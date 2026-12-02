/*
  Proyecto Grupal 2 - CE1110
  Prueba automatizada de frenado a lazo abierto.

  Secuencia:
    1. Servo en posicion de liberacion.
    2. Motor acelera con PWM fijo hasta alcanzar RPM objetivo.
    3. Se deshabilita ENA del L298N (se elimina el accionamiento motriz).
    4. Se ordena al servo un angulo fijo de frenado.
    5. Se registran velocidad, comando del servo y tiempo.

  Monitor Serial: 115200 baudios
  Comandos:
    HELP
    R <angulo>  -> definir angulo de liberacion
    S <angulo>  -> mover servo manualmente (solo en reposo)
    TEST <PWM> <RPM_objetivo> <angulo_freno> <tiempo_max_ms>
    ABORT       -> abortar prueba

  Ejemplo ilustrativo: TEST 90 400 110 12000
  No usar esos angulos sin calibrar primero el mecanismo.
  El angulo del servo no es una medicion directa de fuerza o torque.
*/

#include <Arduino.h>
#include <ESP32Servo.h>
#include <esp_arduino_version.h>
#include <string.h>
#include <stdio.h>

const uint8_t PIN_KY033_DO = 27;
const uint8_t PIN_L298_ENA = 25;
const uint8_t PIN_L298_IN1 = 26;
const uint8_t PIN_L298_IN2 = 33;
const uint8_t PIN_SERVO    = 18;

const uint8_t MARKS_PER_REV = 8;
const uint32_t MIN_PULSE_US = 300;
const uint32_t STOP_TIMEOUT_US = 1500000;

const uint32_t PWM_FREQ_HZ = 1000;
const uint8_t PWM_RES_BITS = 8;
const uint8_t PWM_CHANNEL = 7;

const uint32_t SPINUP_TIMEOUT_MS = 20000;
const uint32_t LOG_INTERVAL_MS = 20; // 50 registros/s
const uint32_t MIN_BRAKE_TIME_MS = 500;
const float STOP_RPM = 5.0f;

int releaseAngle = 90; // calibrar descargado antes de conectar la zapata

Servo brakeServo;
bool servoAttached = false;
int currentServoAngle = 90;
uint8_t currentMotorPWM = 0;

portMUX_TYPE pulseMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t lastPulseUs = 0;
volatile uint32_t pulsePeriodUs = 0;
volatile uint32_t pulseCount = 0;

enum RunState { IDLE, SPINUP, BRAKING };
RunState runState = IDLE;

uint8_t testPWM = 0;
float targetRPM = 0.0f;
int testBrakeAngle = 90;
uint32_t maxBrakeMs = 12000;
uint32_t testStartMs = 0;
uint32_t brakeStartMs = 0;
uint32_t lastLogMs = 0;
float initialBrakeRPM = 0.0f;

char inputBuffer[120];
size_t inputPos = 0;

void setupMotorPWM() {
  pinMode(PIN_L298_IN1, OUTPUT);
  pinMode(PIN_L298_IN2, OUTPUT);
  digitalWrite(PIN_L298_IN1, HIGH);
  digitalWrite(PIN_L298_IN2, LOW);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_L298_ENA, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcWrite(PIN_L298_ENA, 0);
#else
  ledcSetup(PWM_CHANNEL, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttachPin(PIN_L298_ENA, PWM_CHANNEL);
  ledcWrite(PWM_CHANNEL, 0);
#endif
}

void setMotorPWM(uint8_t duty) {
  currentMotorPWM = duty;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_L298_ENA, duty);
#else
  ledcWrite(PWM_CHANNEL, duty);
#endif
}

void setServoAngle(int angle) {
  angle = constrain(angle, 0, 180);
  if (!servoAttached) {
    brakeServo.setPeriodHertz(50);
    brakeServo.attach(PIN_SERVO, 500, 2400);
    servoAttached = true;
  }
  brakeServo.write(angle);
  currentServoAngle = angle;
}

void IRAM_ATTR onMarkDetected() {
  const uint32_t nowUs = micros();
  portENTER_CRITICAL_ISR(&pulseMux);
  if (lastPulseUs == 0) {
    lastPulseUs = nowUs;
    pulseCount++;
  } else {
    const uint32_t dt = nowUs - lastPulseUs;
    if (dt >= MIN_PULSE_US) {
      pulsePeriodUs = dt;
      lastPulseUs = nowUs;
      pulseCount++;
    }
  }
  portEXIT_CRITICAL_ISR(&pulseMux);
}

struct SpeedSnapshot {
  uint32_t lastUs;
  uint32_t periodUs;
  uint32_t count;
};

SpeedSnapshot readSpeedSnapshot() {
  SpeedSnapshot s;
  portENTER_CRITICAL(&pulseMux);
  s.lastUs = lastPulseUs;
  s.periodUs = pulsePeriodUs;
  s.count = pulseCount;
  portEXIT_CRITICAL(&pulseMux);
  return s;
}

float calculateRPM(const SpeedSnapshot &s, uint32_t nowUs) {
  if (s.lastUs == 0 || s.periodUs == 0) return 0.0f;
  if ((uint32_t)(nowUs - s.lastUs) > STOP_TIMEOUT_US) return 0.0f;
  return 60000000.0f / (MARKS_PER_REV * (float)s.periodUs);
}

float calculateOmega(const SpeedSnapshot &s, uint32_t nowUs) {
  if (s.lastUs == 0 || s.periodUs == 0) return 0.0f;
  if ((uint32_t)(nowUs - s.lastUs) > STOP_TIMEOUT_US) return 0.0f;
  return (2.0f * PI * 1000000.0f) /
         (MARKS_PER_REV * (float)s.periodUs);
}

void printHelp() {
  Serial.println("# R <angulo> : definir posicion de liberacion (0..180)");
  Serial.println("# S <angulo> : mover servo manualmente, solo en IDLE");
  Serial.println("# TEST <PWM> <RPM_objetivo> <angulo_freno> <max_ms>");
  Serial.println("# ABORT      : detener motor y liberar servo");
  Serial.println("# Ejemplo ilustrativo: TEST 90 400 110 12000");
}

void finishTest(const char *reason, float finalRPM) {
  const uint32_t duration = (runState == BRAKING)
                          ? (millis() - brakeStartMs) : 0;
  setMotorPWM(0);
  setServoAngle(releaseAngle);
  Serial.printf("# TEST_END,%s,initial_rpm=%.2f,final_rpm=%.2f,brake_duration_ms=%lu\n",
                reason, initialBrakeRPM, finalRPM, (unsigned long)duration);
  runState = IDLE;
}

void startTest(int pwm, float rpmGoal, int brakeAngle, unsigned long maxMs) {
  if (runState != IDLE) {
    Serial.println("# ERROR: ya hay una prueba activa");
    return;
  }
  if (pwm < 1 || pwm > 255 || rpmGoal <= STOP_RPM || rpmGoal > 10000.0f ||
      brakeAngle < 0 || brakeAngle > 180 || maxMs < 1000 || maxMs > 60000) {
    Serial.println("# ERROR: parametros fuera de rango");
    return;
  }

  testPWM = (uint8_t)pwm;
  targetRPM = rpmGoal;
  testBrakeAngle = brakeAngle;
  maxBrakeMs = (uint32_t)maxMs;

  setServoAngle(releaseAngle);
  setMotorPWM(testPWM);
  testStartMs = millis();
  lastLogMs = 0;
  initialBrakeRPM = 0.0f;
  runState = SPINUP;

  Serial.println("# TEST_START");
  Serial.println("DATA,t_global_ms,t_brake_ms,phase,pulses_total,period_us,rpm,omega_rad_s,motor_pwm,servo_deg");
}

void handleCommand(char *line) {
  while (*line == ' ') line++;
  if (*line == '\0') return;

  if (strcmp(line, "HELP") == 0 || strcmp(line, "help") == 0) {
    printHelp();
    return;
  }

  if (strcmp(line, "ABORT") == 0 || strcmp(line, "abort") == 0) {
    if (runState != IDLE) {
      const SpeedSnapshot s = readSpeedSnapshot();
      finishTest("ABORT", calculateRPM(s, micros()));
    } else {
      setMotorPWM(0);
      setServoAngle(releaseAngle);
      Serial.println("# Sistema detenido; servo liberado");
    }
    return;
  }

  if (line[0] == 'R' || line[0] == 'r') {
    if (runState != IDLE) {
      Serial.println("# ERROR: no cambiar liberacion durante una prueba");
      return;
    }
    int angle;
    if (sscanf(line + 1, "%d", &angle) == 1 && angle >= 0 && angle <= 180) {
      releaseAngle = angle;
      setServoAngle(releaseAngle);
      Serial.printf("# Angulo de liberacion=%d\n", releaseAngle);
    } else {
      Serial.println("# Uso: R <angulo 0..180>");
    }
    return;
  }

  if (line[0] == 'S' || line[0] == 's') {
    if (runState != IDLE) {
      Serial.println("# ERROR: servo ocupado durante la prueba");
      return;
    }
    int angle;
    if (sscanf(line + 1, "%d", &angle) == 1 && angle >= 0 && angle <= 180) {
      setServoAngle(angle);
      Serial.printf("# Servo=%d grados\n", angle);
    } else {
      Serial.println("# Uso: S <angulo 0..180>");
    }
    return;
  }

  if (strncmp(line, "TEST", 4) == 0 || strncmp(line, "test", 4) == 0) {
    int pwm, brakeAngle;
    float rpmGoal;
    unsigned long maxMs;
    const int parsed = sscanf(line, "%*s %d %f %d %lu",
                              &pwm, &rpmGoal, &brakeAngle, &maxMs);
    if (parsed == 4) startTest(pwm, rpmGoal, brakeAngle, maxMs);
    else Serial.println("# Uso: TEST <PWM> <RPM_objetivo> <angulo_freno> <max_ms>");
    return;
  }

  Serial.println("# Comando no reconocido. Escriba HELP");
}

void readSerialCommands() {
  while (Serial.available()) {
    const char c = (char)Serial.read();
    if (c == '\n') {
      inputBuffer[inputPos] = '\0';
      handleCommand(inputBuffer);
      inputPos = 0;
    } else if (c != '\r') {
      if (inputPos < sizeof(inputBuffer) - 1) inputBuffer[inputPos++] = c;
      else {
        inputPos = 0;
        Serial.println("# ERROR: comando demasiado largo");
      }
    }
  }
}

void logData(const char *phase, long brakeMs,
             const SpeedSnapshot &s, float rpm, float omega) {
  Serial.printf("DATA,%lu,%ld,%s,%lu,%lu,%.2f,%.4f,%u,%d\n",
                (unsigned long)(millis() - testStartMs), brakeMs, phase,
                (unsigned long)s.count, (unsigned long)s.periodUs,
                rpm, omega, currentMotorPWM, currentServoAngle);
}

void setup() {
  Serial.begin(115200);
  setupMotorPWM();
  setMotorPWM(0);
  pinMode(PIN_KY033_DO, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_KY033_DO), onMarkDetected, FALLING);
  setServoAngle(releaseAngle);
  Serial.println("# PRUEBA DE FRENADO A LAZO ABIERTO");
  printHelp();
}

void loop() {
  readSerialCommands();
  if (runState == IDLE) return;

  const uint32_t nowMs = millis();
  const uint32_t nowUs = micros();
  const SpeedSnapshot s = readSpeedSnapshot();
  const float rpm = calculateRPM(s, nowUs);
  const float omega = calculateOmega(s, nowUs);

  if (runState == SPINUP) {
    if (nowMs - testStartMs > SPINUP_TIMEOUT_MS) {
      finishTest("SPINUP_TIMEOUT", rpm);
      return;
    }
    if (nowMs - lastLogMs >= LOG_INTERVAL_MS) {
      lastLogMs = nowMs;
      logData("SPINUP", -1, s, rpm, omega);
    }
    if (rpm >= targetRPM) {
      initialBrakeRPM = rpm;
      setMotorPWM(0);             // ENA=0: puente deshabilitado, motor en rueda libre
      setServoAngle(testBrakeAngle); // escalon de frenado
      brakeStartMs = millis();
      lastLogMs = 0;
      runState = BRAKING;
      Serial.printf("# BRAKE_START,initial_rpm=%.2f,brake_angle=%d\n",
                    initialBrakeRPM, testBrakeAngle);
    }
    return;
  }

  if (runState == BRAKING) {
    const uint32_t elapsedBrake = nowMs - brakeStartMs;
    if (nowMs - lastLogMs >= LOG_INTERVAL_MS) {
      lastLogMs = nowMs;
      logData("BRAKE", (long)elapsedBrake, s, rpm, omega);
    }
    if (elapsedBrake >= MIN_BRAKE_TIME_MS && rpm <= STOP_RPM) {
      finishTest("STOPPED", rpm);
      return;
    }
    if (elapsedBrake >= maxBrakeMs) {
      finishTest("MAX_TIME", rpm);
      return;
    }
  }
}
