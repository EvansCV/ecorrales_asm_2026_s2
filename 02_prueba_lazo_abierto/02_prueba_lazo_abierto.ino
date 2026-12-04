/*
  Proyecto Grupal 2 — Prueba de frenado a lazo abierto
  NodeMCU ESP-32S + AD33838 + MX1508 + SG90

  Secuencia:
    1. Servo en posición de liberación.
    2. En modo automático, el motor gira durante 7 segundos con PWM fijo.
    3. Se pone IN1 e IN2 en LOW (motor en rueda libre).
    4. El servo aplica 120 grados de frenado.
    5. Se registran RPM y tiempo; al terminar, el servo vuelve a 90 grados.

  Comandos:
    HELP
    R <angulo>
    S <angulo>       (solo en reposo)
    TEST <PWM> <RPM_objetivo> <angulo_freno> <tiempo_max_ms>
    ABORT

  AD33838: DO activo en HIGH; flanco RISING.
  Confirmar nivel lógico de DO (máximo 3.3 V para el ESP32).
  Calibrar el SG90 sin carga antes de conectar la zapata.
*/

#include <Arduino.h>
#include <ESP32Servo.h>
#include <esp_arduino_version.h>
#include <string.h>
#include <stdio.h>

const uint8_t PIN_SENSOR = 27;
const uint8_t PIN_MOTOR_IN1 = 26;  // MX1508: canal A, entrada PWM
const uint8_t PIN_MOTOR_IN2 = 25;  // MX1508: canal A, entrada de direccion
const uint8_t PIN_SERVO = 14;     // GPIO14, mismo lado de la placa que GPIO27

const uint8_t MARKS_PER_REV = 8;
const uint32_t MIN_PULSE_US = 1500;
const uint32_t STOP_TIMEOUT_US = 2000000UL;

const uint32_t PWM_FREQ_HZ = 1000;
const uint8_t PWM_RES_BITS = 8;
const uint8_t PWM_CHANNEL = 7;

const uint32_t SPINUP_TIMEOUT_MS = 20000;
const uint32_t LOG_INTERVAL_MS = 50;
const uint32_t MIN_BRAKE_TIME_MS = 500;
const float STOP_RPM = 5.0f;

// MODO AUTOMATICO: habilitar despues de calibrar el SG90 y comprobar el motor.
// Al cambiar a true, el ensayo comienza solo 5 s despues del arranque.
const bool AUTO_START_ENABLED = true;
const uint32_t AUTO_START_DELAY_MS = 5000;
const uint8_t AUTO_TEST_PWM = 255;
const uint32_t AUTO_SPINUP_DURATION_MS = 7000;  // Motor gira 7 s antes de aplicar el freno.
const int AUTO_RELEASE_ANGLE = 90;
const int AUTO_BRAKE_ANGLE = 120;
const uint32_t AUTO_MAX_BRAKE_MS = 6000;
const uint32_t IDLE_STATUS_INTERVAL_MS = 1000;
const uint32_t SPINUP_NO_PULSE_MS = 8000;  // Margen para completar el giro automatico de 7 s.

int releaseAngle = 90;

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

// Declarar el tipo antes de las funciones para el preprocesador de Arduino.
struct SpeedSnapshot {
  uint32_t lastUs;
  uint32_t periodUs;
  uint32_t count;
};

// Prototipos explícitos para evitar problemas del preprocesador Arduino.
SpeedSnapshot readSpeedSnapshot();
float calculateRPM(const SpeedSnapshot &s, uint32_t nowUs);
float calculateOmega(const SpeedSnapshot &s, uint32_t nowUs);
void logData(const char *phase, long brakeMs,
             const SpeedSnapshot &s, float rpm, float omega);

size_t inputPos = 0;

bool autoStartPending = AUTO_START_ENABLED;
uint32_t bootMs = 0;
uint32_t lastIdleStatusMs = 0;
uint32_t startPulseCount = 0;
bool timedSpinupActive = false;

void setupMotorPWM() {
  // MX1508: IN1/IN2 controlan MOTOR-A. Ambos LOW = rueda libre.
  pinMode(PIN_MOTOR_IN1, OUTPUT);
  pinMode(PIN_MOTOR_IN2, OUTPUT);
  digitalWrite(PIN_MOTOR_IN1, LOW);
  digitalWrite(PIN_MOTOR_IN2, LOW);

#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttach(PIN_MOTOR_IN1, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcWrite(PIN_MOTOR_IN1, 0);
#else
  ledcSetup(PWM_CHANNEL, PWM_FREQ_HZ, PWM_RES_BITS);
  ledcAttachPin(PIN_MOTOR_IN1, PWM_CHANNEL);
  ledcWrite(PWM_CHANNEL, 0);
#endif
}

void setMotorPWM(uint8_t duty) {
  currentMotorPWM = duty;

  // Giro en un solo sentido: IN2 LOW y PWM aplicado a IN1.
  // duty=0 deja IN1 e IN2 en LOW (rueda libre).
  digitalWrite(PIN_MOTOR_IN2, LOW);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(PIN_MOTOR_IN1, duty);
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
  const uint32_t now = micros();
  portENTER_CRITICAL_ISR(&pulseMux);
  if (lastPulseUs == 0) {
    lastPulseUs = now;
    pulseCount++;
  } else {
    const uint32_t dt = now - lastPulseUs;
    if (dt >= MIN_PULSE_US) {
      pulsePeriodUs = dt;
      lastPulseUs = now;
      pulseCount++;
    }
  }
  portEXIT_CRITICAL_ISR(&pulseMux);
}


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
  Serial.println("# R <angulo> : definir posicion de liberacion");
  Serial.println("# S <angulo> : mover servo manualmente, solo en IDLE");
  Serial.println("# TEST <PWM> <RPM_objetivo> <angulo_freno> <max_ms>");
  Serial.println("# ABORT      : detener motor y liberar servo");
}

void finishTest(const char *reason, float finalRPM) {
  const uint32_t duration = (runState == BRAKING)
                          ? (millis() - brakeStartMs) : 0;
  setMotorPWM(0);
  setServoAngle(releaseAngle);
  Serial.printf("# TEST_END,%s,initial_rpm=%.2f,final_rpm=%.2f,brake_duration_ms=%lu\n",
                reason, initialBrakeRPM, finalRPM, (unsigned long)duration);
  runState = IDLE;
  timedSpinupActive = false;
  Serial.printf("# BRAKE_RELEASED,servo_deg=%d\n", releaseAngle);
}

void startTest(int pwm, float rpmGoal, int brakeAngle, unsigned long maxMs, bool timedSpinup) {
  if (runState != IDLE) {
    Serial.println("# ERROR: ya hay una prueba activa");
    return;
  }
  if (pwm < 1 || pwm > 255 || rpmGoal < 5.0f || rpmGoal > 3000.0f ||
      brakeAngle < 0 || brakeAngle > 180 || maxMs < 1000 || maxMs > 60000) {
    Serial.println("# ERROR: parametros fuera de rango");
    return;
  }

  testPWM = (uint8_t)pwm;
  targetRPM = rpmGoal;
  testBrakeAngle = brakeAngle;
  maxBrakeMs = (uint32_t)maxMs;
  timedSpinupActive = timedSpinup;

  setServoAngle(releaseAngle);
  setMotorPWM(testPWM);

  testStartMs = millis();
  startPulseCount = readSpeedSnapshot().count;
  lastLogMs = 0;
  initialBrakeRPM = 0.0f;
  runState = SPINUP;

  Serial.println("# TEST_START");
  if (timedSpinupActive) {
    Serial.printf("# MOTOR_START,pwm=%u,spinup_ms=%lu\n", testPWM,
                  (unsigned long)AUTO_SPINUP_DURATION_MS);
  } else {
    Serial.printf("# MOTOR_START,pwm=%u,target_rpm=%.2f\n", testPWM, targetRPM);
  }
  Serial.println("DATA,t_test_ms,t_brake_ms,phase,pulses_total,period_us,rpm,omega_rad_s,motor_pwm,servo_deg");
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
    if (parsed == 4) startTest(pwm, rpmGoal, brakeAngle, maxMs, false);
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
      if (inputPos < sizeof(inputBuffer) - 1) {
        inputBuffer[inputPos++] = c;
      } else {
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
  delay(1200);  // Permite abrir el Monitor Serial antes del primer mensaje.
  bootMs = millis();
  setupMotorPWM();
  setMotorPWM(0);

  pinMode(PIN_SENSOR, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_SENSOR), onMarkDetected, RISING);

  releaseAngle = AUTO_RELEASE_ANGLE;
  setServoAngle(releaseAngle);

  Serial.println();
  Serial.println("# PRUEBA DE FRENADO A LAZO ABIERTO — MX1508");
  Serial.printf("# AUTO_START_ENABLED=%s\n", AUTO_START_ENABLED ? "true" : "false");
  Serial.println("# El monitor muestra estado y datos; no requiere comandos si se habilita AUTO_START.");
  Serial.println("# Calibre los angulos del servo antes de habilitar el modo automatico.");
  printHelp();
  Serial.println("# Estado: IDLE, esperando configuracion/arranque automatico.");
}

void loop() {
  readSerialCommands();

  const uint32_t nowMs = millis();

  if (runState == IDLE) {
    if (AUTO_START_ENABLED && autoStartPending &&
        nowMs - bootMs >= AUTO_START_DELAY_MS) {
      autoStartPending = false;
      Serial.println("# AUTO_START: iniciando prueba de frenado convencional");
      startTest(AUTO_TEST_PWM, 20.0f,
                AUTO_BRAKE_ANGLE, AUTO_MAX_BRAKE_MS, true);
      return;
    }

    if (nowMs - lastIdleStatusMs >= IDLE_STATUS_INTERVAL_MS) {
      lastIdleStatusMs = nowMs;
      const SpeedSnapshot idleSnapshot = readSpeedSnapshot();
      const float idleRPM = calculateRPM(idleSnapshot, micros());
      Serial.printf("# IDLE, rpm=%.2f, pulsos=%lu, motor_pwm=%u, servo_deg=%d\n",
                    idleRPM, (unsigned long)idleSnapshot.count,
                    currentMotorPWM, currentServoAngle);
    }
    return;
  }
  const uint32_t nowUs = micros();
  const SpeedSnapshot s = readSpeedSnapshot();
  const float rpm = calculateRPM(s, nowUs);
  const float omega = calculateOmega(s, nowUs);

  if (runState == SPINUP) {
    if (s.count == startPulseCount &&
        nowMs - testStartMs >= SPINUP_NO_PULSE_MS) {
      finishTest("NO_SENSOR_PULSES", rpm);
      return;
    }
    if (nowMs - testStartMs > SPINUP_TIMEOUT_MS) {
      finishTest("SPINUP_TIMEOUT", rpm);
      return;
    }
    if (nowMs - lastLogMs >= LOG_INTERVAL_MS) {
      lastLogMs = nowMs;
      logData("SPINUP", -1, s, rpm, omega);
    }
    const bool spinupComplete = timedSpinupActive
        ? (nowMs - testStartMs >= AUTO_SPINUP_DURATION_MS)
        : (rpm >= targetRPM);

    if (spinupComplete) {
      initialBrakeRPM = rpm;
      setMotorPWM(0);                 // Prueba convencional: motor en rueda libre
      setServoAngle(testBrakeAngle);  // Posición fija de frenado
      Serial.printf("# BRAKE_APPLIED,servo_deg=%d,motor_pwm=0\n", testBrakeAngle);
      brakeStartMs = millis();
      lastLogMs = 0;
      runState = BRAKING;
      if (timedSpinupActive) {
        Serial.printf("# SPINUP_COMPLETE,elapsed_ms=%lu,rpm=%.2f\n",
                      (unsigned long)(nowMs - testStartMs), rpm);
      }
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
