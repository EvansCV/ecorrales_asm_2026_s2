/*
  Proyecto Grupal 2 — ABS didáctico
  NodeMCU ESP-32S + AD33838 + MX1508 + SG90

  Este programa implementa un control ABS de banco con referencia virtual
  de RPM. El motor conserva un PWM fijo durante la modulación para permitir
  que el disco recupere velocidad cuando el servo libera el freno.

  Comandos Serial (115200 baudios):
    HELP
    ABS <PWM> <RPM_objetivo> <angulo_freno> <angulo_liberacion> <duracion_ms>
    THR <liberar_pct> <reaplicar_pct>  (por defecto 20 10)
    M <PWM>       (solo IDLE)
    S <angulo>    (solo IDLE)
    R <angulo>    (solo IDLE; fija liberación)
    STOP / ABORT

  Ejemplo de sintaxis, NO de calibración: ABS 100 100 120 90 15000

  IMPORTANTE:
  - Calibrar el SG90 sin varilla/zapata antes de conectar el mecanismo.
  - Verificar que AD33838 DO no aplique más de 3.3 V al GPIO27.
  - Un solo sensor mide velocidad del disco, no velocidad real del vehículo.
  - El deslizamiento reportado es respecto a una referencia virtual de RPM.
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
const uint32_t RPM_ZERO_TIMEOUT_US = 1800000UL;

const uint32_t PWM_FREQ_HZ = 1000;
const uint8_t PWM_RES_BITS = 8;
const uint8_t PWM_CHANNEL = 7;

const uint32_t SPINUP_TIMEOUT_MS = 30000;
const uint32_t SPINUP_NO_PULSE_MS = 5000;
const uint32_t LOG_INTERVAL_MS = 50;
const uint32_t MIN_SERVO_DWELL_MS = 250;
const uint32_t NO_RECOVERY_TIMEOUT_MS = 3500;
const float MIN_RECOVERY_RPM = 5.0f;

const float DEFAULT_SLIP_RELEASE = 0.20f;
const float DEFAULT_SLIP_REAPPLY = 0.10f;

// MODO AUTOMATICO: habilitar despues de calibrar el SG90 y comprobar el motor.
// Al cambiar a true, ABS comienza solo 5 s despues del arranque.
const bool AUTO_START_ENABLED = true;
const uint32_t AUTO_START_DELAY_MS = 5000;
const uint8_t AUTO_TEST_PWM = 255;
const float AUTO_TARGET_RPM = 20.0f;
const int AUTO_BRAKE_ANGLE = 120;
const int AUTO_RELEASE_ANGLE = 90;
const uint32_t AUTO_DURATION_MS = 10000;
const uint32_t IDLE_STATUS_INTERVAL_MS = 1000;

enum RunState {
  IDLE,
  SPINUP,
  ABS_APPLY,
  ABS_RELEASE
};

RunState runState = IDLE;

Servo brakeServo;
bool servoAttached = false;

int releaseAngle = 90;
int brakeAngle = 120;
int servoAngle = 90;

uint8_t motorPWM = 0;
uint8_t testPWM = 0;

float targetRPM = 100.0f;
float referenceRPM = 0.0f;
float rpmFiltered = 0.0f;
float slipRelease = DEFAULT_SLIP_RELEASE;
float slipReapply = DEFAULT_SLIP_REAPPLY;

uint32_t testStartMs = 0;
uint32_t absStartMs = 0;
uint32_t stateStartMs = 0;
uint32_t lastLogMs = 0;
uint32_t spinupStableSinceMs = 0;
uint32_t startPulseCount = 0;

uint32_t maxDurationMs = 15000;

portMUX_TYPE pulseMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t lastPulseUs = 0;
volatile uint32_t pulsePeriodUs = 0;
volatile uint32_t pulseCount = 0;

char inputBuffer[140];

// Declarar el tipo antes de las funciones para el preprocesador de Arduino.
struct SpeedSnapshot {
  uint32_t lastUs;
  uint32_t periodUs;
  uint32_t count;
};

// Prototipos explícitos para evitar problemas del preprocesador Arduino.
SpeedSnapshot readSpeedSnapshot();
float calculateRPM(const SpeedSnapshot &s, uint32_t nowUs);

size_t inputPos = 0;

bool autoStartPending = AUTO_START_ENABLED;
uint32_t bootMs = 0;
uint32_t lastIdleStatusMs = 0;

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
  motorPWM = duty;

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
  servoAngle = angle;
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

/*
  Usa el mayor entre el último periodo medido y el tiempo desde el último
  pulso. Así la estimación puede bajar suavemente si dejan de llegar marcas.
*/
float calculateRPM(const SpeedSnapshot &s, uint32_t nowUs) {
  if (s.lastUs == 0 || s.periodUs == 0) return 0.0f;

  const uint32_t elapsed = nowUs - s.lastUs;
  if (elapsed > RPM_ZERO_TIMEOUT_US) return 0.0f;

  const uint32_t effectivePeriod =
      (elapsed > s.periodUs) ? elapsed : s.periodUs;

  return 60000000.0f / (MARKS_PER_REV * (float)effectivePeriod);
}

float calculateSlip(float rpm) {
  if (referenceRPM < 1.0f) return 0.0f;
  float slip = (referenceRPM - rpm) / referenceRPM;
  if (slip < 0.0f) slip = 0.0f;
  if (slip > 1.0f) slip = 1.0f;
  return slip;
}

const char *stateName() {
  switch (runState) {
    case SPINUP: return "SPINUP";
    case ABS_APPLY: return "APPLY";
    case ABS_RELEASE: return "RELEASE";
    default: return "IDLE";
  }
}

void printHelp() {
  Serial.println("# Comandos ABS:");
  Serial.println("# ABS <PWM> <RPM_objetivo> <angulo_freno> <angulo_liberacion> <duracion_ms>");
  Serial.println("# THR <liberar_pct> <reaplicar_pct>  (por defecto 20 10)");
  Serial.println("# M <PWM>     : motor manual, solo IDLE");
  Serial.println("# S <angulo>  : servo manual, solo IDLE");
  Serial.println("# R <angulo>  : fijar angulo de liberacion, solo IDLE");
  Serial.println("# STOP / ABORT");
  Serial.println("# Ejemplo de sintaxis: ABS 100 100 120 90 15000");
}

void finishTest(const char *reason, float finalRPM) {
  const uint32_t elapsed = (runState == IDLE) ? 0 : millis() - testStartMs;

  setMotorPWM(0);
  setServoAngle(releaseAngle);

  Serial.printf("# ABS_END,%s,elapsed_ms=%lu,reference_rpm=%.2f,final_rpm=%.2f\n",
                reason, (unsigned long)elapsed, referenceRPM, finalRPM);

  runState = IDLE;
  spinupStableSinceMs = 0;
}

void startAbsTest(int pwm, float rpmGoal, int applyAngle,
                  int freeAngle, unsigned long durationMs) {
  if (runState != IDLE) {
    Serial.println("# ERROR: ya hay una prueba activa");
    return;
  }

  if (pwm < 1 || pwm > 255 ||
      rpmGoal < 5.0f || rpmGoal > 3000.0f ||
      applyAngle < 0 || applyAngle > 180 ||
      freeAngle < 0 || freeAngle > 180 ||
      applyAngle == freeAngle ||
      durationMs < 1000 || durationMs > 60000) {
    Serial.println("# ERROR: parametros fuera de rango");
    return;
  }

  testPWM = (uint8_t)pwm;
  targetRPM = rpmGoal;
  brakeAngle = applyAngle;
  releaseAngle = freeAngle;
  maxDurationMs = (uint32_t)durationMs;

  const SpeedSnapshot s = readSpeedSnapshot();
  startPulseCount = s.count;

  rpmFiltered = 0.0f;
  referenceRPM = 0.0f;
  spinupStableSinceMs = 0;

  setServoAngle(releaseAngle);
  setMotorPWM(testPWM);

  testStartMs = millis();
  absStartMs = 0;
  stateStartMs = testStartMs;
  lastLogMs = 0;
  runState = SPINUP;

  Serial.println("# ABS_START");
  Serial.printf("# MOTOR_START,pwm=%u,target_rpm=%.2f\n", testPWM, targetRPM);
  Serial.println("DATA,t_ms,phase,pulses_total,rpm_reference,rpm,slip_pct,servo_deg,motor_pwm");
}

void handleCommand(char *line) {
  while (*line == ' ') line++;
  if (*line == '\0') return;

  if (strcmp(line, "HELP") == 0 || strcmp(line, "help") == 0) {
    printHelp();
    return;
  }

  if (strcmp(line, "STOP") == 0 || strcmp(line, "stop") == 0 ||
      strcmp(line, "ABORT") == 0 || strcmp(line, "abort") == 0) {
    const SpeedSnapshot s = readSpeedSnapshot();
    const float rpm = calculateRPM(s, micros());
    if (runState != IDLE) {
      finishTest("ABORT", rpm);
    } else {
      setMotorPWM(0);
      setServoAngle(releaseAngle);
      Serial.println("# Motor detenido; servo liberado");
    }
    return;
  }

  if (line[0] == 'T' || line[0] == 't') {
    int releasePct, reapplyPct;
    if (sscanf(line + 3, "%d %d", &releasePct, &reapplyPct) == 2 &&
        releasePct > 0 && releasePct <= 80 &&
        reapplyPct >= 0 && reapplyPct < releasePct) {
      if (runState != IDLE) {
        Serial.println("# ERROR: cambiar THR solo en IDLE");
      } else {
        slipRelease = releasePct / 100.0f;
        slipReapply = reapplyPct / 100.0f;
        Serial.printf("# Umbrales: liberar=%.1f%% reaplicar=%.1f%%\n",
                      slipRelease * 100.0f, slipReapply * 100.0f);
      }
    } else {
      Serial.println("# Uso: THR <liberar_pct> <reaplicar_pct>");
    }
    return;
  }

  if (line[0] == 'R' || line[0] == 'r') {
    if (runState != IDLE) {
      Serial.println("# ERROR: no cambiar liberacion durante ABS");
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
      Serial.println("# ERROR: servo ocupado durante ABS");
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

  if (line[0] == 'M' || line[0] == 'm') {
    if (runState != IDLE) {
      Serial.println("# ERROR: motor ocupado durante ABS");
      return;
    }
    int pwm;
    if (sscanf(line + 1, "%d", &pwm) == 1 && pwm >= 0 && pwm <= 255) {
      setMotorPWM((uint8_t)pwm);
      Serial.printf("# Motor PWM=%d\n", pwm);
    } else {
      Serial.println("# Uso: M <PWM 0..255>");
    }
    return;
  }

  if (strncmp(line, "ABS", 3) == 0 || strncmp(line, "abs", 3) == 0) {
    int pwm, applyAngle, freeAngle;
    float rpmGoal;
    unsigned long durationMs;
    const int parsed = sscanf(line, "%*s %d %f %d %d %lu",
                              &pwm, &rpmGoal, &applyAngle,
                              &freeAngle, &durationMs);
    if (parsed == 5) {
      startAbsTest(pwm, rpmGoal, applyAngle, freeAngle, durationMs);
    } else {
      Serial.println("# Uso: ABS <PWM> <RPM_objetivo> <angulo_freno> <angulo_liberacion> <duracion_ms>");
    }
    return;
  }

  Serial.println("# Comando desconocido. Escriba HELP");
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

void logData(uint32_t nowMs, float rpm, float slip) {
  Serial.printf("DATA,%lu,%s,%lu,%.2f,%.2f,%.2f,%d,%u\n",
                (unsigned long)(nowMs - testStartMs),
                stateName(),
                (unsigned long)pulseCount,
                referenceRPM,
                rpm,
                slip * 100.0f,
                servoAngle,
                motorPWM);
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
  brakeAngle = AUTO_BRAKE_ANGLE;
  setServoAngle(releaseAngle);

  Serial.println();
  Serial.println("# CONTROL ABS DIDACTICO — AD33838 + MX1508 + SG90");
  Serial.println("# Referencia virtual de RPM; el motor conserva PWM durante ABS");
  Serial.printf("# AUTO_START_ENABLED=%s\n", AUTO_START_ENABLED ? "true" : "false");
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
      Serial.println("# AUTO_START: iniciando prueba ABS");
      startAbsTest(AUTO_TEST_PWM, AUTO_TARGET_RPM,
                   AUTO_BRAKE_ANGLE, AUTO_RELEASE_ANGLE,
                   AUTO_DURATION_MS);
      return;
    }

    if (nowMs - lastIdleStatusMs >= IDLE_STATUS_INTERVAL_MS) {
      lastIdleStatusMs = nowMs;
      const SpeedSnapshot idleSnapshot = readSpeedSnapshot();
      const float idleRPM = calculateRPM(idleSnapshot, micros());
      Serial.printf("# IDLE, rpm=%.2f, pulsos=%lu, motor_pwm=%u, servo_deg=%d\n",
                    idleRPM, (unsigned long)idleSnapshot.count,
                    motorPWM, servoAngle);
    }
    return;
  }
  const uint32_t nowUs = micros();
  const SpeedSnapshot s = readSpeedSnapshot();

  const float rpmRaw = calculateRPM(s, nowUs);
  // Filtro exponencial sencillo para reducir saltos de la medición por pulsos.
  rpmFiltered += 0.35f * (rpmRaw - rpmFiltered);

  if (runState == SPINUP) {
    if (nowMs - testStartMs > SPINUP_TIMEOUT_MS) {
      finishTest("SPINUP_TIMEOUT", rpmFiltered);
      return;
    }

    if (s.count == startPulseCount &&
        nowMs - testStartMs > SPINUP_NO_PULSE_MS) {
      finishTest("NO_SENSOR_PULSES", rpmFiltered);
      return;
    }

    if (rpmFiltered >= targetRPM * 0.95f) {
      if (spinupStableSinceMs == 0) spinupStableSinceMs = nowMs;

      if (nowMs - spinupStableSinceMs >= 300) {
        referenceRPM = rpmFiltered;
        absStartMs = nowMs;
        stateStartMs = nowMs;
        setServoAngle(brakeAngle);
        runState = ABS_APPLY;
        Serial.printf("# ABS_BRAKE_START,reference_rpm=%.2f,apply_angle=%d\n",
                      referenceRPM, brakeAngle);
      }
    } else {
      spinupStableSinceMs = 0;
    }

    if (nowMs - lastLogMs >= LOG_INTERVAL_MS) {
      lastLogMs = nowMs;
      logData(nowMs, rpmFiltered, 0.0f);
    }
    return;
  }

  const float slip = calculateSlip(rpmFiltered);

  if (runState == ABS_APPLY) {
    if (slip >= slipRelease &&
        nowMs - stateStartMs >= MIN_SERVO_DWELL_MS) {
      setServoAngle(releaseAngle);
      runState = ABS_RELEASE;
      stateStartMs = nowMs;
      Serial.printf("# ABS_RELEASE,slip_pct=%.2f,rpm=%.2f\n",
                    slip * 100.0f, rpmFiltered);
    }
  } else if (runState == ABS_RELEASE) {
    // Compensa lentamente cambios pequeños de velocidad del motor mientras
    // el freno está liberado; la referencia no se reduce por una caída rápida.
    if (rpmFiltered > referenceRPM) {
      referenceRPM = 0.995f * referenceRPM + 0.005f * rpmFiltered;
    }

    if (slip <= slipReapply &&
        nowMs - stateStartMs >= MIN_SERVO_DWELL_MS &&
        rpmFiltered > MIN_RECOVERY_RPM) {
      setServoAngle(brakeAngle);
      runState = ABS_APPLY;
      stateStartMs = nowMs;
      Serial.printf("# ABS_APPLY,slip_pct=%.2f,rpm=%.2f\n",
                    slip * 100.0f, rpmFiltered);
    }

    if (rpmFiltered <= MIN_RECOVERY_RPM &&
        nowMs - stateStartMs >= NO_RECOVERY_TIMEOUT_MS) {
      finishTest("NO_RECOVERY", rpmFiltered);
      return;
    }
  }

  if (nowMs - lastLogMs >= LOG_INTERVAL_MS) {
    lastLogMs = nowMs;
    logData(nowMs, rpmFiltered, slip);
  }

  if (nowMs - absStartMs >= maxDurationMs) {
    finishTest("TIME_LIMIT", rpmFiltered);
    return;
  }
}
