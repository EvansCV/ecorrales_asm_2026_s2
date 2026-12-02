/*
  Proyecto Grupal 2 - CE1110
  ESP32 DevKit V1 + KY-033 + L298N + MG90S

  Objetivo:
    - Verificar las 8 marcas por revolucion.
    - Medir periodo entre marcas, RPM y velocidad angular.
    - Accionar el motor en lazo abierto con PWM manual.
    - Posicionar el servo manualmente para calibrar el mecanismo.

  Monitor Serial: 115200 baudios
  Comandos:
    HELP       -> muestra comandos
    M 0..255   -> PWM del motor
    S 0..180   -> posicion del servo
    STOP       -> apaga el motor y devuelve el servo al angulo de liberacion

  IMPORTANTE: RELEASE_ANGLE es un valor inicial. Calibrar el servo sin
  la zapata conectada antes de utilizar el mecanismo de frenado.
*/

#include <Arduino.h>
#include <ESP32Servo.h>
#include <esp_arduino_version.h>

// Pines ESP32 DevKit V1
const uint8_t PIN_KY033_DO = 27;
const uint8_t PIN_L298_ENA = 25;
const uint8_t PIN_L298_IN1 = 26;
const uint8_t PIN_L298_IN2 = 33;
const uint8_t PIN_SERVO    = 18;

// Sensor: ocho marcas por revolucion
const uint8_t MARKS_PER_REV = 8;
const uint32_t MIN_PULSE_US = 300;
const uint32_t STOP_TIMEOUT_US = 1500000;
const uint32_t REPORT_INTERVAL_MS = 100;

// PWM motor
const uint32_t PWM_FREQ_HZ = 1000;
const uint8_t PWM_RES_BITS = 8;
// Canal 7 para evitar colision con los canales LEDC usados por ESP32Servo
const uint8_t PWM_CHANNEL = 7;

// Posicion inicial: calibrar con el servo descargado
int RELEASE_ANGLE = 90;

Servo brakeServo;
bool servoAttached = false;
uint8_t motorPWM = 0;
int servoAngle = 90;

portMUX_TYPE pulseMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t lastPulseUs = 0;
volatile uint32_t pulsePeriodUs = 0;
volatile uint32_t pulseCount = 0;

uint32_t lastReportMs = 0;
uint32_t previousPulseCount = 0;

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
  motorPWM = duty;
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
  servoAngle = angle;
}

// Una interrupcion por marca. Cambiar FALLING por RISING si la salida DO
// del modulo entrega la polaridad contraria.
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
  Serial.println("# Comandos:");
  Serial.println("# M 0..255 : PWM motor");
  Serial.println("# S 0..180 : angulo servo manual");
  Serial.println("# R 0..180 : definir angulo de liberacion y mover servo");
  Serial.println("# STOP     : motor apagado y servo a RELEASE_ANGLE");
  Serial.println("# HELP     : ayuda");
}

void handleSerial() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();

  if (cmd.equalsIgnoreCase("HELP")) {
    printHelp();
  } else if (cmd.equalsIgnoreCase("STOP")) {
    setMotorPWM(0);
    setServoAngle(RELEASE_ANGLE);
    Serial.println("# STOP ejecutado");
  } else if (cmd.startsWith("M ") || cmd.startsWith("m ")) {
    int value = constrain(cmd.substring(2).toInt(), 0, 255);
    setMotorPWM((uint8_t)value);
    Serial.printf("# Motor PWM=%d\n", value);
  } else if (cmd.startsWith("S ") || cmd.startsWith("s ")) {
    int value = constrain(cmd.substring(2).toInt(), 0, 180);
    setServoAngle(value);
    Serial.printf("# Servo angulo=%d grados\n", value);
  } else if (cmd.startsWith("R ") || cmd.startsWith("r ")) {
    RELEASE_ANGLE = constrain(cmd.substring(2).toInt(), 0, 180);
    setServoAngle(RELEASE_ANGLE);
    Serial.printf("# Angulo de liberacion=%d grados\n", RELEASE_ANGLE);
  } else if (cmd.length() > 0) {
    Serial.println("# Comando no reconocido. Escriba HELP");
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(20);
  setupMotorPWM();
  setMotorPWM(0);

  pinMode(PIN_KY033_DO, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_KY033_DO), onMarkDetected, FALLING);

  // Comprobar primero el recorrido del servo sin zapata ni carga mecanica.
  setServoAngle(RELEASE_ANGLE);

  Serial.println("# PRUEBA DE ADQUISICION KY-033");
  Serial.println("# 8 marcas/rev; una deteccion por marca");
  Serial.println("t_ms,pulsos_totales,pulsos_ventana,periodo_us,rpm,omega_rad_s,motor_pwm,servo_deg");
  printHelp();
  lastReportMs = millis();
}

void loop() {
  handleSerial();
  const uint32_t nowMs = millis();

  if (nowMs - lastReportMs >= REPORT_INTERVAL_MS) {
    lastReportMs = nowMs;
    const uint32_t nowUs = micros();
    const SpeedSnapshot s = readSpeedSnapshot();
    const uint32_t pulsesWindow = s.count - previousPulseCount;
    previousPulseCount = s.count;

    const float rpm = calculateRPM(s, nowUs);
    const float omega = calculateOmega(s, nowUs);

    Serial.printf("%lu,%lu,%lu,%lu,%.2f,%.4f,%u,%d\n",
                  (unsigned long)nowMs,
                  (unsigned long)s.count,
                  (unsigned long)pulsesWindow,
                  (unsigned long)s.periodUs,
                  rpm, omega, motorPWM, servoAngle);
  }
}
