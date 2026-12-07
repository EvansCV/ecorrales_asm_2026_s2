/*
  Proyecto Grupal 2 — Adquisición de velocidad
  NodeMCU ESP-32S + AD33838 + MX1508 + SG90

  Monitor Serial: 115200 baudios
  Comandos:
    HELP
    M 0..255  -> PWM motor
    S 0..180  -> posición manual servo
    R 0..180  -> definir y mover a posición de liberación
    STOP      -> motor apagado y servo liberado

  AD33838: salida digital activa en HIGH. Se cuenta el flanco RISING.
  Confirmar que DO no supere 3.3 V antes de conectarlo al GPIO27.
  Disco: 8 marcas por revolución.
*/

#include <Arduino.h>
#include <ESP32Servo.h>
#include <esp_arduino_version.h>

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

int releaseAngle = 90;
int servoAngle = 90;
uint8_t motorPWM = 0;

Servo servo;
bool servoAttached = false;

portMUX_TYPE pulseMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t lastPulseUs = 0;
volatile uint32_t pulsePeriodUs = 0;
volatile uint32_t pulseCount = 0;

uint32_t lastReportMs = 0;
uint32_t previousPulseCount = 0;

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
    servo.setPeriodHertz(50);
    servo.attach(PIN_SERVO, 500, 2400);
    servoAttached = true;
  }
  servo.write(angle);
  servoAngle = angle;
}

void IRAM_ATTR onMark() {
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


void printHelp() {
  Serial.println("# HELP");
  Serial.println("# M 0..255 : PWM motor");
  Serial.println("# S 0..180 : posicion manual del servo");
  Serial.println("# R 0..180 : definir y mover a posicion de liberacion");
  Serial.println("# STOP     : motor apagado y servo liberado");
}

void handleSerial() {
  if (!Serial.available()) return;

  String cmd = Serial.readStringUntil('\n');
  cmd.trim();

  if (cmd.equalsIgnoreCase("HELP")) {
    printHelp();
  } else if (cmd.equalsIgnoreCase("STOP")) {
    setMotorPWM(0);
    setServoAngle(releaseAngle);
    Serial.println("# STOP ejecutado");
  } else if (cmd.startsWith("M ") || cmd.startsWith("m ")) {
    const int value = constrain(cmd.substring(2).toInt(), 0, 255);
    setMotorPWM((uint8_t)value);
    Serial.printf("# Motor PWM=%d\n", value);
  } else if (cmd.startsWith("S ") || cmd.startsWith("s ")) {
    const int value = constrain(cmd.substring(2).toInt(), 0, 180);
    setServoAngle(value);
    Serial.printf("# Servo=%d grados\n", value);
  } else if (cmd.startsWith("R ") || cmd.startsWith("r ")) {
    releaseAngle = constrain(cmd.substring(2).toInt(), 0, 180);
    setServoAngle(releaseAngle);
    Serial.printf("# Liberacion=%d grados\n", releaseAngle);
  } else if (cmd.length() > 0) {
    Serial.println("# Comando desconocido. Escriba HELP");
  }
}

void setup() {
  Serial.begin(115200);
  Serial.setTimeout(25);

  setupMotorPWM();
  setMotorPWM(0);

  pinMode(PIN_SENSOR, INPUT);
  attachInterrupt(digitalPinToInterrupt(PIN_SENSOR), onMark, RISING);

  setServoAngle(releaseAngle);

  Serial.println("# ADQUISICION DE VELOCIDAD — AD33838");
  Serial.println("# Verifique 8 pulsos por vuelta");
  Serial.println("t_ms,pulsos_totales,pulsos_ventana,periodo_us,rpm,omega_rad_s,motor_pwm,servo_deg");
  printHelp();

  lastReportMs = millis();
}

void loop() {
  handleSerial();

  const uint32_t nowMs = millis();
  if (nowMs - lastReportMs >= 100) {
    lastReportMs = nowMs;

    const uint32_t nowUs = micros();

    // Copia atomica de los datos compartidos con la interrupcion.
    uint32_t lastUs;
    uint32_t periodUs;
    uint32_t count;

    portENTER_CRITICAL(&pulseMux);
    lastUs = lastPulseUs;
    periodUs = pulsePeriodUs;
    count = pulseCount;
    portEXIT_CRITICAL(&pulseMux);

    const uint32_t windowPulses = count - previousPulseCount;
    previousPulseCount = count;

    float rpm = 0.0f;
    float omega = 0.0f;

    if (lastUs != 0 && periodUs != 0 &&
        (uint32_t)(nowUs - lastUs) <= STOP_TIMEOUT_US) {
      rpm = 60000000.0f /
            (MARKS_PER_REV * (float)periodUs);

      omega = (2.0f * PI * 1000000.0f) /
              (MARKS_PER_REV * (float)periodUs);
    }

    Serial.printf("%lu,%lu,%lu,%lu,%.2f,%.4f,%u,%d\n",
                  (unsigned long)nowMs,
                  (unsigned long)count,
                  (unsigned long)windowPulses,
                  (unsigned long)periodUs,
                  rpm, omega, motorPWM, servoAngle);
  }
}
