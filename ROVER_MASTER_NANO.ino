/*
  ROVER MASTER - ARDUINO NANO
  SENSOR + MOTOR CONTROLLER (NO ULTRASONIC / NO SCANNER SERVO)

  Sensors:
    DHT11, MPU6050, MQ-6, wheel encoders

  Motors:
    L298N + DC motors

  I2C:
    Nano A4 SDA <-> ESP32-CAM GPIO14 SDA through a bidirectional level shifter
    Nano A5 SCL <-> ESP32-CAM GPIO15 SCL through a bidirectional level shifter
    Common GND

  Motor commands: F/B/L/R/S. Hold commands refresh every 180 ms; timeout stops motors.
  No obstacle detection, ultrasonic sensor, or scanning servo is used.
*/

#include <Wire.h>
#include <math.h>
#include <DHT.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>

// ---------------- PINS ----------------
#define DHT_PIN       2

#define L298_IN4      4
#define L298_ENA      5
#define L298_ENB      6
#define L298_IN1      7
#define L298_IN2      8
#define L298_IN3      9


#define MQ6_PIN       A0
#define ENC_LEFT      A2
#define ENC_RIGHT     A3

#define I2C_SDA       A4
#define I2C_SCL       A5

// ---------------- DEVICES ----------------
#define DHT_TYPE DHT11
const byte I2C_ADDRESS = 0x12;
const byte I2C_CHUNK_SIZE = 28;

DHT dht(DHT_PIN, DHT_TYPE);
Adafruit_MPU6050 mpu;

// ---------------- SETTINGS ----------------
const int MOTOR_SPEED = 190;

const unsigned long MOTOR_COMMAND_TIMEOUT_MS = 700;

// ---------------- TELEMETRY ----------------
volatile byte requestedChunk = 0;
volatile bool commandPending = false;
volatile char commandBuffer[24];
volatile byte commandLength = 0;

volatile char telemetryBuffer[300];
volatile uint16_t telemetryLength = 0;

// ---------------- SENSOR DATA ----------------
float temperatureC = NAN;
float humidityPct = NAN;
int gasRaw = -1;

float ax = NAN, ay = NAN, az = NAN;
float gx = NAN, gy = NAN, gz = NAN;

float pitchDeg = NAN;
float rollDeg = NAN;

bool dhtOK = false;
bool mpuOK = false;

// ---------------- ENCODERS ----------------
volatile unsigned long leftPulses = 0;
volatile unsigned long rightPulses = 0;

uint8_t lastLeftState = LOW;
uint8_t lastRightState = LOW;

// ---------------- MOTOR STATE ----------------
char currentMotorCommand = 'S';
unsigned long lastMotorCommand = 0;

unsigned long lastSensorRead = 0;
unsigned long lastTelemetry = 0;
unsigned long lastEncoderPoll = 0;

// ============================================================
// I2C
// ============================================================
void i2cReceiveEvent(int count) {
  if (count <= 0) return;

  byte first = Wire.read();
  count--;

  // ESP32 requests telemetry chunks 0..11.
  if (count == 0 && first < 12) {
    requestedChunk = first;
    return;
  }

  // 0xFF means a command follows.
  if (first == 0xFF) {
    byte n = 0;
    while (Wire.available() && n < sizeof(commandBuffer) - 1) {
      commandBuffer[n++] = (char)Wire.read();
    }
    commandBuffer[n] = '\0';
    commandLength = n;
    commandPending = true;
    return;
  }

  while (Wire.available()) Wire.read();
}

void i2cRequestEvent() {
  uint16_t start = (uint16_t)requestedChunk * I2C_CHUNK_SIZE;

  if (start >= telemetryLength) return;

  uint16_t remaining = telemetryLength - start;
  uint8_t n = remaining > I2C_CHUNK_SIZE ? I2C_CHUNK_SIZE : remaining;

  Wire.write((const uint8_t*)&telemetryBuffer[start], n);
}

void processI2CCommand() {
  if (!commandPending) return;

  char local[24];

  noInterrupts();
  byte n = commandLength;
  if (n > sizeof(local) - 1) n = sizeof(local) - 1;
  for (byte i = 0; i < n; i++) local[i] = commandBuffer[i];
  local[n] = '\0';
  commandPending = false;
  interrupts();

  String cmd = String(local);
  cmd.trim();
  cmd.toUpperCase();

  if (cmd.length()) handleCommand(cmd);
}

// ============================================================
// SETUP / LOOP
// ============================================================
void setup() {
  pinMode(L298_IN1, OUTPUT);
  pinMode(L298_IN2, OUTPUT);
  pinMode(L298_IN3, OUTPUT);
  pinMode(L298_IN4, OUTPUT);
  pinMode(L298_ENA, OUTPUT);
  pinMode(L298_ENB, OUTPUT);

  pinMode(MQ6_PIN, INPUT);
  pinMode(ENC_LEFT, INPUT_PULLUP);
  pinMode(ENC_RIGHT, INPUT_PULLUP);

  dht.begin();
  mpuOK = mpu.begin();

  Wire.begin(I2C_ADDRESS);
  Wire.onReceive(i2cReceiveEvent);
  Wire.onRequest(i2cRequestEvent);

  stopMotors();

  lastLeftState = digitalRead(ENC_LEFT);
  lastRightState = digitalRead(ENC_RIGHT);

  delay(300);


  sendTelemetry();
}

void loop() {
  processI2CCommand();
  updateEncoderCounters();

  if (millis() - lastSensorRead >= 500) {
    lastSensorRead = millis();
    readFixedSensors();
  }

  // Safety timeout: if ESP32 stops sending hold commands, stop motors.
  if (currentMotorCommand != 'S' && millis() - lastMotorCommand > MOTOR_COMMAND_TIMEOUT_MS) {
    stopMotors();
  }

  if (millis() - lastTelemetry >= 300) {
    lastTelemetry = millis();
    sendTelemetry();
  }
}

// ============================================================
// COMMANDS
// ============================================================
void handleCommand(String cmd) {
  cmd.trim();
  cmd.toUpperCase();

  if (cmd == "F") {
    lastMotorCommand = millis();

    forwardMotors();
  }
  else if (cmd == "B") {
    lastMotorCommand = millis();
    backwardMotors();
  }
  else if (cmd == "L") {
    lastMotorCommand = millis();
    turnLeft();
  }
  else if (cmd == "R") {
    lastMotorCommand = millis();
    turnRight();
  }
  else if (cmd == "S") {
    stopMotors();
  }
}

// ============================================================
// MOTOR CONTROL
// ============================================================
void setMotorPins(bool leftForward, bool rightForward, int speedValue) {
  digitalWrite(L298_IN1, leftForward ? HIGH : LOW);
  digitalWrite(L298_IN2, leftForward ? LOW : HIGH);

  digitalWrite(L298_IN3, rightForward ? HIGH : LOW);
  digitalWrite(L298_IN4, rightForward ? LOW : HIGH);

  analogWrite(L298_ENA, constrain(speedValue, 0, 255));
  analogWrite(L298_ENB, constrain(speedValue, 0, 255));
}

void forwardMotors() {
  currentMotorCommand = 'F';
  setMotorPins(true, true, MOTOR_SPEED);
}

void backwardMotors() {
  currentMotorCommand = 'B';
  setMotorPins(false, false, MOTOR_SPEED);
}

void turnLeft() {
  currentMotorCommand = 'L';
  setMotorPins(false, true, MOTOR_SPEED);
}

void turnRight() {
  currentMotorCommand = 'R';
  setMotorPins(true, false, MOTOR_SPEED);
}

void stopMotors() {
  currentMotorCommand = 'S';
  analogWrite(L298_ENA, 0);
  analogWrite(L298_ENB, 0);
  digitalWrite(L298_IN1, LOW);
  digitalWrite(L298_IN2, LOW);
  digitalWrite(L298_IN3, LOW);
  digitalWrite(L298_IN4, LOW);
}

// ============================================================
// ENCODERS
// ============================================================
void updateEncoderCounters() {
  if (millis() - lastEncoderPoll < 1) return;
  lastEncoderPoll = millis();

  uint8_t leftNow = digitalRead(ENC_LEFT);
  uint8_t rightNow = digitalRead(ENC_RIGHT);

  if (leftNow == HIGH && lastLeftState == LOW) leftPulses++;
  if (rightNow == HIGH && lastRightState == LOW) rightPulses++;

  lastLeftState = leftNow;
  lastRightState = rightNow;
}

// ============================================================
// FIXED SENSORS
// ============================================================
void readFixedSensors() {
  float t = dht.readTemperature();
  float h = dht.readHumidity();

  if (!isnan(t) && !isnan(h)) {
    temperatureC = t;
    humidityPct = h;
    dhtOK = true;
  } else {
    temperatureC = NAN;
    humidityPct = NAN;
    dhtOK = false;
  }

  gasRaw = analogRead(MQ6_PIN);

  if (mpuOK) {
    sensors_event_t accel, gyro, temp;
    mpu.getEvent(&accel, &gyro, &temp);

    ax = accel.acceleration.x;
    ay = accel.acceleration.y;
    az = accel.acceleration.z;
    gx = gyro.gyro.x;
    gy = gyro.gyro.y;
    gz = gyro.gyro.z;
    pitchDeg = atan2(-ax, sqrt(ay * ay + az * az)) * 180.0 / PI;
    rollDeg = atan2(ay, az) * 180.0 / PI;
  } else {
    ax = ay = az = NAN;
    gx = gy = gz = NAN;
    pitchDeg = rollDeg = NAN;
  }
}

// ============================================================
// TELEMETRY
// ============================================================
String numberOrNA(float v, int decimals) {
  if (isnan(v)) return "NA";
  return String(v, decimals);
}

void sendTelemetry() {
  unsigned long Lcopy, Rcopy;

  noInterrupts();
  Lcopy = leftPulses;
  Rcopy = rightPulses;
  interrupts();

  String line = "DATA";
  line += ",T=" + numberOrNA(temperatureC, 1);
  line += ",H=" + numberOrNA(humidityPct, 1);
  line += ",G=" + String(gasRaw < 0 ? String("NA") : String(gasRaw));
  line += ",AX=" + numberOrNA(ax, 2);
  line += ",AY=" + numberOrNA(ay, 2);
  line += ",AZ=" + numberOrNA(az, 2);
  line += ",GX=" + numberOrNA(gx, 2);
  line += ",GY=" + numberOrNA(gy, 2);
  line += ",GZ=" + numberOrNA(gz, 2);
  line += ",PITCH=" + numberOrNA(pitchDeg, 1);
  line += ",ROLL=" + numberOrNA(rollDeg, 1);
  line += ",L=" + String(Lcopy);
  line += ",R=" + String(Rcopy);
  line += "\n";

  uint16_t n = line.length();
  if (n > sizeof(telemetryBuffer) - 1) n = sizeof(telemetryBuffer) - 1;

  noInterrupts();
  for (uint16_t i = 0; i < n; i++) telemetryBuffer[i] = line[i];
  telemetryBuffer[n] = '\0';
  telemetryLength = n;
  interrupts();
}
