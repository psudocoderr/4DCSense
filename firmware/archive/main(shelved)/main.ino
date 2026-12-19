// LIBRARIES
#include <Arduino.h>
#include <SPI.h>
#include <Wire.h>
#include <math.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include "PCBCUPID_QMC6309.h"
#include "ExponentialFilter.h"

// I2C Pins
#define I2C_SDA         6
#define I2C_SCL         7

// MACROS
// SSD1306 OLED (128x64)
#define SCREEN_WIDTH    128
#define SCREEN_HEIGHT   64
#define OLED_RESET      -1
#define SCREEN_ADDRESS  0x3D // or 0x3C

// HC-SR04 Ultrasonic
#define TRIG_PIN        5
#define ECHO_PIN        18

// DS18B20 1-Wire Temperature
#define ONE_WIRE_BUS    4

// Sampling intervals (ms)
constexpr uint32_t MPU_INTERVAL_MS    = 100;
constexpr uint32_t HCSR04_INTERVAL_MS = 500;
constexpr uint32_t DS18B20_INTERVAL_MS = 1000;
constexpr uint32_t QMC6309_INTERVAL_MS = 20;

// QMC6309 calibration & filter
const float x_offset    = 3485.0f;
const float y_offset    = 1290.0f;
const float declination = 0.22f;

// OBJECTS & SHARED STATE
Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
Adafruit_MPU6050 mpu;
OneWire oneWire(ONE_WIRE_BUS);
DallasTemperature sensors(&oneWire);
PCBCUPID_QMC6309 mag(Wire);
ExponentialFilter headingFilter(0.2f, 0.0f); // locally install header; not on libmanager

bool oledOK   = false;
bool mpuOK    = false;
bool ds18b20OK = false;
bool qmcOK    = false;

long duration      = 0;
float distance_cm  = 0.0f;
float headingDeg   = 0.0f;
float smoothedHeading = 0.0f;
String headingDir  = "N";

uint32_t lastMPU    = 0;
uint32_t lastHCSR04 = 0;
uint32_t lastDS18B20 = 0;
uint32_t lastQMC6309 = 0;

// FUNCTIONS (*_setup / *_loop)

void I2C_setup() {
  Wire.begin(I2C_SDA, I2C_SCL);
  Wire.setClock(100000);
}

void SSD1306_setup() {
  oledOK = display.begin(SSD1306_SWITCHCAPVCC, SCREEN_ADDRESS);
  if (!oledOK) {
    Serial.println(F("SSD1306 allocation failed (continuing without OLED)"));
    return;
  }

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SSD1306_WHITE);
  display.setCursor(0, 0);
  display.println(F("SSD1306 Ready"));
  display.display();
}

void SSD1306_loop() {
  if (!oledOK) return;

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println(F("SENSOR NODE"));
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);

  display.setCursor(0, 14);
  display.print(F("Mag: "));
  if (qmcOK) {
    display.print(smoothedHeading, 1);
    display.print(F(" deg "));
    display.println(headingDir);
  } else {
    display.println(F("N/A"));
  }

  display.print(F("Dist: "));
  display.print(distance_cm, 1);
  display.println(F(" cm"));

  display.print(F("Temp: "));
  if (ds18b20OK) {
    display.print(sensors.getTempCByIndex(0), 1);
    display.println(F(" C"));
  } else {
    display.println(F("N/A"));
  }

  display.display();
}

void MPU6050_setup() {
  mpuOK = mpu.begin();
  if (!mpuOK) {
    Serial.println(F("Failed to find MPU6050 chip (continuing)"));
    return;
  }

  Serial.println(F("MPU6050 Found!"));
  mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
  mpu.setGyroRange(MPU6050_RANGE_500_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_5_HZ);
}

void MPU6050_loop() {
  if (!mpuOK) return;
  uint32_t now = millis();
  if (now - lastMPU < MPU_INTERVAL_MS) return;
  lastMPU = now;

  sensors_event_t a, g, temp;
  mpu.getEvent(&a, &g, &temp);

  Serial.print(F("Accel X: ")); Serial.print(a.acceleration.x);
  Serial.print(F(", Y: ")); Serial.print(a.acceleration.y);
  Serial.print(F(", Z: ")); Serial.println(a.acceleration.z);

  Serial.print(F("Gyro X: ")); Serial.print(g.gyro.x);
  Serial.print(F(", Y: ")); Serial.print(g.gyro.y);
  Serial.print(F(", Z: ")); Serial.println(g.gyro.z);
}

void HCSR04_setup() {
  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  digitalWrite(TRIG_PIN, LOW);
  Serial.println(F("HC-SR04 Ultrasonic Sensor"));
}

void HCSR04_loop() {
  uint32_t now = millis();
  if (now - lastHCSR04 < HCSR04_INTERVAL_MS) return;
  lastHCSR04 = now;

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(2);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  duration = pulseIn(ECHO_PIN, HIGH, 30000);
  if (duration == 0) {
    Serial.println(F("Out of range"));
  } else {
    distance_cm = duration * 0.0343f / 2.0f;
    Serial.print(F("Distance: "));
    Serial.print(distance_cm);
    Serial.println(F(" cm"));
  }
}

void DS18b20_setup() {
  sensors.begin();
  ds18b20OK = (sensors.getDeviceCount() > 0);
  if (ds18b20OK) {
    Serial.println(F("DS18B20 Found!"));
  } else {
    Serial.println(F("DS18B20 not detected"));
  }
}

void DS18b20_loop() {
  if (!ds18b20OK) return;
  uint32_t now = millis();
  if (now - lastDS18B20 < DS18B20_INTERVAL_MS) return;
  lastDS18B20 = now;

  sensors.requestTemperatures();
  float tempC = sensors.getTempCByIndex(0);
  Serial.print(F("Celsius temperature: "));
  Serial.print(tempC);
  Serial.print(F(" - Fahrenheit temperature: "));
  Serial.println(sensors.getTempFByIndex(0));
}

void QMC6309_setup() {
  qmcOK = mag.begin();
  if (!qmcOK) {
    Serial.println(F("Magnetometer init failed (continuing)"));
    return;
  }
  Serial.println(F("QMC6309 Heading with Exponential Filter"));
}

void QMC6309_loop() {
  if (!qmcOK) return;
  uint32_t now = millis();
  if (now - lastQMC6309 < QMC6309_INTERVAL_MS) return;
  lastQMC6309 = now;

  int16_t x, y, z;
  if (mag.readRaw(x, y, z)) {
    float x_cal = x - x_offset;
    float y_cal = y - y_offset;

    float heading = atan2(-x_cal, y_cal) + declination;
    if (heading < 0.0f) heading += 2.0f * PI;
    if (heading > 2.0f * PI) heading -= 2.0f * PI;

    headingDeg = heading * 180.0f / PI;
    headingFilter.update(headingDeg);
    smoothedHeading = headingFilter.get();
    headingDir = mag.headingToDirection(smoothedHeading);

    Serial.print(F("Heading: "));
    Serial.print(smoothedHeading, 1);
    Serial.print(F(" deg ("));
    Serial.print(headingDir);
    Serial.println(F(")"));
  }
}

// SETUP
void setup() {
  Serial.begin(115200);
  delay(200);

  I2C_setup();
  SSD1306_setup();
  MPU6050_setup();
  HCSR04_setup();
  DS18b20_setup();
  QMC6309_setup();
}

void loop() {
  MPU6050_loop();
  HCSR04_loop();
  DS18b20_loop();
  QMC6309_loop();
  SSD1306_loop();
}