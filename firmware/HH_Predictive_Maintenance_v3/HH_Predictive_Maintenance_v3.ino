#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_Sensor.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include "PCBCUPID_QMC6309.h"
#include <lvgl.h>

// PCB Cupid GLYPH C6: pin mapping: 
// constexpr uint8_t PIN_LDR       = 2;   // LDR PIN
// constexpr uint8_t PIN_DRV      = 3;   // Analog DRV output
constexpr uint8_t PIN_ACS712    = 3;   // ACS712 OUT via 10k/22k divider (ADC1_CH3)
constexpr uint8_t PIN_DS18B20   = 1;   // OneWireFOR TEMPERATURE
constexpr uint8_t PIN_I2C_SDA   = 4;   //I2C
constexpr uint8_t PIN_I2C_SCL   = 5;

constexpr uint8_t PIN_RGB_R     = 18;
constexpr uint8_t PIN_RGB_G     = 19;
constexpr uint8_t PIN_RGB_B     = 20;
constexpr uint8_t PIN_BUZZER    = 21;  // BUZZER PIN

// Serial and OLED
constexpr uint32_t SERIAL_BAUD       = 115200;
constexpr bool     SERIAL_CSV        = true;  // true: CSV for Telemetry Viewer, false: readable report
constexpr uint32_t CSV_INTERVAL_MS   = 100;   // 10 Hz, matches MPU_SAMPLE_MS
// UDP telemetry: same CSV row as serial, sent to Telemetry Viewer's UDP connection.
// Set UDP_HOST to the PC's LAN IP and match the port in Telemetry Viewer.
constexpr bool     UDP_ENABLED       = true;
#include "secrets.h"  // WIFI_SSID, WIFI_PASS, UDP_HOST; copy secrets.h.example to secrets.h
constexpr uint16_t UDP_PORT          = 8080;
constexpr uint8_t  OLED_I2C_ADDRESS   = 0x3C; // Try 0x3D if your OLED uses it
constexpr uint16_t OLED_WIDTH        = 128; // CHANGE BASED ON REQUIREDMENTS
constexpr uint16_t OLED_HEIGHT       = 64;  // CHANGE BASED ON REQUIREDMENTS
constexpr uint32_t OLED_REFRESH_MS   = 10000; // 10-second refresh
constexpr uint32_t OLED_PAGE_MS      = 10000; // rotate page every 10 SEC

// Sensor sampling intervals
// constexpr uint32_t DRV_SAMPLE_MS       = 10;    // 100 samples/second
// constexpr uint32_t LDR_SAMPLE_MS       = 500;
constexpr uint32_t MPU_SAMPLE_MS       = 100;
constexpr uint32_t DS18B20_CYCLE_MS    = 1000;
constexpr uint32_t DS18B20_CONVERT_MS  = 750;   // 12-bit conversion time
constexpr uint32_t QMC6309_SAMPLE_MS   = 200;
constexpr uint32_t ACS712_SAMPLE_MS    = 500;
constexpr uint32_t ACS712_WINDOW_MS    = 40;    // blocking burst: 2 mains cycles @ 50 Hz

// QMC6309 hard-iron offsets in raw counts: (max+min)/2 from flat rotation, set/reset on
constexpr float QMC6309_X_OFFSET        = -392.0f;   // measured 2026-12-18, flat 360° turns
constexpr float QMC6309_Y_OFFSET        = -196.0f;
constexpr float QMC6309_DECLINATION_RAD = 0.22f;  // depends on location
constexpr float QMC6309_FILTER_ALPHA    = 0.2f;   // 20% weight on each new sample

// DRV calibration: follows the uploaded document's 5000-sample method.
// The document calculates average(analogRead - 2048), then subtracts it
// from the live ADC reading. DRV baseline is therefore approximately 2048.
// constexpr uint16_t DRV_CALIBRATION_SAMPLES = 5000;
// constexpr int DRV_ADC_MIDPOINT             = 2048;
// constexpr int DRV_DEVIATION_LIMIT          = 500; // ADC counts from midpoint

// ACS712 current sensor. Powered from 5V: OUT idles at VCC/2 (~2.5V) and
// swings 0.5-4.5V, so it MUST go through a divider before the 3.3V ADC.
constexpr float    ACS712_SENSITIVITY_V_PER_A = 0.066f; // 5A: 0.185, 20A: 0.100, 30A: 0.066
constexpr float    ACS712_DIVIDER_RATIO = 22.0f / (10.0f + 22.0f); // R_bottom / (R_top + R_bottom): 10k top, 22k bottom
constexpr uint16_t ACS712_CAL_SAMPLES   = 1000;
constexpr float    ACS712_ZERO_TOLERANCE_MV = 250.0f; // zero must sit near 2.5V * divider
constexpr float    ACS712_MIN_VALID_MV  = 100.0f;     // below this OUT is disconnected (-30A is still 333 mV)
constexpr float    ACS712_DEADBAND_A    = 0.15f;      // noise floor: report 0 A below this

// Alarm thresholds - calibrate these on the actual machine
constexpr float TEMP_WARNING_C              = 60.0f;
// constexpr int   LDR_LOW_PERCENT             = 30;
constexpr float MPU_ACCEL_DEVIATION_MPS2    = 3.0f;
// constexpr bool ENABLE_DRV_ALARM          = true;
constexpr float CURRENT_WARNING_A           = 10.0f;
constexpr float MACHINE_ON_A                = 0.15f;  // MachineOn column: current >= this. Tune: read current with machine off

// Alarm enable/disable controls
constexpr bool ENABLE_TEMP_ALARM       = true;
constexpr bool ENABLE_MPU_ALARM        = true;
constexpr bool ENABLE_CURRENT_ALARM    = true;
constexpr bool ENABLE_LOW_LIGHT_ALARM  = false; // buzzer on low light?
constexpr bool BUZZER_ACTIVE_HIGH      = true;  // set false for active-low module

// Buzzer pattern
constexpr uint32_t BUZZER_BEEP_ON_MS     = 200;
constexpr uint32_t BUZZER_BEEP_PERIOD_MS = 1000;

// RGB PWM
constexpr uint32_t RGB_PWM_FREQUENCY  = 5000;
constexpr uint8_t RGB_PWM_RESOLUTION  = 8; // duty 0..255

// Sensor presence / fault handling
constexpr uint8_t OLED_ADDRS[] = {0x3C, 0x3D};    // probed in order
constexpr uint8_t MPU_ADDRS[]  = {0x68, 0x69};    // AD0 low / high
constexpr uint8_t MAX_CONSECUTIVE_FAILS = 3;      // failed reads before a sensor is disabled
// constexpr bool LDR_USE_PULLDOWN = true;           // empty socket reads 0 instead of noise.
                                                  // Internal ~45k pull-down loads the LDR divider:
                                                  // set false if it skews your readings.
 
// In CSV mode every text line (boot log, faults, report) is discarded so
// the serial stream holds nothing but numeric rows.
struct NullPrint : Print {
  size_t write(uint8_t) override { return 1; }
} nullPrint;
Print &Log = SERIAL_CSV ? (Print &)nullPrint : (Print &)Serial;
WiFiUDP udp;

 // OBJECTS AND SHARED SENSOR DATA
Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, -1);
OneWire oneWire(PIN_DS18B20);
DallasTemperature ds18b20(&oneWire);
PCBCUPID_QMC6309 qmc6309(Wire);             // I2C 0x7C, shares the OLED/MPU bus

bool oledOK = false;
bool mpuOK = false;
bool ds18b20OK = false;
bool rgbPWMOK = false;
bool qmc6309OK = false;
bool acs712OK = false;

uint8_t oledAddr = 0, mpuAddr = 0;
uint8_t oledFails = 0, mpuFails = 0, ds18b20Fails = 0, qmc6309Fails = 0, acs712Fails = 0;

float acs712ZeroMv = 0;        // ADC-pin mV at 0 A, measured in setup()
float currentA = 0;            // RMS amps (AC or DC magnitude)

// int ldrRaw = 0;
// int ldrPercent = 0;

// int32_t drvBias = 0;
// int drvRaw = 0;
// int drvCorrected = DRV_ADC_MIDPOINT;
// int drvDeviation = 0;

float headingDeg = 0;          // raw, unfiltered
float smoothedHeading = 0;
const char *headingDir = "--";
bool headingValid = false;
int16_t magX = 0, magY = 0, magZ = 0;  // raw counts, uncalibrated

float temperatureC = NAN;
bool temperatureValid = false;
bool tempConversionPending = false;
uint32_t tempRequestStartedMs = 0;

float ax = 0, ay = 0, az = 0;
float gx = 0, gy = 0, gz = 0;
float mpuTemperatureC = NAN;
float accelerationMagnitude = 0;
float accelerationDeviation = 0;

bool alarmTemperature = false;
bool alarmLowLight = false;
// bool alarmDRV = false;
bool alarmMPU = false;
bool alarmCurrent = false;
bool anyWarning = false;
bool criticalAlarm = false;

// uint32_t lastDRVMs = 0;
// uint32_t lastLDRMs = 0;
uint32_t lastMPUMs = 0;
uint32_t lastQMC6309Ms = 0;
uint32_t lastACS712Ms = 0;
uint32_t lastOLEDRefreshMs = 0;
uint32_t lastSerialMs = 0;
uint32_t lastBuzzerCycleMs = 0;
uint32_t lastBuzzerStateChangeMs = 0;

uint8_t oledPage = 0;
bool buzzerOn = false;

// SENSOR HEALTH
bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

// Register-level MPU access: Adafruit_MPU6050 rejects this board's
// MPU-6500 (WHO_AM_I 0x70), raw registers work on both.
bool writeReg(uint8_t addr, uint8_t reg, uint8_t val) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  Wire.write(val);
  return Wire.endTransmission() == 0;
}

bool readRegs(uint8_t addr, uint8_t reg, uint8_t *buf, uint8_t len) {
  Wire.beginTransmission(addr);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(addr, len) != len) return false;
  for (uint8_t i = 0; i < len; i++) {
    buf[i] = Wire.read();
  }
  return true;
}

void sensorFailed(bool &ok, uint8_t &fails, const char *name) {
  if (!ok || ++fails < MAX_CONSECUTIVE_FAILS) return;
  ok = false;
  Log.print(F("[FAULT] "));
  Log.print(name);
  Log.println(F(" not responding - disabled, other sensors continue."));
}


//OUTPUT HELPERS
void setBuzzer(bool on) {
  buzzerOn = on;
  const uint8_t level = (on == BUZZER_ACTIVE_HIGH) ? HIGH : LOW;
  digitalWrite(PIN_BUZZER, level);
}

void setRGB(uint8_t red, uint8_t green, uint8_t blue) {
  if (!rgbPWMOK) return;
  // Common-cathode LED: 0 = OFF, 255 = full brightness.
  ledcWrite(PIN_RGB_R, red);
  ledcWrite(PIN_RGB_G, green);
  ledcWrite(PIN_RGB_B, blue);
}

void updateAlarmOutputs() {
  alarmTemperature = ENABLE_TEMP_ALARM &&
                     temperatureValid &&
                     (temperatureC >= TEMP_WARNING_C);

  // alarmLowLight = ENABLE_LOW_LIGHT_ALARM &&
  //                 (ldrPercent <= LDR_LOW_PERCENT);

  // alarmDRV = ENABLE_DRV_ALARM &&
  //            (drvDeviation >= DRV_DEVIATION_LIMIT);

  alarmMPU = ENABLE_MPU_ALARM &&
             mpuOK &&
             (accelerationDeviation >= MPU_ACCEL_DEVIATION_MPS2);

  alarmCurrent = ENABLE_CURRENT_ALARM &&
                 acs712OK &&
                 (currentA >= CURRENT_WARNING_A);

  criticalAlarm = alarmTemperature || alarmMPU || alarmCurrent; // || alarmDRV
  anyWarning = criticalAlarm || alarmLowLight;

  // RGB priority: RED = critical, AMBER = warning, GREEN = normal.
  if (criticalAlarm) {
    setRGB(255, 0, 0);
  } else if (anyWarning) {
    setRGB(255, 100, 0);
  } else {
    setRGB(0, 255, 0);
  }
}

void serviceBuzzer(uint32_t now) {
  const bool buzzerRequired = criticalAlarm || alarmLowLight;

  if (!buzzerRequired) {
    if (buzzerOn) setBuzzer(false);
    return;
  }

  const uint32_t phase = now % BUZZER_BEEP_PERIOD_MS;
  const bool shouldBeOn = phase < BUZZER_BEEP_ON_MS;

  if (shouldBeOn != buzzerOn) {
    setBuzzer(shouldBeOn);
  }
}

// SENSOR DATA ACQUSITION

// void calibrateDRV() {
//   Log.println();
//   Log.println(F("DRV calibration started. Keep the sensor in its normal reference condition."));
//   int64_t sum = 0;

//   for (uint16_t i = 0; i < DRV_CALIBRATION_SAMPLES; i++) {
//     sum += (int)analogRead(PIN_DRV) - DRV_ADC_MIDPOINT;
//     delayMicroseconds(50);
//   }

//   drvBias = (int32_t)(sum / DRV_CALIBRATION_SAMPLES);
//   Log.print(F("DRV calibration offset: "));
//   Log.println(drvBias);
//   Log.println(F("DRV calibration completed."));
// }

// void serviceDRV(uint32_t now) {
//   if (now - lastDRVMs < DRV_SAMPLE_MS) return;
//   lastDRVMs = now;

//   drvRaw = analogRead(PIN_DRV);
//   // Retains the uploaded document's bias subtraction method.
//   drvCorrected = drvRaw - (int)drvBias;
//   // The document's calibration is referenced to ADC midpoint 2048.
//   drvDeviation = abs(drvCorrected - DRV_ADC_MIDPOINT);
// }

// QMC6309 MAGNETOMETER (replaces DRV)

// Status register 0x09: bit0 DRDY. Returns -1 if the chip doesn't answer.
void qmc6309Write(uint8_t reg, uint8_t val) {
  Wire.beginTransmission(QMC6309_I2C_ADDR);
  Wire.write(reg);
  Wire.write(val);
  Wire.endTransmission();
}

// The PCBCUPID library leaves CTRL2 (0x0B) = 0x03: SET/RESET MODE = 11 = off,
// so the chip never cancels its bridge offset (datasheet 9.2.4) and an axis can
// sit gauss-level off zero. Re-enable set/reset; keep the library's other bits
// (RNG ±32 G = 1000 LSB/G, ODR 1 Hz) and its CTRL1 (0xD3: continuous, OSR1=2, OSR2=16).
// Datasheet: pass through suspend when changing mode.
void qmc6309EnableSetReset() {
  qmc6309Write(QMC6309_CONTROL_REG_1, 0x00);   // suspend
  delay(10);
  qmc6309Write(QMC6309_CONTROL_REG_2, 0x00);   // set/reset ON, ±32 G, ODR 1 Hz
  qmc6309Write(QMC6309_CONTROL_REG_1, 0xD3);   // back to library's continuous config
  delay(20);
}

int readQMC6309Status() {
  Wire.beginTransmission(QMC6309_I2C_ADDR);
  Wire.write(QMC6309_STATUS_REG);
  if (Wire.endTransmission(false) != 0) return -1;
  if (Wire.requestFrom((uint8_t)QMC6309_I2C_ADDR, (uint8_t)1) != 1) return -1;
  return Wire.read();
}

void serviceQMC6309(uint32_t now) {
  if (!qmc6309OK || now - lastQMC6309Ms < QMC6309_SAMPLE_MS) return;
  lastQMC6309Ms = now;

  // readRaw() spins up to 2 s waiting for DRDY, which would freeze the
  // buzzer/OLED loop. Only call it once data is already ready.
  const int status = readQMC6309Status();
  if (status < 0) {
    headingValid = false;
    sensorFailed(qmc6309OK, qmc6309Fails, "QMC6309");
    return;
  }
  qmc6309Fails = 0;
  if (!(status & QMC6309_STATUS_DRDY)) return;   // try again next interval

  int16_t x, y, z;
  if (!qmc6309.readRaw(x, y, z)) return;         // overflow: skip sample
  magX = x; magY = y; magZ = z;

  float heading = atan2f(-(x - QMC6309_X_OFFSET), y - QMC6309_Y_OFFSET) + QMC6309_DECLINATION_RAD;
  if (heading < 0.0f) heading += 2.0f * PI;
  if (heading >= 2.0f * PI) heading -= 2.0f * PI;
  headingDeg = heading * 180.0f / PI;

  // Smooth along the shortest arc: a plain EMA on 359 -> 1 deg swings
  // through 180 (shows "S" for a moment). remainderf wraps diff to +/-180.
  if (!headingValid) {
    smoothedHeading = headingDeg;
    headingValid = true;
  } else {
    smoothedHeading += QMC6309_FILTER_ALPHA * remainderf(headingDeg - smoothedHeading, 360.0f);
    if (smoothedHeading < 0.0f) smoothedHeading += 360.0f;
    if (smoothedHeading >= 360.0f) smoothedHeading -= 360.0f;
  }
  headingDir = qmc6309.headingToDirection(smoothedHeading);
}

// ACS712 CURRENT SENSOR
float readACS712AvgMv(uint16_t samples) {
  uint32_t sum = 0;
  for (uint16_t i = 0; i < samples; i++) {
    sum += analogReadMilliVolts(PIN_ACS712);   // eFuse-calibrated, unlike raw counts
  }
  return (float)sum / samples;
}

// Load MUST be off: whatever flows now becomes the zero point.
void calibrateACS712() {
  acs712ZeroMv = readACS712AvgMv(ACS712_CAL_SAMPLES);
  const float expectedMv = 2500.0f * ACS712_DIVIDER_RATIO;
  acs712OK = fabsf(acs712ZeroMv - expectedMv) < ACS712_ZERO_TOLERANCE_MV;

  if (acs712OK) {
    Log.printf("ACS712: OK | zero = %.0f mV\n", acs712ZeroMv);
  } else {
    Log.printf("ACS712 not detected (zero = %.0f mV, expected ~%.0f). Check 5V and divider.\n",
                  acs712ZeroMv, expectedMv);
  }
}

// RMS over a fixed window: gives |I| for DC and true RMS for AC.
// ponytail: blocks loop() for ACS712_WINDOW_MS; move to a timer/DMA ADC if 40 ms ever matters.
void serviceACS712(uint32_t now) {
  if (!acs712OK || now - lastACS712Ms < ACS712_SAMPLE_MS) return;
  lastACS712Ms = now;

  float sumMv = 0, sumSq = 0;
  uint32_t n = 0;
  const uint32_t start = millis();
  while (millis() - start < ACS712_WINDOW_MS) {
    const float mv = analogReadMilliVolts(PIN_ACS712);
    const float d = mv - acs712ZeroMv;
    sumMv += mv;
    sumSq += d * d;
    n++;
  }

  if (n == 0 || sumMv / n < ACS712_MIN_VALID_MV) {
    currentA = 0;
    sensorFailed(acs712OK, acs712Fails, "ACS712");
    return;
  }
  acs712Fails = 0;

  // pin mV -> sensor mV (undo divider) -> amps
  const float rmsMv = sqrtf(sumSq / n) / ACS712_DIVIDER_RATIO;
  currentA = rmsMv / (ACS712_SENSITIVITY_V_PER_A * 1000.0f);
  if (currentA < ACS712_DEADBAND_A) currentA = 0;
}

// void serviceLDR(uint32_t now) {
//   if (now - lastLDRMs < LDR_SAMPLE_MS) return;
//   lastLDRMs = now;

//   ldrRaw = analogRead(PIN_LDR);
//   ldrPercent = (int)lroundf((ldrRaw / 4095.0f) * 100.0f);
//   ldrPercent = constrain(ldrPercent, 0, 100);
// }

void serviceDS18B20(uint32_t now) {
  if (!ds18b20OK) return;

  if (!tempConversionPending &&
      (now - tempRequestStartedMs >= DS18B20_CYCLE_MS)) {
    ds18b20.requestTemperatures();
    tempRequestStartedMs = now;
    tempConversionPending = true;
  }

  if (tempConversionPending &&
      (now - tempRequestStartedMs >= DS18B20_CONVERT_MS)) {
    float value = ds18b20.getTempCByIndex(0);

    if (value != DEVICE_DISCONNECTED_C &&
        value > -55.0f && value < 125.0f) {
      temperatureC = value;
      temperatureValid = true;
      ds18b20Fails = 0;
    } else {
      temperatureValid = false;
      sensorFailed(ds18b20OK, ds18b20Fails, "DS18B20");
    }

    tempConversionPending = false;
  }
}

void serviceMPU(uint32_t now) {
  if (!mpuOK || now - lastMPUMs < MPU_SAMPLE_MS) return;
  lastMPUMs = now;

  // A failed read leaves the old values in place (no false vibration alarm).
  uint8_t raw[14];
  if (!readRegs(mpuAddr, 0x3B, raw, 14)) {
    sensorFailed(mpuOK, mpuFails, "MPU6050");
    return;
  }
  mpuFails = 0;

  const int16_t rawAx   = (raw[0] << 8) | raw[1];
  const int16_t rawAy   = (raw[2] << 8) | raw[3];
  const int16_t rawAz   = (raw[4] << 8) | raw[5];
  const int16_t tempRaw = (raw[6] << 8) | raw[7];
  const int16_t rawGx   = (raw[8] << 8) | raw[9];
  const int16_t rawGy   = (raw[10] << 8) | raw[11];
  const int16_t rawGz   = (raw[12] << 8) | raw[13];

  // +/-8 g = 4096 LSB/g, +/-500 deg/s = 65.5 LSB/(deg/s).
  // Gyro kept in rad/s, the unit v2 has always used (Gyro_rads).
  const float gToMs2 = 9.80665f / 4096.0f;
  ax = rawAx * gToMs2;
  ay = rawAy * gToMs2;
  az = rawAz * gToMs2;

  gx = rawGx / 65.5f * DEG_TO_RAD;
  gy = rawGy / 65.5f * DEG_TO_RAD;
  gz = rawGz / 65.5f * DEG_TO_RAD;

  mpuTemperatureC = (tempRaw / 340.0f) + 36.53f;

  accelerationMagnitude = sqrtf(ax * ax + ay * ay + az * az);
  accelerationDeviation = fabsf(accelerationMagnitude - 9.80665f);
}


//OLED DISPLAY - THREE PAGES, ONE PAGE EVERY 10 SECONDS
void oledHeader(const char *title) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println(title);
  display.drawLine(0, 10, 127, 10, SSD1306_WHITE);
}

void drawPage0() {
  oledHeader("GLYPH C6 | ENVIRONMENT");

  display.setCursor(0, 14);
  display.print(F("Temp: "));
  if (temperatureValid) {
    display.print(temperatureC, 1);
    display.println(F(" C"));
  } else {
    display.println(F("No sensor"));
  }

  // display.print(F("LDR: "));
  // display.print(ldrPercent);
  // display.print(F("% ("));
  // display.print(ldrRaw);
  // display.println(F(")"));

  display.print(F("Heading: "));
  if (headingValid) {
    display.print(smoothedHeading, 0);
    display.print(F(" deg "));
    display.println(headingDir);
  } else {
    display.println(F("N/A"));
  }

  display.print(F("Current: "));
  if (acs712OK) {
    display.print(currentA, 2);
    display.println(F(" A"));
  } else {
    display.println(F("No sensor"));
  }

  // display.print(F("DRV deviation: "));
  // display.println(drvDeviation);

  display.setCursor(0, 56);
  display.print(F("Page 1/3  Refresh 10s"));
  display.display();
}

void drawPage1() {
  oledHeader("GLYPH C6 | MPU6050");

  display.setCursor(0, 14);
  if (!mpuOK) {
    display.println(F("MPU6050 NOT FOUND"));
  } else {
    display.print(F("Accel X: ")); display.println(ax, 2);
    display.print(F("Accel Y: ")); display.println(ay, 2);
    display.print(F("Accel Z: ")); display.println(az, 2);
    display.print(F("Gyro X:  ")); display.println(gx, 2);
    display.print(F("Gyro Y:  ")); display.println(gy, 2);
    display.print(F("Gyro Z:  ")); display.println(gz, 2);
  }

  display.setCursor(0, 56);
  display.print(F("Page 2/3  Accel m/s2"));
  display.display();
}

void drawPage2() {
  oledHeader("GLYPH C6 | ALERT STATUS");

  display.setCursor(0, 14);
  display.print(F("Temperature: "));
  display.println(alarmTemperature ? F("ALERT") : F("OK"));

  // display.print(F("Low light: "));
  // display.println(ldrPercent <= LDR_LOW_PERCENT ? F("YES") : F("NO"));

  // display.print(F("DRV signal: "));
  // display.println(alarmDRV ? F("ALERT") : F("OK"));

  display.print(F("MPU vibration: "));
  display.println(alarmMPU ? F("ALERT") : F("OK"));

  display.print(F("Current: "));
  display.println(alarmCurrent ? F("ALERT") : F("OK"));

  display.print(F("MPU temp: "));
  if (mpuOK) {
    display.print(mpuTemperatureC, 1);
    display.println(F(" C"));
  } else {
    display.println(F("N/A"));
  }

  display.setCursor(0, 56);
  display.print(F("Buzzer: "));
  display.print(buzzerOn ? F("ON") : F("OFF"));
  display.print(F("  ")); 
  display.println(anyWarning ? F("WARNING") : F("NORMAL"));
  display.display();
}

void refreshOLED(uint32_t now, bool force = false) {
  if (!oledOK) return;
  if (!force && now - lastOLEDRefreshMs < OLED_REFRESH_MS) return;

  lastOLEDRefreshMs = now;

  if (!i2cPresent(oledAddr)) {
    sensorFailed(oledOK, oledFails, "OLED");
    return;
  }
  oledFails = 0;

  oledPage = (oledPage + 1) % 3;

  if (oledPage == 0) drawPage0();
  else if (oledPage == 1) drawPage1();
  else drawPage2();
}

  // SERIAL TELEMETRY
// One row per CSV_INTERVAL_MS. Columns (Telemetry Viewer "location"):
// 0 ax  1 ay  2 az [m/s2] | 3 gx  4 gy  5 gz [rad/s] | 6 unused (was LDR, always 0) |
// 7 current [A] | 8 heading [deg] | 9 temperature [C] |
// 10 magX  11 magY  12 magZ [raw counts, no offsets applied] |
// 13 SensorOK bitmask: 1 MPU, 2 ACS712, 4 QMC6309, 8 DS18B20 (15 = all valid; a 0 value
//    with its bit clear means "not found/invalid", not a real zero) | 14 MachineOn 0/1
// Missing/invalid sensors print 0 so every row keeps 10 numeric columns.
void printCSV(uint32_t now) {
  if (now - lastSerialMs < CSV_INTERVAL_MS) return;
  lastSerialMs = now;

  char line[160];
  const int len = snprintf(line, sizeof line,
                "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%.2f,%.1f,%.2f,%d,%d,%d,%d,%d\n",
                mpuOK ? ax : 0.0f, mpuOK ? ay : 0.0f, mpuOK ? az : 0.0f,
                mpuOK ? gx : 0.0f, mpuOK ? gy : 0.0f, mpuOK ? gz : 0.0f,
                0,  // was ldrPercent: LDR removed, column kept so the viewer layout still matches
                acs712OK ? currentA : 0.0f,
                headingValid ? smoothedHeading : 0.0f,
                temperatureValid ? temperatureC : 0.0f,
                headingValid ? magX : 0, headingValid ? magY : 0, headingValid ? magZ : 0,
                mpuOK | acs712OK << 1 | headingValid << 2 | temperatureValid << 3,
                acs712OK && currentA >= MACHINE_ON_A);
  // Nobody reading USB (e.g. viewer on UDP): the CDC buffer fills and write()
  // blocks, stalling loop() and UDP. Drop the serial row instead.
  if (Serial.availableForWrite() >= len) Serial.write(line, len);

  // Not connected yet (or dropped): skip the packet; WiFi reconnects on its own.
  if (UDP_ENABLED && WiFi.status() == WL_CONNECTED) {
    udp.beginPacket(UDP_HOST, UDP_PORT);
    udp.write((const uint8_t *)line, len);
    udp.endPacket();
  }
}

void printSerialStatus(uint32_t now) {
  if (now - lastSerialMs < 1000) return;
  lastSerialMs = now;

  Log.println();
  Log.println(F("========== SENSOR READINGS =========="));

  Log.print(F("Temperature_C: "));
  if (temperatureValid) Log.println(temperatureC, 2);
  else Log.println(F("INVALID"));

  // Log.print(F("LDR_raw: "));
  // Log.print(ldrRaw);
  // Log.print(F(" | LDR_percent: "));
  // Log.println(ldrPercent);

  // Log.print(F("DRV_raw: "));
  // Log.print(drvRaw);
  // Log.print(F(" | DRV_corrected: "));
  // Log.print(drvCorrected);
  // Log.print(F(" | DRV_deviation: "));
  // Log.println(drvDeviation);

  Log.print(F("Heading_deg: "));
  if (headingValid) {
    Log.print(smoothedHeading, 1);
    Log.print(F(" ("));
    Log.print(headingDir);
    Log.println(F(")"));
  } else {
    Log.println(F("INVALID"));
  }

  if (mpuOK) {
    Log.print(F("Accel_mps2: "));
    Log.print(ax, 3); Log.print(',');
    Log.print(ay, 3); Log.print(',');
    Log.println(az, 3);

    Log.print(F("Gyro_rads: "));
    Log.print(gx, 3); Log.print(',');
    Log.print(gy, 3); Log.print(',');
    Log.println(gz, 3);

    Log.print(F("Accel_magnitude: "));
    Log.print(accelerationMagnitude, 3);
    Log.print(F(" | Deviation: "));
    Log.println(accelerationDeviation, 3);
  } else {
    Log.println(F("MPU6050: NOT FOUND"));
  }

  Log.print(F("Current_A: "));
  if (acs712OK) Log.println(currentA, 2);
  else Log.println(F("NOT FOUND"));

  Log.printf("Alarm flags [TEMP,MPU,CUR]: %d,%d,%d\n",
                alarmTemperature, alarmMPU, alarmCurrent);

  Log.println(F("====================================="));
}


void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(300);

  Log.println();
  Log.println(F("PCB CUPID GLYPH C6 - INTEGRATED MONITOR"));
  Log.println(F("Starting peripherals..."));

  if (UDP_ENABLED) {           // non-blocking: connects in the background
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);      // modem sleep drops/delays 10 Hz UDP; costs ~80 mA
    WiFi.setAutoReconnect(true);
    WiFi.begin(WIFI_SSID, WIFI_PASS);
  }

  analogReadResolution(12);
  // analogSetPinAttenuation(PIN_LDR, ADC_11db);
  // analogSetPinAttenuation(PIN_DRV, ADC_11db);
  analogSetPinAttenuation(PIN_ACS712, ADC_11db);   // 0-~3.1V usable range

  // No pinMode() on the LDR: it would detach the ADC. The ADC init above
  // switches the pin's pulls off, so set the pull-down after it.
  // if (LDR_USE_PULLDOWN) {
  //   gpio_pullup_dis((gpio_num_t)PIN_LDR);
  //   gpio_pulldown_en((gpio_num_t)PIN_LDR);
  // }
  // pinMode(PIN_DRV, INPUT);

  pinMode(PIN_BUZZER, OUTPUT);
  setBuzzer(false);

  rgbPWMOK = true;
  rgbPWMOK &= ledcAttach(PIN_RGB_R, RGB_PWM_FREQUENCY, RGB_PWM_RESOLUTION);
  rgbPWMOK &= ledcAttach(PIN_RGB_G, RGB_PWM_FREQUENCY, RGB_PWM_RESOLUTION);
  rgbPWMOK &= ledcAttach(PIN_RGB_B, RGB_PWM_FREQUENCY, RGB_PWM_RESOLUTION);
  setRGB(0, 0, 0);

  // I2C on GPIO4/GPIO5 (where the MPU is wired). GPIO4/5 are JTAG
  // strapping pins (MTMS/MTDI) but only matter if JTAG eFuses are set.
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000);

  for (uint8_t addr : OLED_ADDRS) {
    if (i2cPresent(addr) && display.begin(SSD1306_SWITCHCAPVCC, addr)) {
      oledAddr = addr;
      oledOK = true;
      break;
    }
  }
  if (!oledOK) {
    Log.println(F("SSD1306 not found at 0x3C or 0x3D. Continuing without display."));
  } else {
    Log.printf("SSD1306: OK at 0x%02X\n", oledAddr);
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println(F("GLYPH C6 MONITOR"));
    display.println(F("Initializing..."));
    display.display();
  }

  // MPU6050 shares the OLED I2C bus.
  for (uint8_t addr : MPU_ADDRS) {
    if (i2cPresent(addr)) {
      mpuAddr = addr;
      mpuOK = true;
      break;
    }
  }
  if (mpuOK) {
    uint8_t who = 0;
    readRegs(mpuAddr, 0x75, &who, 1);
    // Wake (clear sleep bit), DLPF ~21 Hz, gyro +/-500 deg/s, accel +/-8 g
    writeReg(mpuAddr, 0x6B, 0x00);
    writeReg(mpuAddr, 0x1A, 0x04);
    writeReg(mpuAddr, 0x1B, 0x08);
    writeReg(mpuAddr, 0x1C, 0x10);
    delay(50);
    Log.printf("MPU6050: OK at 0x%02X | WHO_AM_I = 0x%02X\n", mpuAddr, who);
  } else {
    Log.println(F("MPU6050 not found at 0x68 or 0x69. Other sensors will continue."));
  }

  ds18b20.begin();
  ds18b20.setResolution(12);
  ds18b20.setWaitForConversion(false);
  ds18b20OK = (ds18b20.getDeviceCount() > 0);

  if (ds18b20OK) {
    Log.println(F("DS18B20: OK"));
  } else {
    Log.println(F("DS18B20 not detected. Check 4.7k pull-up."));
  }

  // calibrateDRV();
  Log.println(F("ACS712 calibrating - keep the load OFF..."));
  calibrateACS712();
  // QMC6309 shares the OLED I2C bus. Must run after Wire.begin(6,7):
  // its begin() re-calls Wire.begin(), which the core ignores once started.
  qmc6309OK = i2cPresent(QMC6309_I2C_ADDR) && qmc6309.begin();
  if (qmc6309OK) {
    qmc6309EnableSetReset();
    Log.printf("QMC6309: OK at 0x%02X\n", QMC6309_I2C_ADDR);
  } else {
    Log.println(F("QMC6309 not found at 0x7C. Other sensors will continue."));
  }

  // Start first temperature conversion immediately.
  if (ds18b20OK) {
    ds18b20.requestTemperatures();
    tempRequestStartedMs = millis();
    tempConversionPending = true;
  }

  // lastDRVMs = millis();
  // lastLDRMs = millis();
  lastMPUMs = millis();
  lastQMC6309Ms = millis();
  lastACS712Ms = millis();
  lastOLEDRefreshMs = millis() - OLED_REFRESH_MS; // first page immediately
  lastSerialMs = millis();
  oledPage = 2; // first refresh advances to page 1

  // serviceLDR(millis());
  // serviceDRV(millis());
  if (mpuOK) serviceMPU(millis());

  updateAlarmOutputs();
  refreshOLED(millis(), true);

  Log.println(F("Initialization complete."));
  Log.println(F("Serial telemetry interval: 1 second"));
  Log.println(F("OLED page refresh interval: 10 seconds"));
}

void loop() {
  const uint32_t now = millis();

  // serviceDRV(now);
  serviceQMC6309(now);
  serviceACS712(now);
  // serviceLDR(now);
  serviceDS18B20(now);
  serviceMPU(now);

  updateAlarmOutputs();
  serviceBuzzer(now);

  refreshOLED(now);
  if (SERIAL_CSV) printCSV(now);
  else printSerialStatus(now);
}
