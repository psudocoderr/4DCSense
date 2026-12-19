#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_Sensor.h>
#include <OneWire.h>
#include <DallasTemperature.h>

// PCB Cupid GLYPH C6: pin mapping: 
constexpr uint8_t PIN_LDR       = 2;   // LDR PIN
// constexpr uint8_t PIN_DRV       = 3;   // Analog DRV output
constexpr uint8_t PIN_DS18B20   = 1;   // OneWireFOR TEMPERATURE
constexpr uint8_t PIN_I2C_SDA   = 6;   //I2C
constexpr uint8_t PIN_I2C_SCL   = 7;

constexpr uint8_t PIN_HCSR04_TRIG = 22;
constexpr uint8_t PIN_HCSR04_ECHO = 23;

constexpr uint8_t PIN_RGB_R     = 18;
constexpr uint8_t PIN_RGB_G     = 19;
constexpr uint8_t PIN_RGB_B     = 20;
constexpr uint8_t PIN_BUZZER    = 21;  // BUZZER PIN

// Serial and OLED
constexpr uint32_t SERIAL_BAUD       = 115200;
constexpr uint8_t OLED_I2C_ADDRESS   = 0x3C; // Try 0x3D if your OLED uses it
constexpr uint16_t OLED_WIDTH        = 128; // CHANGE BASED ON REQUIREDMENTS
constexpr uint16_t OLED_HEIGHT       = 64;  // CHANGE BASED ON REQUIREDMENTS
constexpr uint32_t OLED_REFRESH_MS   = 10000; // 10-second refresh
constexpr uint32_t OLED_PAGE_MS      = 10000; // rotate page every 10 SEC

// Sensor sampling intervals
// constexpr uint32_t DRV_SAMPLE_MS       = 10;    // 100 samples/second
constexpr uint32_t LDR_SAMPLE_MS       = 500;
constexpr uint32_t ULTRASONIC_MS       = 500;
constexpr uint32_t MPU_SAMPLE_MS       = 100;
constexpr uint32_t DS18B20_CYCLE_MS    = 1000;
constexpr uint32_t DS18B20_CONVERT_MS  = 750;   // 12-bit conversion time

// DRV calibration: follows the uploaded document's 5000-sample method.
// The document calculates average(analogRead - 2048), then subtracts it
// from the live ADC reading. DRV baseline is therefore approximately 2048.
// constexpr uint16_t DRV_CALIBRATION_SAMPLES = 5000;
// constexpr int DRV_ADC_MIDPOINT             = 2048;
// constexpr int DRV_DEVIATION_LIMIT          = 500; // ADC counts from midpoint

// Alarm thresholds - calibrate these on the actual machine
constexpr float TEMP_WARNING_C             = 60.0f;
constexpr float DISTANCE_WARNING_CM         = 10.0f;
constexpr int   LDR_LOW_PERCENT             = 30;
constexpr float MPU_ACCEL_DEVIATION_MPS2    = 3.0f;constexpr bool ENABLE_DRV_ALARM        = true;

// Alarm enable/disable controls
constexpr bool ENABLE_TEMP_ALARM       = true;
constexpr bool ENABLE_DISTANCE_ALARM   = true;
// 
constexpr bool ENABLE_MPU_ALARM        = true;
constexpr bool ENABLE_LOW_LIGHT_ALARM  = false; // buzzer on low light?
constexpr bool BUZZER_ACTIVE_HIGH      = true;  // set false for active-low module

// Buzzer pattern
constexpr uint32_t BUZZER_BEEP_ON_MS    = 200;
constexpr uint32_t BUZZER_BEEP_PERIOD_MS = 1000;

// RGB PWM
constexpr uint32_t RGB_PWM_FREQUENCY = 5000;
constexpr uint8_t RGB_PWM_RESOLUTION  = 8; // duty 0..255
 
 // OBJECTS AND SHARED SENSOR DATA
Adafruit_SSD1306 display(OLED_WIDTH, OLED_HEIGHT, &Wire, -1);
Adafruit_MPU6050 mpu;
OneWire oneWire(PIN_DS18B20);
DallasTemperature ds18b20(&oneWire);

bool oledOK = false;
bool mpuOK = false;
bool ds18b20OK = false;
bool rgbPWMOK = false;

int ldrRaw = 0;
int ldrPercent = 0;

// int32_t drvBias = 0;
// int drvRaw = 0;
// int drvCorrected = DRV_ADC_MIDPOINT;
// int drvDeviation = 0;

float distanceCm = NAN;
bool distanceValid = false;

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
bool alarmDistance = false;
bool alarmLowLight = false;
// bool alarmDRV = false;
bool alarmMPU = false;
bool anyWarning = false;
bool criticalAlarm = false;

// uint32_t lastDRVMs = 0;
uint32_t lastLDRMs = 0;
uint32_t lastUltrasonicMs = 0;
uint32_t lastMPUMs = 0;
uint32_t lastOLEDRefreshMs = 0;
uint32_t lastSerialMs = 0;
uint32_t lastBuzzerCycleMs = 0;
uint32_t lastBuzzerStateChangeMs = 0;

uint8_t oledPage = 0;
bool buzzerOn = false;

// HC-SR04 echo timing captured by interrupt
volatile uint32_t echoRiseUs = 0;
volatile uint32_t echoFallUs = 0;
volatile bool echoPulseComplete = false;
bool ultrasonicWaiting = false;
uint32_t ultrasonicTriggerMs = 0;


//ULTRASONIC 

void IRAM_ATTR echoISR() {
  if (digitalRead(PIN_HCSR04_ECHO) == HIGH) {
    echoRiseUs = micros();
    echoPulseComplete = false;
  } else {
    echoFallUs = micros();
    echoPulseComplete = true;
  }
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

  alarmDistance = ENABLE_DISTANCE_ALARM &&
                  distanceValid &&
                  (distanceCm <= DISTANCE_WARNING_CM);

  alarmLowLight = ENABLE_LOW_LIGHT_ALARM &&
                  (ldrPercent <= LDR_LOW_PERCENT);

  // alarmDRV = ENABLE_DRV_ALARM &&
  //            (drvDeviation >= DRV_DEVIATION_LIMIT);

  alarmMPU = ENABLE_MPU_ALARM &&
             mpuOK &&
             (accelerationDeviation >= MPU_ACCEL_DEVIATION_MPS2);

  criticalAlarm = alarmTemperature || alarmMPU; // || alarmDRV
  anyWarning = criticalAlarm || alarmDistance || alarmLowLight;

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
  const bool buzzerRequired = criticalAlarm || alarmDistance || alarmLowLight;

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
//   Serial.println();
//   Serial.println(F("DRV calibration started. Keep the sensor in its normal reference condition."));
//   int64_t sum = 0;

//   for (uint16_t i = 0; i < DRV_CALIBRATION_SAMPLES; i++) {
//     sum += (int)analogRead(PIN_DRV) - DRV_ADC_MIDPOINT;
//     delayMicroseconds(50);
//   }

//   drvBias = (int32_t)(sum / DRV_CALIBRATION_SAMPLES);
//   Serial.print(F("DRV calibration offset: "));
//   Serial.println(drvBias);
//   Serial.println(F("DRV calibration completed."));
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

void serviceLDR(uint32_t now) {
  if (now - lastLDRMs < LDR_SAMPLE_MS) return;
  lastLDRMs = now;

  ldrRaw = analogRead(PIN_LDR);
  ldrPercent = (int)lroundf((ldrRaw / 4095.0f) * 100.0f);
  ldrPercent = constrain(ldrPercent, 0, 100);
}

void triggerUltrasonic() {
  noInterrupts();
  echoPulseComplete = false;
  echoRiseUs = 0;
  echoFallUs = 0;
  interrupts();

  digitalWrite(PIN_HCSR04_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_HCSR04_TRIG, HIGH);
  delayMicroseconds(10);
  digitalWrite(PIN_HCSR04_TRIG, LOW);

  ultrasonicWaiting = true;
  ultrasonicTriggerMs = millis();
}

void serviceUltrasonic(uint32_t now) {
  if (!ultrasonicWaiting && (now - lastUltrasonicMs >= ULTRASONIC_MS)) {
    lastUltrasonicMs = now;
    triggerUltrasonic();
  }

  if (!ultrasonicWaiting) return;

  bool complete;
  uint32_t rise, fall;

  noInterrupts();
  complete = echoPulseComplete;
  rise = echoRiseUs;
  fall = echoFallUs;
  interrupts();

  if (complete) {
    uint32_t pulseDuration = fall - rise;
    distanceCm = (pulseDuration * 0.0343f) / 2.0f;
    distanceValid = (distanceCm > 0.0f && distanceCm <= 400.0f);
    ultrasonicWaiting = false;
  } else if (now - ultrasonicTriggerMs >= 35) {
    distanceValid = false;
    distanceCm = NAN;
    ultrasonicWaiting = false;
  }
}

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
    } else {
      temperatureValid = false;
    }

    tempConversionPending = false;
  }
}

void serviceMPU(uint32_t now) {
  if (!mpuOK || now - lastMPUMs < MPU_SAMPLE_MS) return;
  lastMPUMs = now;

  sensors_event_t accel, gyro, temp;
  mpu.getEvent(&accel, &gyro, &temp);

  ax = accel.acceleration.x;
  ay = accel.acceleration.y;
  az = accel.acceleration.z;

  gx = gyro.gyro.x;
  gy = gyro.gyro.y;
  gz = gyro.gyro.z;

  mpuTemperatureC = temp.temperature;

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

  display.print(F("Distance: "));
  if (distanceValid) {
    display.print(distanceCm, 1);
    display.println(F(" cm"));
  } else {
    display.println(F("No echo"));
  }

  display.print(F("LDR: "));
  display.print(ldrPercent);
  display.print(F("% ("));
  display.print(ldrRaw);
  display.println(F(")"));

  // display.print(F("DRV: "));
  // display.println(drvCorrected);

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

  display.print(F("Distance: "));
  display.println(alarmDistance ? F("ALERT") : F("OK"));

  display.print(F("Low light: "));
  display.println(ldrPercent <= LDR_LOW_PERCENT ? F("YES") : F("NO"));

  // display.print(F("DRV signal: "));
  // display.println(alarmDRV ? F("ALERT") : F("OK"));

  display.print(F("MPU vibration: "));
  display.println(alarmMPU ? F("ALERT") : F("OK"));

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
  oledPage = (oledPage + 1) % 3;

  if (oledPage == 0) drawPage0();
  else if (oledPage == 1) drawPage1();
  else drawPage2();
}


  //SERIAL TELEMETRY

void printSerialStatus(uint32_t now) {
  if (now - lastSerialMs < 1000) return;
  lastSerialMs = now;

  Serial.println();
  Serial.println(F("========== SENSOR READINGS =========="));

  Serial.print(F("Temperature_C: "));
  if (temperatureValid) Serial.println(temperatureC, 2);
  else Serial.println(F("INVALID"));

  Serial.print(F("Distance_cm: "));
  if (distanceValid) Serial.println(distanceCm, 2);
  else Serial.println(F("INVALID"));

  Serial.print(F("LDR_raw: "));
  Serial.print(ldrRaw);
  Serial.print(F(" | LDR_percent: "));
  Serial.println(ldrPercent);

  // Serial.print(F("DRV_raw: "));
  // Serial.print(drvRaw);
  // Serial.print(F(" | DRV_corrected: "));
  // Serial.print(drvCorrected);
  // Serial.print(F(" | DRV_deviation: "));
  // Serial.println(drvDeviation);

  if (mpuOK) {
    Serial.print(F("Accel_mps2: "));
    Serial.print(ax, 3); Serial.print(',');
    Serial.print(ay, 3); Serial.print(',');
    Serial.println(az, 3);

    Serial.print(F("Gyro_rads: "));
    Serial.print(gx, 3); Serial.print(',');
    Serial.print(gy, 3); Serial.print(',');
    Serial.println(gz, 3);

    Serial.print(F("Accel_magnitude: "));
    Serial.print(accelerationMagnitude, 3);
    Serial.print(F(" | Deviation: "));
    Serial.println(accelerationDeviation, 3);
  } else {
    Serial.println(F("MPU6050: NOT FOUND"));
  }

  Serial.print(F("Alarm flags [TEMP,DIST,LDR,DRV,MPU]: "));
  Serial.print(alarmTemperature); Serial.print(',');
  Serial.print(alarmDistance); Serial.print(',');
  Serial.print(alarmLowLight); Serial.print(',');
  // Serial.print(alarmDRV); Serial.print(',');
  Serial.println(alarmMPU);

  Serial.println(F("====================================="));
}


void setup() {
  Serial.begin(SERIAL_BAUD);
  delay(300);

  Serial.println();
  Serial.println(F("PCB CUPID GLYPH C6 - INTEGRATED MONITOR"));
  Serial.println(F("Starting peripherals..."));

  analogReadResolution(12);
  analogSetPinAttenuation(PIN_LDR, ADC_11db);
  // analogSetPinAttenuation(PIN_DRV, ADC_11db);

  pinMode(PIN_LDR, INPUT);
  // pinMode(PIN_DRV, INPUT);

  pinMode(PIN_HCSR04_TRIG, OUTPUT);
  pinMode(PIN_HCSR04_ECHO, INPUT);
  digitalWrite(PIN_HCSR04_TRIG, LOW);
  attachInterrupt(digitalPinToInterrupt(PIN_HCSR04_ECHO), echoISR, CHANGE);

  pinMode(PIN_BUZZER, OUTPUT);
  setBuzzer(false);

  rgbPWMOK = true;
  rgbPWMOK &= ledcAttach(PIN_RGB_R, RGB_PWM_FREQUENCY, RGB_PWM_RESOLUTION);
  rgbPWMOK &= ledcAttach(PIN_RGB_G, RGB_PWM_FREQUENCY, RGB_PWM_RESOLUTION);
  rgbPWMOK &= ledcAttach(PIN_RGB_B, RGB_PWM_FREQUENCY, RGB_PWM_RESOLUTION);
  setRGB(0, 0, 0);

  // Use GPIO6/GPIO7 for I2C, avoiding the board's GPIO4/GPIO5
  // strapping-pin considerations.
  Wire.begin(PIN_I2C_SDA, PIN_I2C_SCL);
  Wire.setClock(100000);

  oledOK = display.begin(SSD1306_SWITCHCAPVCC, OLED_I2C_ADDRESS);
  if (!oledOK) {
    Serial.println(F("SSD1306 not detected at 0x3C. Check wiring or try 0x3D."));
  } else {
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 0);
    display.println(F("GLYPH C6 MONITOR"));
    display.println(F("Initializing..."));
    display.display();
  }

  // MPU6050 shares the OLED I2C bus.
  mpuOK = mpu.begin(0x68, &Wire);
  if (mpuOK) {
    mpu.setAccelerometerRange(MPU6050_RANGE_8_G);
    mpu.setGyroRange(MPU6050_RANGE_500_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_5_HZ);
    Serial.println(F("MPU6050: OK"));
  } else {
    Serial.println(F("MPU6050 not found. Other sensors will continue."));
  }

  ds18b20.begin();
  ds18b20.setResolution(12);
  ds18b20.setWaitForConversion(false);
  ds18b20OK = (ds18b20.getDeviceCount() > 0);

  if (ds18b20OK) {
    Serial.println(F("DS18B20: OK"));
  } else {
    Serial.println(F("DS18B20 not detected. Check 4.7k pull-up."));
  }

  // calibrateDRV();

  // Start first temperature conversion immediately.
  if (ds18b20OK) {
    ds18b20.requestTemperatures();
    tempRequestStartedMs = millis();
    tempConversionPending = true;
  }

  // lastDRVMs = millis();
  lastLDRMs = millis();
  lastUltrasonicMs = millis();
  lastMPUMs = millis();
  lastOLEDRefreshMs = millis() - OLED_REFRESH_MS; // first page immediately
  lastSerialMs = millis();
  oledPage = 2; // first refresh advances to page 1

  serviceLDR(millis());
  // serviceDRV(millis());
  if (mpuOK) serviceMPU(millis());

  updateAlarmOutputs();
  refreshOLED(millis(), true);

  Serial.println(F("Initialization complete."));
  Serial.println(F("Serial telemetry interval: 1 second"));
  Serial.println(F("OLED page refresh interval: 10 seconds"));
}

void loop() {
  const uint32_t now = millis();

  // serviceDRV(now);
  serviceLDR(now);
  serviceUltrasonic(now);
  serviceDS18B20(now);
  serviceMPU(now);

  updateAlarmOutputs();
  serviceBuzzer(now);

  refreshOLED(now);
  printSerialStatus(now);
}
