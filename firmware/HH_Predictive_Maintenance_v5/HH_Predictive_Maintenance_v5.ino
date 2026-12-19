#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <Adafruit_Sensor.h>
#include <OneWire.h>
#include <DallasTemperature.h>
#include "PCBCUPID_QMC6309.h"
#include <lvgl.h>
// EEZ Studio UI (Flow): OctaviaUI.eez-project exports to src/ui/, which Arduino
// compiles with the sketch. Without it v5 still builds and shows a placeholder screen.
#if __has_include("src/ui/ui.h")
#define HAVE_EEZ_UI 1
#include "src/ui/ui.h"
#include "src/ui/vars.h"
#include "src/ui/screens.h"
LV_FONT_DECLARE(octavia_font_unscii_8);    // octavia_font_unscii_8.c
#else
#define HAVE_EEZ_UI 0
#endif

// PCB Cupid GLYPH C6: pin mapping: 
constexpr uint8_t PIN_DS18B20   = 14;   // OneWireFOR TEMPERATURE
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
// List every receiver in UDP_HOSTS (LAN PC, public IP/relay, ...) and match the port in Telemetry Viewer.
// false = serial only (old v2 behaviour; WiFi never starts, secrets.h not needed).
// Load hh_telemetry_viewer_udp_layout.txt or hh_telemetry_viewer_serial_layout.txt to match.
constexpr bool     UDP_ENABLED       = true;
#if __has_include("secrets.h")
#include "secrets.h"  // WIFI_SSID, WIFI_PASS, UDP_HOSTS; copy secrets.h.example to secrets.h
#else
static_assert(!UDP_ENABLED, "UDP_ENABLED needs secrets.h: copy secrets.h.example to secrets.h");
constexpr char     WIFI_SSID[]       = "";
constexpr char     WIFI_PASS[]       = "";
const IPAddress    UDP_HOSTS[] = {IPAddress()};
#endif
constexpr uint16_t UDP_PORT          = 8080;
constexpr uint16_t OLED_WIDTH        = 128; // CHANGE BASED ON REQUIREDMENTS
constexpr uint16_t OLED_HEIGHT       = 64;  // CHANGE BASED ON REQUIREDMENTS

// Sensor sampling intervals
constexpr uint32_t MPU_SAMPLE_MS       = 100;
constexpr uint32_t DS18B20_CYCLE_MS    = 1000;
constexpr uint32_t DS18B20_CONVERT_MS  = 750;   // 12-bit conversion time
constexpr uint32_t QMC6309_SAMPLE_MS   = 200;

// QMC6309 hard-iron offsets in raw counts: (max+min)/2 from flat rotation, set/reset on
constexpr float QMC6309_X_OFFSET        = -392.0f;   // measured 2026-12-18, flat 360° turns
constexpr float QMC6309_Y_OFFSET        = -196.0f;
constexpr float QMC6309_DECLINATION_RAD = 0.22f;  // depends on location
constexpr float QMC6309_FILTER_ALPHA    = 0.2f;   // 20% weight on each new sample

// Alarm thresholds - calibrate these on the actual machine
constexpr float TEMP_WARNING_C              = 60.0f;
constexpr float MPU_ACCEL_DEVIATION_MPS2    = 3.0f;
// ponytail: fan on/off from vibration alone; replace with the Edge Impulse speed
// classifier (off/speed1-3) once it runs on the board. Calibrate on the real fan.
constexpr float FAN_ON_DEVIATION_MPS2       = 0.3f;
constexpr uint32_t UI_UPDATE_MS             = 500;   // push sensor values to the EEZ UI

// Alarm enable/disable controls
constexpr bool ENABLE_TEMP_ALARM       = true;
constexpr bool ENABLE_MPU_ALARM        = true;
constexpr bool BUZZER_ACTIVE_HIGH      = true;  // set false for active-low module

// Buzzer pattern
constexpr uint32_t BUZZER_BEEP_ON_MS     = 200;
constexpr uint32_t BUZZER_BEEP_PERIOD_MS = 1000;

// RGB PWM
constexpr uint32_t RGB_PWM_FREQUENCY  = 5000;
constexpr uint8_t RGB_PWM_RESOLUTION  = 8; // duty 0..255
constexpr bool    RGB_COMMON_ANODE    = true; // set false for common-cathode LED

// Sensor presence / fault handling
constexpr uint8_t OLED_ADDRS[] = {0x3C, 0x3D};    // probed in order
constexpr uint8_t MPU_ADDRS[]  = {0x68, 0x69};    // AD0 low / high
constexpr uint8_t MAX_CONSECUTIVE_FAILS = 3;      // failed reads before a sensor is disabled
 
// In CSV mode every text line (boot log, faults, report) is discarded so
// the serial stream holds nothing but numeric rows.
struct NullPrint : Print {
  size_t write(uint8_t) override { return 1; }
} nullPrint;
Print &Log = SERIAL_CSV ? (Print &)nullPrint : (Print &)Serial;
WiFiUDP udp;

 // OBJECTS AND SHARED SENSOR DATA
OneWire oneWire(PIN_DS18B20);
DallasTemperature ds18b20(&oneWire);
PCBCUPID_QMC6309 qmc6309(Wire);             // I2C 0x7C, shares the OLED/MPU bus

bool oledOK = false;
bool mpuOK = false;
bool ds18b20OK = false;
bool rgbPWMOK = false;
bool qmc6309OK = false;

uint8_t oledAddr = 0, mpuAddr = 0;
uint8_t mpuFails = 0, ds18b20Fails = 0, qmc6309Fails = 0;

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
bool alarmMPU = false;
bool anyWarning = false;
bool criticalAlarm = false;

uint32_t lastMPUMs = 0;
uint32_t lastQMC6309Ms = 0;
uint32_t lastSerialMs = 0;
uint32_t lastBuzzerCycleMs = 0;
uint32_t lastBuzzerStateChangeMs = 0;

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
  // Callers pass 0 = OFF, 255 = full brightness. Common anode sinks current,
  // so the duty is inverted: 255 = OFF.
  if (RGB_COMMON_ANODE) { red = 255 - red; green = 255 - green; blue = 255 - blue; }
  ledcWrite(PIN_RGB_R, red);
  ledcWrite(PIN_RGB_G, green);
  ledcWrite(PIN_RGB_B, blue);
}

void updateAlarmOutputs() {
  alarmTemperature = ENABLE_TEMP_ALARM &&
                     temperatureValid &&
                     (temperatureC >= TEMP_WARNING_C);

  alarmMPU = ENABLE_MPU_ALARM &&
             mpuOK &&
             (accelerationDeviation >= MPU_ACCEL_DEVIATION_MPS2);

  criticalAlarm = alarmTemperature || alarmMPU;
  anyWarning = criticalAlarm;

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
  const bool buzzerRequired = criticalAlarm;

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


// LVGL DISPLAY: SSD1306 128x64 over I2C. LVGL renders 8-bit grayscale (L8) and the
// flush thresholds it to 1 bit. LVGL's own I1 mode drops every anti-aliased pixel
// below 100% coverage, which leaves text and arcs thin and broken.
// Init follows the LVGL Arduino template; the UI itself comes from EEZ Studio.
#define TFT_HOR_RES   OLED_WIDTH
#define TFT_VER_RES   OLED_HEIGHT

// L8 = 1 byte per pixel. FULL render mode needs the whole screen: 128*64 = 8 KB.
#define DRAW_BUF_SIZE (TFT_HOR_RES * TFT_VER_RES)
// Grayscale level (0-255) at or above which a pixel lights. Lower = bolder strokes.
// 64 keeps the EEZ default font (Montserrat 14) solid; tune on the real OLED.
constexpr uint8_t OLED_THRESHOLD = 64;
uint32_t draw_buf[DRAW_BUF_SIZE / 4];
uint8_t oledFrame[TFT_HOR_RES * TFT_VER_RES / 8];   // SSD1306 column layout

#if LV_USE_LOG != 0
void my_print(lv_log_level_t level, const char *buf) {
  LV_UNUSED(level);
  Log.println(buf);   // Log, not Serial: keeps the CSV stream clean
}
#endif

void ssd1306Command(const uint8_t *cmds, size_t n) {
  Wire.beginTransmission(oledAddr);
  Wire.write(0x00);                       // control byte: command stream
  Wire.write(cmds, n);
  Wire.endTransmission();
}

void ssd1306Init() {
  const uint8_t init[] = {
    0xAE,                                 // display off
    0xD5, 0x80,                           // clock divide
    0xA8, TFT_VER_RES - 1,                // multiplex = height - 1
    0xD3, 0x00,                           // display offset 0
    0x40,                                 // start line 0
    0x8D, 0x14,                           // charge pump on (internal VCC)
    0x20, 0x01,                           // vertical addressing: column-major frame
    0xA1, 0xC8,                           // segment remap + COM scan down (not mirrored)
    0xDA, TFT_VER_RES == 64 ? 0x12 : 0x02, // COM pins config
    0x81, 0xCF,                           // contrast
    0xD9, 0xF1,                           // pre-charge
    0xDB, 0x40,                           // VCOMH deselect
    0xA4, 0xA6,                           // show RAM, normal (not inverted)
    0x2E,                                 // no scrolling
    0xAF,                                 // display on
  };
  ssd1306Command(init, sizeof init);
}

/* LVGL calls it when a rendered image needs to be copied to the display */
void my_disp_flush(lv_display_t *disp, const lv_area_t *area, uint8_t *px_map) {
  LV_UNUSED(area);                        // FULL mode: always the whole screen
  // L8 is row-major, 1 byte per pixel. SSD1306 vertical addressing wants each
  // column as TFT_VER_RES/8 bytes, LSB = top pixel of the 8-pixel page.
  memset(oledFrame, 0, sizeof oledFrame);
  for (uint16_t x = 0; x < TFT_HOR_RES; x++)
    for (uint16_t y = 0; y < TFT_VER_RES; y++)
      if (px_map[y * TFT_HOR_RES + x] >= OLED_THRESHOLD)
        oledFrame[x * (TFT_VER_RES / 8) + y / 8] |= 1 << (y % 8);
  const uint8_t window[] = {0x21, 0, TFT_HOR_RES - 1, 0x22, 0, TFT_VER_RES / 8 - 1};
  ssd1306Command(window, sizeof window);
  for (size_t i = 0; i < sizeof oledFrame; i += 32) {   // ESP32 Wire buffer is 128 B
    Wire.beginTransmission(oledAddr);
    Wire.write(0x40);                     // control byte: data stream
    Wire.write(oledFrame + i, 32);
    Wire.endTransmission();
  }
  lv_display_flush_ready(disp);           // tell LVGL we are ready
}

/* use Arduino's millis() as tick source */
static uint32_t my_tick(void) {
  return millis();
}

void lvglInit() {
  lv_init();
  lv_tick_set_cb(my_tick);                // LVGL needs to know how much time elapsed
#if LV_USE_LOG != 0
  lv_log_register_print_cb(my_print);
#endif

  ssd1306Init();
  lv_display_t *disp = lv_display_create(TFT_HOR_RES, TFT_VER_RES);
  lv_display_set_color_format(disp, LV_COLOR_FORMAT_L8);
  lv_display_set_flush_cb(disp, my_disp_flush);
  lv_display_set_buffers(disp, draw_buf, NULL, sizeof(draw_buf), LV_DISPLAY_RENDER_MODE_FULL);

#if HAVE_EEZ_UI
  ui_init();                              // EEZ Flow: creates and loads the first screen
  // Unscii 8: an 8x8 pixel font made for small 1-bit screens. Labels inherit it from
  // the screen. Set here, not in src/ui/, because EEZ regenerates those files.
  lv_obj_set_style_text_font(objects.main, &octavia_font_unscii_8, 0);
#else
  lv_obj_t *scr = lv_screen_active();
  lv_obj_set_style_bg_color(scr, lv_color_black(), 0);
  lv_obj_t *label = lv_label_create(scr);
  lv_obj_set_style_text_color(label, lv_color_white(), 0);
  lv_label_set_text(label, "OCTAVIA\nno EEZ UI yet");
  lv_obj_align(label, LV_ALIGN_CENTER, 0, 0);
#endif
}

#if HAVE_EEZ_UI
// EEZ Flow global variables (OctaviaUI.eez-project). Strings are lowercase.
void updateUIVars(uint32_t now) {
  static uint32_t lastUIMs = 0;
  if (now - lastUIMs < UI_UPDATE_MS) return;
  lastUIMs = now;

  const bool fanOn = mpuOK && accelerationDeviation >= FAN_ON_DEVIATION_MPS2;
  const bool hwOK = mpuOK && qmc6309OK && ds18b20OK;
  // ±32 G range = 1000 LSB/G = 10 LSB/uT (the library's convertToMicroTesla
  // assumes another range). X/Y hard-iron corrected; Z has no measured offset.
  float magUT = 0;
  if (headingValid) {
    const float mx = (magX - QMC6309_X_OFFSET) / 10.0f;
    const float my = (magY - QMC6309_Y_OFFSET) / 10.0f;
    const float mz = magZ / 10.0f;
    magUT = sqrtf(mx * mx + my * my + mz * mz);
  }
  using namespace eez;
  flow::setGlobalVariable(FLOW_GLOBAL_VARIABLE_FAN_STATE, StringValue(fanOn ? "on" : "off"));
  flow::setGlobalVariable(FLOW_GLOBAL_VARIABLE_HW_STATE, StringValue(hwOK ? "ok" : "err"));
  flow::setGlobalVariable(FLOW_GLOBAL_VARIABLE_TEMP_VAL, FloatValue(temperatureValid ? temperatureC : 0.0f));
  flow::setGlobalVariable(FLOW_GLOBAL_VARIABLE_MAG_MAGNETOMETER, FloatValue(magUT));
}
#endif

void serviceLVGL() {
  if (!oledOK) return;
#if HAVE_EEZ_UI
  updateUIVars(millis());
  ui_tick();                              // EEZ Flow + widget bindings
#endif
  lv_timer_handler();                     // let the GUI do its work
}

  // SERIAL TELEMETRY
// One row per CSV_INTERVAL_MS. Columns (Telemetry Viewer "location"):
// 0 ax  1 ay  2 az [m/s2] | 3 gx  4 gy  5 gz [rad/s] |
// 6 heading [deg] | 7 temperature [C] |
// 8 magX  9 magY  10 magZ [raw counts, no offsets applied] |
// 11 SensorOK bitmask: 1 MPU, 4 QMC6309, 8 DS18B20 (13 = all valid; a 0 value
//    with its bit clear means "not found/invalid", not a real zero)
// Missing/invalid sensors print 0 so every row keeps 12 numeric columns.
void printCSV(uint32_t now) {
  if (now - lastSerialMs < CSV_INTERVAL_MS) return;
  lastSerialMs = now;

  char line[160];
  const int len = snprintf(line, sizeof line,
                "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.1f,%.2f,%d,%d,%d,%d\n",
                mpuOK ? ax : 0.0f, mpuOK ? ay : 0.0f, mpuOK ? az : 0.0f,
                mpuOK ? gx : 0.0f, mpuOK ? gy : 0.0f, mpuOK ? gz : 0.0f,
                headingValid ? smoothedHeading : 0.0f,
                temperatureValid ? temperatureC : 0.0f,
                headingValid ? magX : 0, headingValid ? magY : 0, headingValid ? magZ : 0,
                mpuOK | headingValid << 2 | temperatureValid << 3);
  // Nobody reading USB (e.g. viewer on UDP): the CDC buffer fills and write()
  // blocks, stalling loop() and UDP. Drop the serial row instead.
  if (Serial.availableForWrite() >= len) Serial.write(line, len);

  // Not connected yet (or dropped): skip the packet; WiFi reconnects on its own.
  if (UDP_ENABLED && WiFi.status() == WL_CONNECTED) {
    for (const IPAddress &host : UDP_HOSTS) {   // same row to every receiver
      udp.beginPacket(host, UDP_PORT);
      udp.write((const uint8_t *)line, len);
      udp.endPacket();
    }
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

  Log.printf("Alarm flags [TEMP,MPU]: %d,%d\n",
                alarmTemperature, alarmMPU);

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
    if (i2cPresent(addr)) {
      oledAddr = addr;
      oledOK = true;
      break;
    }
  }
  if (!oledOK) {
    Log.println(F("SSD1306 not found at 0x3C or 0x3D. Continuing without display."));
  } else {
    Log.printf("SSD1306: OK at 0x%02X\n", oledAddr);
    Log.printf("LVGL %d.%d.%d, EEZ UI: %s\n", lv_version_major(), lv_version_minor(),
               lv_version_patch(), HAVE_EEZ_UI ? "yes" : "no (placeholder)");
    lvglInit();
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

  lastMPUMs = millis();
  lastQMC6309Ms = millis();
  lastSerialMs = millis();

  if (mpuOK) serviceMPU(millis());

  updateAlarmOutputs();
  serviceLVGL();

  Log.println(F("Initialization complete."));
  Log.println(F("Serial telemetry interval: 1 second"));
}

void loop() {
  const uint32_t now = millis();

  serviceQMC6309(now);
  serviceDS18B20(now);
  serviceMPU(now);

  updateAlarmOutputs();
  serviceBuzzer(now);

  serviceLVGL();
  if (SERIAL_CSV) printCSV(now);
  else printSerialStatus(now);
}
