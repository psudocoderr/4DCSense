#include <Wire.h>

#define I2C_SDA 4
#define I2C_SCL 5

uint8_t mpuAddr = 0x68;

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

void setup() {
  Serial.begin(115200);
  while (!Serial) delay(10);

  Wire.begin(I2C_SDA, I2C_SCL, 100000);

  // Auto-pick 0x68 or 0x69
  Wire.beginTransmission(0x68);
  if (Wire.endTransmission() == 0) {
    mpuAddr = 0x68;
  } else {
    Wire.beginTransmission(0x69);
    if (Wire.endTransmission() == 0) {
      mpuAddr = 0x69;
    } else {
      Serial.println("No ACK at 0x68 or 0x69 on GPIO 4/5");
      while (1) delay(100);
    }
  }

  uint8_t who = 0;
  readRegs(mpuAddr, 0x75, &who, 1);
  Serial.print("Connected at 0x");
  Serial.print(mpuAddr, HEX);
  Serial.print(" | WHO_AM_I = 0x");
  Serial.println(who, HEX);

  // Wake up MPU-6050 (clear sleep bit in PWR_MGMT_1)
  writeReg(mpuAddr, 0x6B, 0x00);
  // Accel +/- 8g (4096 LSB/g), Gyro +/- 500 deg/s (65.5 LSB/(deg/s)), DLPF ~21 Hz
  writeReg(mpuAddr, 0x1A, 0x04);
  writeReg(mpuAddr, 0x1B, 0x08);
  writeReg(mpuAddr, 0x1C, 0x10);
  delay(50);
}

void loop() {
  uint8_t raw[14];
  if (!readRegs(mpuAddr, 0x3B, raw, 14)) {
    Serial.println("Read error");
    delay(200);
    return;
  }

  int16_t ax = (raw[0] << 8) | raw[1];
  int16_t ay = (raw[2] << 8) | raw[3];
  int16_t az = (raw[4] << 8) | raw[5];
  int16_t tempRaw = (raw[6] << 8) | raw[7];
  int16_t gx = (raw[8] << 8) | raw[9];
  int16_t gy = (raw[10] << 8) | raw[11];
  int16_t gz = (raw[12] << 8) | raw[13];

  // Convert to m/s^2, deg/s, and C (matches Adafruit's units)
  const float gToMs2 = 9.80665f / 4096.0f;
  Serial.print("Accel X: "); Serial.print(ax * gToMs2, 2);
  Serial.print(" Y: "); Serial.print(ay * gToMs2, 2);
  Serial.print(" Z: "); Serial.print(az * gToMs2, 2);
  Serial.print(" | Gyro X: "); Serial.print(gx / 65.5f, 2);
  Serial.print(" Y: "); Serial.print(gy / 65.5f, 2);
  Serial.print(" Z: "); Serial.print(gz / 65.5f, 2);
  Serial.print(" | Temp: "); Serial.print((tempRaw / 340.0f) + 36.53f, 1);
  Serial.println(" C");

  delay(200);
}