/*
  KneeLab Tri-Sense - IMU stage (prototype)
  ESP32 + MPU6050 -> live knee angle on Arduino Serial Plotter

  Wiring:
    MPU6050 VCC -> ESP32 3V3
    MPU6050 GND -> ESP32 GND
    MPU6050 SCL -> ESP32 GPIO 22 (D22)
    MPU6050 SDA -> ESP32 GPIO 21 (D21)

  Serial speed: 115200
*/

#include <Wire.h>

#define MPU_ADDR      0x68   // AD0 pin left unconnected
#define SDA_PIN       21
#define SCL_PIN       22
#define USE_Y_AXIS    0      // set to 1 if the angle does not change when you bend
#define ZERO_AT_START 1      // 1 = leg position at power-on becomes 0 degrees
#define ALPHA         0.98f  // filter weight: gyro (smooth) vs accelerometer (drift-free)
#define LOOP_MS       20     // about 50 Hz

float gyroBias = 0.0f;
float zeroOffset = 0.0f;
float angle = 0.0f;
unsigned long lastUs = 0;

int16_t read16() {
  int16_t hi = Wire.read();
  int16_t lo = Wire.read();
  return (hi << 8) | lo;
}

bool readMPU(int16_t &ax, int16_t &ay, int16_t &az, int16_t &gx, int16_t &gy) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(0x3B);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(MPU_ADDR, 14, true) != 14) return false;
  ax = read16(); ay = read16(); az = read16();
  read16();                 // temperature (not used)
  gx = read16(); gy = read16();
  read16();                 // gz (not used)
  return true;
}

float accelAngle(int16_t ax, int16_t ay, int16_t az) {
#if USE_Y_AXIS
  return atan2(-(float)ax, sqrt((float)ay * ay + (float)az * az)) * RAD_TO_DEG;
#else
  return atan2((float)ay, (float)az) * RAD_TO_DEG;
#endif
}

float gyroRate(int16_t gx, int16_t gy) {
#if USE_Y_AXIS
  return gy / 131.0f;       // degrees per second (+-250 dps range)
#else
  return gx / 131.0f;
#endif
}

void setup() {
  Serial.begin(115200);
  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(400000);

  Wire.beginTransmission(MPU_ADDR);   // wake the sensor
  Wire.write(0x6B);
  Wire.write(0x00);
  if (Wire.endTransmission() != 0) {
    while (true) {
      Serial.println("MPU6050 not found - check wiring (VCC, GND, SCL, SDA)");
      delay(1000);
    }
  }

  Wire.beginTransmission(MPU_ADDR);   // built-in low-pass filter
  Wire.write(0x1A);
  Wire.write(0x03);
  Wire.endTransmission();
  delay(100);

  Serial.println("Keep leg straight and still for 3 seconds...");
  delay(500);

  float gSum = 0, aSum = 0;
  int n = 0;
  for (int i = 0; i < 200; i++) {
    int16_t ax, ay, az, gx, gy;
    if (readMPU(ax, ay, az, gx, gy)) {
      gSum += gyroRate(gx, gy);
      aSum += accelAngle(ax, ay, az);
      n++;
    }
    delay(10);
  }
  if (n > 0) {
    gyroBias = gSum / n;
#if ZERO_AT_START
    zeroOffset = aSum / n;
#endif
    angle = (aSum / n) - zeroOffset;
  }
  lastUs = micros();
  Serial.println("Ready");
}

void loop() {
  int16_t ax, ay, az, gx, gy;
  if (!readMPU(ax, ay, az, gx, gy)) {
    Serial.println("read error");
    delay(100);
    return;
  }

  unsigned long now = micros();
  float dt = (now - lastUs) / 1000000.0f;
  lastUs = now;

  float accAng = accelAngle(ax, ay, az) - zeroOffset;
  float rate = gyroRate(gx, gy) - gyroBias;

  // Complementary filter: gyro for smooth motion, accelerometer corrects drift
  angle = ALPHA * (angle + rate * dt) + (1.0f - ALPHA) * accAng;

  Serial.print("knee_angle:");  Serial.print(angle, 1);
  Serial.print(",accel_angle:"); Serial.println(accAng, 1);

  delay(LOOP_MS);
}
