/*
 * IMU Reader — MPU6050 with Complementary Filter
 * Provides tilt angle and angular rate for LQR controller
 *
 * Author: AEROMADDY (Kishan Chhari)
 */

#include <Wire.h>

#define MPU6050_ADDR   0x68
#define COMP_ALPHA     0.98f   // Complementary filter weight (gyro trust)

// Calibration offsets (run imu_calibrate() on flat surface)
static float gyro_offset_x = 0, gyro_offset_y = 0, gyro_offset_z = 0;
static float accel_offset_x = 0, accel_offset_y = 0;

// State
static float comp_angle = 0.0f;   // degrees
static float gyro_rate  = 0.0f;   // deg/s

void imu_init() {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x6B);  // PWR_MGMT_1
  Wire.write(0x01);  // Use PLL with X-axis gyro reference
  Wire.endTransmission();

  // Gyro full-scale: ±250 deg/s
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1B);
  Wire.write(0x00);
  Wire.endTransmission();

  // Accel full-scale: ±2g
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1C);
  Wire.write(0x00);
  Wire.endTransmission();

  // DLPF: 44Hz bandwidth
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x1A);
  Wire.write(0x03);
  Wire.endTransmission();
}

void imu_calibrate() {
  const int N = 500;
  long gx = 0, gy = 0, gz = 0, ax = 0, ay = 0;
  for (int i = 0; i < N; i++) {
    int16_t raw[7];
    _read_raw(raw);
    ax += raw[0]; ay += raw[1];
    gx += raw[4]; gy += raw[5]; gz += raw[6];
    delay(2);
  }
  accel_offset_x = ax / N;
  accel_offset_y = ay / N;
  gyro_offset_x  = gx / N / 131.0f;
  gyro_offset_y  = gy / N / 131.0f;
  gyro_offset_z  = gz / N / 131.0f;
}

void imu_update(float dt) {
  int16_t raw[7];
  _read_raw(raw);

  // Accelerometer angle (degrees)
  float ax = (raw[0] - accel_offset_x) / 16384.0f;
  float ay = (raw[1] - accel_offset_y) / 16384.0f;
  float az = raw[2] / 16384.0f;
  float accel_angle = atan2f(ay, az) * 180.0f / M_PI;

  // Gyro rate (deg/s)
  gyro_rate = raw[4] / 131.0f - gyro_offset_x;

  // Complementary filter
  comp_angle = COMP_ALPHA * (comp_angle + gyro_rate * dt)
             + (1.0f - COMP_ALPHA) * accel_angle;
}

float imu_get_angle()     { return comp_angle; }
float imu_get_gyro_rate() { return gyro_rate;  }

void _read_raw(int16_t* out) {
  Wire.beginTransmission(MPU6050_ADDR);
  Wire.write(0x3B);
  Wire.endTransmission(false);
  Wire.requestFrom(MPU6050_ADDR, 14, true);
  for (int i = 0; i < 7; i++) {
    out[i] = Wire.read() << 8 | Wire.read();
  }
}
