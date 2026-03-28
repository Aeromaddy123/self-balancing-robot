/*
 * LQR State-Feedback Balance Controller
 * Self-Balancing Two-Wheeled Robot
 *
 * Architecture: Arduino Nano (real-time loop) + Raspberry Pi 4 (high-level AI)
 * Control: Linear Quadratic Regulator (LQR) with IMU + encoder state feedback
 * Loop time: <10ms (sub-10ms correction cycle)
 *
 * Author: AEROMADDY (Kishan Chhari)
 */

#include <Wire.h>
#include "imu_reader.h"
#include "motor_control.h"

// ── LQR Gain Matrix (computed offline via MATLAB/Python) ──────────────────────
// State vector: [theta, theta_dot, x, x_dot]
// Tuned for 2-wheel inverted pendulum on 3S LiPo (11.1V)
const float K[4] = {
  -42.5f,   // K_theta      : tilt angle gain
  -6.8f,    // K_theta_dot  : angular velocity gain
   3.2f,    // K_x          : position gain
   1.4f     // K_x_dot      : velocity gain
};

// ── System Parameters ──────────────────────────────────────────────────────────
#define LOOP_PERIOD_MS     8         // Control loop period (8ms → 125Hz)
#define BALANCE_DEADBAND   0.3f      // degrees — ignore micro-tilts
#define MOTOR_MAX_PWM      255
#define MOTOR_DEADZONE_PWM 30        // Minimum PWM to overcome stiction

// ── Serial Command Protocol (from RPi via UART) ────────────────────────────────
// Format: "CMD:<value>\n"
// Commands: FWD, BWD, LEFT, RIGHT, STOP, SET_BIAS:<deg>
#define SERIAL_BAUD        115200

// ── State Variables ───────────────────────────────────────────────────────────
struct RobotState {
  float theta;        // Tilt angle (degrees, positive = forward lean)
  float theta_dot;    // Angular velocity (deg/s)
  float x;            // Estimated position (encoder ticks)
  float x_dot;        // Wheel velocity (ticks/s)
};

RobotState state;
float drive_bias     = 0.0f;   // Set by RPi for forward/backward motion
float steer_offset   = 0.0f;   // Set by RPi for turning
float setpoint_theta = 0.0f;   // Target lean angle (0 = perfectly upright)

unsigned long last_loop_ms = 0;
long encoder_left  = 0;
long encoder_right = 0;
long prev_enc_avg  = 0;

// Encoder ISR pins (hardware interrupt)
#define ENC_LEFT_A   2
#define ENC_RIGHT_A  3

// ── Setup ─────────────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(SERIAL_BAUD);
  Wire.begin();
  Wire.setClock(400000);  // 400kHz I2C for MPU6050

  imu_init();
  motor_init();

  attachInterrupt(digitalPinToInterrupt(ENC_LEFT_A),  isr_enc_left,  RISING);
  attachInterrupt(digitalPinToInterrupt(ENC_RIGHT_A), isr_enc_right, RISING);

  // Allow IMU to settle
  delay(200);
  imu_calibrate();

  Serial.println("ROBOT_READY");
}

// ── Main Loop ─────────────────────────────────────────────────────────────────
void loop() {
  unsigned long now = millis();
  if (now - last_loop_ms < LOOP_PERIOD_MS) return;
  float dt = (now - last_loop_ms) * 0.001f;
  last_loop_ms = now;

  // 1. Read IMU (complementary filter: accel + gyro)
  imu_update(dt);
  state.theta     = imu_get_angle()   - setpoint_theta;
  state.theta_dot = imu_get_gyro_rate();

  // 2. Read encoders
  long enc_avg = (encoder_left + encoder_right) / 2;
  state.x     = (float)enc_avg;
  state.x_dot = (float)(enc_avg - prev_enc_avg) / dt;
  prev_enc_avg = enc_avg;

  // 3. Safety cutoff — robot has fallen
  if (fabsf(state.theta) > 35.0f) {
    motor_stop();
    return;
  }

  // 4. LQR control output
  float u = -(K[0] * state.theta
             + K[1] * state.theta_dot
             + K[2] * state.x
             + K[3] * state.x_dot)
            + drive_bias;

  // 5. Apply deadband
  if (fabsf(state.theta) < BALANCE_DEADBAND && fabsf(drive_bias) < 0.5f) {
    u = 0.0f;
  }

  // 6. Drive motors with differential steering
  int pwm_left  = constrain((int)(u + steer_offset), -MOTOR_MAX_PWM, MOTOR_MAX_PWM);
  int pwm_right = constrain((int)(u - steer_offset), -MOTOR_MAX_PWM, MOTOR_MAX_PWM);

  motor_set(pwm_left, pwm_right);

  // 7. Report state to RPi (~10Hz is enough for high-level decisions)
  static uint8_t report_div = 0;
  if (++report_div >= 10) {
    report_div = 0;
    Serial.print("STATE:");
    Serial.print(state.theta, 2);   Serial.print(",");
    Serial.print(state.theta_dot, 2); Serial.print(",");
    Serial.print(state.x, 0);       Serial.print(",");
    Serial.println(state.x_dot, 1);
  }

  // 8. Parse any incoming command from RPi
  parse_serial_command();
}

// ── Serial Command Parser ─────────────────────────────────────────────────────
void parse_serial_command() {
  if (!Serial.available()) return;
  String cmd = Serial.readStringUntil('\n');
  cmd.trim();

  if (cmd == "CMD:FWD")        drive_bias =  8.0f;
  else if (cmd == "CMD:BWD")   drive_bias = -8.0f;
  else if (cmd == "CMD:STOP")  { drive_bias = 0.0f; steer_offset = 0.0f; }
  else if (cmd == "CMD:LEFT")  steer_offset = -20.0f;
  else if (cmd == "CMD:RIGHT") steer_offset =  20.0f;
  else if (cmd.startsWith("SET_BIAS:")) {
    drive_bias = cmd.substring(9).toFloat();
  }
}

// ── Encoder ISRs ──────────────────────────────────────────────────────────────
void isr_enc_left()  { encoder_left++;  }
void isr_enc_right() { encoder_right++; }
