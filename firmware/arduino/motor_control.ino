/*
 * Motor Control — DRV8833 Dual H-Bridge
 * PWM-based DC motor driver for differential-drive robot
 *
 * Author: AEROMADDY (Kishan Chhari)
 */

// ── Pin Definitions ───────────────────────────────────────────────────────────
// DRV8833 has two H-bridges, each controlled by two PWM inputs
#define MOTOR_L_IN1   5   // PWM
#define MOTOR_L_IN2   6   // PWM
#define MOTOR_R_IN1   9   // PWM
#define MOTOR_R_IN2  10   // PWM
#define MOTOR_SLEEP  A0   // Active HIGH to enable driver

#define MOTOR_DEADZONE 30

void motor_init() {
  pinMode(MOTOR_L_IN1, OUTPUT);
  pinMode(MOTOR_L_IN2, OUTPUT);
  pinMode(MOTOR_R_IN1, OUTPUT);
  pinMode(MOTOR_R_IN2, OUTPUT);
  pinMode(MOTOR_SLEEP, OUTPUT);
  digitalWrite(MOTOR_SLEEP, HIGH);  // Wake driver
  motor_stop();
}

// pwm: -255 to +255 (negative = reverse)
void motor_set(int left_pwm, int right_pwm) {
  _drive_motor(MOTOR_L_IN1, MOTOR_L_IN2, left_pwm);
  _drive_motor(MOTOR_R_IN1, MOTOR_R_IN2, right_pwm);
}

void motor_stop() {
  analogWrite(MOTOR_L_IN1, 0); analogWrite(MOTOR_L_IN2, 0);
  analogWrite(MOTOR_R_IN1, 0); analogWrite(MOTOR_R_IN2, 0);
}

void _drive_motor(uint8_t pin_a, uint8_t pin_b, int pwm) {
  // Apply deadzone compensation
  if (pwm > 0 && pwm < MOTOR_DEADZONE)  pwm = MOTOR_DEADZONE;
  if (pwm < 0 && pwm > -MOTOR_DEADZONE) pwm = -MOTOR_DEADZONE;

  int speed = constrain(abs(pwm), 0, 255);
  if (pwm > 0) {
    analogWrite(pin_a, speed);
    analogWrite(pin_b, 0);
  } else if (pwm < 0) {
    analogWrite(pin_a, 0);
    analogWrite(pin_b, speed);
  } else {
    // Brake (short both to GND)
    analogWrite(pin_a, 255);
    analogWrite(pin_b, 255);
  }
}
