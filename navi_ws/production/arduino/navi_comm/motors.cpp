// motors.cpp
// ─────────────────────────────────────────────────────────────────────────────
// BTS7960 dual H-bridge motor driver implementation.
// See motors.h for pin assignments and control logic.
// ─────────────────────────────────────────────────────────────────────────────
#include "motors.h"
#include <Arduino.h>

// ─── Internal helper ─────────────────────────────────────────────────────────

// Drive one motor channel.
//   rpwm_pin / lpwm_pin: the two PWM pins for this channel
//   pwm: -255 … +255 (positive = forward via RPWM, negative = backward via LPWM)
static void set_channel(uint8_t rpwm_pin, uint8_t lpwm_pin, int pwm) {
    pwm = constrain(pwm, -255, 255);
    if (pwm > 0) {
        analogWrite(rpwm_pin, (uint8_t)pwm);
        analogWrite(lpwm_pin, 0);
    } else if (pwm < 0) {
        analogWrite(rpwm_pin, 0);
        analogWrite(lpwm_pin, (uint8_t)(-pwm));
    } else {
        analogWrite(rpwm_pin, 0);
        analogWrite(lpwm_pin, 0);
    }
}

// ─── Public API ──────────────────────────────────────────────────────────────

void motor_init() {
    pinMode(MOTOR_LEFT_RPWM,  OUTPUT);
    pinMode(MOTOR_LEFT_LPWM,  OUTPUT);
    pinMode(MOTOR_LEFT_EN,    OUTPUT);
    pinMode(MOTOR_RIGHT_RPWM, OUTPUT);
    pinMode(MOTOR_RIGHT_LPWM, OUTPUT);
    pinMode(MOTOR_RIGHT_EN,   OUTPUT);

    // Enable both BTS7960 drivers
    digitalWrite(MOTOR_LEFT_EN,  HIGH);
    digitalWrite(MOTOR_RIGHT_EN, HIGH);

    // Ensure motors start stopped
    motor_stop();
}

void motor_drive(int left_pwm, int right_pwm) {
    set_channel(MOTOR_LEFT_RPWM,  MOTOR_LEFT_LPWM,  left_pwm);
    set_channel(MOTOR_RIGHT_RPWM, MOTOR_RIGHT_LPWM, right_pwm);
}

void motor_stop() {
    analogWrite(MOTOR_LEFT_RPWM,  0);
    analogWrite(MOTOR_LEFT_LPWM,  0);
    analogWrite(MOTOR_RIGHT_RPWM, 0);
    analogWrite(MOTOR_RIGHT_LPWM, 0);
}
