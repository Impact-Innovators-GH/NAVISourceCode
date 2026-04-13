// motors.h
// ─────────────────────────────────────────────────────────────────────────────
// BTS7960 dual H-bridge motor driver interface.
//
// Wiring (change the #defines below to match your physical wiring):
//   Each BTS7960 module has two pairs of pins per channel:
//     RPWM — forward PWM  (must be a PWM-capable pin: 3,5,6,9,10,11 on R4 Minima)
//     LPWM — backward PWM (must be a PWM-capable pin)
//     EN   — enable (tie R_EN and L_EN together on the module, connect to one pin)
//
// Control logic:
//   Forward:  RPWM = duty (0–255), LPWM = 0
//   Backward: RPWM = 0,            LPWM = duty (0–255)
//   Stop:     RPWM = 0,            LPWM = 0
//   EN must be HIGH to enable the driver (set once in motor_init).
// ─────────────────────────────────────────────────────────────────────────────
#pragma once

// ── Pin assignments — change these to match your wiring ──────────────────────

#define MOTOR_LEFT_RPWM   3   // PWM pin — left motor forward
#define MOTOR_LEFT_LPWM   5   // PWM pin — left motor backward
#define MOTOR_LEFT_EN     2   // Digital  — left driver enable

#define MOTOR_RIGHT_RPWM  6   // PWM pin — right motor forward
#define MOTOR_RIGHT_LPWM  9   // PWM pin — right motor backward
#define MOTOR_RIGHT_EN    7   // Digital  — right driver enable

// ── API ───────────────────────────────────────────────────────────────────────

// Initialise pin modes and enable both drivers.
// Call once in setup() before any motor commands.
void motor_init();

// Drive both motors.
//   left_pwm / right_pwm: -255 (full reverse) … 0 (stop) … +255 (full forward)
//   Values are clamped to [-255, 255] internally.
//   Turning in-place: pass opposite signs, e.g. motor_drive(150, -150).
void motor_drive(int left_pwm, int right_pwm);

// Coast both motors to a stop (zero PWM on all pins).
void motor_stop();
