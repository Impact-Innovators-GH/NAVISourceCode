#include "sensors.h"
#include <stdio.h>
#include <math.h>
#include <Wire.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_BNO055.h>

static Adafruit_BNO055 _bno = Adafruit_BNO055(55, 0x28);

// ─────────────────────────────────────────────────────────────────────────────
// STUB IMPLEMENTATIONS
//
// These functions return plausible fake data so the communication framework
// can be tested end-to-end before any physical sensors are connected.
//
// To add a real sensor:
//   1. Include its driver library at the top of this file.
//   2. Replace the stub body of the corresponding _init() and _read() function.
//   3. The struct fields and payload format strings do not change.
// ─────────────────────────────────────────────────────────────────────────────

// ─── IMU (stub) ───────────────────────────────────────────────────────────────

void imu_init() {
    Wire.begin();
    _bno.begin();
    _bno.setExtCrystalUse(true);
}

ImuData imu_read() {
    ImuData d;
    imu::Vector<3> accel = _bno.getVector(Adafruit_BNO055::VECTOR_ACCELEROMETER);
    imu::Vector<3> gyro  = _bno.getVector(Adafruit_BNO055::VECTOR_GYROSCOPE);
    imu::Quaternion quat = _bno.getQuat();
    d.ax = accel.x(); d.ay = accel.y(); d.az = accel.z();
    d.gx = gyro.x();  d.gy = gyro.y();  d.gz = gyro.z();
    d.qw = quat.w();  d.qx = quat.x();  d.qy = quat.y();  d.qz = quat.z();
    return d;
}

void format_imu_payload(const ImuData& d, char* buf, uint16_t buf_len) {
    snprintf(buf, buf_len, "%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f",
             d.ax, d.ay, d.az, d.gx, d.gy, d.gz, d.qw, d.qx, d.qy, d.qz);
}

// ─── Encoders (stub) ──────────────────────────────────────────────────────────

static int32_t _enc_left  = 0;
static int32_t _enc_right = 0;

void encoder_init() {
    // TODO: attach interrupt pins for real quadrature encoders
    _enc_left  = 0;
    _enc_right = 0;
}

EncoderData encoder_read() {
    // Stub: slowly incrementing counts
    _enc_left  += 3;
    _enc_right += 3;
    return { _enc_left, _enc_right };
}

void format_encoder_payload(const EncoderData& d, char* buf, uint16_t buf_len) {
    snprintf(buf, buf_len, "%ld,%ld", (long)d.left, (long)d.right);
}

// ─── Ultrasonic (stub) ────────────────────────────────────────────────────────

void ultrasonic_init() {
    // TODO: configure trigger/echo pins for HC-SR04 or similar
}

UltrasonicData ultrasonic_read() {
    // Stub: gentle oscillation between 20 and 80 cm
    float t = (float)millis() / 1000.0f;
    UltrasonicData d;
    d.distance_cm = 50.0f + 30.0f * sinf(t * 0.5f);
    return d;
}

void format_ultrasonic_payload(const UltrasonicData& d, char* buf, uint16_t buf_len) {
    snprintf(buf, buf_len, "%.2f", d.distance_cm);
}
