#ifndef SENSORS_H
#define SENSORS_H

#include <Arduino.h>

// ─── Sensor data structs ──────────────────────────────────────────────────────
// One struct per sensor type.  When a real sensor is wired up, replace the
// stub read function body in sensors.cpp — the struct and signature stay the same.

struct ImuData {
    float ax, ay, az;   // Accelerometer (m/s²)
    float gx, gy, gz;   // Gyroscope (rad/s)
    float qw, qx, qy, qz; // Orientation quaternion (BNO055 fusion)
};

struct EncoderData {
    int32_t left;       // Cumulative tick count, left wheel
    int32_t right;      // Cumulative tick count, right wheel
};

struct UltrasonicData {
    float distance_cm;  // Measured distance in centimetres
};

// ─── Initialisation ───────────────────────────────────────────────────────────
// Call these in setup() for each sensor you plan to use.

void imu_init();
void encoder_init();
void ultrasonic_init();

// ─── Read functions ───────────────────────────────────────────────────────────
// Return a freshly-read (or stub) sample.

ImuData       imu_read();
EncoderData   encoder_read();
UltrasonicData ultrasonic_read();

// ─── Payload formatters ───────────────────────────────────────────────────────
// Convert a sensor struct into the comma-separated data string that goes after
// the SENSOR_ID field in a DAT message.
//
// Example IMU output: "-0.01,9.80,0.02,0.001,-0.002,0.000"

void format_imu_payload(const ImuData& d, char* buf, uint16_t buf_len);
void format_encoder_payload(const EncoderData& d, char* buf, uint16_t buf_len);
void format_ultrasonic_payload(const UltrasonicData& d, char* buf, uint16_t buf_len);

#endif // SENSORS_H
