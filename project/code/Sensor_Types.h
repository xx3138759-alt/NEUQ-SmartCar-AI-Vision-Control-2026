/*
 * Boundary:
 * This file only defines cross-layer sensor data structures.
 * It is not wired into the existing data flow at this stage.
 * Future layering for encoder raw samples, wheel speeds, IMU raw samples,
 * and yaw estimates may use these types.
 * This file owns no hardware reads, filtering, integration, PID,
 * navigation, or state machine logic.
 */
#ifndef SENSOR_TYPES_H
#define SENSOR_TYPES_H

#include <stdint.h>

typedef struct {
    int32_t delta_lf;
    int32_t delta_rf;
    int32_t delta_lb;
    int32_t delta_rb;
    uint32_t dt_ms;
} Encoder_RawSample_t;

typedef struct {
    int64_t acc_lf;
    int64_t acc_rf;
    int64_t acc_lb;
    int64_t acc_rb;
    uint32_t sample_count;
    uint32_t total_ticks;
    uint32_t total_time_ms;
    uint8_t enabled;
} Encoder_AccSample_t;

typedef struct {
    float lf_cm_s;
    float rf_cm_s;
    float lb_cm_s;
    float rb_cm_s;
} Wheel_Speed_t;

typedef struct {
    int16_t gyro_x_raw;
    int16_t gyro_y_raw;
    int16_t gyro_z_raw;
    int16_t acc_x_raw;
    int16_t acc_y_raw;
    int16_t acc_z_raw;
    float temperature;
    uint32_t timestamp_ms;
} IMU_RawSample_t;

typedef struct {
    float yaw_deg;
    float yaw_rad;
    float wz_deg_s;
    float wz_rad_s;
} Yaw_Estimate_t;

#endif
