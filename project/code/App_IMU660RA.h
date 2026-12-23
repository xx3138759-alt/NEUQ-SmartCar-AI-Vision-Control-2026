#ifndef _APP_IMU660RA_H_
#define _APP_IMU660RA_H_

#include "zf_common_headfile.h"

typedef struct
{
    // Raw data cache, unit: raw/LSB, debug only.
    int16 RawGyro[3];
    int16 RawAccel[3];

    // Converted physical values.
    float Gyro[3];         // rad/s
    float Accel[3];        // m/s^2
    float CorrectedGyro[3]; // rad/s, zero-offset corrected

    // Temperature and acceleration norm.
    float Temperature;     // deg C
    float gNorm;           // m/s^2

    // Reserved for future zero-offset calibration.
    float GyroOffset[3];   // rad/s
    float TempWhenCali;    // deg C
    float AccelScale;      // scale factor
    float wz_rad_s;        // rad/s, corrected Z-axis angular velocity
    float wz_deg_s;        // deg/s, corrected Z-axis angular velocity
    float yaw_deg;         // deg, wrapped to 0~360
    float yaw_total_deg;   // deg, continuous yaw

    // Status flags.
    uint8 initialized;
    uint8 data_ready;
    uint8 calibrated;
    uint8 calibrating;
    uint16 calib_sample_count;
    uint16 calib_retry_count;

} App_IMU660RA_Data_t;

extern App_IMU660RA_Data_t g_app_imu660ra;

uint8 App_IMU660RA_Init(void);
void App_IMU660RA_BridgeRead(void);
void App_IMU660RA_Update(void);
const App_IMU660RA_Data_t *App_IMU660RA_GetData(void);
void App_IMU660RA_ResetBridgeData(void);
uint8 App_IMU660RA_IsCalibrated(void);
float App_IMU660RA_GetWzRadS(void);
float App_IMU660RA_GetWzDegS(void);
float App_IMU660RA_GetYawDeg(void);
float App_IMU660RA_GetYawTotalDeg(void);
void App_IMU660RA_ResetYaw(float yaw_deg);
void App_IMU660RA_RestartCalibration(void);

#endif
