#include "zf_common_headfile.h"
#include "App_IMU660RA.h"
#include "Driver_Uart.h"
#include <math.h>
#include <stdio.h>

// ==================== App_IMU660RA Bridge 参数 ====================
#define APP_IMU660RA_DEG2RAD   0.017453292519943295f
#define APP_IMU660RA_RAD2DEG   57.29577951308232f
#define APP_IMU660RA_GRAVITY   9.80665f

// ==================== App_IMU660RA Upper 参数 ====================
#define APP_IMU660RA_UPDATE_DT_S                  0.01f

#define APP_IMU660RA_CALIB_SAMPLE_TARGET          1000U
#define APP_IMU660RA_CALIB_GYRO_DIFF_MAX_RAD_S    0.025f
#define APP_IMU660RA_CALIB_GNORM_DIFF_MAX_MPS2    0.30f
#define APP_IMU660RA_CALIB_GNORM_TARGET_MPS2      9.80665f
#define APP_IMU660RA_CALIB_GNORM_ERR_MAX_MPS2     0.20f
#define APP_IMU660RA_CALIB_OFFSET_MAX_RAD_S       0.02f

#define APP_IMU660RA_WZ_SIGN                      (-1.0f)
#define APP_IMU660RA_GYRO_DEADZONE_RAD_S          0.00070f

// ==================== App_IMU660RA Bridge 数据 ====================
App_IMU660RA_Data_t g_app_imu660ra;

static float s_calib_gyro_sum[3];
static float s_calib_gyro_max[3];
static float s_calib_gyro_min[3];

static float s_calib_gnorm_sum;
static float s_calib_gnorm_max;
static float s_calib_gnorm_min;

static float s_last_wz_rad_s;
static uint8 s_yaw_integrator_ready;

// ==================== App_IMU660RA Bridge 内部工具函数 ====================
static void App_IMU660RA_ClearInt16Vector(int16 value[3])
{
    value[0] = 0;
    value[1] = 0;
    value[2] = 0;
}

static void App_IMU660RA_ClearFloatVector(float value[3])
{
    value[0] = 0.0f;
    value[1] = 0.0f;
    value[2] = 0.0f;
}

static float App_IMU660RA_GyroRawToRadS(int16 raw)
{
    // raw/LSB -> deg/s -> rad/s
    return imu660ra_gyro_transition(raw) * APP_IMU660RA_DEG2RAD;
}

static float App_IMU660RA_AccelRawToMps2(int16 raw)
{
    // raw/LSB -> g -> m/s^2
    return imu660ra_acc_transition(raw) * APP_IMU660RA_GRAVITY;
}

static void App_IMU660RA_UpdateRawCache(void)
{
    // Gyro unit: raw/LSB.
    g_app_imu660ra.RawGyro[0] = imu660ra_gyro_x;
    g_app_imu660ra.RawGyro[1] = imu660ra_gyro_y;
    g_app_imu660ra.RawGyro[2] = imu660ra_gyro_z;

    // Accel unit: raw/LSB.
    g_app_imu660ra.RawAccel[0] = imu660ra_acc_x;
    g_app_imu660ra.RawAccel[1] = imu660ra_acc_y;
    g_app_imu660ra.RawAccel[2] = imu660ra_acc_z;
}

static void App_IMU660RA_UpdatePhysicalValues(void)
{
    // Gyro unit: rad/s.
    g_app_imu660ra.Gyro[0] = App_IMU660RA_GyroRawToRadS(g_app_imu660ra.RawGyro[0]);
    g_app_imu660ra.Gyro[1] = App_IMU660RA_GyroRawToRadS(g_app_imu660ra.RawGyro[1]);
    g_app_imu660ra.Gyro[2] = App_IMU660RA_GyroRawToRadS(g_app_imu660ra.RawGyro[2]);

    // Accel unit: m/s^2.
    g_app_imu660ra.Accel[0] = App_IMU660RA_AccelRawToMps2(g_app_imu660ra.RawAccel[0]);
    g_app_imu660ra.Accel[1] = App_IMU660RA_AccelRawToMps2(g_app_imu660ra.RawAccel[1]);
    g_app_imu660ra.Accel[2] = App_IMU660RA_AccelRawToMps2(g_app_imu660ra.RawAccel[2]);

    // Acceleration norm unit: m/s^2.
    g_app_imu660ra.gNorm = sqrtf(g_app_imu660ra.Accel[0] * g_app_imu660ra.Accel[0]
                               + g_app_imu660ra.Accel[1] * g_app_imu660ra.Accel[1]
                               + g_app_imu660ra.Accel[2] * g_app_imu660ra.Accel[2]);

    // Temperature unit: deg C.
    g_app_imu660ra.Temperature = imu660ra_temperature;
}

static float App_IMU660RA_AbsFloat(float value)
{
    return (value >= 0.0f) ? value : -value;
}

static void App_IMU660RA_CalibResetWindow(void)
{
    App_IMU660RA_ClearFloatVector(s_calib_gyro_sum);
    App_IMU660RA_ClearFloatVector(s_calib_gyro_max);
    App_IMU660RA_ClearFloatVector(s_calib_gyro_min);

    s_calib_gnorm_sum = 0.0f;
    s_calib_gnorm_max = 0.0f;
    s_calib_gnorm_min = 0.0f;

    g_app_imu660ra.calib_sample_count = 0;
}

static void App_IMU660RA_CalibPushSample(void)
{
    uint8 first_sample = (g_app_imu660ra.calib_sample_count == 0) ? 1U : 0U;

    for (int i = 0; i < 3; i++)
    {
        float gyro = g_app_imu660ra.Gyro[i]; // rad/s

        s_calib_gyro_sum[i] += gyro;

        if (first_sample)
        {
            s_calib_gyro_max[i] = gyro;
            s_calib_gyro_min[i] = gyro;
        }
        else
        {
            if (gyro > s_calib_gyro_max[i]) s_calib_gyro_max[i] = gyro;
            if (gyro < s_calib_gyro_min[i]) s_calib_gyro_min[i] = gyro;
        }
    }

    s_calib_gnorm_sum += g_app_imu660ra.gNorm; // m/s^2
    if (first_sample)
    {
        s_calib_gnorm_max = g_app_imu660ra.gNorm;
        s_calib_gnorm_min = g_app_imu660ra.gNorm;
    }
    else
    {
        if (g_app_imu660ra.gNorm > s_calib_gnorm_max) s_calib_gnorm_max = g_app_imu660ra.gNorm;
        if (g_app_imu660ra.gNorm < s_calib_gnorm_min) s_calib_gnorm_min = g_app_imu660ra.gNorm;
    }

    if (g_app_imu660ra.calib_sample_count < 0xFFFFU)
    {
        g_app_imu660ra.calib_sample_count++;
    }
}

static uint8 App_IMU660RA_CalibEvaluateWindow(void)
{
    uint16 sample_count = g_app_imu660ra.calib_sample_count;
    float gyro_mean[3];
    float gyro_diff[3];
    uint8 stable = 1U;
    uint8 fail_gyro_diff = 0U;
    uint8 fail_gyro_mean = 0U;
    uint8 fail_gnorm_diff = 0U;
    uint8 fail_gnorm_err = 0U;

    if (sample_count == 0)
    {
        App_IMU660RA_CalibResetWindow();
        return 0U;
    }

    for (int i = 0; i < 3; i++)
    {
        gyro_mean[i] = s_calib_gyro_sum[i] / (float)sample_count; // rad/s
        gyro_diff[i] = s_calib_gyro_max[i] - s_calib_gyro_min[i]; // rad/s

        if (gyro_diff[i] >= APP_IMU660RA_CALIB_GYRO_DIFF_MAX_RAD_S)
        {
            stable = 0U;
            fail_gyro_diff = 1U;
        }
        if (App_IMU660RA_AbsFloat(gyro_mean[i]) >= APP_IMU660RA_CALIB_OFFSET_MAX_RAD_S)
        {
            stable = 0U;
            fail_gyro_mean = 1U;
        }
    }

    float gnorm_mean = s_calib_gnorm_sum / (float)sample_count; // m/s^2
    float gnorm_diff = s_calib_gnorm_max - s_calib_gnorm_min;   // m/s^2
    float gnorm_err = App_IMU660RA_AbsFloat(gnorm_mean - APP_IMU660RA_CALIB_GNORM_TARGET_MPS2);

    if (gnorm_diff >= APP_IMU660RA_CALIB_GNORM_DIFF_MAX_MPS2)
    {
        stable = 0U;
        fail_gnorm_diff = 1U;
    }

    if (gnorm_err >= APP_IMU660RA_CALIB_GNORM_ERR_MAX_MPS2)
    {
        stable = 0U;
        fail_gnorm_err = 1U;
    }

    if (stable)
    {
        g_app_imu660ra.GyroOffset[0] = gyro_mean[0]; // rad/s
        g_app_imu660ra.GyroOffset[1] = gyro_mean[1]; // rad/s
        g_app_imu660ra.GyroOffset[2] = gyro_mean[2]; // rad/s
        g_app_imu660ra.gNorm = gnorm_mean;           // m/s^2

        if (gnorm_mean > 0.001f)
        {
            g_app_imu660ra.AccelScale = APP_IMU660RA_GRAVITY / gnorm_mean;
        }
        else
        {
            g_app_imu660ra.AccelScale = 1.0f;
        }

        g_app_imu660ra.TempWhenCali = g_app_imu660ra.Temperature; // deg C
        g_app_imu660ra.calibrated = 1U;
        {
            char buf[160];

            sprintf(buf,
                    "[IMU660RA CAL OK] offset=(%.6f,%.6f,%.6f) rad/s gnorm=%.3f temp=%.2f\r\n",
                    g_app_imu660ra.GyroOffset[0],
                    g_app_imu660ra.GyroOffset[1],
                    g_app_imu660ra.GyroOffset[2],
                    g_app_imu660ra.gNorm,
                    g_app_imu660ra.TempWhenCali);
            WirelessUart_WriteString(buf);
        }
        g_app_imu660ra.calibrating = 0U;
        g_app_imu660ra.yaw_deg = 0.0f;
        g_app_imu660ra.yaw_total_deg = 0.0f;
        s_last_wz_rad_s = 0.0f;
        s_yaw_integrator_ready = 0U;
        return 1U;
    }

    {
        char buf[256];

        sprintf(buf,
                "[IMU CAL FAIL] retry=%u gd=(%.6f,%.6f,%.6f) gm=(%.6f,%.6f,%.6f) gmean=%.6f gdiff=%.6f gerr=%.6f flag gd=%u gm=%u gdiff=%u gerr=%u\r\n",
                (unsigned int)g_app_imu660ra.calib_retry_count,
                gyro_diff[0], gyro_diff[1], gyro_diff[2],
                gyro_mean[0], gyro_mean[1], gyro_mean[2],
                gnorm_mean,
                gnorm_diff,
                gnorm_err,
                (unsigned int)fail_gyro_diff,
                (unsigned int)fail_gyro_mean,
                (unsigned int)fail_gnorm_diff,
                (unsigned int)fail_gnorm_err);

        WirelessUart_WriteString(buf);
    }

    if (g_app_imu660ra.calib_retry_count < 0xFFFFU)
    {
        g_app_imu660ra.calib_retry_count++;
    }
    App_IMU660RA_CalibResetWindow();
    return 0U;
}

static float App_IMU660RA_ApplyDeadzoneRadS(float wz_rad_s)
{
    if (App_IMU660RA_AbsFloat(wz_rad_s) < APP_IMU660RA_GYRO_DEADZONE_RAD_S)
    {
        return 0.0f;
    }
    return wz_rad_s;
}

static float App_IMU660RA_WrapYaw360(float yaw_deg)
{
    while (yaw_deg >= 360.0f) yaw_deg -= 360.0f;
    while (yaw_deg < 0.0f) yaw_deg += 360.0f;
    return yaw_deg;
}

static void App_IMU660RA_UpdateCorrectedGyro(void)
{
    for (int i = 0; i < 3; i++)
    {
        // rad/s
        g_app_imu660ra.CorrectedGyro[i] = g_app_imu660ra.Gyro[i] - g_app_imu660ra.GyroOffset[i];
    }

    g_app_imu660ra.wz_rad_s = APP_IMU660RA_WZ_SIGN * g_app_imu660ra.CorrectedGyro[2]; // rad/s
    g_app_imu660ra.wz_rad_s = App_IMU660RA_ApplyDeadzoneRadS(g_app_imu660ra.wz_rad_s);
    g_app_imu660ra.wz_deg_s = g_app_imu660ra.wz_rad_s * APP_IMU660RA_RAD2DEG; // deg/s
}

static void App_IMU660RA_UpdateYaw(void)
{
    if (!s_yaw_integrator_ready)
    {
        s_last_wz_rad_s = g_app_imu660ra.wz_rad_s;
        s_yaw_integrator_ready = 1U;
        return;
    }

    float wz_avg_rad_s = 0.5f * (g_app_imu660ra.wz_rad_s + s_last_wz_rad_s);
    float delta_yaw_deg = wz_avg_rad_s * APP_IMU660RA_UPDATE_DT_S * APP_IMU660RA_RAD2DEG;

    g_app_imu660ra.yaw_total_deg += delta_yaw_deg;
    g_app_imu660ra.yaw_deg = App_IMU660RA_WrapYaw360(g_app_imu660ra.yaw_deg + delta_yaw_deg);

    s_last_wz_rad_s = g_app_imu660ra.wz_rad_s;
}

// ==================== App_IMU660RA Bridge 对外接口 ====================
uint8 App_IMU660RA_Init(void)
{
    uint8 ret = imu660ra_init();
    App_IMU660RA_ResetBridgeData();
    g_app_imu660ra.initialized = (ret == 0);
    g_app_imu660ra.calibrated = 0U;
    g_app_imu660ra.calibrating = 1U;
    g_app_imu660ra.calib_sample_count = 0U;
    g_app_imu660ra.calib_retry_count = 0U;
    App_IMU660RA_ClearFloatVector(g_app_imu660ra.CorrectedGyro);
    g_app_imu660ra.wz_rad_s = 0.0f;       // rad/s
    g_app_imu660ra.wz_deg_s = 0.0f;       // deg/s
    g_app_imu660ra.yaw_deg = 0.0f;        // deg
    g_app_imu660ra.yaw_total_deg = 0.0f;  // deg
    s_last_wz_rad_s = 0.0f;
    s_yaw_integrator_ready = 0U;
    App_IMU660RA_CalibResetWindow();
    {
        char buf[64];

        if (ret == 0U)
        {
            sprintf(buf, "[IMU660RA INIT OK] bmi bridge initialized\r\n");
        }
        else
        {
            sprintf(buf, "[IMU660RA INIT FAIL] ret=%u\r\n", (unsigned int)ret);
        }
        WirelessUart_WriteString(buf);
    }
    return ret;
}

void App_IMU660RA_ResetBridgeData(void)
{
    App_IMU660RA_ClearInt16Vector(g_app_imu660ra.RawGyro);
    App_IMU660RA_ClearInt16Vector(g_app_imu660ra.RawAccel);
    App_IMU660RA_ClearFloatVector(g_app_imu660ra.Gyro);
    App_IMU660RA_ClearFloatVector(g_app_imu660ra.Accel);
    App_IMU660RA_ClearFloatVector(g_app_imu660ra.CorrectedGyro);
    App_IMU660RA_ClearFloatVector(g_app_imu660ra.GyroOffset);

    g_app_imu660ra.Temperature = 0.0f;  // deg C
    g_app_imu660ra.gNorm = 0.0f;        // m/s^2
    g_app_imu660ra.TempWhenCali = 0.0f; // deg C
    g_app_imu660ra.AccelScale = 1.0f;   // scale factor
    g_app_imu660ra.wz_rad_s = 0.0f;     // rad/s
    g_app_imu660ra.wz_deg_s = 0.0f;     // deg/s
    g_app_imu660ra.yaw_deg = 0.0f;      // deg
    g_app_imu660ra.yaw_total_deg = 0.0f;// deg
    g_app_imu660ra.calibrated = 0U;
    g_app_imu660ra.calibrating = 1U;
    g_app_imu660ra.calib_sample_count = 0U;
    g_app_imu660ra.calib_retry_count = 0U;
    g_app_imu660ra.data_ready = 0;
    s_last_wz_rad_s = 0.0f;
    s_yaw_integrator_ready = 0U;
}

void App_IMU660RA_BridgeRead(void)
{
    imu660ra_get_acc();
    imu660ra_get_gyro();
    imu660ra_get_temp();

    App_IMU660RA_UpdateRawCache();
    App_IMU660RA_UpdatePhysicalValues();

    g_app_imu660ra.data_ready = 1;
}

void App_IMU660RA_Update(void)
{
    if (!g_app_imu660ra.initialized)
    {
        return;
    }

    App_IMU660RA_BridgeRead();

    if (!g_app_imu660ra.calibrated)
    {
        g_app_imu660ra.calibrating = 1U;

        App_IMU660RA_CalibPushSample();

        if (g_app_imu660ra.calib_sample_count >= APP_IMU660RA_CALIB_SAMPLE_TARGET)
        {
            App_IMU660RA_CalibEvaluateWindow();
        }

        App_IMU660RA_ClearFloatVector(g_app_imu660ra.CorrectedGyro);
        g_app_imu660ra.wz_rad_s = 0.0f; // rad/s
        g_app_imu660ra.wz_deg_s = 0.0f; // deg/s
        s_last_wz_rad_s = 0.0f;
        s_yaw_integrator_ready = 0U;
        return;
    }

    App_IMU660RA_UpdateCorrectedGyro();
    App_IMU660RA_UpdateYaw();
}

const App_IMU660RA_Data_t *App_IMU660RA_GetData(void)
{
    return &g_app_imu660ra;
}

uint8 App_IMU660RA_IsCalibrated(void)
{
    return g_app_imu660ra.calibrated;
}

float App_IMU660RA_GetWzRadS(void)
{
    return g_app_imu660ra.wz_rad_s;
}

float App_IMU660RA_GetWzDegS(void)
{
    return g_app_imu660ra.wz_deg_s;
}

float App_IMU660RA_GetYawDeg(void)
{
    return g_app_imu660ra.yaw_deg;
}

float App_IMU660RA_GetYawTotalDeg(void)
{
    return g_app_imu660ra.yaw_total_deg;
}

void App_IMU660RA_ResetYaw(float yaw_deg)
{
    float wrapped_yaw = App_IMU660RA_WrapYaw360(yaw_deg);

    g_app_imu660ra.yaw_deg = wrapped_yaw;       // deg
    g_app_imu660ra.yaw_total_deg = wrapped_yaw; // deg
    s_last_wz_rad_s = g_app_imu660ra.wz_rad_s;
    s_yaw_integrator_ready = 0U;
}

void App_IMU660RA_RestartCalibration(void)
{
    App_IMU660RA_ClearFloatVector(g_app_imu660ra.GyroOffset);
    App_IMU660RA_ClearFloatVector(g_app_imu660ra.CorrectedGyro);

    g_app_imu660ra.calibrated = 0U;
    g_app_imu660ra.calibrating = 1U;
    g_app_imu660ra.calib_retry_count = 0U;
    g_app_imu660ra.TempWhenCali = 0.0f; // deg C
    g_app_imu660ra.AccelScale = 1.0f;
    g_app_imu660ra.wz_rad_s = 0.0f; // rad/s
    g_app_imu660ra.wz_deg_s = 0.0f; // deg/s
    g_app_imu660ra.yaw_deg = 0.0f;  // deg
    g_app_imu660ra.yaw_total_deg = 0.0f;
    s_last_wz_rad_s = 0.0f;
    s_yaw_integrator_ready = 0U;

    App_IMU660RA_CalibResetWindow();
}

// ==================== 后续校准/积分预留区 ====================
// Future work:
// 1. Visual yaw fusion.
// 2. Dynamic zero-offset update.
// 3. Temperature-related offset compensation in deg C.
// 4. Higher-level angular-rate loop integration.
