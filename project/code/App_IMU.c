/*
 * Boundary:
 * App_IMU_GetYawTotal currently returns raw yaw from test_yaw_raw. The visual
 * fused yaw is not the main closed-loop input today. Any future change to the
 * yaw source must explicitly state the affected control, odometry, and posture
 * paths.
 */

#include "zf_common_headfile.h"
#include "App_IMU.h"
#include "App_IMU660RA.h"
#include "Driver_Uart.h"
#include "Fine_Adjust.h"
#include "Vision_Calib.h"
#include "mecanum_config.h"
#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

// App_IMU.c - IMU 航向角积分、视觉角度融合与零漂调试
// 本次回退说明（方案 A）：
// 1) 停用“上电 10s 线性拟合角度”作为航向闭环输入。
// 2) 停用线性模型 ACTIVE/HOLD 对闭环角的影响。
// 3) 航向闭环重新使用 test_yaw_raw，也就是原始角速度积分角。
// 4) 保留 0.01deg/s 原始角速度积分死区，因为它只是积分前的小零飘抑制，不是线性拟合补偿。
// 5) ZUPT 动态零偏修正仍然禁用，不参与闭环主角度。
//
// 2026-06-07 串口拦截层调整：
// - START / IMU 仍在本文件处理；
// - VCAL / CAL / H0205 / HOME0205 转交给 Vision_Calib_Tune_HandleCommand()；
// - H0205 保留为旧命令兼容入口，实际参数已迁移为“返航默认校准点”。

// ==================== 开机静态零偏校准参数 ====================
#define IMU_CALIB_MIN_SAMPLES  200   // 最少 2 秒，按 10ms 周期计算
#define IMU_CALIB_MAX_SAMPLES  500   // 最多 5 秒
#define IMU_CALIB_VAR_THRESH   2.0f  // 方差收敛阈值（LSB^2）

// ==================== 航向角积分参数 ====================
#define IMU_UPDATE_DT_S                  0.01f
#define IMU_GYRO_DEADZONE_DEG_S          0.01f

// 【调试参数】默认零漂补偿值：当前不参与闭环主角度，只供 DBG COMP_YAW 对照线使用。
#define IMU_YAW_DRIFT_DEFAULT_DEG_S      0.03053f

// ==================== 全局实例与内部状态 ====================
IMU_Data_t g_imu_data;

// START 发车门控：IMU 校准完成后立即 calibrated 并持续积分；
// START 只记录自动模式释放请求，不再控制 IMU calibrated 本身。
static volatile uint8_t s_imu_calib_ready = 0;
static volatile uint8_t s_start_requested = 0;

// 梯形积分上一拍角速度缓存
static float s_wz_raw_prev  = 0.0f;
static float s_wz_zupt_prev = 0.0f;
static float s_wz_comp_prev = 0.0f;

// 静止状态缓存（当前 ZUPT 禁用，保持为 0，仅保留接口兼容）
static volatile uint8_t s_is_stationary = 0;

// 【运行时可调】线性零漂补偿，单位 deg/s。当前只作为调试波形对照参数。
static volatile float s_yaw_drift_comp_deg_s = IMU_YAW_DRIFT_DEFAULT_DEG_S;

extern volatile uint32_t g_sys_ms;

static void App_IMU_ResetIntegralHistory(void)
{
    s_wz_raw_prev  = 0.0f;
    s_wz_zupt_prev = 0.0f;
    s_wz_comp_prev = 0.0f;
}

static float App_IMU_WrapYaw360(float angle_deg)
{
    while (angle_deg >= 360.0f) angle_deg -= 360.0f;
    while (angle_deg < 0.0f)    angle_deg += 360.0f;
    return angle_deg;
}

static float App_IMU_ApplyGyroDeadzone(float wz_deg_s)
{
    // 陀螺仪扣除 initial_bias_gz 后，如果只剩极小角速度，优先认为是微小零飘/噪声，直接不积分。
    if (fabsf(wz_deg_s) < IMU_GYRO_DEADZONE_DEG_S) {
        return 0.0f;
    }
    return wz_deg_s;
}

void App_IMU_SetYawDriftCompDegS(float drift_deg_s)
{
    if (isnan(drift_deg_s) || isinf(drift_deg_s)) return;

    // 防止误输 3、30 这种离谱值导致调试曲线直接炸掉。
    if (drift_deg_s > 1.0f)  drift_deg_s = 1.0f;
    if (drift_deg_s < -1.0f) drift_deg_s = -1.0f;

    __disable_irq();
    s_yaw_drift_comp_deg_s = drift_deg_s;
    __enable_irq();
}

float App_IMU_GetYawDriftCompDegS(void)
{
    float v;
    __disable_irq();
    v = s_yaw_drift_comp_deg_s;
    __enable_irq();
    return v;
}

void App_IMU_Init(void)
{
    // 底层 BMI/IMU 由 SysInit() 中先调用的 App_IMU660RA_Init() 统一初始化。
    // 此处只初始化 App_IMU.c 自己维护的数据结构，避免重复初始化底层器件。
    g_imu_data.calibrated = 0;
    g_imu_data.calib_progress = 0;

    g_imu_data.bias_gx = 0.0f;
    g_imu_data.bias_gy = 0.0f;
    g_imu_data.bias_gz = 0.0f;
    g_imu_data.initial_bias_gz = 0.0f;

    g_imu_data.wz_deg_s = 0.0f;
    g_imu_data.wz_rad_s = 0.0f;

    g_imu_data.test_yaw_raw = 0.0f;
    g_imu_data.yaw_total_deg = 0.0f;
    g_imu_data.yaw_vision_fused = 0.0f;

    s_imu_calib_ready = 0;
    s_start_requested = 0;
    s_is_stationary = 0;
    s_yaw_drift_comp_deg_s = IMU_YAW_DRIFT_DEFAULT_DEG_S;
    App_IMU_ResetIntegralHistory();
}

// 核心更新函数：建议在 10ms 定时中断里调用
void App_IMU_Update(void)
{
    // 1. 获取最新原始数据
    imu660ra_get_gyro();
    imu660ra_get_temp();

    // 2. 开机静态校准：校准完成后立即进入 calibrated，让 yaw 积分不依赖 START。
    if (!g_imu_data.calibrated) {
        static float s_sum_sq = 0.0f;

        if (!s_imu_calib_ready) {
            g_imu_data.bias_gz += (float)imu660ra_gyro_z;
            s_sum_sq += (float)imu660ra_gyro_z * (float)imu660ra_gyro_z;
            g_imu_data.calib_progress++;

            uint32_t n = g_imu_data.calib_progress;
            if (n >= IMU_CALIB_MIN_SAMPLES) {
                float mean = g_imu_data.bias_gz / (float)n;
                float variance = s_sum_sq / (float)n - mean * mean;

                if (variance < IMU_CALIB_VAR_THRESH || n >= IMU_CALIB_MAX_SAMPLES) {
                    g_imu_data.bias_gx = 0.0f;
                    g_imu_data.bias_gy = 0.0f;
                    g_imu_data.bias_gz = mean;
                    g_imu_data.initial_bias_gz = mean;

                    g_imu_data.test_yaw_raw = 0.0f;
                    g_imu_data.yaw_total_deg = 0.0f;
                    g_imu_data.yaw_vision_fused = 0.0f;

                    s_sum_sq = 0.0f;
                    s_imu_calib_ready = 1;
                    g_imu_data.calibrated = 1;
                    App_IMU_ResetIntegralHistory();
                }
            }
        }

        return;
    }

    // 3. 正常运行模式
    int raw_z = imu660ra_gyro_z;
    float scale = imu660ra_transition_factor[1];

    // 扣除开机锁死 initial_bias_gz 后的原始角速度。
    float wz_raw_before_deadzone_deg = -((float)raw_z - g_imu_data.initial_bias_gz) / scale;
    float wz_raw_deg = App_IMU_ApplyGyroDeadzone(wz_raw_before_deadzone_deg);

    // ZUPT 与 DRIFT 当前均不参与闭环主角度，仅保留变量名用于回滚/对照。
    float wz_zupt_deg = wz_raw_deg;
    float wz_comp_deg = wz_raw_deg;

    g_imu_data.wz_deg_s = wz_raw_deg;
    g_imu_data.wz_rad_s = wz_raw_deg * MECANUM_DEG2RAD;

    // 原始积分角：theta_raw。当前航向闭环实际使用这个角度。
    g_imu_data.test_yaw_raw = App_IMU_WrapYaw360(
        g_imu_data.test_yaw_raw + ((wz_raw_deg + s_wz_raw_prev) / 2.0f) * IMU_UPDATE_DT_S);
    g_imu_data.yaw_total_deg = g_imu_data.test_yaw_raw;
    g_imu_data.yaw_vision_fused = g_imu_data.test_yaw_raw;

    s_wz_raw_prev  = wz_raw_deg;
    s_wz_zupt_prev = wz_zupt_deg;
    s_wz_comp_prev = wz_comp_deg;
}

// 调试输出：非阻塞，通过 WirelessUART 发送
void App_IMU_DebugPoll(void)
{
    static uint32_t last_print = 0;

    if (g_sys_ms - last_print < 100) return;
    last_print = g_sys_ms;

    char buf[128];
    if (!g_imu_data.calibrated) {
        sprintf(buf, "IMU Calibrating... %d%%\r\n",
                (int)(g_imu_data.calib_progress * 100 / IMU_CALIB_MAX_SAMPLES));
    } else {
        sprintf(buf, "IMU RAW: wz=%.3f deg/s, raw_yaw=%.2f deg, drift_dbg=%.5f deg/s\r\n",
                g_imu_data.wz_deg_s,
                App_IMU_GetYawTotal(),
                App_IMU_GetYawDriftCompDegS());
    }

    WirelessUart_WriteString(buf);
}

// 归零接口
void App_IMU_ResetYaw(void)
{
    __disable_irq();
    g_imu_data.test_yaw_raw = 0.0f;
    g_imu_data.yaw_total_deg = 0.0f;
    g_imu_data.yaw_vision_fused = 0.0f;
    App_IMU_ResetIntegralHistory();
    App_IMU660RA_ResetYaw(0.0f);
    __enable_irq();
}

// 读取接口：航向闭环实际使用这个角度。
float App_IMU_GetYawTotal(void)
{
    float yaw;
    __disable_irq();
    yaw = g_imu_data.test_yaw_raw;
    __enable_irq();
    return yaw;
}

uint8_t App_IMU_IsStartRequested(void)
{
    uint8_t requested;
    __disable_irq();
    requested = s_start_requested;
    __enable_irq();
    return requested;
}

// 强制设置航向角接口（用于视觉定点吸附校准）
void App_IMU_ResetYawTo(float angle)
{
    angle = App_IMU_WrapYaw360(angle);

    __disable_irq();
    g_imu_data.test_yaw_raw = angle;
    g_imu_data.yaw_total_deg = angle;
    g_imu_data.yaw_vision_fused = angle;
    App_IMU_ResetIntegralHistory();
    App_IMU660RA_ResetYaw(angle);
    __enable_irq();
}

// ===================================================================
// UART8 IMU/START/FA/VCAL/H0205 拦截层
// ===================================================================
#define IMU_TUNE_LINE_BUF_MAX  128

static char s_imu_tune_line[IMU_TUNE_LINE_BUF_MAX];
static uint16_t s_imu_tune_len = 0;

static char *imu_ltrim_ascii(char *s)
{
    while (*s == ' ' || *s == '\t') s++;
    return s;
}

static void imu_rtrim_ascii_inplace(char *s)
{
    size_t n = strlen(s);
    while (n > 0) {
        char c = s[n - 1];
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
            s[n - 1] = '\0';
            n--;
        } else {
            break;
        }
    }
}

static void imu_upper_ascii_inplace(char *s)
{
    for (; *s; s++) {
        if (*s >= 'a' && *s <= 'z') *s = (char)(*s - ('a' - 'A'));
    }
}

static void imu_forward_line_to_old_protocol(const char *line_with_newline, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        WirelessUart_RxPushByte((uint8_t)line_with_newline[i]);
    }
}

static void imu_handle_start_command(void)
{
    __disable_irq();
    s_start_requested = 1;
    __enable_irq();

    if (s_imu_calib_ready) {
        WirelessUart_WriteString("OK START BOOT_RELEASED\r\n");
    } else {
        WirelessUart_WriteString("OK START LATCHED_WAIT_IMU\r\n");
    }
}

static uint8_t imu_handle_line_if_match(char *line)
{
    char work[IMU_TUNE_LINE_BUF_MAX];
    char *p;
    char *obj;
    char *args;
    char *colon;
    char out[128];

    strncpy(work, line, sizeof(work) - 1);
    work[sizeof(work) - 1] = '\0';
    imu_rtrim_ascii_inplace(work);

    p = imu_ltrim_ascii(work);
    if (*p == '\0') return 0;

    obj = p;
    while (*p && *p != ' ' && *p != '\t') p++;

    if (*p == '\0') {
        char empty_args[1] = "";
        imu_upper_ascii_inplace(obj);
        if (0 == strcmp(obj, "START")) {
            imu_handle_start_command();
            return 1;
        }
        if (Vision_Calib_Tune_HandleCommand(obj, empty_args)) {
            return 1;
        }
        return 0;
    }

    *p = '\0';
    args = imu_ltrim_ascii(p + 1);
    imu_upper_ascii_inplace(obj);

    if (0 == strcmp(obj, "START")) {
        imu_handle_start_command();
        return 1;
    }

    if (0 == strcmp(obj, "FA")) {
        char fa_args[16];
        char *fa_p;

        strncpy(fa_args, args, sizeof(fa_args) - 1);
        fa_args[sizeof(fa_args) - 1] = '\0';
        imu_rtrim_ascii_inplace(fa_args);
        fa_p = imu_ltrim_ascii(fa_args);
        imu_upper_ascii_inplace(fa_p);

        if (0 == strcmp(fa_p, "VIS") ||
            0 == strcmp(fa_p, "VISION") ||
            0 == strcmp(fa_p, "CHECK") ||
            0 == strcmp(fa_p, "FINE")) {
            return FineAdjust_PrintVisionCheck();
        }
    }

    if (Vision_Calib_Tune_HandleCommand(obj, args)) {
        return 1;
    }

    if (0 != strcmp(obj, "IMU")) return 0;

    // IMU GET：读取当前调试补偿参数与闭环角度
    if (0 == strncmp(args, "GET", 3)) {
        sprintf(out, "OK IMU RAW=%.2f YAW=%.2f DRIFT_DBG=%.5f READY=%u START=%u\r\n",
                g_imu_data.test_yaw_raw,
                App_IMU_GetYawTotal(),
                App_IMU_GetYawDriftCompDegS(),
                (unsigned int)s_imu_calib_ready,
                (unsigned int)s_start_requested);
        WirelessUart_WriteString(out);
        return 1;
    }

    // IMU OFF：关闭调试补偿，等价于 DRIFT:0。当前不影响闭环主角度。
    if (0 == strncmp(args, "OFF", 3)) {
        App_IMU_SetYawDriftCompDegS(0.0f);
        WirelessUart_WriteString("OK IMU DRIFT_DBG=0.00000 deg/s\r\n");
        return 1;
    }

    // 支持 IMU DRIFT:0.03053，也支持 IMU DRIFT 0.03053
    colon = strchr(args, ':');
    if (colon != NULL) {
        *colon = '\0';
        imu_rtrim_ascii_inplace(args);
        imu_upper_ascii_inplace(args);
        if (0 == strcmp(args, "DRIFT")) {
            char *val_str = imu_ltrim_ascii(colon + 1);
            char *end = NULL;
            float v = strtof(val_str, &end);
            if (end == val_str || isnan(v) || isinf(v)) {
                WirelessUart_WriteString("ERR IMU BAD_VALUE\r\n");
                return 1;
            }
            App_IMU_SetYawDriftCompDegS(v);
            sprintf(out, "OK IMU DRIFT_DBG=%.5f deg/s\r\n", App_IMU_GetYawDriftCompDegS());
            WirelessUart_WriteString(out);
            return 1;
        }
    } else {
        char *space = args;
        while (*space && *space != ' ' && *space != '\t') space++;
        if (*space != '\0') {
            *space = '\0';
            char *val_str = imu_ltrim_ascii(space + 1);
            imu_upper_ascii_inplace(args);
            if (0 == strcmp(args, "DRIFT")) {
                char *end = NULL;
                float v = strtof(val_str, &end);
                if (end == val_str || isnan(v) || isinf(v)) {
                    WirelessUart_WriteString("ERR IMU BAD_VALUE\r\n");
                    return 1;
                }
                App_IMU_SetYawDriftCompDegS(v);
                sprintf(out, "OK IMU DRIFT_DBG=%.5f deg/s\r\n", App_IMU_GetYawDriftCompDegS());
                WirelessUart_WriteString(out);
                return 1;
            }
        }
    }

    WirelessUart_WriteString("ERR IMU BAD_PARAM\r\n");
    return 1;
}

void App_IMU_DriftTune_RxPushByte(uint8_t ch)
{
    // 拦截层策略：先按行缓存。若整行不是 IMU/START/FA/VCAL/H0205 命令，则原样转发给旧 WirelessTune_Poll 协议。
    if (s_imu_tune_len < (IMU_TUNE_LINE_BUF_MAX - 1)) {
        s_imu_tune_line[s_imu_tune_len++] = (char)ch;
    } else {
        // 行太长：为了不影响旧协议，直接把已缓存内容和当前字节全转发
        imu_forward_line_to_old_protocol(s_imu_tune_line, s_imu_tune_len);
        WirelessUart_RxPushByte(ch);
        s_imu_tune_len = 0;
        return;
    }

    if (ch == '\n') {
        s_imu_tune_line[s_imu_tune_len] = '\0';
        if (!imu_handle_line_if_match(s_imu_tune_line)) {
            imu_forward_line_to_old_protocol(s_imu_tune_line, s_imu_tune_len);
        }
        s_imu_tune_len = 0;
    }
}

// ===================================================================
// ZUPT（零速更新）静态修正逻辑：当前调试阶段全部禁用
// ===================================================================
#define IMU_ZUPT_ALPHA_FAST  0.05f   // 保留参数，后续恢复 ZUPT 时使用
#define IMU_ZUPT_ALPHA_SLOW  0.005f  // 保留参数，后续恢复 ZUPT 时使用

static uint32_t s_stationary_ticks = 0; // 连续静止计数器，当前禁用时始终清零

void App_IMU_ZUPT_Update(uint8_t is_stationary)
{
    (void)is_stationary;
    // 当前阶段明确禁用 ZUPT：不再根据静止状态更新 g_imu_data.bias_gz。
    s_stationary_ticks = 0;
}

uint8_t App_IMU_IsStationary(void)
{
    return s_is_stationary;
}

// ===================================================================
// 视觉-惯导角度软融合 v2
// 当前 IMU 主角度已回退为 raw_yaw，融合预测也基于 raw_yaw。
// ===================================================================
void App_IMU_FuseVisualYaw(int16_t vis_angle)
{
    if (!g_imu_data.calibrated) return;
    if (vis_angle < 0 || vis_angle >= 360) return;

    static uint8_t s_init_done = 0;
    static float   s_vis_anchor = 0.0f;
    static float   s_imu_anchor = 0.0f;

    float imu_now = App_IMU_GetYawTotal();

    if (!s_init_done) {
        s_vis_anchor = (float)vis_angle;
        s_imu_anchor = imu_now;

        __disable_irq();
        g_imu_data.yaw_vision_fused = (float)vis_angle;
        __enable_irq();

        s_init_done = 1;
        return;
    }

    float delta_imu    = imu_now - s_imu_anchor;
    float vis_expected = s_vis_anchor + delta_imu;
    float err = (float)vis_angle - vis_expected;
    while (err >  180.0f) err -= 360.0f;
    while (err < -180.0f) err += 360.0f;

    const float TRUST_RADIUS = 3.0f;

    if (fabsf(err) <= TRUST_RADIUS) {
        __disable_irq();
        g_imu_data.yaw_vision_fused = vis_expected + err;
        __enable_irq();
    } else {
        __disable_irq();
        g_imu_data.yaw_vision_fused = vis_expected;
        __enable_irq();
    }
}

/**
 * @brief  ZUPT 自动执行任务
 * 当前调试阶段禁用：不做静止判断、不更新 bias_gz，仅清空静止状态。
 */
void App_IMU_ZUPT_Task(void)
{
    s_is_stationary = 0;
    s_stationary_ticks = 0;
}
