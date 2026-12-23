/*
 * Boundary:
 * Odometry_Update currently reads info_*.current_speed, so odometry uses the
 * filtered wheel speeds owned by the control layer, not raw encoder deltas.
 * Raw-delta odometry must be handled as a separate explicit task.
 */

#include "App_Odometry.h"
#include "App_Control.h"    // 需要读取 info_lf 等电机速度，以及调用 PID 重置
#include "App_IMU.h"        // 需要读取 yaw
#include "App_IMU660RA.h"
#include "Driver_Encoder.h"
#include "mecanum.h"        // 需要使用 Mecanum_SolveForward
#include "mecanum_config.h" // 需要使用坐标系配置和补偿系数
#include <math.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

// ================== [配置区] 视觉与里程计动态互补滤波 ==================
#define FUSION_K_MOVE   0.00f   // 运动时：绝对盲跑 (权重设为0)，彻底切断视觉拉扯和抽搐！
float g_fusion_k_stop = 0.80f;  // 【修改】停车时视觉信任系数，改为全局变量供串口调试
#define FUSION_MAX_ERR  100.0f  // 异常跳变保护阈值 (cm)

// ================== 全局与静态变量 ==================
Odometry_t       g_odom;           // 对外发布的最终坐标 (融合后)
Odom_Local_t     g_odom_local;     // 【新】纯里程计积分(原 s_odom_raw 暴露)
Odom_Local_t     g_odom_raw_delta; // Debug-only raw encoder-delta odometry
static float s_fusion_offset_x = 0.0f; // 视觉/对表补偿偏移量
static float s_fusion_offset_y = 0.0f;

// ================== 1. 归零接口 ==================
void Odometry_Reset(void)
{
    __disable_irq();
    g_odom.x_cm = 0.0f;
    g_odom.y_cm = 0.0f;
    
    g_odom.yaw_rad = 0.0f;
    g_odom.vx_global = 0.0f;
    g_odom.vy_global = 0.0f;
    
    g_odom_local.x_cm = 0.0f;
    g_odom_local.y_cm = 0.0f;
    g_odom_local.yaw_rad = 0.0f;
    g_odom_local.mcu_timestamp = 0; // 【本地时间戳复位】

    s_fusion_offset_x = 0.0f;
    s_fusion_offset_y = 0.0f;
    __enable_irq();
}

// ================== 2. 里程计更新 (10ms) ==================
void Odometry_Update(void)
{
    // 1. 获取滤波后的轮速
    float v_lf = info_lf.current_speed;
    float v_rf = info_rf.current_speed;
    float v_lb = info_lb.current_speed;
    float v_rb = info_rb.current_speed;

    // 2. 运动学正解 -> 车身坐标系速度 (Body Frame)
    float body_vx, body_vy, body_wz;
    Mecanum_SolveForward(v_lf, v_rf, v_lb, v_rb, MECANUM_K_CM, &body_vx, &body_vy, &body_wz);


    // 物理滑移补偿
    float k_vx = (body_vx >= 0.0f) ? ENC_CALIB_K_FORWARD : ENC_CALIB_K_BACKWARD;
    float k_vy = (body_vy >= 0.0f) ? ENC_CALIB_K_LEFT    : ENC_CALIB_K_RIGHT;
    body_vx *= k_vx;  
    body_vy *= k_vy;
    
    

    // 3. 获取 IMU 角度 (Body Frame Yaw)
    float yaw_body_rad = App_IMU660RA_GetYawDeg() * MECANUM_DEG2RAD;

    // 4. 【坐标系变换】Body -> Map (车头指向 Map Y+)
    float yaw_map_rad = yaw_body_rad + (M_PI / 2.0f);
    float cos_a = cosf(yaw_map_rad);
    float sin_a = sinf(yaw_map_rad);

    // 投影到地图坐标系
    float vx_map = body_vx * cos_a - body_vy * sin_a;
    float vy_map = body_vx * sin_a + body_vy * cos_a;

    // 5. 积分更新 Raw Odom (主观坐标)
    float dt = 0.01f;
    g_odom_local.x_cm   += vx_map * dt;
    g_odom_local.y_cm   += vy_map * dt;
    g_odom_local.yaw_rad = yaw_body_rad;   // 同步本地航向

    // 【同步】记录当前坐标所属的 MCU 绝对时刻
    extern volatile uint32_t g_sys_ms;
    g_odom_local.mcu_timestamp = g_sys_ms; // <--- 使用新变量名

    // 6. 发布最终坐标 (Local + Offset = 客观坐标)
    g_odom.x_cm = g_odom_local.x_cm + s_fusion_offset_x;
    g_odom.y_cm = g_odom_local.y_cm + s_fusion_offset_y;
    g_odom.yaw_rad = yaw_body_rad; // 控制环依然用 Body 角度
    
    // 调试数据
    g_odom.vx_global = vx_map;
    g_odom.vy_global = vy_map;
}

// ================== Raw encoder-delta odometry bypass (debug only) ==================
void Odometry_RawDelta_Update(uint8_t ticks)
{
    Encoder_RawSample_t sample;
    float tick_scale;
    float v_lf;
    float v_rf;
    float v_lb;
    float v_rb;
    float body_vx;
    float body_vy;
    float body_wz;
    float yaw_body_rad;
    float yaw_map_rad;
    float cos_a;
    float sin_a;
    float vx_map;
    float vy_map;
    float dt;
    extern volatile uint32_t g_sys_ms;

    if (ticks == 0U) {
        return;
    }

    sample = Driver_Encoder_GetRawSample();
    tick_scale = ENCODER_TO_SPEED_K / (float)ticks;
    v_lf = (float)sample.delta_lf * tick_scale;
    v_rf = (float)sample.delta_rf * tick_scale;
    v_lb = (float)sample.delta_lb * tick_scale;
    v_rb = (float)sample.delta_rb * tick_scale;

    Mecanum_SolveForward(v_lf, v_rf, v_lb, v_rb,
                         MECANUM_K_CM, &body_vx, &body_vy, &body_wz);
    (void)body_wz;

    body_vx *= (body_vx >= 0.0f) ? ENC_CALIB_K_FORWARD : ENC_CALIB_K_BACKWARD;
    body_vy *= (body_vy >= 0.0f) ? ENC_CALIB_K_LEFT    : ENC_CALIB_K_RIGHT;

    yaw_body_rad = App_IMU660RA_GetYawDeg() * MECANUM_DEG2RAD;
    yaw_map_rad = yaw_body_rad + (M_PI / 2.0f);
    cos_a = cosf(yaw_map_rad);
    sin_a = sinf(yaw_map_rad);
    vx_map = body_vx * cos_a - body_vy * sin_a;
    vy_map = body_vx * sin_a + body_vy * cos_a;

    dt = (float)ticks * 0.01f;
    g_odom_raw_delta.x_cm += vx_map * dt;
    g_odom_raw_delta.y_cm += vy_map * dt;
    g_odom_raw_delta.yaw_rad = yaw_body_rad;
    g_odom_raw_delta.mcu_timestamp = g_sys_ms;
}

void Odometry_RawDelta_Reset(void)
{
    __disable_irq();
    g_odom_raw_delta.x_cm = 0.0f;
    g_odom_raw_delta.y_cm = 0.0f;
    g_odom_raw_delta.yaw_rad = 0.0f;
    g_odom_raw_delta.mcu_timestamp = 0U;
    __enable_irq();
}

void Odometry_RawDelta_Get(Odom_Local_t *out)
{
    if (out == NULL) {
        return;
    }

    __disable_irq();
    *out = g_odom_raw_delta;
    __enable_irq();
}

// ================== 3. 手动对表接口 ==================
void Odometry_Set_Grid(uint8_t gx, uint8_t gy)
{
    float true_x = (float)gx * GRID_SIZE_CM + GRID_OFFSET_CM;
    float true_y = (float)gy * GRID_SIZE_CM + GRID_OFFSET_CM;
    Odometry_Set_CM(true_x, true_y);
}

void Odometry_Set_CM(float x_cm, float y_cm)
{
    __disable_irq();
    // 计算 Offset
    s_fusion_offset_x = x_cm - g_odom_local.x_cm;
    s_fusion_offset_y = y_cm - g_odom_local.y_cm;
    
    // 立即刷新
    g_odom.x_cm = x_cm;
    g_odom.y_cm = y_cm;
    __enable_irq();
    
    // 通知控制层坐标已突变，防止 PID 暴冲 (保持原有逻辑解耦)
    Control_Notify_Odometry_Jump(x_cm, y_cm);
}

// ================== 4. 视觉互补滤波 ==================
void Odometry_Fusion_Update(float vis_x, float vis_y)
{
    float err_x = vis_x - g_odom.x_cm;
    float err_y = vis_y - g_odom.y_cm;

    if (fabsf(err_x) > FUSION_MAX_ERR || fabsf(err_y) > FUSION_MAX_ERR) return;

    float cur_speed = sqrtf(g_odom.vx_global * g_odom.vx_global + g_odom.vy_global * g_odom.vy_global);
    float K = (cur_speed > 2.0f) ? FUSION_K_MOVE : g_fusion_k_stop;

    if (Debug_Is_Channel_Open(DBG_CH_POS)) {
    static uint32_t s_last_fus_dbg_ms = 0;
    extern volatile uint32_t g_sys_ms;

    if ((uint32_t)(g_sys_ms - s_last_fus_dbg_ms) >= 100U) {
        char dbg[256];

        s_last_fus_dbg_ms = g_sys_ms;

        sprintf(dbg,
                "[FUS] vis=(%.1f,%.1f) odom=(%.1f,%.1f) local=(%.1f,%.1f) err=(%.1f,%.1f) K=%.2f speed=%.2f offset=(%.1f,%.1f)\r\n",
                vis_x,
                vis_y,
                g_odom.x_cm,
                g_odom.y_cm,
                g_odom_local.x_cm,
                g_odom_local.y_cm,
                err_x,
                err_y,
                K,
                cur_speed,
                s_fusion_offset_x,
                s_fusion_offset_y);

        WirelessUart_WriteString(dbg);
    }
}

    __disable_irq();
    s_fusion_offset_x += err_x * K;
    s_fusion_offset_y += err_y * K;

    g_odom.x_cm = g_odom_local.x_cm + s_fusion_offset_x;
    g_odom.y_cm = g_odom_local.y_cm + s_fusion_offset_y;
    __enable_irq();
}
