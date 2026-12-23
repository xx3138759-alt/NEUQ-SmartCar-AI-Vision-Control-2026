#ifndef _APP_ODOMETRY_H
#define _APP_ODOMETRY_H

#include "zf_common_headfile.h"

// ================== 本地里程计 + 融合发布 ==================

// —— 本地主观世界观:纯里程计积分,无任何视觉干预 ——
typedef struct {
    float x_cm;        // 积分 X (cm)
    float y_cm;        // 积分 Y (cm)
    float yaw_rad;     // IMU 累计航向 (rad)
    uint32_t mcu_timestamp; // <--- 本地时间戳：MCU 本地运行时间戳 (ms)
} Odom_Local_t;

// —— 融合发布(保持原样,所有外部调用点零改动) ——
typedef struct {
    float x_cm;        // 全局坐标系 X (cm) - 客观视角(包含融合补偿)
    float y_cm;        // 全局坐标系 Y (cm) - 客观视角
    float yaw_rad;     // 车辆朝向 (弧度) - 主客观统一(由IMU主导)
    
    // 调试用 (车身/地图系下的合速度)
    float vx_global;   
    float vy_global;
} Odometry_t;



// ================== 核心坐标发布声明 ==================

/**
 * 1. 【主观世界观 / 本地坐标系】 (Subjective / Local)
 * 来源：纯里程计（编码器 + IMU）的积分结果。
 * 特点：极其丝滑，没有跳变，但随时间会有累积漂移。
 */
extern Odom_Local_t  g_odom_local;    // 【新增】纯里程计主观坐标 

/**
 * Raw encoder-delta odometry used only for debug comparison.
 * It is independent from the local/fused/global odometry chain.
 */
extern Odom_Local_t g_odom_raw_delta;

/**
 * 2. 【最终真理 / 融合坐标系】 (Fused / Final)
 * 来源：g_odom_local + 互补滤波偏移量。
 * 作用：这是交给 Nav_Control (寻路) 和 App_Control (位置闭环) 使用的最终坐标。
 */
extern Odometry_t g_odom; 

// ================== 【新增】全局参数暴露 ==================
extern float g_fusion_k_stop; // 视觉互补滤波停车信任系数   

// ================== 核心接口 ==================
void Odometry_Reset(void);                           // 全部世界观归零
void Odometry_Update(void);                          // 每 10ms 更新一次 g_odom_local 和 g_odom
void Odometry_RawDelta_Update(uint8_t ticks);
void Odometry_RawDelta_Reset(void);
void Odometry_RawDelta_Get(Odom_Local_t *out);
void Odometry_Set_Grid(uint8_t gx, uint8_t gy);      // 强制对齐发布里程计到指定网格中心
void Odometry_Set_CM(float x_cm, float y_cm);        // 显式对齐到指定物理坐标(cm)
void Odometry_Fusion_Update(float vis_x, float vis_y); // 显式视觉观测注入；当前无自动调用方

#endif
