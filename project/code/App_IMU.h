#ifndef _APP_IMU_H_
#define _APP_IMU_H_

#include "zf_common_headfile.h"

// 定义数据结构
typedef struct {
    // --- 状态 ---
    uint8_t  calibrated;
    uint32_t calib_progress;

    // --- 原始偏置 (Zero Bias) ---
    float bias_gx;
    float bias_gy;
    float bias_gz;          // 当前阶段不再由 ZUPT 动态更新，仅保留兼容/观测
    float initial_bias_gz;  // 开机静态校准锁死的 Z 轴零偏，raw yaw 积分基准

    // --- 最终物理量 ---
    float wz_deg_s;         // 扣 initial_bias_gz 后，再经过 0.01deg/s 死区的角速度
    float wz_rad_s;

    // ============================================
    // 角度变量
    // ============================================
    float test_yaw_raw;        // (1) 原始积分角，当前按 [0,360) 周期归一化。
    float yaw_total_deg;       // (2) 当前同步为 test_yaw_raw，保留旧接口兼容
    float yaw_vision_fused;    // (3) 视觉软融合版角度

} IMU_Data_t;

// 确保 g_imu_data 是外部可见的
extern IMU_Data_t g_imu_data;

// API
void App_IMU_Init(void);
void App_IMU_Update(void);     // 放入 10ms 中断或循环
void App_IMU_DebugPoll(void);  // 放入主循环打印

// 角度管理接口
void App_IMU_ResetYaw(void);          // 归零当前角度
void App_IMU_ResetYawTo(float angle); // 强制设置当前角度为指定值
float App_IMU_GetYawTotal(void);      // 当前直接返回 [0,360) 的 test_yaw_raw。
uint8_t App_IMU_IsStartRequested(void); // START 是否已经释放自动模式门控

// ==================== 陀螺仪线性零漂补偿调参接口 ====================
// 参数单位：deg/s。
// 当前阶段：IMU DRIFT 不参与闭环主角度，只供 DBG COMP_YAW 的第二列 raw_comp_yaw 对照使用。
// 上电 10s 线性拟合、ACTIVE/HOLD 冻结逻辑已从闭环主链路移除。
void App_IMU_SetYawDriftCompDegS(float drift_deg_s);
float App_IMU_GetYawDriftCompDegS(void);

// UART8 接收入口前的 IMU 指令拦截层：
// 支持：IMU DRIFT:0.03053 / IMU GET / IMU OFF
// 当前 DRIFT 仅为调试参数，不影响 App_IMU_GetYawTotal()。
void App_IMU_DriftTune_RxPushByte(uint8_t ch);

void App_IMU_ZUPT_Update(uint8_t is_stationary);
// ZUPT 静态修正任务：当前调试阶段已禁用，不更新 bias_gz
void App_IMU_ZUPT_Task(void);
// 视觉-惯导角度软融合（在 Map_Poll 解析出合法帧时调用）
void App_IMU_FuseVisualYaw(int16_t vis_angle);

// 供其他模块查询当前是否静止（ZUPT 禁用时固定为 0）
uint8_t App_IMU_IsStationary(void);

#endif
