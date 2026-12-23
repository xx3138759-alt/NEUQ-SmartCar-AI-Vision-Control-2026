#ifndef _APP_DEBUG_H_
#define _APP_DEBUG_H_

#include "zf_common_headfile.h"
// =========================================================
// [新增] 调试通道定义 (使用位掩码，支持组合开启)
// =========================================================
typedef enum {
    DBG_CH_NONE       = 0x0000, // 全闭

    // 1. 底层与波形通道 (高频，建议互斥开启)
    DBG_CH_MOTOR_RAW  = 0x0001,
    DBG_CH_WAVE_SPD   = 0x0002, 
    DBG_CH_WAVE_YAW   = 0x0004, 

    // 2. 导航与定位通道 (中低频)
    DBG_CH_ODOM       = 0x0008, 
    DBG_CH_FSM        = 0x0010, 
    DBG_CH_TRACK      = 0x0020, 

    // 3. 视觉与地图通道 (低频或事件驱动)
    DBG_CH_MAP        = 0x0040, 
    DBG_CH_VISION     = 0x0080, 

    // 4. [新增] 传感器底层原始数据
    DBG_CH_RAW_GZ     = 0x0100, // <--- 专门用于看原始角速度
    DBG_CH_COMP_YAW   = 0x0200, // <--- [新增] 专门用于对比两套积分角度
    DBG_CH_DEADZONE   = 0x0400, // <--- [新增] 负载死区测试专用波形通道

    DBG_CH_MAP_TS     = 0x0800, // <--- 专门用于打印地图时间戳的高频轻量通道
    DBG_CH_MAP_HR     = 0x1000, // <--- 【新增】专门用于高低精度视觉坐标对比的通道

    DBG_CH_GO         = 0x2000, // <--- 【新增】专门用于打印小车实时网格坐标和里程计坐标
    DBG_CH_ACCEL      = 0x4000, // Print chassis speed and acceleration
    DBG_CH_IMU660RA_CMP = 0x8000, // IMU660RA bridge compare output
    DBG_CH_IMU660RA_UPPER = 0x00010000, // IMU660RA upper status output
    DBG_CH_IMU660RA_YAW_VOFA = 0x00020000, // IMU660RA yaw_total_deg VOFA single-column output
    DBG_CH_IMU_YAW_CMP_VOFA = 0x00040000, // IMU660RA yaw_total_deg and old IMU yaw VOFA compare output

    DBG_CH_YRATE = 0x00080000, // Yaw-rate loop VOFA output
    DBG_CH_YRATE_SPEED = 0x00100000, // Yaw-rate loop + selected wheel speed VOFA output
    DBG_CH_YAWCAS = 0x00200000, // Cascaded yaw angle/yaw-rate loop VOFA output
    DBG_CH_POS = 0x00400000, // Position-loop target/odometry/error VOFA output
    DBG_CH_POSTUNE = 0x00800000, // Position/yaw/yaw-rate/wheel integrated VOFA output
    DBG_CH_WHEEL_SPD4_ABS = 0x01000000, // Four-wheel filtered actual-speed absolute values
    DBG_CH_WHEEL_PWM4_ABS = 0x02000000, // Four-wheel actual motor-output PWM absolute values
    DBG_CH_SHORT_MOVE = 0x04000000, // 短距离位置速度规划精简 CSV


    DBG_CH_ALL        = 0x07FFFFFF  // 全开
} Debug_Channel_e;



// 暴露全局通道控制器
extern volatile uint32_t g_debug_channels;

// ================= 通道控制 API =================
void Debug_Channel_Set(Debug_Channel_e ch, uint8_t enable);
uint8_t Debug_Is_Channel_Open(Debug_Channel_e ch);
void Debug_Channel_ClearAll(void);
// ================= 任务调度入口 =================

void App_Debug_Event_Task(void);  
void App_Debug_Periodic_Task(void);
void App_Debug_PostuneRuntime_Task(void);

// ================= 大脑层探针 API (降维解耦) =================
// 彻底放弃结构体传参，全部改为基础 int 类型，根绝循环依赖！
void Debug_Nav_Parsed_Entities(int car_r, int car_c, int box_r, int box_c, int tgt_r, int tgt_c);
void Debug_Nav_Message(const char *msg);

// ================= 底层控制探针 API =================
void Debug_For_VOFA_Speed(void);
void Debug_WheelSpeed4Abs_For_VOFA(void);
void Debug_WheelPwm4Abs_For_VOFA(void);

/**
 * @brief 选择 WAVE_SPD 波形输出的轮子
 * @param wheel_idx 0=LF, 1=RF, 2=LB, 3=RB
 */
void Debug_WaveSpeed_SelectWheel(uint8_t wheel_idx);

void Debug_FFDBG_Start(uint8_t wheel, float scale);
void Debug_FFDBG_StartAll(float scale);
void Debug_FFDBG_Stop(void);
void Debug_FFDBG_Update(void);
void Debug_Odom_Position(void);
void Debug_Show_Real_Speed(void);
void Debug_Show_Raw_Pulses(void);
void Debug_Encoder_ReplySnapshot(void);
void Debug_Encoder_StreamSetEnable(uint8_t enable);
void Debug_Encoder_StreamTask(void);
void Debug_EncoderVofa_SetEnable(uint8_t enable);
void Debug_EncoderVofa_Task(void);
void Debug_EncoderAcc_ClearAndReply(void);
void Debug_EncoderAcc_SetEnableAndReply(uint8_t enable);
void Debug_EncoderAcc_Print(void);
void Debug_OdometryCompare_SetEnable(uint8_t enable);
void Debug_OdometryCompare_Clear(void);
void Debug_OdometryCompare_Task(void);

// ================= 导航 FSM 探针 API =================
void Debug_FSM_State(const char *state_str, const char *msg);
void Debug_FSM_Track(int waypoint_index, int waypoint_count,
                     float cur_x, float cur_y, float tgt_x, float tgt_y);

// ================= 导航 FSM 探针 API =================
void Debug_FSM_State(const char *state_str, const char *msg);
void Debug_FSM_Track(int waypoint_index, int waypoint_count,
                     float cur_x, float cur_y, float tgt_x, float tgt_y);

// ================= 视觉感知层探针 API =================
// [新增] 用于打印第二块视觉模块解析结果的接口
void Debug_Vision2_Value(uint8_t value);

// ================= [新增] 专门用于 YAW 角度环调试的波形探针 =================
/**
 * @brief 将 YAW 环的目标值、当前值和 PID 输出打包发送至 VOFA+
 */
void Debug_YAW_Waveform(float target, float current, float output);
void Debug_YawCascade_Waveform(void);
void Debug_YRate_Waveform(void);
void Debug_YRateSpeed_SelectWheel(uint8_t wheel);
void Debug_YRateSpeed_Waveform(void);
void Debug_PosError_Waveform(void);
void Debug_PosTune_SelectWheel(uint8_t wheel);
void Debug_PosTune_Waveform(void);

void Debug_Show_Raw_GyroZ(void);
void Debug_Show_Compare_Yaw(void);
void Debug_Show_DeadZone(void);
void Debug_Show_Car_Accel(void);
void App_Debug_IMU660RA_BridgeCompare(void);
void App_Debug_IMU660RA_UpperStatus(void);
void App_Debug_IMU660RA_YawTotal_VOFA(void);
void App_Debug_IMU_YawCompare_VOFA(void);



#endif // _APP_DEBUG_H_