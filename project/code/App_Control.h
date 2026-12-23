#ifndef _APP_CONTROL_H
#define _APP_CONTROL_H

// 在这里声明：速度闭环函数、位置闭环函数、麦轮解算函数

#include <stdint.h>

// 定义 PID 结构体
typedef struct {
    // --- 参数区 (需要你调的) ---
    float Kp;           // 比例系数
    float Ki;           // 积分系数 (在增量式里，这其实是积分的增益)
    float Kd;           // 微分系数
    
    float max_output;   // 输出限幅 (比如 PWM 满占空比是 10000)
    float integral_limit; // 积分限幅 (通常设为 max_output 的 80% 左右)
    float dead_zone;    // 死区电压 (PWM值)，小于这个值电机不动
    
    // --- 状态区 (运行时自动变化的) ---
    float error_prev;   // 上一次误差 (e[k-1])
    float error_prev2;  // 上上次误差 (e[k-2])
    float output;       // 当前的 PWM 输出值
    
} Speed_PID_t;



// === 位置式 PID 结构体 (用于角度控制: 角度误差 -> 旋转速度 Wz) ===
typedef struct {
    // --- 参数区 ---
    float Kp;
    float Ki;
    float Kd;
    
    float max_output;     // 输出限幅 (对应最大旋转角速度 rad/s)
    float integral_limit; // 积分限幅 (防止积分饱和)
    float dead_zone;      // (可选) 角度死区，比如误差 < 1度就不调了
    
    // --- 状态区 ---
    float error_prev;     // 上一次误差 (e[k-1])
    float integral_sum;   // 积分累计值 (Sum of e)
    
} Heading_PID_t;


// === Yaw-rate PID struct (wz_target - wz_feedback -> wz_final) ===
typedef struct {
    float Kp;
    float Ki;
    float Kd;

    float max_output;     // output limit (rad/s)
    float integral_limit; // integral limit
    float dead_zone;      // yaw-rate error dead zone (rad/s)

    float error_prev;
    float integral_sum;

} YawRate_PID_t;



// 声明 PID 实例
extern Heading_PID_t pid_yaw;
extern YawRate_PID_t pid_yaw_rate;

extern volatile float g_control_wz_target_rad_s;
extern volatile float g_control_wz_feedback_rad_s;
extern volatile float g_control_wz_final_rad_s;

// 新增函数声明
void Heading_PID_Init(Heading_PID_t *pid, float kp, float ki, float kd, float max_out, float i_limit);
float PID_Calc_Heading(Heading_PID_t *pid, float target_angle, float current_angle);
void YawRate_PID_Init(YawRate_PID_t *pid, float kp, float ki, float kd,
                      float max_out, float i_limit, float dead_zone);
float PID_Calc_YawRate(YawRate_PID_t *pid, float target_rad_s, float feedback_rad_s);

typedef enum
{
    CONTROL_YRATE_PID_PARAM_KP = 0,
    CONTROL_YRATE_PID_PARAM_KI,
    CONTROL_YRATE_PID_PARAM_KD,
    CONTROL_YRATE_PID_PARAM_MAX,
    CONTROL_YRATE_PID_PARAM_ILIM,
    CONTROL_YRATE_PID_PARAM_DZ,
} Control_YawRatePidParam_t;

uint8_t Control_SetYawRatePidParam(Control_YawRatePidParam_t param, float value);
void Control_GetYawRatePid(YawRate_PID_t *pid_out);
void Control_GetYawRateDebug(float *wz_target_rad_s,
                              float *wz_feedback_rad_s,
                              float *wz_final_rad_s,
                              float *error_rad_s);
void Control_ResetYawRatePidState_Public(void);
uint8_t Control_SetSpinSpeedErrDeadband(float deadband_cm_s);
float Control_GetSpinSpeedErrDeadband(void);



//系统参数结构体
typedef struct {
    float target_speed;   // 目标速度 (cm/s 或 脉冲数)
    float current_speed;  // 当前测量速度
    
    // 你还可以加一些调试用的数据
    float current_pwm; // 当前实际给的PWM
    // float speed_lf_prev = 0;//定义全局变量记录上一次的速度
} Motor_Info_t;

typedef enum
{
    CONTROL_WHEEL_LF = 0,
    CONTROL_WHEEL_RF = 1,
    CONTROL_WHEEL_LB = 2,
    CONTROL_WHEEL_RB = 3,
} Control_WheelIndex_t;
typedef enum
{
    CONTROL_SPEED_FF_PARAM_KS = 0,
    CONTROL_SPEED_FF_PARAM_KV,
    CONTROL_SPEED_FF_PARAM_KA,
} Control_SpeedFeedForwardParam_t;
typedef enum
{
    CONTROL_FF_GROUP_SPD = 0,
    CONTROL_FF_GROUP_Y_LEFT,
    CONTROL_FF_GROUP_Y_RIGHT,
    CONTROL_FF_GROUP_W_CCW,
    CONTROL_FF_GROUP_W_CW,
    CONTROL_FF_GROUP_X_FORWARD_LOW,
    CONTROL_FF_GROUP_X_BACKWARD_LOW,
} Control_FF_Group_t;
typedef enum
{
    CONTROL_FF_PARAM_KS = 0,
    CONTROL_FF_PARAM_KV,
    CONTROL_FF_PARAM_KA,
} Control_FF_Param_t;
// 函数声明
void PID_Init(Speed_PID_t *pid, float kp, float ki, float kd, float max_out, float dead_zone);
float PID_Calc(Speed_PID_t *pid, float target, float current);
void PID_Reset(Speed_PID_t *pid);
void Control_ResetSpeedPidState(void);
void Control_ClearSpeedPidGains(void);
uint8_t Control_SetFeedForwardParam(Control_FF_Group_t group,
                                    Control_WheelIndex_t wheel,
                                    Control_FF_Param_t param,
                                    float value);
uint8_t Control_GetFeedForwardParam(Control_FF_Group_t group,
                                    Control_WheelIndex_t wheel,
                                    float *ks,
                                    float *kv,
                                    float *ka);
uint8_t Control_SetSpeedFeedForwardParam(Control_WheelIndex_t wheel,
                                         Control_SpeedFeedForwardParam_t param,
                                         float value);
uint8_t Control_GetSpeedFeedForward(Control_WheelIndex_t wheel,
                                    float *ks,
                                    float *kv,
                                    float *ka);
uint8_t Control_SetLateralLowFeedForwardScale(Control_FF_Group_t group,
                                              Control_WheelIndex_t wheel,
                                              float scale);
float Control_GetLateralLowFeedForwardScale(Control_FF_Group_t group,
                                            Control_WheelIndex_t wheel);
void App_Control_Init(void);
void Speed_Loop_Update(uint8_t ticks);
void Control_GetWheelDebugData(uint8_t wheel,
                               float *pid_target_speed,
                               float *current_speed,
                               float *ff_pwm);
extern Motor_Info_t info_lf;
extern Motor_Info_t info_rf;
extern Motor_Info_t info_lb;
extern Motor_Info_t info_rb;

// 4 个轮子的 PID 参数（用于无线调参热更新）
extern Speed_PID_t pid_lf;
extern Speed_PID_t pid_rf;
extern Speed_PID_t pid_lb;
extern Speed_PID_t pid_rb;

// ======================== 底盘目标接口（麦轮逆解输入） ========================
// 单位：vx/vy = cm/s；wz = rad/s（默认）
// 调用 Chassis_SetTarget 后会自动使能底盘控制：Speed_Loop_Update 内将覆盖四轮 target_speed
void Chassis_SetTarget(float vx_cm_s, float vy_cm_s, float wz_rad_s);

// 若你上位机更习惯 deg/s，可用这个显式接口（内部会转 rad/s）
void Chassis_SetTargetDeg(float vx_cm_s, float vy_cm_s, float wz_deg_s);

// 设置最大轮速限幅（cm/s）；<=0 表示关闭归一化缩放
void Chassis_SetMaxWheelSpeed(float max_cm_s);

// 使能/关闭底盘控制：关闭后不再覆盖四轮 target_speed（便于继续用单轮 SPD 调试）
void Chassis_Enable(uint8_t enable);
uint8_t Chassis_IsEnabled(void);

// （可选）正运动学：由四轮线速度反算底盘 (vx,vy,wz)，用于调试/里程计（wz: rad/s）
void Chassis_SolveForward(float v_lf, float v_rf, float v_lb, float v_rb,
                          float *vx_cm_s, float *vy_cm_s, float *wz_rad_s);

// ======================== 控制模式（硬性规则写死） ========================
typedef enum
{
    MODE_WHEEL = 0,    // 轮速直设：只认 SPD（旧逻辑）
    MODE_CHASSIS = 1,  // 底盘三自由度：每周期逆解覆盖四轮 target_speed
} Control_Mode_t;

typedef enum
{
    CHASSIS_YAW_FREE = 0,   // 不做航向 PID，wz=0 就真的不转
    CHASSIS_YAW_LOCK = 1,   // 锁定目标 yaw，用 PID_Calc_Heading 输出 wz_correction
    CHASSIS_YAW_RATE = 2    // user wz_rad_s target closed by yaw-rate PID
} Chassis_YawMode_t;

typedef enum
{
    CONTROL_SPEED_PID_MODE_SAFE = 0,
    CONTROL_SPEED_PID_MODE_AGGRESSIVE = 1,
} Control_SpeedPidMode_t;

// 设置/读取当前模式（串口解析会调用，Speed_Loop_Update 会读取）
void Control_SetMode(Control_Mode_t mode);
Control_Mode_t Control_GetMode(void);
void Control_SetSpeedRampEnable(uint8_t enable);
uint8_t Control_GetSpeedRampEnable(void);
uint8_t Control_SetSpeedPidMode(Control_SpeedPidMode_t mode);
Control_SpeedPidMode_t Control_GetSpeedPidMode(void);
uint8_t Control_SetLowSpeedPidKp(float value);
uint8_t Control_SetLowSpeedPidKi(float value);
uint8_t Control_SetLowSpeedPidKd(float value);
uint8_t Control_SetLowSpeedPidSegment(uint8_t seg);
uint8_t Control_GetLowSpeedPidSegment(void);
void Control_GetLowSpeedPidGains(float *kp, float *ki, float *kd);
void Control_GetLowSpeedPidAllGains(float *seg0_kp, float *seg0_ki, float *seg0_kd,
                                    float *seg1_kp, float *seg1_ki, float *seg1_kd,
                                    uint8_t *seg);

// ======================== 底盘目标量（VX/VY/WZ）接口 ========================
// 注意：这些接口都会“切到 MODE_CHASSIS”，并且只更新对应分量，其它分量保持不变
void Chassis_SetVX(float vx_cm_s);
void Chassis_SetVY(float vy_cm_s);
void Chassis_SetWZ(float wz_rad_s);


// 显式清零：VX/VY/WZ=0 且保持 MODE_CHASSIS
void Chassis_ClearTarget(void);

// 最大轮速（cm/s），<=0 关闭归一化限幅（建议保留开启）
float Chassis_GetMaxWheelSpeed(void);

// 供 ALL GET 输出：读取当前目标与“上一次逆解后的四轮目标”（用于调试）
void Chassis_GetTarget(float *vx_cm_s, float *vy_cm_s, float *wz_rad_s);
void Chassis_GetLastWheelTarget(float *v_lf, float *v_rf, float *v_lb, float *v_rb);

// 显式航向模式接口：默认 LOCK0，FREE 仅用于纯底盘测试
void Chassis_SetYawFree(void);
void Chassis_SetYawLock(float target_deg);
void Chassis_SetYawRate(float wz_rad_s);
Chassis_YawMode_t Chassis_GetYawMode(void);
float Chassis_GetYawTarget(void);

// 新增：设置“航向锁定”的目标角度 (用于绝对角度转向)
// 例如调用 Chassis_SetYawTarget(90.0f)，车子就会自动旋转到 90度
void Chassis_SetYawTarget(float target_deg);



// ================== [新增] 位置环控制相关 ==================

// ================== [修改] 位置环控制相关 ==================
// 位置环参数结构体 (支持串口调节)
typedef struct {
    float kp;           // 比例系数 (P): 决定“离目标远时跑多快”
    float ki;           // 积分系数 (I): 消除稳态误差 (通常给0或很小)
    float kd;           // 微分系数 (D): 阻尼，防止刹车过头 (位置环很少用，可给0)
    
    float max_speed;    // 最大巡航速度 (cm/s): 防止位置误差太大时车子飞出去
    float dist_tolerance;// 到达阈值/死区 (cm): 进入这个范围认为到达，停止调节
    
    // 积分限幅 (防止 I 项过大)
    float i_limit;      
    
    // 【新增】到达驻留时间 (ms)，用于视觉校准
    float arrive_wait_ms; 
    
} Pos_Ctrl_Param_t;

// 导出全局参数实例，供 Driver_Uart 修改
extern Pos_Ctrl_Param_t g_pos_param;

// 【新增】暴露当前的锁轴状态，供导航状态机同步读取
extern uint8_t g_pos_locked_axis;

// 导出控制接口
void Move_To(float x, float y);  // 启动位置闭环，去往 (x, y)
void Move_To_WithMinSpeed(float x, float y);
uint8_t Control_SetPositionMinSpeed(float cm_s);
float Control_GetPositionMinSpeed(void);
void Control_SetPositionMinSpeedActive(uint8_t active);
uint8_t Control_GetPositionMinSpeedActive(void);
void Move_Stop(void);            // 紧急停止 / 取消位置闭环
void Control_GetPositionDebug(float *target_x_cm,
                              float *target_y_cm,
                              float *odom_x_cm,
                              float *odom_y_cm,
                              float *err_x_cm,
                              float *err_y_cm,
                              float *dist_cm,
                              uint8_t *active);
void Position_Loop_Update(void); // 位置环计算任务 (放入 10ms 循环)


// ================== [新增] 自主导航开关 ==================
extern uint8_t g_nav_mode_enabled; // 1: 开启自主导航, 0: 关闭

// ================== [新增] 控制层挂起接口 (供测试模块调用) ==================
void Control_Suspend_PID(uint8_t suspend);

// 供 Odometry_Set_Grid 调用的 PID 状态重置接口
void Control_Notify_Odometry_Jump(float new_x, float new_y);

static void PID_Reset_All(void);
static void Position_BrakeOnly(void);
#endif
