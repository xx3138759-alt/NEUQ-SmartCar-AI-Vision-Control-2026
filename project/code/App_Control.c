/**
  * @file    App_Control.c
  * @brief   【运动控制层】包含运动学解算、PID算法与闭环控制
  *
  * @core    Kinematics_Solve(vx, vy, w) : 麦克纳姆轮逆运动学解算 (核心公式)
  * @core    PID_Pos_Calc()              : 位置环/串级PID计算
  * @core    PID_Speed_Calc()            : 速度环PID计算
  *
  * @process Control_Periodic_Task()     : 10ms定时任务
  * 1. 输入目标 Vx, Vy, W
  * 2. 调用 Kinematics_Solve 算出 4轮目标转速
  * 3. 读取 Driver_Encoder 里的编码器反馈
  * 4. 运行 PID 算出 4个PWM值
  * 5. 调用 Driver_Motor 输出 PWM
  */

#include "zf_common_headfile.h"
#include "App_IMU660RA.h"
#include "App_DirectPwm.h"
#include "Driver_Encoder.h"
#include "Driver_Uart.h"
#include "Forward_Preload.h"
#include <math.h>
#include <stdio.h>

extern volatile uint32_t g_sys_ms;


// 四个 PID 算法控制器 (负责“怎么算”)
Speed_PID_t pid_lf; // 左前
Speed_PID_t pid_rf; // 右前
Speed_PID_t pid_lb; // 左后
Speed_PID_t pid_rb; // 右后

// 四个电机系统参数 (负责“存数据”)
Motor_Info_t info_lf;
Motor_Info_t info_rf;
Motor_Info_t info_lb;
Motor_Info_t info_rb;

typedef struct {
    uint8_t active;
    int16_t pwm_lf;
    int16_t pwm_rf;
    int16_t pwm_lb;
    int16_t pwm_rb;
    uint16_t duration_ms;
    uint32_t start_ms;
} Control_DirectPwmState_t;

static Control_DirectPwmState_t s_direct_pwm = {0};

/*
 * Low-speed lateral launch START_PWM.
 *
 * 该功能不是稳态前馈，也不是持续死区补偿；它只是在横移从静止启动时，
 * 用短时间 START_PWM 破静摩擦。脉冲结束后必须交还给正常速度闭环。
 *
 * This is not steady-state feed-forward and it is not continuous dead-zone
 * compensation. It is a one-shot open-loop pulse used only to break static
 * friction when a stopped chassis starts a low-speed strafe. After 80 ms the
 * normal speed feed-forward + speed PID path must take control again.
 */
#define LAT_START_PULSE_MS                 80
#define LAT_START_VX_ZERO_CM_S             1.0f
#define LAT_START_WZ_ZERO_RAD_S            0.03f
#define LAT_START_VY_ZERO_CM_S             1.0f
#define LAT_START_VY_MAX_CM_S              25.0f
#define LAT_START_WHEEL_STOP_CM_S          2.0f

#define LAT_START_LEFT_PWM_LF              (-850)
#define LAT_START_LEFT_PWM_RF              (+900)
#define LAT_START_LEFT_PWM_LB              (+1050)
#define LAT_START_LEFT_PWM_RB              (-900)

#define LAT_START_RIGHT_PWM_LF             (+1100)
#define LAT_START_RIGHT_PWM_RF             (-900)
#define LAT_START_RIGHT_PWM_LB             (-1050)
#define LAT_START_RIGHT_PWM_RB             (+900)

/*
 * LATPULSE is the low-speed lateral START_PWM comparison switch.
 * It is enabled by default; when disabled, lateral starts go directly through
 * the original steady-state feed-forward + speed PID closed loop.
 *
 * LATPULSE 是横移低速启动脉冲调试开关，用于对比开启/关闭破静摩擦
 * START_PWM 后的低速横移效果。默认开启，关闭后不触发启动脉冲。
 */
static volatile uint8_t s_lat_start_pulse_enable = 1;

volatile uint8_t g_lat_start_active = 0u;
volatile int8_t g_lat_start_direction = 0; /* +1=LEFT, -1=RIGHT, 0=not triggered */
volatile uint8_t g_lat_start_armed = 1u;
volatile uint32_t g_lat_start_start_ms = 0u;
volatile uint32_t g_lat_start_elapsed_ms = 0u;
volatile uint32_t g_lat_start_trigger_count = 0u;
volatile int16_t g_lat_start_pwm_lf = 0;
volatile int16_t g_lat_start_pwm_rf = 0;
volatile int16_t g_lat_start_pwm_lb = 0;
volatile int16_t g_lat_start_pwm_rb = 0;

static float s_lat_start_last_vy_target = 0.0f;

// ==========================================
// 新增：速度滤波相关定义
// ==========================================

// 定义4个静态变量，用来记住“上一次的滤波后速度”
// static 关键字保证函数退出后，这些变量的值不丢失
static float speed_prev_lf = 0.0f;
static float speed_prev_rf = 0.0f;
static float speed_prev_lb = 0.0f;
static float speed_prev_rb = 0.0f;

// ================== 速度环调参阶段：关闭目标速度斜坡 ==================
// 0：关闭斜坡，目标速度直接跳变，用于调速度环
// 1：开启斜坡，后续用于底盘/位置环/导航，避免猛冲
// Feed-forward owns an internal slew target, so Ka remains active whether
// the PID target ramp is enabled or bypassed.
#define SPEED_TARGET_RAMP_ENABLE       1
#define SPEED_TARGET_DEADBAND_CM_S      3.0f

#define SPEED_TARGET_RAMP_ACCEL_CM_S2  150.0f
#define SPEED_TARGET_RAMP_DECEL_CM_S2  220.0f
#define SPIN_TARGET_RAMP_ACCEL_CM_S2   800.0f
#define SPIN_TARGET_RAMP_DECEL_CM_S2   SPEED_TARGET_RAMP_DECEL_CM_S2
#define SPEED_TARGET_RAMP_DT_S         0.01f

// Runtime-tunable low-speed gains; pid_lf/rf/lb/rb keep the per-wheel high-speed gains.
// Safe mode is the power-on default and keeps the current low-speed scheduler unchanged.
static float s_speed_pid_low0_kp = 44.83f;
static float s_speed_pid_low0_ki = 0.58f;
static float s_speed_pid_low0_kd = 0.0f;
static float s_speed_pid_low1_kp = 44.83f;
static float s_speed_pid_low1_ki = 0.58f;
static float s_speed_pid_low1_kd = 0.0f;
// Aggressive mode restores the low-speed gains from commit 0e97af18.
static float s_speed_pid_aggr_low0_kp = 158.79f;
static float s_speed_pid_aggr_low0_ki = 2.58f;
static float s_speed_pid_aggr_low0_kd = 282.34f;
static float s_speed_pid_aggr_low1_kp = 153.37f;
static float s_speed_pid_aggr_low1_ki = 1.78f;
static float s_speed_pid_aggr_low1_kd = 186.48f;
static volatile Control_SpeedPidMode_t s_speed_pid_mode = CONTROL_SPEED_PID_MODE_SAFE;
static uint8_t s_speed_pid_low_seg = 0u;

#define SPEED_FF_PARAM_MAX              10000.0f
static float s_speed_ff_ks[4] = {371.0f, 383.0f, 375.0f, 380.0f};
static float s_speed_ff_kv[4] = {6.14f, 6.09f, 6.11f, 6.02f};
static float s_speed_ff_ka[4] = {2.0f, 2.0f, 2.0f, 2.0f};

#define SPEED_PID_LOW0_MAX_CM_S        10.0f
#define SPEED_PID_LOW1_MIN_CM_S        15.0f
#define SPEED_PID_LOW1_MAX_CM_S        25.0f
#define SPEED_PID_HIGH_MIN_CM_S        35.0f

#define PLATEAU_DAMP_ACCEL_EPS_CM_S2   1.0f
#define PLATEAU_DAMP_LAG_CM_S          4.0f
#define PLATEAU_DAMP_SPEED_EPS_CM_S    0.5f
#define PLATEAU_DAMP_HOLD_TICKS        3u
#define PLATEAU_DAMP_PID_CAP_PWM       80.0f

#define SPEED_BRAKE_RAW_ZERO_EPS       0.001f
#define SPEED_BRAKE_EXIT_CM_S          1.0f
#define SPEED_BRAKE_MIN_PWM            150.0f
#define SPEED_BRAKE_MAX_PWM            300.0f
#define SPEED_BRAKE_KP                 12.0f

static volatile uint8_t s_speed_target_ramp_enabled =
    (SPEED_TARGET_RAMP_ENABLE != 0) ? 1u : 0u;

static float s_ramp_target_lf = 0.0f;
static float s_ramp_target_rf = 0.0f;
static float s_ramp_target_lb = 0.0f;
static float s_ramp_target_rb = 0.0f;

static float s_ff_target_lf = 0.0f;
static float s_ff_target_rf = 0.0f;
static float s_ff_target_lb = 0.0f;
static float s_ff_target_rb = 0.0f;

static float s_last_ff_accel_lf = 0.0f;
static float s_last_ff_accel_rf = 0.0f;
static float s_last_ff_accel_lb = 0.0f;
static float s_last_ff_accel_rb = 0.0f;

static uint8_t s_plateau_damp_lf = 0u;
static uint8_t s_plateau_damp_rf = 0u;
static uint8_t s_plateau_damp_lb = 0u;
static uint8_t s_plateau_damp_rb = 0u;

static float s_dbg_pid_target_lf = 0.0f;
static float s_dbg_pid_target_rf = 0.0f;
static float s_dbg_pid_target_lb = 0.0f;
static float s_dbg_pid_target_rb = 0.0f;

static float s_dbg_ff_pwm_lf = 0.0f;
static float s_dbg_ff_pwm_rf = 0.0f;
static float s_dbg_ff_pwm_lb = 0.0f;
static float s_dbg_ff_pwm_rb = 0.0f;

static float s_dbg_raw_target_lf = 0.0f;
static float s_dbg_raw_target_rf = 0.0f;
static float s_dbg_raw_target_lb = 0.0f;
static float s_dbg_raw_target_rb = 0.0f;

static float s_dbg_ff_target_lf = 0.0f;
static float s_dbg_ff_target_rf = 0.0f;
static float s_dbg_ff_target_lb = 0.0f;
static float s_dbg_ff_target_rb = 0.0f;

static float s_dbg_pid_pwm_lf = 0.0f;
static float s_dbg_pid_pwm_rf = 0.0f;
static float s_dbg_pid_pwm_lb = 0.0f;
static float s_dbg_pid_pwm_rb = 0.0f;

static float s_dbg_final_pwm_lf = 0.0f;
static float s_dbg_final_pwm_rf = 0.0f;
static float s_dbg_final_pwm_lb = 0.0f;
static float s_dbg_final_pwm_rb = 0.0f;

typedef struct {
    float kp;
    float ki;
    float kd;
} Speed_PID_Gains_t;

static void Control_GetScheduledSpeedPidGains(Control_WheelIndex_t wheel,
                                               float target_speed,
                                               Speed_PID_Gains_t *gains);
static float PID_Calc_WithGains(Speed_PID_t *pid,
                                float target,
                                float current,
                                const Speed_PID_Gains_t *gains);
static float PID_Calc_WithErrorDeadband(Speed_PID_t *pid,
                                        float target,
                                        float current,
                                        float err_deadband,
                                        const Speed_PID_Gains_t *gains);
static void PID_Reset_All(void);

static float s_last_raw_target_lf = 0.0f;
static float s_last_raw_target_rf = 0.0f;
static float s_last_raw_target_lb = 0.0f;
static float s_last_raw_target_rb = 0.0f;

static uint8_t s_braking_lf = 0u;
static uint8_t s_braking_rf = 0u;
static uint8_t s_braking_lb = 0u;
static uint8_t s_braking_rb = 0u;

typedef struct {
    float ks_lf;
    float kv_lf;
    float ks_rf;
    float kv_rf;
    float ks_lb;
    float kv_lb;
    float ks_rb;
    float kv_rb;
} DirectionalFF_t;

typedef DirectionalFF_t LateralRightFF_t;
typedef DirectionalFF_t LateralLeftFF_t;
typedef DirectionalFF_t SpinFF_t;

// Pure forward low-speed FF (VX+ LOW), fitted from SPDFIT VX+ 5 1 20.
// It is independent of s_speed_ff_*; FF SPD remains the generic/high-speed model.
static DirectionalFF_t s_ff_x_forward_low = {
    464.454f, 2.951f,
    438.943f, 2.858f,
    481.393f, 3.282f,
    428.683f, 2.056f,
};

// Pure backward low-speed FF (VX- LOW), fitted from SPDFIT VX- 5 1 20.
static DirectionalFF_t s_ff_x_backward_low = {
    433.399f, 3.580f,
    439.404f, 4.627f,
    446.530f, 3.912f,
    425.386f, 3.211f,
};

// FF_Y_RIGHT comes from LATLOADFF RIGHT 750 10 120 open-loop steady-state test.
// It is only used for right strafe chassis targets (VY < 0); forward/backward FF stays unchanged.
static LateralRightFF_t s_ff_y_right = {
    682.59f, 8.18f,
    605.71f, 7.39f,
    664.94f, 9.08f,
    555.38f, 8.34f,
};
// Shared by the low/high right-strafe segments; Ks/Kv remain independently fitted.
static float s_ff_y_right_ka[4] = {2.0f, 2.0f, 2.0f, 2.0f};

// Low-speed right strafe FF is used when the wheel FF target is at most 30 cm/s.
static LateralRightFF_t s_ff_y_right_low = {
    639.00f, 7.21f,
    665.51f, 6.08f,
    754.70f, 9.72f,
    599.85f, 6.50f,
};
static volatile float s_ff_y_right_low_scale[4] = {
    1.08f, 1.08f, 1.08f, 1.08f
};

// FF_Y_LEFT comes from LATLOADFF LEFT open-loop steady-state test.
// It is only used for left strafe chassis targets (VY > 0); other cases keep the generic FF path.
static LateralLeftFF_t s_ff_y_left = {
    592.19f, 9.00f,
    557.95f, 8.43f,
    842.87f, 8.11f,
    578.72f, 8.77f,
};
// Shared by the low/high left-strafe segments; Ks/Kv remain independently fitted.
static float s_ff_y_left_ka[4] = {2.0f, 2.0f, 2.0f, 2.0f};

// Low-speed left strafe FF is used when the wheel FF target is at most 30 cm/s.
static LateralLeftFF_t s_ff_y_left_low = {
    610.99f, 6.77f,
    643.72f, 6.45f,
    830.74f, 8.09f,
    657.85f, 7.60f,
};
static volatile float s_ff_y_left_low_scale[4] = {
    1.08f, 1.08f, 1.08f, 1.08f
};

// FF_W_CCW comes from the latest SPINFF counter-clockwise open-loop steady-state test.
// Current kinematics and SPINFF POS both use LF-/RF+/LB-/RB+ for WZ > 0.
static SpinFF_t s_ff_w_ccw = {
    452.79f, 6.79f,
    403.91f, 7.27f,
    404.33f, 7.24f,
    359.41f, 7.76f,
};

// FF_W_CW comes from the latest SPINFF clockwise open-loop steady-state test.
// CW spin signs use LF/LB positive and RF/RB negative.
static SpinFF_t s_ff_w_cw = {
    442.99f, 7.34f,
    361.83f, 7.78f,
    433.40f, 7.34f,
    330.85f, 8.52f,
};

// 在文件头部的 static 变量区域新增：
static App_Log_FFT_Data_t s_fft_log_data;

// ================== [修改] 位置环全局变量 ==================
// 1. 默认参数 (直接解除封印版本)
Pos_Ctrl_Param_t g_pos_param = {
    .kp = 2.5f,            // 【提速】爆发力拉满
    .ki = 0.0f,            
    .kd = 1.5f,            // 【防冲】给足刹车皮
    .max_speed = 150.0f,    // 【解封】极速从 40 提到 80
    .dist_tolerance = 0.5f,// 到达判定阈值 (cm)
    .i_limit = 10.0f,       
    .arrive_wait_ms = 100.0f// 默认普通到达驻留100ms；串口 WAIT 调参接口保留
};

// 2. 运行时状态
static float s_target_x_cm = 0.0f;
static float s_target_y_cm = 0.0f;
static uint8_t s_pos_mode_active = 0; // 0=手动/停止, 1=位置接管
static volatile uint8_t s_pos_min_speed_active = 0u;
static volatile float s_pos_min_speed_cm_s = 10.0f;

// ================== 位置速度规划参数 ==================
// Move_To_WithMinSpeed() 的短距离目标全程规划，长距离目标仅规划最后 30 cm；
// 普通 Move_To() 继续保留原有精细移动逻辑。速度单位为 cm/s，加速度为 cm/s^2。
#define SHORT_MOVE_MAX_DIST_CM               40.0f
// 长距离正常在最后 30 cm 接管；高速时按制动距离提前，接入阶段先较快降到末段上限。
#define LONG_MOVE_FINISH_ENTRY_DIST_CM       30.0f
#define LONG_MOVE_FINISH_SAFETY_MARGIN_CM      3.0f
#define LONG_MOVE_HANDOFF_DECEL_CM_S2        220.0f
#define SHORT_MOVE_DT_S                       0.01f
#define SHORT_MOVE_DEBUG_PERIOD_MS          100u

// 纵向（车体 X 主导）参数。
#define SHORT_MOVE_LONG_MIN_SPEED_CM_S        10.0f
#define SHORT_MOVE_LONG_MAX_SPEED_CM_S        60.0f
#define SHORT_MOVE_LONG_ACCEL_CM_S2          280.0f
#define SHORT_MOVE_LONG_DECEL_CM_S2          180.0f
#define SHORT_MOVE_LONG_RESERVE_CM             1.2f

// 横向（车体 Y 主导）参数。
#define SHORT_MOVE_LAT_MIN_SPEED_CM_S         10.0f
#define SHORT_MOVE_LAT_MAX_SPEED_CM_S         50.0f
#define SHORT_MOVE_LAT_ACCEL_CM_S2           230.0f
#define SHORT_MOVE_LAT_DECEL_CM_S2           170.0f
#define SHORT_MOVE_LAT_RESERVE_CM              1.2f

// 规划器接管时，底层平移斜坡只作为保护，限制略高于上面的主规划器。
#define SHORT_MOVE_RAMP_ACCEL_CM_S2          350.0f
#define SHORT_MOVE_RAMP_DECEL_CM_S2          250.0f

typedef struct {
    uint8_t active;            // 当前是否由规划器接管速度大小
    uint8_t long_finish_armed; // 长距离目标下发时锁存，前段仍走原逻辑
    uint8_t long_finish_active;// 已进入长距离末段规划
    float total_dist_cm;       // 目标下发瞬间的有效距离
    float current_speed_cm_s;  // 当前规划速度
    float peak_speed_cm_s;     // 本次理论峰值经最高速度限制后的结果
    float brake_speed_cm_s;    // 当前剩余距离允许的制动速度
    float min_speed_cm_s;
    float max_speed_cm_s;
    float accel_cm_s2;
    float decel_cm_s2;
    float reserve_cm;
    uint32_t last_debug_ms;
} ShortMovePlan_t;

static ShortMovePlan_t s_short_move_plan = {0};
static void ShortMove_Reset_NoIrq(void);
static void ShortMove_Reset(void);
static uint8_t ShortMove_IsActive(void);

// 积分记忆变量
static float s_pos_err_sum_x = 0.0f;
static float s_pos_err_sum_y = 0.0f;
static float s_pos_last_err_x = 0.0f;
static float s_pos_last_err_y = 0.0f;
//===========================位置闭环==============================

// ================== [新增] 自主导航开关 ==================
uint8_t g_nav_mode_enabled = 0; // 默认开机为关闭状态，等待上位机唤醒


#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif


//============================互补导航==============================

// ======================== 底盘控制：模式 + 目标量（VX/VY/WZ） ========================
// 说明：
// 1) MODE_WHEEL：完全保持旧逻辑，info_*.target_speed 只由 SPD 指令写入
// 2) MODE_CHASSIS：每个 10ms 周期用 (VX,VY,WZ) 逆解并覆盖四轮 target_speed
static volatile Control_Mode_t s_ctrl_mode = MODE_WHEEL;

// 底盘目标：vx/vy=cm/s，wz=rad/s
static volatile float s_chassis_vx = 0.0f;
static volatile float s_chassis_vy = 0.0f;
static volatile float s_chassis_wz = 0.0f;

#define CONTROL_SPINSPD_DIR_CCW  0u
#define CONTROL_SPINSPD_DIR_CW   1u
#define SPIN_SPEED_ERR_DEADBAND_MIN_CM_S  (0.0f)
#define SPIN_SPEED_ERR_DEADBAND_MAX_CM_S  (10.0f)

static volatile uint8_t s_spinspd_active = 0u;
static volatile uint8_t s_spinspd_stop_hold = 0u;
static volatile uint8_t s_spinspd_dir = CONTROL_SPINSPD_DIR_CCW;
static volatile float s_spinspd_speed_cm_s = 0.0f;
static volatile float s_spin_speed_err_deadband_cm_s = 2.0f;

// 最大轮速（cm/s），用于归一化限幅
static volatile float s_max_wheel_speed = MECANUM_MAX_WHEEL_SPEED_DEFAULT;

// 记录“上一次逆解 + 限幅”后的四轮目标（用于 ALL GET 调试输出）
static volatile float s_last_wheel_target[4] = {0.0f, 0.0f, 0.0f, 0.0f};

// === 航向锁定控制变量 ===
static volatile Chassis_YawMode_t s_yaw_mode = CHASSIS_YAW_LOCK;
static float s_lock_yaw_target = 0.0f;
static uint8_t s_is_yaw_locked = 1;
static float s_last_yaw_output = 0.0f; //  新增：记住最新算出来的YAW输出

// 1. 实例化航向 PID 对象
Heading_PID_t pid_yaw;
YawRate_PID_t pid_yaw_rate;

volatile float g_control_wz_target_rad_s = 0.0f;
volatile float g_control_wz_feedback_rad_s = 0.0f;
volatile float g_control_wz_final_rad_s = 0.0f;
volatile float g_control_wz_boost_rad_s = 0.0f;
volatile float g_control_wz_cmd_rad_s = 0.0f;
volatile float g_control_wz_error_rad_s = 0.0f;

#define CHASSIS_DEFAULT_YAW_TARGET_DEG  (0.0f)
#define CHASSIS_WZ_LOCK_DEADBAND_RAD_S  (0.01f)

#define CHASSIS_YAW_RATE_PID_DT_S             (0.01f)
#define CHASSIS_YAW_RATE_PID_KP               (0.34f)
#define CHASSIS_YAW_RATE_PID_KI               (0.0f)
#define CHASSIS_YAW_RATE_PID_KD               (0.01f)
#define CHASSIS_YAW_RATE_PID_MAX_RAD_S        (15.0f)
#define CHASSIS_YAW_RATE_PID_I_LIMIT          (1.0f)
#define CHASSIS_YAW_RATE_PID_DEADZONE_RAD_S   (0.005f)

#define SPIN_STARTUP_BOOST_KP                  (0.00f)
#define SPIN_STARTUP_BOOST_MAX_RAD_S           (0.00f)
#define SPIN_STARTUP_EXIT_RATIO                (0.80f)
#define SPIN_STARTUP_VXY_EPS_CM_S              (0.5f)

static float s_spin_startup_last_wz_target_rad_s = 0.0f;
static uint8_t s_spin_startup_boost_active = 0u;

#define SPIN_FF_KALPHA                         (0.0f)
#define SPIN_FF_ALPHA_LIMIT                    (0.0f)
#define SPIN_FF_ALPHA_PWM_LIMIT                (0.0f)

static float s_spin_ff_last_wz_target_rad_s = 0.0f;
static float s_spin_ff_last_wz_final_rad_s = 0.0f;
static uint8_t s_spin_ff_startup_active = 0u;

static void Position_BrakeOnly(void)
{
    // 只清位置PID内部记忆，避免终点附近抖动
    s_pos_err_sum_x = 0.0f;
    s_pos_err_sum_y = 0.0f;

    // 保持 last_err 为当前误差，避免下一次切点 D 项突变
    s_pos_last_err_x = s_target_x_cm - g_odom.x_cm;
    s_pos_last_err_y = s_target_y_cm - g_odom.y_cm;

    // 只让底盘硬刹，不关闭位置任务，不解除锁轴
    Chassis_ClearTarget();

    // 绝对不要写：
    // s_pos_mode_active = 0;
    // g_pos_locked_axis = 0;
    // s_pos_min_speed_active = 0;
}

static float Control_WrapAngle360Deg(float angle_deg)
{
    while (angle_deg >= 360.0f) angle_deg -= 360.0f;
    while (angle_deg < 0.0f)    angle_deg += 360.0f;
    return angle_deg;
}

static float Control_WrapAngleErrorDeg(float error_deg)
{
    while (error_deg > 180.0f)  error_deg -= 360.0f;
    while (error_deg < -180.0f) error_deg += 360.0f;
    return error_deg;
}

static void Control_SelectYawPidProfile(float target_deg)
{
    float kp = 0.12f;

    if (App_IMU660RA_IsCalibrated())
    {
        float curr_yaw = App_IMU660RA_GetYawDeg();
        float error_deg = Control_WrapAngleErrorDeg(target_deg - curr_yaw);
        float abs_err = fabsf(error_deg);

        if (abs_err >= 135.0f)
        {
            kp = 0.09f;
        }
        else if (abs_err >= 60.0f)
        {
            kp = 0.12f;
        }
        else if (abs_err > 1.0f)
        {
            kp = 0.25f;
        }
        else
        {
            kp = 0.20f;
        }
    }

    pid_yaw.Kp = kp;
    pid_yaw.Ki = 0.0f;
    pid_yaw.Kd = 0.0f;
    pid_yaw.max_output = 8.0f;
}

static void Control_ResetYawRatePidState(void)
{
    pid_yaw_rate.integral_sum = 0.0f;
    pid_yaw_rate.error_prev = 0.0f;
    g_control_wz_target_rad_s = 0.0f;
    g_control_wz_feedback_rad_s = 0.0f;
    g_control_wz_final_rad_s = 0.0f;
    g_control_wz_boost_rad_s = 0.0f;
    g_control_wz_cmd_rad_s = 0.0f;
    g_control_wz_error_rad_s = 0.0f;
    s_spin_ff_last_wz_target_rad_s = 0.0f;
    s_spin_ff_last_wz_final_rad_s = 0.0f;
    s_spin_ff_startup_active = 0u;
}

static void Control_ResetYawPidState(void)
{
    pid_yaw.integral_sum = 0.0f;
    pid_yaw.error_prev = 0.0f;
    s_last_yaw_output = 0.0f;
    Control_ResetYawRatePidState();
}

static void Control_LockDefaultYaw0_NoIrq(void)
{
    if (s_yaw_mode == CHASSIS_YAW_LOCK &&
        s_is_yaw_locked &&
        fabsf(Control_WrapAngleErrorDeg(s_lock_yaw_target - CHASSIS_DEFAULT_YAW_TARGET_DEG)) < 0.001f) {
        return;
    }

    s_yaw_mode = CHASSIS_YAW_LOCK;
    s_lock_yaw_target = CHASSIS_DEFAULT_YAW_TARGET_DEG;
    s_chassis_wz = 0.0f;
    s_is_yaw_locked = 1;
    Control_ResetYawPidState();
    s_spin_startup_last_wz_target_rad_s = 0.0f;
    s_spin_startup_boost_active = 0u;
}

// [新增] 屏蔽 PID 输出的锁 (0:正常输出, 1:挂起)
static uint8_t s_pid_output_suspended = 0;

void Control_Suspend_PID(uint8_t suspend) {
    s_pid_output_suspended = suspend;
}

static void Control_CancelSpinSpd_NoIrq(void)
{
    s_spinspd_active = 0u;
    s_spinspd_stop_hold = 0u;
    s_spinspd_speed_cm_s = 0.0f;
}

// -------------------- 模式接口 --------------------
void Control_SetMode(Control_Mode_t mode)
{
    __disable_irq();
    Control_CancelSpinSpd_NoIrq();
    if (mode != MODE_CHASSIS) {
        // 显式切离底盘模式时，本次短距离规划不再继续。
        ShortMove_Reset_NoIrq();
    }
    s_ctrl_mode = mode;
    __enable_irq();
}

Control_Mode_t Control_GetMode(void)
{
    Control_Mode_t m;
    __disable_irq();
    m = s_ctrl_mode;
    __enable_irq();
    return m;
}

void Control_SpinSpd_Start(uint8_t dir, float speed_cm_s)
{
    __disable_irq();

    s_spinspd_dir = (dir == CONTROL_SPINSPD_DIR_CW) ?
        CONTROL_SPINSPD_DIR_CW : CONTROL_SPINSPD_DIR_CCW;
    s_spinspd_speed_cm_s = (speed_cm_s < 0.0f) ? -speed_cm_s : speed_cm_s;
    s_spinspd_active = 1u;
    s_spinspd_stop_hold = 0u;

    s_chassis_vx = 0.0f;
    s_chassis_vy = 0.0f;
    s_chassis_wz = 0.0f;
    s_ctrl_mode = MODE_CHASSIS;
    s_yaw_mode = CHASSIS_YAW_FREE;
    s_is_yaw_locked = 0u;
    Control_ResetYawPidState();

    __enable_irq();
}

void Control_SpinSpd_Stop(void)
{
    __disable_irq();

    s_spinspd_active = 0u;
    s_spinspd_stop_hold = 1u;
    s_spinspd_speed_cm_s = 0.0f;

    s_chassis_vx = 0.0f;
    s_chassis_vy = 0.0f;
    s_chassis_wz = 0.0f;
    s_ctrl_mode = MODE_CHASSIS;
    s_yaw_mode = CHASSIS_YAW_FREE;
    s_is_yaw_locked = 0u;
    Control_ResetYawRatePidState();

    __enable_irq();
}

void Control_SpinSpd_Get(uint8_t *active,
                         uint8_t *dir,
                         float *speed_cm_s,
                         uint8_t *using_spin_ff)
{
    uint8_t a;
    uint8_t d;
    float speed;

    __disable_irq();
    a = s_spinspd_active;
    d = s_spinspd_dir;
    speed = s_spinspd_speed_cm_s;
    __enable_irq();

    if (active != NULL) *active = a;
    if (dir != NULL) *dir = d;
    if (speed_cm_s != NULL) *speed_cm_s = speed;
    if (using_spin_ff != NULL) {
        *using_spin_ff = (a && speed > 0.0f) ? 1u : 0u;
    }
}

uint8_t Control_SetSpinSpeedErrDeadband(float deadband_cm_s)
{
    if (isnan(deadband_cm_s) || isinf(deadband_cm_s)) return 0u;
    if (deadband_cm_s < SPIN_SPEED_ERR_DEADBAND_MIN_CM_S ||
        deadband_cm_s > SPIN_SPEED_ERR_DEADBAND_MAX_CM_S) {
        return 0u;
    }

    __disable_irq();
    s_spin_speed_err_deadband_cm_s = deadband_cm_s;
    __enable_irq();

    return 1u;
}

float Control_GetSpinSpeedErrDeadband(void)
{
    float deadband;

    __disable_irq();
    deadband = s_spin_speed_err_deadband_cm_s;
    __enable_irq();

    return deadband;
}

// -------------------- 底盘目标接口（都会切到 MODE_CHASSIS） --------------------
void Chassis_SetVX(float vx_cm_s)
{
    __disable_irq();
    Control_CancelSpinSpd_NoIrq();
    s_chassis_vx = vx_cm_s;
    s_ctrl_mode = MODE_CHASSIS;
    __enable_irq();
}

void Chassis_SetVY(float vy_cm_s)
{
    __disable_irq();
    Control_CancelSpinSpd_NoIrq();
    s_chassis_vy = vy_cm_s;
    s_ctrl_mode = MODE_CHASSIS;
    __enable_irq();
}

void Chassis_SetWZ(float wz_rad_s)
{
    __disable_irq();
    Control_CancelSpinSpd_NoIrq();
    s_ctrl_mode = MODE_CHASSIS;

    if (fabsf(wz_rad_s) < CHASSIS_WZ_LOCK_DEADBAND_RAD_S) {
        s_chassis_wz = 0.0f;
        Control_LockDefaultYaw0_NoIrq();
    } else {
        s_yaw_mode = CHASSIS_YAW_RATE;
        s_chassis_wz = wz_rad_s;
        s_is_yaw_locked = 0;
        Control_ResetYawPidState();
    }

    __enable_irq();
}

void Chassis_SetTarget(float vx_cm_s, float vy_cm_s, float wz_rad_s)
{
    __disable_irq();
    Control_CancelSpinSpd_NoIrq();
    s_chassis_vx = vx_cm_s;
    s_chassis_vy = vy_cm_s;
    s_chassis_wz = wz_rad_s;
    s_ctrl_mode = MODE_CHASSIS;

    if (fabsf(wz_rad_s) >= CHASSIS_WZ_LOCK_DEADBAND_RAD_S) {
        s_yaw_mode = CHASSIS_YAW_RATE;
        s_is_yaw_locked = 0;
        Control_ResetYawPidState();
    }

    __enable_irq();
}

void Chassis_SetTargetDeg(float vx_cm_s, float vy_cm_s, float wz_deg_s)
{
    Chassis_SetTarget(vx_cm_s, vy_cm_s, wz_deg_s * MECANUM_DEG2RAD);
}

void Chassis_ClearTarget(void)
{
    __disable_irq();

    Control_CancelSpinSpd_NoIrq();
    s_chassis_vx = 0.0f;
    s_chassis_vy = 0.0f;
    s_chassis_wz = 0.0f;
    s_ctrl_mode = MODE_CHASSIS; // 清零也保持底盘模式

    if (s_yaw_mode == CHASSIS_YAW_RATE) {
        Control_LockDefaultYaw0_NoIrq();
    }

    // ===== 【核心修复 1：彻底斩断速度斜坡残余】 =====
    // 清空速度斜坡，防止停车时带着前馈惯性“多走一点”
    s_ramp_target_lf = 0.0f; s_ramp_target_rf = 0.0f;
    s_ramp_target_lb = 0.0f; s_ramp_target_rb = 0.0f;
    s_ff_target_lf = 0.0f; s_ff_target_rf = 0.0f;
    s_ff_target_lb = 0.0f; s_ff_target_rb = 0.0f;
    // ===============================================

    s_last_ff_accel_lf = 0.0f;
    s_last_ff_accel_rf = 0.0f;
    s_last_ff_accel_lb = 0.0f;
    s_last_ff_accel_rb = 0.0f;
    s_plateau_damp_lf = 0u;
    s_plateau_damp_rf = 0u;
    s_plateau_damp_lb = 0u;
    s_plateau_damp_rb = 0u;
    
    // 注意：绝对不要在这里清零 s_last_raw_target，
    // 必须保留它，才能让后面的刹车逻辑 (braking_flag) 成功触发！
    PID_Reset_All();

    __enable_irq();
}

void Chassis_SetMaxWheelSpeed(float max_cm_s)
{
    __disable_irq();
    s_max_wheel_speed = max_cm_s;
    __enable_irq();
}

float Chassis_GetMaxWheelSpeed(void)
{
    float v;
    __disable_irq();
    v = s_max_wheel_speed;
    __enable_irq();
    return v;
}

void Chassis_GetTarget(float *vx_cm_s, float *vy_cm_s, float *wz_rad_s)
{
    __disable_irq();
    if (vx_cm_s) *vx_cm_s = s_chassis_vx;
    if (vy_cm_s) *vy_cm_s = s_chassis_vy;
    if (wz_rad_s) *wz_rad_s = s_chassis_wz;
    __enable_irq();
}

void Chassis_GetLastWheelTarget(float *v_lf, float *v_rf, float *v_lb, float *v_rb)
{
    __disable_irq();
    if (v_lf) *v_lf = s_last_wheel_target[0];
    if (v_rf) *v_rf = s_last_wheel_target[1];
    if (v_lb) *v_lb = s_last_wheel_target[2];
    if (v_rb) *v_rb = s_last_wheel_target[3];
    __enable_irq();
}

// 兼容你旧代码里可能用到的 enable 接口：用 mode 来表达
void Chassis_Enable(uint8_t enable)
{
    Control_SetMode(enable ? MODE_CHASSIS : MODE_WHEEL);
}

uint8_t Chassis_IsEnabled(void)
{
    return (Control_GetMode() == MODE_CHASSIS) ? 1 : 0;
}

void Control_SetSpeedRampEnable(uint8_t enable)
{
    __disable_irq();
    s_speed_target_ramp_enabled = enable ? 1u : 0u;
    __enable_irq();
}

uint8_t Control_GetSpeedRampEnable(void)
{
    uint8_t enabled;

    __disable_irq();
    enabled = s_speed_target_ramp_enabled;
    __enable_irq();

    return enabled;
}

uint8_t Control_SetSpeedPidMode(Control_SpeedPidMode_t mode)
{
    if (mode != CONTROL_SPEED_PID_MODE_SAFE &&
        mode != CONTROL_SPEED_PID_MODE_AGGRESSIVE)
    {
        return 0u;
    }

    __disable_irq();
    if (s_speed_pid_mode != mode)
    {
        s_speed_pid_mode = mode;
        PID_Reset_All();
    }
    __enable_irq();

    return 1u;
}

Control_SpeedPidMode_t Control_GetSpeedPidMode(void)
{
    Control_SpeedPidMode_t mode;

    __disable_irq();
    mode = s_speed_pid_mode;
    __enable_irq();

    return mode;
}

static uint8_t Control_SetLowSpeedPidSelectedValue(uint8_t gain_idx, float value)
{
    if (gain_idx > 2u || isnan(value) || isinf(value) || value < 0.0f) return 0u;

    __disable_irq();
    if (s_speed_pid_mode == CONTROL_SPEED_PID_MODE_AGGRESSIVE)
    {
        if (s_speed_pid_low_seg == 0u)
        {
            if (gain_idx == 0u) s_speed_pid_aggr_low0_kp = value;
            else if (gain_idx == 1u) s_speed_pid_aggr_low0_ki = value;
            else s_speed_pid_aggr_low0_kd = value;
        }
        else
        {
            if (gain_idx == 0u) s_speed_pid_aggr_low1_kp = value;
            else if (gain_idx == 1u) s_speed_pid_aggr_low1_ki = value;
            else s_speed_pid_aggr_low1_kd = value;
        }
    }
    else
    {
        if (s_speed_pid_low_seg == 0u)
        {
            if (gain_idx == 0u) s_speed_pid_low0_kp = value;
            else if (gain_idx == 1u) s_speed_pid_low0_ki = value;
            else s_speed_pid_low0_kd = value;
        }
        else
        {
            if (gain_idx == 0u) s_speed_pid_low1_kp = value;
            else if (gain_idx == 1u) s_speed_pid_low1_ki = value;
            else s_speed_pid_low1_kd = value;
        }
    }
    __enable_irq();

    return 1u;
}

uint8_t Control_SetLowSpeedPidKp(float value)
{
    return Control_SetLowSpeedPidSelectedValue(0u, value);
}

uint8_t Control_SetLowSpeedPidKi(float value)
{
    return Control_SetLowSpeedPidSelectedValue(1u, value);
}

uint8_t Control_SetLowSpeedPidKd(float value)
{
    return Control_SetLowSpeedPidSelectedValue(2u, value);
}

uint8_t Control_SetLowSpeedPidSegment(uint8_t seg)
{
    if (seg > 1u) return 0u;

    __disable_irq();
    s_speed_pid_low_seg = seg;
    __enable_irq();

    return 1u;
}

uint8_t Control_GetLowSpeedPidSegment(void)
{
    uint8_t seg;

    __disable_irq();
    seg = s_speed_pid_low_seg;
    __enable_irq();

    return seg;
}

void Control_GetLowSpeedPidGains(float *kp, float *ki, float *kd)
{
    __disable_irq();
    if (s_speed_pid_mode == CONTROL_SPEED_PID_MODE_AGGRESSIVE)
    {
        if (s_speed_pid_low_seg == 0u)
        {
            if (kp != NULL) *kp = s_speed_pid_aggr_low0_kp;
            if (ki != NULL) *ki = s_speed_pid_aggr_low0_ki;
            if (kd != NULL) *kd = s_speed_pid_aggr_low0_kd;
        }
        else
        {
            if (kp != NULL) *kp = s_speed_pid_aggr_low1_kp;
            if (ki != NULL) *ki = s_speed_pid_aggr_low1_ki;
            if (kd != NULL) *kd = s_speed_pid_aggr_low1_kd;
        }
    }
    else
    {
        if (s_speed_pid_low_seg == 0u)
        {
            if (kp != NULL) *kp = s_speed_pid_low0_kp;
            if (ki != NULL) *ki = s_speed_pid_low0_ki;
            if (kd != NULL) *kd = s_speed_pid_low0_kd;
        }
        else
        {
            if (kp != NULL) *kp = s_speed_pid_low1_kp;
            if (ki != NULL) *ki = s_speed_pid_low1_ki;
            if (kd != NULL) *kd = s_speed_pid_low1_kd;
        }
    }
    __enable_irq();
}

void Control_GetLowSpeedPidAllGains(float *seg0_kp, float *seg0_ki, float *seg0_kd,
                                    float *seg1_kp, float *seg1_ki, float *seg1_kd,
                                    uint8_t *seg)
{
    __disable_irq();
    if (s_speed_pid_mode == CONTROL_SPEED_PID_MODE_AGGRESSIVE)
    {
        if (seg0_kp != NULL) *seg0_kp = s_speed_pid_aggr_low0_kp;
        if (seg0_ki != NULL) *seg0_ki = s_speed_pid_aggr_low0_ki;
        if (seg0_kd != NULL) *seg0_kd = s_speed_pid_aggr_low0_kd;
        if (seg1_kp != NULL) *seg1_kp = s_speed_pid_aggr_low1_kp;
        if (seg1_ki != NULL) *seg1_ki = s_speed_pid_aggr_low1_ki;
        if (seg1_kd != NULL) *seg1_kd = s_speed_pid_aggr_low1_kd;
    }
    else
    {
        if (seg0_kp != NULL) *seg0_kp = s_speed_pid_low0_kp;
        if (seg0_ki != NULL) *seg0_ki = s_speed_pid_low0_ki;
        if (seg0_kd != NULL) *seg0_kd = s_speed_pid_low0_kd;
        if (seg1_kp != NULL) *seg1_kp = s_speed_pid_low1_kp;
        if (seg1_ki != NULL) *seg1_ki = s_speed_pid_low1_ki;
        if (seg1_kd != NULL) *seg1_kd = s_speed_pid_low1_kd;
    }
    if (seg != NULL) *seg = s_speed_pid_low_seg;
    __enable_irq();
}

static uint8_t Control_IsValidWheelIndex(Control_WheelIndex_t wheel)
{
    return (wheel >= CONTROL_WHEEL_LF && wheel <= CONTROL_WHEEL_RB) ? 1u : 0u;
}

static DirectionalFF_t *Control_GetDirectionalFeedForward(Control_FF_Group_t group)
{
    switch (group)
    {
        case CONTROL_FF_GROUP_Y_LEFT:  return &s_ff_y_left;
        case CONTROL_FF_GROUP_Y_RIGHT: return &s_ff_y_right;
        case CONTROL_FF_GROUP_W_CCW:   return &s_ff_w_ccw;
        case CONTROL_FF_GROUP_W_CW:    return &s_ff_w_cw;
        case CONTROL_FF_GROUP_X_FORWARD_LOW:  return &s_ff_x_forward_low;
        case CONTROL_FF_GROUP_X_BACKWARD_LOW: return &s_ff_x_backward_low;
        default:                       return NULL;
    }
}

static uint8_t Control_SetDirectionalFeedForwardParam(DirectionalFF_t *ff,
                                                       Control_WheelIndex_t wheel,
                                                       Control_FF_Param_t param,
                                                       float value)
{
    if (ff == NULL) return 0u;

    switch (wheel)
    {
        case CONTROL_WHEEL_LF:
            if (param == CONTROL_FF_PARAM_KS) ff->ks_lf = value;
            else if (param == CONTROL_FF_PARAM_KV) ff->kv_lf = value;
            else return 0u;
            break;
        case CONTROL_WHEEL_RF:
            if (param == CONTROL_FF_PARAM_KS) ff->ks_rf = value;
            else if (param == CONTROL_FF_PARAM_KV) ff->kv_rf = value;
            else return 0u;
            break;
        case CONTROL_WHEEL_LB:
            if (param == CONTROL_FF_PARAM_KS) ff->ks_lb = value;
            else if (param == CONTROL_FF_PARAM_KV) ff->kv_lb = value;
            else return 0u;
            break;
        case CONTROL_WHEEL_RB:
            if (param == CONTROL_FF_PARAM_KS) ff->ks_rb = value;
            else if (param == CONTROL_FF_PARAM_KV) ff->kv_rb = value;
            else return 0u;
            break;
        default:
            return 0u;
    }

    return 1u;
}

static uint8_t Control_GetDirectionalFeedForwardParam(const DirectionalFF_t *ff,
                                                       Control_WheelIndex_t wheel,
                                                       float *ks,
                                                       float *kv)
{
    if (ff == NULL) return 0u;

    switch (wheel)
    {
        case CONTROL_WHEEL_LF:
            if (ks != NULL) *ks = ff->ks_lf;
            if (kv != NULL) *kv = ff->kv_lf;
            break;
        case CONTROL_WHEEL_RF:
            if (ks != NULL) *ks = ff->ks_rf;
            if (kv != NULL) *kv = ff->kv_rf;
            break;
        case CONTROL_WHEEL_LB:
            if (ks != NULL) *ks = ff->ks_lb;
            if (kv != NULL) *kv = ff->kv_lb;
            break;
        case CONTROL_WHEEL_RB:
            if (ks != NULL) *ks = ff->ks_rb;
            if (kv != NULL) *kv = ff->kv_rb;
            break;
        default:
            return 0u;
    }

    return 1u;
}

uint8_t Control_SetFeedForwardParam(Control_FF_Group_t group,
                                    Control_WheelIndex_t wheel,
                                    Control_FF_Param_t param,
                                    float value)
{
    uint8_t idx;
    uint8_t result = 1u;
    DirectionalFF_t *directional_ff;

    if (isnan(value) || isinf(value) ||
        value < 0.0f || value > SPEED_FF_PARAM_MAX)
    {
        return 0u;
    }

    if (!Control_IsValidWheelIndex(wheel))
    {
        return 0u;
    }

    if (group < CONTROL_FF_GROUP_SPD ||
        group > CONTROL_FF_GROUP_X_BACKWARD_LOW ||
        param < CONTROL_FF_PARAM_KS || param > CONTROL_FF_PARAM_KA)
    {
        return 0u;
    }

    if (param == CONTROL_FF_PARAM_KA &&
        group != CONTROL_FF_GROUP_SPD &&
        group != CONTROL_FF_GROUP_Y_LEFT &&
        group != CONTROL_FF_GROUP_Y_RIGHT)
    {
        return 0u;
    }

    idx = (uint8_t)wheel;
    directional_ff = Control_GetDirectionalFeedForward(group);

    __disable_irq();
    if (group == CONTROL_FF_GROUP_SPD)
    {
        switch (param)
        {
            case CONTROL_FF_PARAM_KS: s_speed_ff_ks[idx] = value; break;
            case CONTROL_FF_PARAM_KV: s_speed_ff_kv[idx] = value; break;
            case CONTROL_FF_PARAM_KA: s_speed_ff_ka[idx] = value; break;
            default: result = 0u; break;
        }
    }
    else if (param == CONTROL_FF_PARAM_KA)
    {
        if (group == CONTROL_FF_GROUP_Y_LEFT)
        {
            s_ff_y_left_ka[idx] = value;
        }
        else if (group == CONTROL_FF_GROUP_Y_RIGHT)
        {
            s_ff_y_right_ka[idx] = value;
        }
        else
        {
            result = 0u;
        }
    }
    else
    {
        result = Control_SetDirectionalFeedForwardParam(directional_ff, wheel, param, value);
    }
    __enable_irq();

    return result;
}

uint8_t Control_GetFeedForwardParam(Control_FF_Group_t group,
                                    Control_WheelIndex_t wheel,
                                    float *ks_out,
                                    float *kv_out,
                                    float *ka_out)
{
    uint8_t idx;
    uint8_t result = 1u;
    float ks_value = 0.0f;
    float kv_value = 0.0f;
    float ka_value = 0.0f;
    DirectionalFF_t *directional_ff;

    if (!Control_IsValidWheelIndex(wheel) ||
        group < CONTROL_FF_GROUP_SPD ||
        group > CONTROL_FF_GROUP_X_BACKWARD_LOW)
    {
        return 0u;
    }

    idx = (uint8_t)wheel;
    directional_ff = Control_GetDirectionalFeedForward(group);

    __disable_irq();
    if (group == CONTROL_FF_GROUP_SPD)
    {
        ks_value = s_speed_ff_ks[idx];
        kv_value = s_speed_ff_kv[idx];
        ka_value = s_speed_ff_ka[idx];
    }
    else
    {
        result = Control_GetDirectionalFeedForwardParam(directional_ff,
                                                        wheel,
                                                        &ks_value,
                                                        &kv_value);
        if (group == CONTROL_FF_GROUP_Y_LEFT)
        {
            ka_value = s_ff_y_left_ka[idx];
        }
        else if (group == CONTROL_FF_GROUP_Y_RIGHT)
        {
            ka_value = s_ff_y_right_ka[idx];
        }
    }
    __enable_irq();

    if (!result) return 0u;

    if (ks_out != NULL) *ks_out = ks_value;
    if (kv_out != NULL) *kv_out = kv_value;
    if (ka_out != NULL) *ka_out = ka_value;

    return 1u;
}

uint8_t Control_SetSpeedFeedForwardParam(Control_WheelIndex_t wheel,
                                         Control_SpeedFeedForwardParam_t param,
                                         float value)
{
    return Control_SetFeedForwardParam(CONTROL_FF_GROUP_SPD,
                                       wheel,
                                       (Control_FF_Param_t)param,
                                       value);
}

uint8_t Control_GetSpeedFeedForward(Control_WheelIndex_t wheel,
                                    float *ks_out,
                                    float *kv_out,
                                    float *ka_out)
{
    return Control_GetFeedForwardParam(CONTROL_FF_GROUP_SPD,
                                       wheel,
                                       ks_out,
                                       kv_out,
                                       ka_out);
}

uint8_t Control_SetLateralLowFeedForwardScale(Control_FF_Group_t group,
                                              Control_WheelIndex_t wheel,
                                              float scale)
{
    uint8_t idx;

    if (isnan(scale) || isinf(scale) || scale < 0.0f || scale > 5.0f)
    {
        return 0u;
    }

    if (!Control_IsValidWheelIndex(wheel))
    {
        return 0u;
    }

    if (group != CONTROL_FF_GROUP_Y_LEFT &&
        group != CONTROL_FF_GROUP_Y_RIGHT)
    {
        return 0u;
    }

    idx = (uint8_t)wheel;
    __disable_irq();
    if (group == CONTROL_FF_GROUP_Y_LEFT)
    {
        s_ff_y_left_low_scale[idx] = scale;
    }
    else
    {
        s_ff_y_right_low_scale[idx] = scale;
    }
    __enable_irq();

    return 1u;
}

float Control_GetLateralLowFeedForwardScale(Control_FF_Group_t group,
                                            Control_WheelIndex_t wheel)
{
    float scale = 1.0f;
    uint8_t idx;

    if (!Control_IsValidWheelIndex(wheel))
    {
        return scale;
    }

    idx = (uint8_t)wheel;
    __disable_irq();
    if (group == CONTROL_FF_GROUP_Y_LEFT)
    {
        scale = s_ff_y_left_low_scale[idx];
    }
    else if (group == CONTROL_FF_GROUP_Y_RIGHT)
    {
        scale = s_ff_y_right_low_scale[idx];
    }
    __enable_irq();

    return scale;
}

void Chassis_SolveForward(float v_lf, float v_rf, float v_lb, float v_rb,
                          float *vx_cm_s, float *vy_cm_s, float *wz_rad_s)
{
    Mecanum_SolveForward(v_lf, v_rf, v_lb, v_rb, MECANUM_K_CM, vx_cm_s, vy_cm_s, wz_rad_s);
}

// === 航向目标接口 ===
void Chassis_SetYawFree(void)
{
    __disable_irq();
    Control_CancelSpinSpd_NoIrq();
    s_yaw_mode = CHASSIS_YAW_FREE;
    s_chassis_wz = 0.0f;
    s_is_yaw_locked = 0;
    Control_ResetYawPidState();
    __enable_irq();
}

void Chassis_SetYawLock(float target_deg)
{
    __disable_irq();
    Control_CancelSpinSpd_NoIrq();
    s_yaw_mode = CHASSIS_YAW_LOCK;
    s_lock_yaw_target = Control_WrapAngle360Deg(target_deg);
    s_chassis_wz = 0.0f;
    s_is_yaw_locked = 1;
    Control_SelectYawPidProfile(s_lock_yaw_target);
    Control_ResetYawPidState();
    s_ctrl_mode = MODE_CHASSIS;
    __enable_irq();
}

void Chassis_SetYawRate(float wz_rad_s)
{
    __disable_irq();
    Control_CancelSpinSpd_NoIrq();
    s_yaw_mode = CHASSIS_YAW_RATE;
    s_chassis_wz = wz_rad_s;
    s_is_yaw_locked = 0;
    Control_ResetYawPidState();
    s_ctrl_mode = MODE_CHASSIS;
    __enable_irq();
}

Chassis_YawMode_t Chassis_GetYawMode(void)
{
    Chassis_YawMode_t mode;
    __disable_irq();
    mode = s_yaw_mode;
    __enable_irq();
    return mode;
}

float Chassis_GetYawTarget(void)
{
    float target;
    __disable_irq();
    target = s_lock_yaw_target;
    __enable_irq();
    return target;
}

void Control_ResetYawRatePidState_Public(void)
{
    __disable_irq();
    Control_ResetYawRatePidState();
    __enable_irq();
}

uint8_t Control_SetYawRatePidParam(Control_YawRatePidParam_t param, float value)
{
    switch (param)
    {
        case CONTROL_YRATE_PID_PARAM_KP:
        case CONTROL_YRATE_PID_PARAM_KI:
        case CONTROL_YRATE_PID_PARAM_KD:
            if (value < 0.0f) return 0u;
            break;

        case CONTROL_YRATE_PID_PARAM_MAX:
            if (value < 0.0f || value > 15.0f) return 0u;
            break;

        case CONTROL_YRATE_PID_PARAM_ILIM:
            if (value < 0.0f) return 0u;
            break;

        case CONTROL_YRATE_PID_PARAM_DZ:
            if (value < 0.0f || value > 0.2f) return 0u;
            break;

        default:
            return 0u;
    }

    __disable_irq();
    switch (param)
    {
        case CONTROL_YRATE_PID_PARAM_KP:   pid_yaw_rate.Kp = value; break;
        case CONTROL_YRATE_PID_PARAM_KI:   pid_yaw_rate.Ki = value; break;
        case CONTROL_YRATE_PID_PARAM_KD:   pid_yaw_rate.Kd = value; break;
        case CONTROL_YRATE_PID_PARAM_MAX:  pid_yaw_rate.max_output = value; break;
        case CONTROL_YRATE_PID_PARAM_ILIM: pid_yaw_rate.integral_limit = value; break;
        case CONTROL_YRATE_PID_PARAM_DZ:   pid_yaw_rate.dead_zone = value; break;
        default: break;
    }
    Control_ResetYawRatePidState();
    __enable_irq();

    return 1u;
}

void Control_GetYawRatePid(YawRate_PID_t *pid_out)
{
    if (pid_out == NULL) return;

    __disable_irq();
    *pid_out = pid_yaw_rate;
    __enable_irq();
}

void Control_GetYawRateDebug(float *wz_target_rad_s,
                              float *wz_feedback_rad_s,
                              float *wz_final_rad_s,
                              float *error_rad_s)
{
    float target;
    float feedback;
    float final;

    __disable_irq();
    target = g_control_wz_target_rad_s;
    feedback = g_control_wz_feedback_rad_s;
    final = g_control_wz_final_rad_s;
    __enable_irq();

    if (wz_target_rad_s != NULL) *wz_target_rad_s = target;
    if (wz_feedback_rad_s != NULL) *wz_feedback_rad_s = feedback;
    if (wz_final_rad_s != NULL) *wz_final_rad_s = final;
    if (error_rad_s != NULL) *error_rad_s = target - feedback;
}

void Control_GetSpinStartupBoostDebug(float *wz_boost_rad_s,
                                      float *wz_cmd_rad_s)
{
    float boost;
    float cmd;

    __disable_irq();
    boost = g_control_wz_boost_rad_s;
    cmd = g_control_wz_cmd_rad_s;
    __enable_irq();

    if (wz_boost_rad_s != NULL) *wz_boost_rad_s = boost;
    if (wz_cmd_rad_s != NULL) *wz_cmd_rad_s = cmd;
}

void Chassis_SetYawTarget(float target_deg)
{
    Chassis_SetYawLock(target_deg);
}

// 2. 初始化函数
void Heading_PID_Init(Heading_PID_t *pid, float kp, float ki, float kd, float max_out, float i_limit)
{
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->max_output = max_out;
    pid->integral_limit = i_limit;
    pid->dead_zone = 0.2f; // 默认 0.5度以内不调节
    
    pid->error_prev = 0.0f;
    pid->integral_sum = 0.0f;
}


// 初始化工具函数
void YawRate_PID_Init(YawRate_PID_t *pid, float kp, float ki, float kd,
                      float max_out, float i_limit, float dead_zone)
{
    if (pid == NULL) return;

    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->max_output = max_out;
    pid->integral_limit = i_limit;
    pid->dead_zone = dead_zone;
    pid->error_prev = 0.0f;
    pid->integral_sum = 0.0f;
}


void PID_Init(Speed_PID_t *pid, float kp, float ki, float kd, float max_out, float dead_zone)
{
    pid->Kp = kp;
    pid->Ki = ki;
    pid->Kd = kd;
    pid->max_output = max_out;
    pid->dead_zone  = dead_zone;
    
    // 同时也把历史状态清零，防止刚上电就乱跑
    pid->error_prev  = 0;
    pid->error_prev2 = 0;
    pid->output      = 0;
}

void PID_Reset(Speed_PID_t *pid)
{
    if (pid == NULL) return;

    pid->error_prev  = 0.0f;
    pid->error_prev2 = 0.0f;
    pid->output      = 0.0f;
}

static void PID_Reset_All(void)
{
    PID_Reset(&pid_lf);
    PID_Reset(&pid_rf);
    PID_Reset(&pid_lb);
    PID_Reset(&pid_rb);
}

static void Control_ResetSpeedPidState_NoIrq(void)
{
    PID_Reset_All();

    s_last_raw_target_lf = 0.0f;
    s_last_raw_target_rf = 0.0f;
    s_last_raw_target_lb = 0.0f;
    s_last_raw_target_rb = 0.0f;

    s_braking_lf = 0u;
    s_braking_rf = 0u;
    s_braking_lb = 0u;
    s_braking_rb = 0u;

    s_ramp_target_lf = 0.0f;
    s_ramp_target_rf = 0.0f;
    s_ramp_target_lb = 0.0f;
    s_ramp_target_rb = 0.0f;

    s_ff_target_lf = 0.0f;
    s_ff_target_rf = 0.0f;
    s_ff_target_lb = 0.0f;
    s_ff_target_rb = 0.0f;

    s_last_ff_accel_lf = 0.0f;
    s_last_ff_accel_rf = 0.0f;
    s_last_ff_accel_lb = 0.0f;
    s_last_ff_accel_rb = 0.0f;

    s_plateau_damp_lf = 0u;
    s_plateau_damp_rf = 0u;
    s_plateau_damp_lb = 0u;
    s_plateau_damp_rb = 0u;
}

void Control_ResetSpeedPidState(void)
{
    __disable_irq();
    Control_ResetSpeedPidState_NoIrq();
    __enable_irq();
}

static void Control_WriteDirectPwm(int16_t pwm_lf,
                                   int16_t pwm_rf,
                                   int16_t pwm_lb,
                                   int16_t pwm_rb)
{
    // Do not apply preload here: the requested signed PWM must reach the
    // driver unchanged so startup measurements remain repeatable.
    s_dbg_final_pwm_lf = (float)pwm_lf;
    s_dbg_final_pwm_rf = (float)pwm_rf;
    s_dbg_final_pwm_lb = (float)pwm_lb;
    s_dbg_final_pwm_rb = (float)pwm_rb;

    info_lf.current_pwm = (float)pwm_lf;
    info_rf.current_pwm = (float)pwm_rf;
    info_lb.current_pwm = (float)pwm_lb;
    info_rb.current_pwm = (float)pwm_rb;

    Motor_Set_PWM(pwm_lf, pwm_rf, pwm_lb, pwm_rb);
}

uint8_t Control_DirectPwmStart(int16_t pwm_lf,
                               int16_t pwm_rf,
                               int16_t pwm_lb,
                               int16_t pwm_rb,
                               uint16_t duration_ms)
{
    if (pwm_lf < -CONTROL_DIRECT_PWM_MAX || pwm_lf > CONTROL_DIRECT_PWM_MAX ||
        pwm_rf < -CONTROL_DIRECT_PWM_MAX || pwm_rf > CONTROL_DIRECT_PWM_MAX ||
        pwm_lb < -CONTROL_DIRECT_PWM_MAX || pwm_lb > CONTROL_DIRECT_PWM_MAX ||
        pwm_rb < -CONTROL_DIRECT_PWM_MAX || pwm_rb > CONTROL_DIRECT_PWM_MAX ||
        duration_ms < CONTROL_DIRECT_PWM_MIN_MS ||
        duration_ms > CONTROL_DIRECT_PWM_MAX_MS)
    {
        return 0u;
    }

    __disable_irq();
    s_direct_pwm.pwm_lf = pwm_lf;
    s_direct_pwm.pwm_rf = pwm_rf;
    s_direct_pwm.pwm_lb = pwm_lb;
    s_direct_pwm.pwm_rb = pwm_rb;
    s_direct_pwm.duration_ms = duration_ms;
    s_direct_pwm.start_ms = g_sys_ms;
    s_direct_pwm.active = 1u;
    Control_ResetSpeedPidState_NoIrq();
    __enable_irq();

    Control_WriteDirectPwm(pwm_lf, pwm_rf, pwm_lb, pwm_rb);
    return 1u;
}

void Control_DirectPwmStop(void)
{
    __disable_irq();
    s_direct_pwm.active = 0u;
    s_direct_pwm.pwm_lf = 0;
    s_direct_pwm.pwm_rf = 0;
    s_direct_pwm.pwm_lb = 0;
    s_direct_pwm.pwm_rb = 0;
    s_direct_pwm.duration_ms = 0u;
    Control_ResetSpeedPidState_NoIrq();
    __enable_irq();

    Control_WriteDirectPwm(0, 0, 0, 0);
}

uint8_t Control_DirectPwmIsActive(void)
{
    uint8_t active;

    __disable_irq();
    active = s_direct_pwm.active;
    __enable_irq();
    return active;
}

static uint8_t Control_UpdateDirectPwm(void)
{
    Control_DirectPwmState_t state;

    __disable_irq();
    state = s_direct_pwm;
    __enable_irq();

    if (!state.active)
    {
        return 0u;
    }

    if ((uint32_t)(g_sys_ms - state.start_ms) >= (uint32_t)state.duration_ms)
    {
        Control_DirectPwmStop();
        return 1u;
    }

    Control_WriteDirectPwm(state.pwm_lf,
                           state.pwm_rf,
                           state.pwm_lb,
                           state.pwm_rb);
    return 1u;
}

void Control_SetLatStartPulseEnable(uint8_t enable)
{
    uint8_t cancel_active_pulse = 0u;
    uint8_t direct_pwm_active = 0u;

    __disable_irq();
    s_lat_start_pulse_enable = enable ? 1u : 0u;

    /*
     * Synchronize the edge detector whenever the switch changes. Re-enabling
     * LATPULSE while VY is already nonzero must not look like a fresh start.
     */
    s_lat_start_last_vy_target = s_chassis_vy;

    if (!s_lat_start_pulse_enable && g_lat_start_active)
    {
        uint32_t elapsed_ms = (uint32_t)(g_sys_ms - g_lat_start_start_ms);

        g_lat_start_active = 0u;
        g_lat_start_elapsed_ms =
            (elapsed_ms < (uint32_t)LAT_START_PULSE_MS) ?
            elapsed_ms : (uint32_t)LAT_START_PULSE_MS;
        PID_Reset_All();
        direct_pwm_active = s_direct_pwm.active;
        cancel_active_pulse = 1u;
    }
    __enable_irq();

    if (cancel_active_pulse && !direct_pwm_active)
    {
        /*
         * OFF immediately releases START_PWM. Zero the held hardware command;
         * the next 10 ms control tick resumes the unchanged normal loop.
         */
        Control_WriteDirectPwm(0, 0, 0, 0);
    }
}

uint8_t Control_GetLatStartPulseEnable(void)
{
    uint8_t enable;

    __disable_irq();
    enable = s_lat_start_pulse_enable;
    __enable_irq();
    return enable;
}

void Control_ClearSpeedPidGains(void)
{
    __disable_irq();

    pid_lf.Kp = 0.0f;
    pid_lf.Ki = 0.0f;
    pid_lf.Kd = 0.0f;
    pid_rf.Kp = 0.0f;
    pid_rf.Ki = 0.0f;
    pid_rf.Kd = 0.0f;
    pid_lb.Kp = 0.0f;
    pid_lb.Ki = 0.0f;
    pid_lb.Kd = 0.0f;
    pid_rb.Kp = 0.0f;
    pid_rb.Ki = 0.0f;
    pid_rb.Kd = 0.0f;

    s_speed_pid_low0_kp = 0.0f;
    s_speed_pid_low0_ki = 0.0f;
    s_speed_pid_low0_kd = 0.0f;
    s_speed_pid_low1_kp = 0.0f;
    s_speed_pid_low1_ki = 0.0f;
    s_speed_pid_low1_kd = 0.0f;
    s_speed_pid_aggr_low0_kp = 0.0f;
    s_speed_pid_aggr_low0_ki = 0.0f;
    s_speed_pid_aggr_low0_kd = 0.0f;
    s_speed_pid_aggr_low1_kp = 0.0f;
    s_speed_pid_aggr_low1_ki = 0.0f;
    s_speed_pid_aggr_low1_kd = 0.0f;

    Control_ResetSpeedPidState_NoIrq();

    __enable_irq();
}


void App_Control_Init(void)
{
    Forward_Preload_Init();
    ShortMove_Reset_NoIrq();

    s_lat_start_pulse_enable = 1u;
    g_lat_start_active = 0u;
    g_lat_start_direction = 0;
    g_lat_start_armed = 1u;
    g_lat_start_start_ms = 0u;
    g_lat_start_elapsed_ms = 0u;
    g_lat_start_trigger_count = 0u;
    g_lat_start_pwm_lf = 0;
    g_lat_start_pwm_rf = 0;
    g_lat_start_pwm_lb = 0;
    g_lat_start_pwm_rb = 0;
    s_lat_start_last_vy_target = 0.0f;

    //        顺序(变量名,      Kp,    Ki,   Kd,   Max,  DeadZone)
    /**/PID_Init(&pid_lf,      100.35f, 1.83f, 0.0f, 5000,  0);
    /**/PID_Init(&pid_rf,      76.25f, 1.36f, 0.0f, 5000,  0);
    /**/PID_Init(&pid_lb,      100.35f, 1.83f, 0.0f, 5000,  0);
    /**/PID_Init(&pid_rb,      100.35f, 2.44f, 0.0f, 5000,  0);

    // 初始化系统参数 (目标全部先置 0)
    info_lf.target_speed = 0; info_lf.current_speed = 0;
    info_rf.target_speed = 0; info_rf.current_speed = 0;
    info_lb.target_speed = 0; info_lb.current_speed = 0;
    info_rb.target_speed = 0; info_rb.current_speed = 0;

    s_last_raw_target_lf = 0.0f;
    s_last_raw_target_rf = 0.0f;
    s_last_raw_target_lb = 0.0f;
    s_last_raw_target_rb = 0.0f;
    s_last_ff_accel_lf = 0.0f;
    s_last_ff_accel_rf = 0.0f;
    s_last_ff_accel_lb = 0.0f;
    s_last_ff_accel_rb = 0.0f;
    s_plateau_damp_lf = 0u;
    s_plateau_damp_rf = 0u;
    s_plateau_damp_lb = 0u;
    s_plateau_damp_rb = 0u;
    s_braking_lf = 0u;
    s_braking_rf = 0u;
    s_braking_lb = 0u;
    s_braking_rb = 0u;

    // === 新增：航向环 PID 参数初始化 ===
    // 参数说明：
    // Kp=0.1: 误差10度 -> 输出 1.0 rad/s (约57度/秒) 的转速
    // Ki=0.0: 暂时不用积分，防止超调
    // Kd=0.0: 暂时不用微分
    // Max=2.0: 最大允许转速 2.0 rad/s (约115度/秒)
    // ILim=0.5: 积分限幅
    // Heading_PID_Init(&pid_yaw, 0.15f, 0.0f, 0.0f, 2.0f, 1.0f);
    Heading_PID_Init(&pid_yaw, 0.15f, 0.008f, 0.02f, 2.0f, 1.0f);
    YawRate_PID_Init(&pid_yaw_rate,
                     CHASSIS_YAW_RATE_PID_KP,
                     CHASSIS_YAW_RATE_PID_KI,
                     CHASSIS_YAW_RATE_PID_KD,
                     CHASSIS_YAW_RATE_PID_MAX_RAD_S,
                     CHASSIS_YAW_RATE_PID_I_LIMIT,
                     CHASSIS_YAW_RATE_PID_DEADZONE_RAD_S);
    s_yaw_mode = CHASSIS_YAW_LOCK;
    s_lock_yaw_target = CHASSIS_DEFAULT_YAW_TARGET_DEG;
    s_chassis_wz = 0.0f;
    s_is_yaw_locked = 1;
    Control_ResetYawPidState();
}




/**
 * @brief 一阶低通滤波函数
 * @param new_val 当前采样到的原始值
 * @param prev_val 上一次滤波后的值（指针）
 * @return 滤波后的新值
 * 
 */
// 滤波系数 (0.0 ~ 1.0)
// 1.0 = 不滤波（完全信任新值）
// 0.3 = 强滤波（数据平滑，但滞后大）
// 0.6 = 推荐折中值
// #define SPEED_FILTER_ALPHA  1.0f
#define SPEED_FILTER_ALPHA  0.20f


float Low_Pass_Filter(float new_val, float *prev_val)
{
    // 核心公式：out = α * new + (1-α) * old
    float filtered_val = (SPEED_FILTER_ALPHA * new_val) + ((1.0f - SPEED_FILTER_ALPHA) * (*prev_val));
    
    // 更新历史值，供下一次使用
    *prev_val = filtered_val;
    
    return filtered_val;
}



// 【新增】定义全局锁轴标志：0=不锁(斜向), 1=锁X轴, 2=锁Y轴
uint8_t g_pos_locked_axis = 0; 

//==================================================================
static void ShortMove_Reset_NoIrq(void)
{
    s_short_move_plan = (ShortMovePlan_t){0};
}

static void ShortMove_Reset(void)
{
    __disable_irq();
    ShortMove_Reset_NoIrq();
    __enable_irq();
}

static uint8_t ShortMove_IsActive(void)
{
    uint8_t active;

    __disable_irq();
    active = s_short_move_plan.active;
    __enable_irq();
    return active;
}

static float ShortMove_EffectiveDistance(float err_x_map, float err_y_map)
{
    if (g_pos_locked_axis == 1) return fabsf(err_x_map);
    if (g_pos_locked_axis == 2) return fabsf(err_y_map);
    return sqrtf(err_x_map * err_x_map + err_y_map * err_y_map);
}

static void ShortMove_SelectParams_NoIrq(float err_x_map, float err_y_map)
{
    float dir_x_map = err_x_map;
    float dir_y_map = err_y_map;
    float yaw_map_rad;
    float body_x;
    float body_y;
    float configured_min;

    if (g_pos_locked_axis == 1) dir_y_map = 0.0f;
    else if (g_pos_locked_axis == 2) dir_x_map = 0.0f;

    // 用目标下发瞬间的主要车体输出方向选一次参数，本次运动中不再切换。
    yaw_map_rad = g_odom.yaw_rad + (M_PI / 2.0f);
    body_x = dir_x_map * cosf(yaw_map_rad) + dir_y_map * sinf(yaw_map_rad);
    body_y = -dir_x_map * sinf(yaw_map_rad) + dir_y_map * cosf(yaw_map_rad);

    if (fabsf(body_x) >= fabsf(body_y)) {
        s_short_move_plan.min_speed_cm_s = SHORT_MOVE_LONG_MIN_SPEED_CM_S;
        s_short_move_plan.max_speed_cm_s = SHORT_MOVE_LONG_MAX_SPEED_CM_S;
        s_short_move_plan.accel_cm_s2 = SHORT_MOVE_LONG_ACCEL_CM_S2;
        s_short_move_plan.decel_cm_s2 = SHORT_MOVE_LONG_DECEL_CM_S2;
        s_short_move_plan.reserve_cm = SHORT_MOVE_LONG_RESERVE_CM;
    } else {
        s_short_move_plan.min_speed_cm_s = SHORT_MOVE_LAT_MIN_SPEED_CM_S;
        s_short_move_plan.max_speed_cm_s = SHORT_MOVE_LAT_MAX_SPEED_CM_S;
        s_short_move_plan.accel_cm_s2 = SHORT_MOVE_LAT_ACCEL_CM_S2;
        s_short_move_plan.decel_cm_s2 = SHORT_MOVE_LAT_DECEL_CM_S2;
        s_short_move_plan.reserve_cm = SHORT_MOVE_LAT_RESERVE_CM;
    }

    // 既有 POS MIN 仍可把最低速度调高，但短距离不会低于已验证的 10 cm/s。
    configured_min = s_pos_min_speed_cm_s;
    if (configured_min > s_short_move_plan.min_speed_cm_s) {
        s_short_move_plan.min_speed_cm_s = configured_min;
    }

    // 保留 g_pos_param.max_speed 作为位置环总上限，不改变该全局参数的含义。
    if (g_pos_param.max_speed < s_short_move_plan.max_speed_cm_s) {
        s_short_move_plan.max_speed_cm_s = g_pos_param.max_speed;
    }
    if (s_short_move_plan.max_speed_cm_s < 0.0f) {
        s_short_move_plan.max_speed_cm_s = 0.0f;
    }
    if (s_short_move_plan.min_speed_cm_s > s_short_move_plan.max_speed_cm_s) {
        s_short_move_plan.min_speed_cm_s = s_short_move_plan.max_speed_cm_s;
    }
}

static void ShortMove_Init_NoIrq(float target_x_cm,
                                  float target_y_cm,
                                  uint8_t allow_speed_plan)
{
    float err_x_map = target_x_cm - g_odom.x_cm;
    float err_y_map = target_y_cm - g_odom.y_cm;
    float usable_dist;
    float peak_sq;

    ShortMove_Reset_NoIrq();
    s_short_move_plan.total_dist_cm =
        ShortMove_EffectiveDistance(err_x_map, err_y_map);

    // 目标类型只在下发时锁存；普通 Move_To() 和零距离目标保持原逻辑。
    if (!allow_speed_plan ||
        s_short_move_plan.total_dist_cm <= 0.0f) {
        return;
    }

    ShortMove_SelectParams_NoIrq(err_x_map, err_y_map);

    // 长距离前段完全沿用原位置环，只预先锁存末段规划，避免运行中改变任务类型。
    if (s_short_move_plan.total_dist_cm > SHORT_MOVE_MAX_DIST_CM) {
        s_short_move_plan.long_finish_armed = 1u;
        s_short_move_plan.peak_speed_cm_s = s_short_move_plan.max_speed_cm_s;
        return;
    }

    s_short_move_plan.active = 1u;

    usable_dist = s_short_move_plan.total_dist_cm - s_short_move_plan.reserve_cm;
    if (usable_dist < 0.0f) usable_dist = 0.0f;

    // 从最低稳定速度出发并以最低稳定速度结束；达到上限时自然形成梯形段。
    peak_sq = s_short_move_plan.min_speed_cm_s * s_short_move_plan.min_speed_cm_s;
    if ((s_short_move_plan.accel_cm_s2 + s_short_move_plan.decel_cm_s2) > 0.0f) {
        peak_sq += 2.0f * s_short_move_plan.accel_cm_s2 *
                   s_short_move_plan.decel_cm_s2 * usable_dist /
                   (s_short_move_plan.accel_cm_s2 + s_short_move_plan.decel_cm_s2);
    }

    s_short_move_plan.peak_speed_cm_s = sqrtf(peak_sq);
    if (s_short_move_plan.peak_speed_cm_s > s_short_move_plan.max_speed_cm_s) {
        s_short_move_plan.peak_speed_cm_s = s_short_move_plan.max_speed_cm_s;
    }
    if (s_short_move_plan.peak_speed_cm_s < s_short_move_plan.min_speed_cm_s) {
        s_short_move_plan.peak_speed_cm_s = s_short_move_plan.min_speed_cm_s;
    }

    s_short_move_plan.current_speed_cm_s = s_short_move_plan.min_speed_cm_s;
    s_short_move_plan.brake_speed_cm_s = s_short_move_plan.peak_speed_cm_s;
}

static void ShortMove_TryStartLongFinish(float remain_dist_cm,
                                         float command_speed_cm_s,
                                         float measured_speed_cm_s)
{
    float position_speed_limit;
    float safety_speed_cm_s;
    float entry_speed_cm_s;
    float required_entry_dist_cm;

    if (!s_short_move_plan.long_finish_armed ||
        s_short_move_plan.active) {
        return;
    }

    position_speed_limit = g_pos_param.max_speed;
    if (position_speed_limit < 0.0f) position_speed_limit = 0.0f;
    if (command_speed_cm_s > position_speed_limit) {
        command_speed_cm_s = position_speed_limit;
    }

    // 正常在最后 30 cm 接管；高车速时按两段制动距离自动提前，避免为了干脆而过冲。
    safety_speed_cm_s = command_speed_cm_s;
    if (measured_speed_cm_s > safety_speed_cm_s) {
        safety_speed_cm_s = measured_speed_cm_s;
    }
    required_entry_dist_cm = s_short_move_plan.reserve_cm +
                             LONG_MOVE_FINISH_SAFETY_MARGIN_CM;
    if (s_short_move_plan.peak_speed_cm_s > s_short_move_plan.min_speed_cm_s &&
        s_short_move_plan.decel_cm_s2 > 0.0f) {
        required_entry_dist_cm +=
            (s_short_move_plan.peak_speed_cm_s * s_short_move_plan.peak_speed_cm_s -
             s_short_move_plan.min_speed_cm_s * s_short_move_plan.min_speed_cm_s) /
            (2.0f * s_short_move_plan.decel_cm_s2);
    }
    if (safety_speed_cm_s > s_short_move_plan.peak_speed_cm_s) {
        required_entry_dist_cm +=
            (safety_speed_cm_s * safety_speed_cm_s -
             s_short_move_plan.peak_speed_cm_s * s_short_move_plan.peak_speed_cm_s) /
            (2.0f * LONG_MOVE_HANDOFF_DECEL_CM_S2);
    }
    if (required_entry_dist_cm < LONG_MOVE_FINISH_ENTRY_DIST_CM) {
        required_entry_dist_cm = LONG_MOVE_FINISH_ENTRY_DIST_CM;
    }
    if (remain_dist_cm > required_entry_dist_cm) {
        return;
    }

    // 从原目标/实测速度中较大的安全值连续接入，再收敛到末段最高速度。
    entry_speed_cm_s = measured_speed_cm_s;
    if (entry_speed_cm_s > position_speed_limit) {
        entry_speed_cm_s = position_speed_limit;
    }
    if (command_speed_cm_s > entry_speed_cm_s) {
        entry_speed_cm_s = command_speed_cm_s;
    }
    if (entry_speed_cm_s < s_short_move_plan.min_speed_cm_s) {
        entry_speed_cm_s = s_short_move_plan.min_speed_cm_s;
    }

    s_short_move_plan.current_speed_cm_s = entry_speed_cm_s;
    s_short_move_plan.brake_speed_cm_s = s_short_move_plan.peak_speed_cm_s;
    s_short_move_plan.long_finish_armed = 0u;
    s_short_move_plan.long_finish_active = 1u;
    s_short_move_plan.active = 1u;
}

static float ShortMove_UpdateSpeed(float remain_dist_cm)
{
    float brake_dist;
    float brake_sq;
    float target_speed;
    float step;
    float decel_cm_s2;

    if (!s_short_move_plan.active) return 0.0f;

    brake_dist = remain_dist_cm - s_short_move_plan.reserve_cm;
    if (brake_dist < 0.0f) brake_dist = 0.0f;

    brake_sq = s_short_move_plan.min_speed_cm_s * s_short_move_plan.min_speed_cm_s +
               2.0f * s_short_move_plan.decel_cm_s2 * brake_dist;
    s_short_move_plan.brake_speed_cm_s = sqrtf(brake_sq);
    if (s_short_move_plan.brake_speed_cm_s > s_short_move_plan.peak_speed_cm_s) {
        s_short_move_plan.brake_speed_cm_s = s_short_move_plan.peak_speed_cm_s;
    }
    if (s_short_move_plan.brake_speed_cm_s < s_short_move_plan.min_speed_cm_s) {
        s_short_move_plan.brake_speed_cm_s = s_short_move_plan.min_speed_cm_s;
    }

    target_speed = s_short_move_plan.brake_speed_cm_s;
    if (target_speed > s_short_move_plan.current_speed_cm_s) {
        step = s_short_move_plan.accel_cm_s2 * SHORT_MOVE_DT_S;
        s_short_move_plan.current_speed_cm_s += step;
        if (s_short_move_plan.current_speed_cm_s > target_speed) {
            s_short_move_plan.current_speed_cm_s = target_speed;
        }
    } else if (target_speed < s_short_move_plan.current_speed_cm_s) {
        decel_cm_s2 = s_short_move_plan.decel_cm_s2;
        if (s_short_move_plan.long_finish_active &&
            s_short_move_plan.current_speed_cm_s > s_short_move_plan.peak_speed_cm_s) {
            decel_cm_s2 = LONG_MOVE_HANDOFF_DECEL_CM_S2;
        }
        step = decel_cm_s2 * SHORT_MOVE_DT_S;
        s_short_move_plan.current_speed_cm_s -= step;
        if (s_short_move_plan.current_speed_cm_s < target_speed) {
            s_short_move_plan.current_speed_cm_s = target_speed;
        }
    }

    if (s_short_move_plan.current_speed_cm_s < s_short_move_plan.min_speed_cm_s) {
        s_short_move_plan.current_speed_cm_s = s_short_move_plan.min_speed_cm_s;
    }
    return s_short_move_plan.current_speed_cm_s;
}

static void ShortMove_DebugOutput(float remain_dist_cm,
                                  float vx_body_cm_s,
                                  float vy_body_cm_s)
{
    ShortMovePlan_t plan;
    uint8_t debug_mode;
    char message[160];

    // 关闭时在格式化前直接返回，不占用串口带宽和浮点格式化时间。
    if (!Debug_Is_Channel_Open(DBG_CH_SHORT_MOVE)) return;

    __disable_irq();
    if ((uint32_t)(g_sys_ms - s_short_move_plan.last_debug_ms) <
        SHORT_MOVE_DEBUG_PERIOD_MS) {
        __enable_irq();
        return;
    }
    s_short_move_plan.last_debug_ms = g_sys_ms;
    plan = s_short_move_plan;
    __enable_irq();

    // mode: 0=原位置环，1=短距离规划，2=长距离末段规划。
    debug_mode = plan.active ? (plan.long_finish_active ? 2u : 1u) : 0u;

    snprintf(message, sizeof(message),
             "SHORT,%u,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f\r\n",
             (unsigned int)debug_mode,
             plan.total_dist_cm,
             remain_dist_cm,
             plan.peak_speed_cm_s,
             plan.brake_speed_cm_s,
             plan.current_speed_cm_s,
             vx_body_cm_s,
             vy_body_cm_s);
    WirelessUart_WriteString(message);
}

uint8_t Control_SetPositionMinSpeed(float cm_s)
{
    if (isnan(cm_s) || isinf(cm_s) || cm_s < 0.0f) return 0u;

    __disable_irq();
    s_pos_min_speed_cm_s = cm_s;
    __enable_irq();

    return 1u;
}

float Control_GetPositionMinSpeed(void)
{
    float cm_s;

    __disable_irq();
    cm_s = s_pos_min_speed_cm_s;
    __enable_irq();

    return cm_s;
}

void Control_SetPositionMinSpeedActive(uint8_t active)
{
    __disable_irq();
    s_pos_min_speed_active = active ? 1u : 0u;
    __enable_irq();
}

uint8_t Control_GetPositionMinSpeedActive(void)
{
    uint8_t active;

    __disable_irq();
    active = s_pos_min_speed_active;
    __enable_irq();

    return active;
}

static void Move_To_Internal(float x, float y, uint8_t min_speed_active)
{
    __disable_irq();
    s_pos_min_speed_active = min_speed_active ? 1u : 0u;
    s_target_x_cm = x;
    s_target_y_cm = y;
    ShortMove_Init_NoIrq(x, y, min_speed_active);
    
    // 积分清零保持不变（切段换线，历史积分作废）
    s_pos_err_sum_x = 0; 
    s_pos_err_sum_y = 0;
    
    // 【核心修复：消除微分冲击】
    // 将 last_err 初始化为当前的真实误差，使得切点后第一拍的 D项输出为 0
    s_pos_last_err_x = x - g_odom.x_cm;
    s_pos_last_err_y = y - g_odom.y_cm;
    
    s_pos_mode_active = 1; // 激活位置环
    
    // 同时也激活底盘模式
    Chassis_Enable(1);
    __enable_irq();
}

// 普通位置闭环：供校准、视觉微调等精细移动使用，不启用最低速度限制。
void Move_To(float x, float y)
{
    Move_To_Internal(x, y, 0u);
}

// MOV/NAV 位置闭环：启用统一的最低速度限制。
void Move_To_WithMinSpeed(float x, float y)
{
    Move_To_Internal(x, y, 1u);
}

// 当底盘发生强制对表/瞬移时，调用此函数重置位置环 PID，防止“灵魂出窍”导致暴冲
void Control_Notify_Odometry_Jump(float new_x, float new_y)
{
    __disable_irq();
    ShortMove_Reset_NoIrq();
    // 清空 PID 积分
    s_pos_err_sum_x = 0; 
    s_pos_err_sum_y = 0;
    s_pos_last_err_x = 0; 
    s_pos_last_err_y = 0;

    // 如果正在跑位置模式，重置目标为当前点，防止抽搐
    if (s_pos_mode_active) {
        s_target_x_cm = new_x;
        s_target_y_cm = new_y;
    }
    __enable_irq();
}

// 停止指令
void Move_Stop(void)
{
    ShortMove_Reset();
    s_pos_min_speed_active = 0u;
    s_pos_mode_active = 0;
    g_pos_locked_axis = 0; // 【新增】停车时安全解除锁轴
    s_pos_err_sum_x = 0.0f;
    s_pos_err_sum_y = 0.0f;
    s_pos_last_err_x = 0.0f;
    s_pos_last_err_y = 0.0f;
    Chassis_ClearTarget();
}

void Control_GetPositionDebug(float *target_x_cm,
                              float *target_y_cm,
                              float *odom_x_cm,
                              float *odom_y_cm,
                              float *err_x_cm,
                              float *err_y_cm,
                              float *dist_cm,
                              uint8_t *active)
{
    float tx;
    float ty;
    float ox;
    float oy;
    uint8_t act;

    __disable_irq();
    tx = s_target_x_cm;
    ty = s_target_y_cm;
    ox = g_odom.x_cm;
    oy = g_odom.y_cm;
    act = s_pos_mode_active;
    __enable_irq();

    float ex = tx - ox;
    float ey = ty - oy;
    float dist = sqrtf(ex * ex + ey * ey);

    if (target_x_cm != NULL) *target_x_cm = tx;
    if (target_y_cm != NULL) *target_y_cm = ty;
    if (odom_x_cm != NULL) *odom_x_cm = ox;
    if (odom_y_cm != NULL) *odom_y_cm = oy;
    if (err_x_cm != NULL) *err_x_cm = ex;
    if (err_y_cm != NULL) *err_y_cm = ey;
    if (dist_cm != NULL) *dist_cm = dist;
    if (active != NULL) *active = act;
}
// 通用位置 PID 计算器 (输入误差，输出速度)
// 【修改】平滑前馈衰减 + 微积分兜底
static float Pos_PID_Calc(float error, float *sum_err, float *last_err)
{
    float abs_err = fabsf(error);
    
    // 1.【修改】条件积分累加（近距离开启，提供"爬坡"力量克服静摩擦）
    if (abs_err < 15.0f && abs_err > g_pos_param.dist_tolerance * 0.5f) { 
        // 仅在 [死区/2, 15cm] 区间累加，太远不累加防饱和，太近不累加防过冲
        *sum_err += error;
    } else if (abs_err <= g_pos_param.dist_tolerance * 0.5f) {
        // 进入半死区后逐步衰减积分，防止停车后积分残留导致蠕动
        *sum_err *= 0.8f;
    } else {
        *sum_err = 0.0f; 
    }
    
    // 积分限幅
    if (*sum_err > g_pos_param.i_limit) *sum_err = g_pos_param.i_limit;
    else if (*sum_err < -g_pos_param.i_limit) *sum_err = -g_pos_param.i_limit;
    
    // 2. 计算各项
    float p_out = g_pos_param.kp * error;
    float i_out = g_pos_param.ki * (*sum_err);
    float d_out = g_pos_param.kd * (error - *last_err);
    
    *last_err = error; 
    
    float out = p_out + i_out + d_out;

    // 3.【核心修改】平滑前馈衰减（替代粗暴的阶跃函数）
    //    在 [dist_tolerance, FF_RAMP_DIST] 区间做线性插值
    #define MIN_FF_FAR    19.8f   // 远距离前馈保底
    #define MIN_FF_NEAR    0.0f   // 【修改点】：改成0，防止接近终点时产生速度阶跃
    #define FF_RAMP_DIST  20.0f   // 前馈开始衰减的距离 (cm)
    
    if (abs_err > g_pos_param.dist_tolerance) {
        // 线性插值: ratio=0 → MIN_FF_NEAR, ratio=1 → MIN_FF_FAR
        float ratio = (abs_err - g_pos_param.dist_tolerance) 
                     / (FF_RAMP_DIST - g_pos_param.dist_tolerance);
        if (ratio > 1.0f) ratio = 1.0f;
        if (ratio < 0.0f) ratio = 0.0f;
        
        // 接近死区时，保底前馈推力会平滑衰减到0
        float min_ff = MIN_FF_NEAR + (MIN_FF_FAR - MIN_FF_NEAR) * ratio;
        
        // 如果 PID 算出的推力小于静摩擦保底，强行顶上
        if (out > 0.0f && out < min_ff) out = min_ff;
        else if (out < 0.0f && out > -min_ff) out = -min_ff;
    } else {
        // 进入容忍度死区，彻底切断动力
        out = 0.0f;
    }

    return out;
}
// ================== 位置环核心逻辑 ==================
// ================== 4. 位置环更新 (10ms) ==================
void Position_Loop_Update(void)
{
    if (s_pos_mode_active == 0) return;

    // 1. 计算地图系误差 (Map Frame Error)
    float err_x_map = s_target_x_cm - g_odom.x_cm;
    float err_y_map = s_target_y_cm - g_odom.y_cm;
    
    // 【修改】降维到达判定 (替换掉原来的 float dist = sqrtf(...) 那行) [cite: 88, 89]
    float dist;
    if (g_pos_locked_axis == 1) {
        dist = fabsf(err_x_map); // 锁X时，完全无视Y轴漂移
    } else if (g_pos_locked_axis == 2) {
        dist = fabsf(err_y_map); // 锁Y时，完全无视X轴漂移
    } else {
        dist = sqrtf(err_x_map*err_x_map + err_y_map*err_y_map); // 传统2D判定
    }
    
    // 2. 到达判定
    if (dist < g_pos_param.dist_tolerance)
    {
        // 到达只结束内部规划器；原位置任务、锁轴和上层可见状态仍由既有逻辑维护。
        ShortMove_Reset();
        Position_BrakeOnly();
        return;
    }

    // 3. PID 计算 -> 得到地图系下的期望速度 (V_map)
    float v_map_x = Pos_PID_Calc(err_x_map, &s_pos_err_sum_x, &s_pos_last_err_x);
    float v_map_y = Pos_PID_Calc(err_y_map, &s_pos_err_sum_y, &s_pos_last_err_y);

    // ===== 【核心修复 2：赋予锁轴真正的约束力，杜绝斜行】 =====
    if (g_pos_locked_axis == 1) {
        v_map_y = 0.0f;          // 锁X时，彻底斩断Y轴漂移调节
        s_pos_err_sum_y = 0.0f;  // 清空Y轴积分，防止解锁后暴冲
    } else if (g_pos_locked_axis == 2) {
        v_map_x = 0.0f;          // 锁Y时，彻底斩断X轴漂移调节
        s_pos_err_sum_x = 0.0f;
    }
    // ==========================================================

    // 4. 速度大小生成：短距离全程规划；长距离只在锁存的末段内规划。
    float v_mag = sqrtf(v_map_x*v_map_x + v_map_y*v_map_y);
    float measured_v_mag = sqrtf(g_odom.vx_global * g_odom.vx_global +
                                 g_odom.vy_global * g_odom.vy_global);
    ShortMove_TryStartLongFinish(dist, v_mag, measured_v_mag);
    uint8_t position_plan_active = ShortMove_IsActive();
    if (position_plan_active)
    {
        float dir_x_map = err_x_map;
        float dir_y_map = err_y_map;
        float plan_speed = ShortMove_UpdateSpeed(dist);
        float dir_mag;

        if (g_pos_locked_axis == 1) dir_y_map = 0.0f;
        else if (g_pos_locked_axis == 2) dir_x_map = 0.0f;

        dir_mag = sqrtf(dir_x_map * dir_x_map + dir_y_map * dir_y_map);
        if (dir_mag > 0.001f) {
            float scale = plan_speed / dir_mag;
            v_map_x = dir_x_map * scale;
            v_map_y = dir_y_map * scale;
        } else {
            v_map_x = 0.0f;
            v_map_y = 0.0f;
        }
    }
    else if (v_mag > g_pos_param.max_speed)
    {
        float scale = g_pos_param.max_speed / v_mag;
        v_map_x *= scale;
        v_map_y *= scale;
    }

    // Only MOV/NAV targets opt in to avoiding the chassis low-speed region.
    if (!position_plan_active &&
        (s_pos_min_speed_active == 1u) &&
        (dist > g_pos_param.dist_tolerance))
    {
        const float speed_epsilon = 0.001f;
        float min_speed = Control_GetPositionMinSpeed();

        if (min_speed > g_pos_param.max_speed)
        {
            min_speed = g_pos_param.max_speed;
        }

        v_mag = sqrtf(v_map_x*v_map_x + v_map_y*v_map_y);
        if ((min_speed > 0.0f) &&
            (v_mag > speed_epsilon) &&
            (v_mag < min_speed))
        {
            float scale = min_speed / v_mag;
            v_map_x *= scale;
            v_map_y *= scale;
        }
        else if ((min_speed > 0.0f) && (v_mag <= speed_epsilon))
        {
            float err_mag = sqrtf(err_x_map*err_x_map + err_y_map*err_y_map);
            if (err_mag > speed_epsilon)
            {
                float scale = min_speed / err_mag;
                v_map_x = err_x_map * scale;
                v_map_y = err_y_map * scale;
            }
        }
    }
    
    // 5. 【逆坐标变换】Map -> Body
    //    正变换：Map = Body + 90
    //    逆变换：Body = Map - 90
    //    我们把 v_map 投影回 body 坐标系
    
    float yaw_map_rad = g_odom.yaw_rad + (M_PI / 2.0f);
    float cos_a = cosf(yaw_map_rad);
    float sin_a = sinf(yaw_map_rad);

    // 旋转 -yaw_map
    // Vx_body =  Vx_map * cos + Vy_map * sin
    // Vy_body = -Vx_map * sin + Vy_map * cos
    float v_body_x =  v_map_x * cos_a + v_map_y * sin_a;
    float v_body_y = -v_map_x * sin_a + v_map_y * cos_a;

    // ShortMove_DebugOutput(dist, v_body_x, v_body_y);  // 比赛模式：关闭短距离控制波形。

    if (Debug_Is_Channel_Open(DBG_CH_POS)) {
    static uint32_t s_last_pos_dbg_ms = 0;

    if ((uint32_t)(g_sys_ms - s_last_pos_dbg_ms) >= 100U) {
        char dbg[256];

        s_last_pos_dbg_ms = g_sys_ms;

        sprintf(dbg,
                "[POS] act=%d lock=%d min=%d tgt=(%.1f,%.1f) odom=(%.1f,%.1f) err=(%.2f,%.2f) dist=%.2f vmap=(%.2f,%.2f) vbody=(%.2f,%.2f) yaw=%.1f\r\n",
                s_pos_mode_active,
                g_pos_locked_axis,
                s_pos_min_speed_active,
                s_target_x_cm,
                s_target_y_cm,
                g_odom.x_cm,
                g_odom.y_cm,
                err_x_map,
                err_y_map,
                dist,
                v_map_x,
                v_map_y,
                v_body_x,
                v_body_y,
                App_IMU660RA_GetYawDeg());

        // WirelessUart_WriteString(dbg);  // 比赛模式：关闭位置环高频详情。
    }
}

    // 6. 输出到底盘 (纯数学推导，无需手动加负号补丁)
    Chassis_SetVX(v_body_x);
    Chassis_SetVY(v_body_y);
}

//===============================位置闭环===============================================


/**
 * @brief 速度更新，用于实现速度闭环
 * 
 */
/**
 * @brief 速度更新，用于实现速度闭环（10ms 周期）
 */
// 航向模式在文件头部维护；默认 LOCK0，FREE/RATE 由显式接口切换
// Speed_Loop_Update 只在 CHASSIS_YAW_LOCK 下调用航向 PID

typedef struct {
    Control_Mode_t mode;
    float vx;
    float vy;
    float wz_user;
    float max_ws;
    Chassis_YawMode_t yaw_mode;
    float yaw_target;
} Control_ChassisSnapshot_t;

typedef struct {
    float lf;
    float rf;
    float lb;
    float rb;
} Control_WheelPwm_t;

static uint8_t Control_LateralStartWheelsStopped(void)
{
    return (fabsf(info_lf.current_speed) < LAT_START_WHEEL_STOP_CM_S &&
            fabsf(info_rf.current_speed) < LAT_START_WHEEL_STOP_CM_S &&
            fabsf(info_lb.current_speed) < LAT_START_WHEEL_STOP_CM_S &&
            fabsf(info_rb.current_speed) < LAT_START_WHEEL_STOP_CM_S) ? 1u : 0u;
}

static void Control_LateralStartPrint(const char *event_name,
                                      const char *direction_name,
                                      uint32_t duration_ms)
{
    char message[128];

    snprintf(message, sizeof(message),
             "LAT_START %s DIR=%s PWM LF=%d RF=%d LB=%d RB=%d DURATION=%lums\r\n",
             event_name,
             direction_name,
             (int)g_lat_start_pwm_lf,
             (int)g_lat_start_pwm_rf,
             (int)g_lat_start_pwm_lb,
             (int)g_lat_start_pwm_rb,
             (unsigned long)duration_ms);
    // WirelessUart_WriteString(message);  // 比赛模式：关闭横移脉冲参数详情。
}

static void Control_LateralStartBegin(int8_t direction)
{
    const char *direction_name;

    g_lat_start_direction = direction;
    if (direction > 0)
    {
        direction_name = "LEFT";
        g_lat_start_pwm_lf = LAT_START_LEFT_PWM_LF;
        g_lat_start_pwm_rf = LAT_START_LEFT_PWM_RF;
        g_lat_start_pwm_lb = LAT_START_LEFT_PWM_LB;
        g_lat_start_pwm_rb = LAT_START_LEFT_PWM_RB;
    }
    else
    {
        direction_name = "RIGHT";
        g_lat_start_pwm_lf = LAT_START_RIGHT_PWM_LF;
        g_lat_start_pwm_rf = LAT_START_RIGHT_PWM_RF;
        g_lat_start_pwm_lb = LAT_START_RIGHT_PWM_LB;
        g_lat_start_pwm_rb = LAT_START_RIGHT_PWM_RB;
    }

    g_lat_start_start_ms = g_sys_ms;
    g_lat_start_elapsed_ms = 0u;
    g_lat_start_active = 1u;
    g_lat_start_armed = 0u;
    g_lat_start_trigger_count++;

    /* Freeze the speed loop from a clean state while START_PWM owns output. */
    PID_Reset_All();
    Control_WriteDirectPwm(g_lat_start_pwm_lf,
                           g_lat_start_pwm_rf,
                           g_lat_start_pwm_lb,
                           g_lat_start_pwm_rb);
    Control_LateralStartPrint(direction_name, direction_name, LAT_START_PULSE_MS);
}

static uint8_t Control_UpdateActiveLateralStart(void)
{
    uint32_t elapsed_ms;
    const char *direction_name;

    if (!g_lat_start_active)
    {
        return 0u;
    }

    elapsed_ms = (uint32_t)(g_sys_ms - g_lat_start_start_ms);
    g_lat_start_elapsed_ms = elapsed_ms;
    if (elapsed_ms >= (uint32_t)LAT_START_PULSE_MS)
    {
        direction_name = (g_lat_start_direction > 0) ? "LEFT" : "RIGHT";
        g_lat_start_active = 0u;
        g_lat_start_elapsed_ms = LAT_START_PULSE_MS;

        /*
         * START_PWM ends here. Reset all four speed PID histories before the
         * normal feed-forward + PID path takes over in this same control tick.
         * No startup PWM is held after the timeout.
         */
        PID_Reset_All();
        Control_LateralStartPrint("END", direction_name, LAT_START_PULSE_MS);
        return 0u;
    }

    /*
     * Direct signed PWM only: no target ramp, feed-forward, speed PID,
     * heading/yaw-rate correction, position correction, or inverse solve.
     */
    Control_WriteDirectPwm(g_lat_start_pwm_lf,
                           g_lat_start_pwm_rf,
                           g_lat_start_pwm_lb,
                           g_lat_start_pwm_rb);
    return 1u;
}

static uint8_t Control_TryStartLateralPulse(const Control_ChassisSnapshot_t *snapshot)
{
    uint8_t wheels_stopped;
    uint8_t target_rising_edge;
    uint8_t eligible;
    float abs_vy;

    if (snapshot == NULL)
    {
        return 0u;
    }

    if (!s_lat_start_pulse_enable)
    {
        /*
         * LATPULSE OFF completely bypasses startup-pulse decisions. Keep only
         * the edge history synchronized so ON cannot retrigger a held target.
         */
        s_lat_start_last_vy_target = snapshot->vy;
        return 0u;
    }

    wheels_stopped = Control_LateralStartWheelsStopped();
    abs_vy = fabsf(snapshot->vy);

    /*
     * Re-arm only after both the uncorrected lateral target and all measured
     * wheel speeds have returned near zero. Small yaw/position corrections
     * cannot re-arm this one-shot latch.
     */
    if (abs_vy <= LAT_START_VY_ZERO_CM_S && wheels_stopped)
    {
        g_lat_start_armed = 1u;
    }

    target_rising_edge =
        (fabsf(s_lat_start_last_vy_target) <= LAT_START_VY_ZERO_CM_S &&
         abs_vy > LAT_START_VY_ZERO_CM_S) ? 1u : 0u;

    eligible =
        (snapshot->mode == MODE_CHASSIS &&
         !s_pid_output_suspended &&
         g_lat_start_armed &&
         target_rising_edge &&
         fabsf(snapshot->vx) < LAT_START_VX_ZERO_CM_S &&
         fabsf(snapshot->wz_user) < LAT_START_WZ_ZERO_RAD_S &&
         abs_vy <= LAT_START_VY_MAX_CM_S &&
         wheels_stopped) ? 1u : 0u;

    s_lat_start_last_vy_target = snapshot->vy;

    if (!eligible)
    {
        return 0u;
    }

    Control_LateralStartBegin((snapshot->vy > 0.0f) ? +1 : -1);
    return 1u;
}

static uint8_t Control_UseLateralRightFeedForward(const Control_ChassisSnapshot_t *snapshot)
{
    if (snapshot == NULL) return 0u;
    if (snapshot->mode != MODE_CHASSIS) return 0u;
    
    // 【核心修复】：必须满足两个条件才开启右移前馈：
    // 1. 横移目标速度超过死区 (例如小于 -2.0 cm/s)
    // 2. 运动主要成分是横移 (横移绝对值必须远大于直行绝对值)
    if (snapshot->vy < -2.0f && fabsf(snapshot->vy) > fabsf(snapshot->vx) * 2.0f) {
        return 1u;
    }
    return 0u;
}

static uint8_t Control_UseLateralLeftFeedForward(const Control_ChassisSnapshot_t *snapshot)
{
    if (snapshot == NULL) return 0u;
    if (snapshot->mode != MODE_CHASSIS) return 0u;
    
    // 【核心修复】：必须满足两个条件才开启左移前馈
    if (snapshot->vy > 2.0f && fabsf(snapshot->vy) > fabsf(snapshot->vx) * 2.0f) {
        return 1u;
    }
    return 0u;
}

static uint8_t Control_UsePureLongitudinalLowFeedForward(
    const Control_ChassisSnapshot_t *snapshot)
{
    const float X_FF_MIN_VX_CM_S = 2.0f;
    const float X_FF_MAX_VY_CM_S = 2.0f;
    const float X_FF_MAX_WZ_RAD_S = CHASSIS_WZ_LOCK_DEADBAND_RAD_S;

    if (snapshot == NULL) return 0u;
    if (snapshot->mode != MODE_CHASSIS) return 0u;
    if (fabsf(snapshot->vx) <= X_FF_MIN_VX_CM_S) return 0u;
    if (fabsf(snapshot->vy) >= X_FF_MAX_VY_CM_S) return 0u;
    if (fabsf(snapshot->wz_user) >= X_FF_MAX_WZ_RAD_S) return 0u;
    return 1u;
}

static uint8_t Control_UseSpinCcwFeedForward(const Control_ChassisSnapshot_t *snapshot)
{
    const float SPIN_CCW_TRANSLATION_EPS_CM_S = 0.5f;
    uint8_t spinspd_active;
    uint8_t spinspd_dir;
    float spinspd_speed;

    __disable_irq();
    spinspd_active = s_spinspd_active;
    spinspd_dir = s_spinspd_dir;
    spinspd_speed = s_spinspd_speed_cm_s;
    __enable_irq();

    if (spinspd_active &&
        spinspd_dir == CONTROL_SPINSPD_DIR_CCW &&
        spinspd_speed > 0.0f) {
        return 1u;
    }

    if (snapshot == NULL) return 0u;
    if (snapshot->mode != MODE_CHASSIS) return 0u;
    if (snapshot->yaw_mode != CHASSIS_YAW_RATE) return 0u;
    if (fabsf(snapshot->vx) > SPIN_CCW_TRANSLATION_EPS_CM_S) return 0u;
    if (fabsf(snapshot->vy) > SPIN_CCW_TRANSLATION_EPS_CM_S) return 0u;
    return (snapshot->wz_user > CHASSIS_WZ_LOCK_DEADBAND_RAD_S) ? 1u : 0u;
}

static uint8_t Control_UseSpinCwFeedForward(const Control_ChassisSnapshot_t *snapshot)
{
    const float SPIN_CW_TRANSLATION_EPS_CM_S = 0.5f;
    uint8_t spinspd_active;
    uint8_t spinspd_dir;
    float spinspd_speed;

    __disable_irq();
    spinspd_active = s_spinspd_active;
    spinspd_dir = s_spinspd_dir;
    spinspd_speed = s_spinspd_speed_cm_s;
    __enable_irq();

    if (spinspd_active &&
        spinspd_dir == CONTROL_SPINSPD_DIR_CW &&
        spinspd_speed > 0.0f) {
        return 1u;
    }

    if (snapshot == NULL) return 0u;
    if (snapshot->mode != MODE_CHASSIS) return 0u;
    if (snapshot->yaw_mode != CHASSIS_YAW_RATE) return 0u;
    if (fabsf(snapshot->vx) > SPIN_CW_TRANSLATION_EPS_CM_S) return 0u;
    if (fabsf(snapshot->vy) > SPIN_CW_TRANSLATION_EPS_CM_S) return 0u;
    return (snapshot->wz_user < -CHASSIS_WZ_LOCK_DEADBAND_RAD_S) ? 1u : 0u;
}

static void Control_UpdateWheelFeedback(uint8_t ticks)
{
    // Stage: Encoder sampling
    Driver_Encoder_Update(ticks);

    float raw_speed_lf = Driver_Encoder_GetSpeedLF();
    float raw_speed_rf = Driver_Encoder_GetSpeedRF();
    float raw_speed_lb = Driver_Encoder_GetSpeedLB();
    float raw_speed_rb = Driver_Encoder_GetSpeedRB();

    // 【新增】保存原始速度用于 FFT 频谱分析
    s_fft_log_data.timestamp = g_sys_ms;
    s_fft_log_data.raw_speed_lf = raw_speed_lf;
    s_fft_log_data.raw_speed_rf = raw_speed_rf;
    s_fft_log_data.raw_speed_lb = raw_speed_lb;
    s_fft_log_data.raw_speed_rb = raw_speed_rb;

    // Stage: Wheel speed filtering
    info_lf.current_speed = Low_Pass_Filter(raw_speed_lf, &speed_prev_lf);
    info_rf.current_speed = Low_Pass_Filter(raw_speed_rf, &speed_prev_rf);
    info_lb.current_speed = Low_Pass_Filter(raw_speed_lb, &speed_prev_lb);
    info_rb.current_speed = Low_Pass_Filter(raw_speed_rb, &speed_prev_rb);
}
static void Control_UpdateOdometryAndPositionLoop(void)
{
   // ================== [新增] 更新里程计与位置环 ==================
    // Stage: Odometry update
    Odometry_Update();       // 1. 算我在哪
    // Stage: Position loop update
    Position_Loop_Update();  // 2. 算我要去哪 (如果激活了 MOV)
    // =============================================================
}

static void Control_TakeChassisSnapshot(Control_ChassisSnapshot_t *snapshot)
{
    if (snapshot == NULL) return;

    __disable_irq();
    // Stage: Chassis target snapshot
    snapshot->mode        = s_ctrl_mode;
    snapshot->vx          = s_chassis_vx;
    snapshot->vy          = s_chassis_vy;
    snapshot->wz_user     = s_chassis_wz; // 这是用户的原始指令
    snapshot->max_ws      = s_max_wheel_speed;
    snapshot->yaw_mode    = s_yaw_mode;
    snapshot->yaw_target  = s_lock_yaw_target;
    __enable_irq();
}

static uint8_t Control_UpdateWheelTargetFromSpinSpd(void)
{
    uint8_t active;
    uint8_t stop_hold;
    uint8_t dir;
    float speed;
    float v_lf = 0.0f;
    float v_rf = 0.0f;
    float v_lb = 0.0f;
    float v_rb = 0.0f;

    __disable_irq();
    active = s_spinspd_active;
    stop_hold = s_spinspd_stop_hold;
    dir = s_spinspd_dir;
    speed = s_spinspd_speed_cm_s;
    __enable_irq();

    if (!active && !stop_hold) {
        return 0u;
    }

    // SPINSPD bypasses yaw-rate PID and writes fixed wheel-speed targets.
    // The speed loop still applies its existing target slew to these raw targets.
    if (active)
    {
        if (dir == CONTROL_SPINSPD_DIR_CCW)
        {
            v_lf = -speed;
            v_rf =  speed;
            v_lb = -speed;
            v_rb =  speed;
        }
        else
        {
            v_lf =  speed;
            v_rf = -speed;
            v_lb =  speed;
            v_rb = -speed;
        }
    }

    info_lf.target_speed = v_lf;
    info_rf.target_speed = v_rf;
    info_lb.target_speed = v_lb;
    info_rb.target_speed = v_rb;

    __disable_irq();
    s_last_wheel_target[0] = v_lf;
    s_last_wheel_target[1] = v_rf;
    s_last_wheel_target[2] = v_lb;
    s_last_wheel_target[3] = v_rb;
    __enable_irq();

    return 1u;
}

static float Control_ClampYawRateCommand(float value)
{
    float max_abs = pid_yaw_rate.max_output;

    if (max_abs <= 0.0f) return 0.0f;
    if (value > max_abs) return max_abs;
    if (value < -max_abs) return -max_abs;
    return value;
}

static float Control_UpdateSpinStartupBoost(
    const Control_ChassisSnapshot_t *snapshot,
    float wz_target,
    float wz_feedback,
    float wz_final)
{
    float wz_error = wz_target - wz_feedback;
    float wz_boost = 0.0f;
    float wz_cmd = wz_final;
    uint8_t yaw_rate_mode;
    uint8_t pure_spin;
    uint8_t target_started;
    uint8_t target_reversed;
    uint8_t target_decreased;
    uint8_t feedback_lagging;
    uint8_t feedback_reached_exit;

    yaw_rate_mode =
        (snapshot != NULL &&
         snapshot->mode == MODE_CHASSIS &&
         snapshot->yaw_mode == CHASSIS_YAW_RATE) ? 1u : 0u;
    pure_spin =
        (yaw_rate_mode &&
         fabsf(snapshot->vx) <= SPIN_STARTUP_VXY_EPS_CM_S &&
         fabsf(snapshot->vy) <= SPIN_STARTUP_VXY_EPS_CM_S) ? 1u : 0u;

    target_started =
        (fabsf(s_spin_startup_last_wz_target_rad_s) <=
             CHASSIS_WZ_LOCK_DEADBAND_RAD_S &&
         fabsf(wz_target) > CHASSIS_WZ_LOCK_DEADBAND_RAD_S) ? 1u : 0u;
    target_reversed =
        (fabsf(s_spin_startup_last_wz_target_rad_s) >
             CHASSIS_WZ_LOCK_DEADBAND_RAD_S &&
         wz_target * s_spin_startup_last_wz_target_rad_s <= 0.0f) ? 1u : 0u;
    target_decreased =
        (fabsf(wz_target) <
         fabsf(s_spin_startup_last_wz_target_rad_s)) ? 1u : 0u;

    feedback_reached_exit =
        (fabsf(wz_target) > CHASSIS_WZ_LOCK_DEADBAND_RAD_S &&
         fabsf(wz_feedback) >=
             SPIN_STARTUP_EXIT_RATIO * fabsf(wz_target)) ? 1u : 0u;
    feedback_lagging =
        (!feedback_reached_exit &&
         wz_error * wz_target > 0.0f) ? 1u : 0u;

    if (!pure_spin ||
        fabsf(wz_target) <= CHASSIS_WZ_LOCK_DEADBAND_RAD_S ||
        target_reversed ||
        target_decreased ||
        feedback_reached_exit)
    {
        s_spin_startup_boost_active = 0u;
    }
    else if (target_started && feedback_lagging)
    {
        s_spin_startup_boost_active = 1u;
    }

    if (s_spin_startup_boost_active && feedback_lagging)
    {
        wz_boost = SPIN_STARTUP_BOOST_KP * wz_error;
        if (wz_boost > SPIN_STARTUP_BOOST_MAX_RAD_S)
        {
            wz_boost = SPIN_STARTUP_BOOST_MAX_RAD_S;
        }
        else if (wz_boost < -SPIN_STARTUP_BOOST_MAX_RAD_S)
        {
            wz_boost = -SPIN_STARTUP_BOOST_MAX_RAD_S;
        }

        wz_cmd = Control_ClampYawRateCommand(wz_final + wz_boost);
    }

    s_spin_startup_last_wz_target_rad_s =
        yaw_rate_mode ? wz_target : 0.0f;

    g_control_wz_target_rad_s = yaw_rate_mode ? wz_target : 0.0f;
    g_control_wz_feedback_rad_s = yaw_rate_mode ? wz_feedback : 0.0f;
    g_control_wz_final_rad_s = yaw_rate_mode ? wz_final : 0.0f;
    g_control_wz_boost_rad_s = yaw_rate_mode ? wz_boost : 0.0f;
    g_control_wz_cmd_rad_s = yaw_rate_mode ? wz_cmd : 0.0f;
    g_control_wz_error_rad_s = yaw_rate_mode ? wz_error : 0.0f;

    return wz_cmd;
}

static void Control_UpdateWheelTargetFromChassis(const Control_ChassisSnapshot_t *snapshot)
{
    if (snapshot == NULL) return;

    if (snapshot->mode != MODE_CHASSIS)
    {
        (void)Control_UpdateSpinStartupBoost(snapshot, 0.0f, 0.0f, 0.0f);
        return;
    }

    // -----------------------------------------------------------
    // 第二步：底盘解算 (新增直线纠偏逻辑)
    // -----------------------------------------------------------
    if (snapshot->mode == MODE_CHASSIS)
    {
        float wz_final = snapshot->wz_user; // 默认最终 WZ 等于用户指令
        float wz_feedback = 0.0f;
        float yaw_lock_wz_target = 0.0f;
        float yaw_lock_wz_feedback = 0.0f;
        uint8_t yaw_lock_debug_valid = 0u;

        // Stage: Heading control
        if (snapshot->yaw_mode == CHASSIS_YAW_LOCK)
        {
            if (App_IMU660RA_IsCalibrated())
            {
                float curr_yaw = App_IMU660RA_GetYawDeg();
                yaw_lock_wz_target =
                    PID_Calc_Heading(&pid_yaw, snapshot->yaw_target, curr_yaw);
                yaw_lock_wz_feedback = App_IMU660RA_GetWzRadS();
                wz_final = PID_Calc_YawRate(
                    &pid_yaw_rate,
                    yaw_lock_wz_target,
                    yaw_lock_wz_feedback);
                s_last_yaw_output = wz_final;
                yaw_lock_debug_valid = 1u;
            }
            else
            {
                // Do not let an uncalibrated yaw drive the heading loop.
                pid_yaw.integral_sum = 0.0f;
                pid_yaw.error_prev = 0.0f;
                Control_ResetYawRatePidState();
                wz_final = 0.0f;
                s_last_yaw_output = 0.0f;
            }
        }
        else if (snapshot->yaw_mode == CHASSIS_YAW_RATE)
        {
            float wz_target = snapshot->wz_user;
            wz_feedback = App_IMU660RA_GetWzRadS();
            wz_final = PID_Calc_YawRate(&pid_yaw_rate, wz_target, wz_feedback);

            g_control_wz_target_rad_s = wz_target;
            g_control_wz_feedback_rad_s = wz_feedback;
            g_control_wz_final_rad_s = wz_final;
            s_last_yaw_output = wz_final;
        }
        else
        {
            // CHASSIS_YAW_FREE
            wz_final = snapshot->wz_user;
            s_last_yaw_output = 0.0f;
        }

// ================== [核心替换] 四轮独立分量动力微调 ==================
        // 既然宏观补偿被PID死区吃掉，我们直接对四轮目标速度的“病因分量”开刀！
        // 只补偿侧移时的麦轮辊子效率差异，完美保护前后直行的对称性。
        
        // 侧移乘数 (Y轴分量)：
        // 现象：向右飘前(+Y)，说明 LF 和 RB(提供向右前推力) 效率太高，RF 和 LB 偏低。
        // 所以我们把强势轮削弱 2%，弱势轮增强 2%。
        const float TRIM_Y_LF = 0.98f; 
        const float TRIM_Y_RB = 0.98f; 
        const float TRIM_Y_RF = 1.02f; 
        const float TRIM_Y_LB = 1.02f; 

        // 直行乘数 (X轴分量)：默认全 1.0，如果以后发现直行跑偏，再调这里
        const float TRIM_X_LF = 1.00f;
        const float TRIM_X_RF = 1.00f;
        const float TRIM_X_LB = 1.00f;
        const float TRIM_X_RB = 1.00f;

        float wz_cmd;
        float v_wx;
        float v[4];

        if (snapshot->yaw_mode == CHASSIS_YAW_RATE)
        {
            wz_cmd = Control_UpdateSpinStartupBoost(
                snapshot,
                snapshot->wz_user,
                wz_feedback,
                wz_final);
        }
        else
        {
            wz_cmd = Control_UpdateSpinStartupBoost(
                snapshot, 0.0f, 0.0f, wz_final);
        }

        if (yaw_lock_debug_valid)
        {
            // Control_UpdateSpinStartupBoost clears these outside YAW_RATE mode.
            g_control_wz_target_rad_s = yaw_lock_wz_target;
            g_control_wz_feedback_rad_s = yaw_lock_wz_feedback;
            g_control_wz_final_rad_s = wz_final;
            g_control_wz_error_rad_s =
                yaw_lock_wz_target - yaw_lock_wz_feedback;
        }

        v_wx = wz_cmd * MECANUM_K_CM; // 旋转分量
        
        // 展开标准麦轮逆解公式，对不同运动分量施加独立倍率
        // Stage: Mecanum inverse kinematics
        v[0] = (snapshot->vx * TRIM_X_LF) - (snapshot->vy * TRIM_Y_LF) - v_wx; // LF: 左前
        v[1] = (snapshot->vx * TRIM_X_RF) + (snapshot->vy * TRIM_Y_RF) + v_wx; // RF: 右前
        v[2] = (snapshot->vx * TRIM_X_LB) + (snapshot->vy * TRIM_Y_LB) - v_wx; // LB: 左后
        v[3] = (snapshot->vx * TRIM_X_RB) - (snapshot->vy * TRIM_Y_RB) + v_wx; // RB: 右后
        // =========================================================================

        // 2) 归一化限幅
        (void)Mecanum_Normalize4(v, snapshot->max_ws);

        // 3) 覆盖四轮速度环目标
        info_lf.target_speed = v[0];
        info_rf.target_speed = v[1];
        info_lb.target_speed = v[2];
        info_rb.target_speed = v[3];

        if (Debug_Is_Channel_Open(DBG_CH_POS)) {
    static uint32_t s_last_chs_dbg_ms = 0;

    if ((uint32_t)(g_sys_ms - s_last_chs_dbg_ms) >= 100U) {
        char dbg[256];

        s_last_chs_dbg_ms = g_sys_ms;

        sprintf(dbg,
                "[CHS] vx=%.2f vy=%.2f wz_user=%.3f wz_cmd=%.3f wheel_tgt=(%.1f,%.1f,%.1f,%.1f) wheel_cur=(%.1f,%.1f,%.1f,%.1f) pwm=(%.0f,%.0f,%.0f,%.0f)\r\n",
                snapshot->vx,
                snapshot->vy,
                snapshot->wz_user,
                wz_cmd,
                v[0], v[1], v[2], v[3],
                info_lf.current_speed,
                info_rf.current_speed,
                info_lb.current_speed,
                info_rb.current_speed,
                info_lf.current_pwm,
                info_rf.current_pwm,
                info_lb.current_pwm,
                info_rb.current_pwm);

        // WirelessUart_WriteString(dbg);  // 比赛模式：关闭底盘高频详情。
    }
}

        // 4) 记录调试数据
        __disable_irq();
        s_last_wheel_target[0] = v[0];
        s_last_wheel_target[1] = v[1];
        s_last_wheel_target[2] = v[2];
        s_last_wheel_target[3] = v[3];
        __enable_irq();
    }
}

static float Control_LimitWheelPwm(float pwm, float max_abs)
{
    if (pwm > max_abs) return max_abs;
    if (pwm < -max_abs) return -max_abs;
    return pwm;
}

static uint8_t Control_IsRawTargetZero(float raw_target)
{
    return (fabsf(raw_target) <= SPEED_BRAKE_RAW_ZERO_EPS) ? 1u : 0u;
}

static float Control_GetBrakePwm(float current_speed, float max_abs)
{
    float brake_pwm = SPEED_BRAKE_MIN_PWM +
        SPEED_BRAKE_KP * fabsf(current_speed);

    if (brake_pwm < SPEED_BRAKE_MIN_PWM) brake_pwm = SPEED_BRAKE_MIN_PWM;
    if (brake_pwm > SPEED_BRAKE_MAX_PWM) brake_pwm = SPEED_BRAKE_MAX_PWM;
    if (brake_pwm > max_abs) brake_pwm = max_abs;
    return brake_pwm;
}

static void Control_UpdateWheelBrake(float raw_target,
                                     float current_speed,
                                     float *last_raw_target,
                                     uint8_t *braking_flag,
                                     Speed_PID_t *pid,
                                     float *brake_comp,
                                     uint8_t *force_zero)
{
    uint8_t last_nonzero;
    uint8_t raw_zero;
    float abs_speed;

    if ((last_raw_target == NULL) || (braking_flag == NULL) ||
        (pid == NULL) || (brake_comp == NULL) || (force_zero == NULL))
    {
        return;
    }

    *brake_comp = 0.0f;
    *force_zero = 0u;

    last_nonzero = Control_IsRawTargetZero(*last_raw_target) ? 0u : 1u;
    raw_zero = Control_IsRawTargetZero(raw_target);

    if (last_nonzero && raw_zero)
    {
        *braking_flag = 1u;
    }
    else if (!raw_zero)
    {
        *braking_flag = 0u;
    }

    *last_raw_target = raw_target;
    abs_speed = fabsf(current_speed);

    if (!raw_zero)
    {
        return;
    }

    if (abs_speed <= SPEED_BRAKE_EXIT_CM_S)
    {
        *braking_flag = 0u;
        *force_zero = 1u;
        PID_Reset(pid);
        return;
    }

    if (!(*braking_flag))
    {
        return;
    }

    {
        float brake_pwm = Control_GetBrakePwm(current_speed, pid->max_output);
        *brake_comp = (current_speed > 0.0f) ? -brake_pwm : brake_pwm;
    }
}

static float Control_ApplyPlateauDamping(float target_speed,
                                         float current_speed,
                                         float now_target_accel,
                                         float *last_target_accel,
                                         uint8_t *plateau_damp_counter,
                                         uint8_t braking_flag,
                                         Speed_PID_t *pid,
                                         float pid_output)
{
    float direction;
    float last_accel_along;
    float now_accel_along;
    float lag;

    if ((last_target_accel == NULL) || (plateau_damp_counter == NULL) ||
        (pid == NULL))
    {
        return pid_output;
    }

    if ((fabsf(target_speed) > PLATEAU_DAMP_SPEED_EPS_CM_S) &&
        (braking_flag == 0u))
    {
        direction = (target_speed > 0.0f) ? 1.0f : -1.0f;
        last_accel_along = direction * (*last_target_accel);
        now_accel_along = direction * now_target_accel;
        lag = direction * (target_speed - current_speed);

        if ((last_accel_along > PLATEAU_DAMP_ACCEL_EPS_CM_S2) &&
            (fabsf(now_accel_along) < PLATEAU_DAMP_ACCEL_EPS_CM_S2) &&
            (lag < PLATEAU_DAMP_LAG_CM_S) &&
            (braking_flag == 0u))
        {
            *plateau_damp_counter = PLATEAU_DAMP_HOLD_TICKS;
        }
    }

    *last_target_accel = now_target_accel;

    if (*plateau_damp_counter > 0u)
    {
        (*plateau_damp_counter)--;

        if (fabsf(target_speed) > PLATEAU_DAMP_SPEED_EPS_CM_S)
        {
            direction = (target_speed > 0.0f) ? 1.0f : -1.0f;

            if ((direction * pid->output) > PLATEAU_DAMP_PID_CAP_PWM)
            {
                pid->output = direction * PLATEAU_DAMP_PID_CAP_PWM;
            }

            if ((direction * pid_output) > PLATEAU_DAMP_PID_CAP_PWM)
            {
                pid_output = direction * PLATEAU_DAMP_PID_CAP_PWM;
            }
        }
    }

    return pid_output;
}

static float Control_CalcSpeedAccelGate(float target_speed,
                                        float current_speed,
                                        float target_accel)
{
    const float SPEED_FF_EPS = 0.5f;
    const float SPEED_FF_ACCEL_EPS = 0.001f;
    const float SPEED_FF_GATE_LAG_OFF_CM_S = 5.0f;//6.23修改，不知道什么效果，之前是5
    const float SPEED_FF_GATE_LAG_ON_CM_S = 10.0f;
    float direction;
    float lag;
    float t;

    if ((fabsf(target_speed) < SPEED_FF_EPS) ||
        (fabsf(target_accel) < SPEED_FF_ACCEL_EPS)) {
        return 0.0f;
    }

    direction = (target_speed > 0.0f) ? 1.0f : -1.0f;
    if ((target_accel * direction) <= SPEED_FF_ACCEL_EPS) {
        return 0.0f;
    }

    lag = direction * (target_speed - current_speed);
    if (lag <= SPEED_FF_GATE_LAG_OFF_CM_S) {
        return 0.0f;
    }
    if (lag >= SPEED_FF_GATE_LAG_ON_CM_S) {
        return 1.0f;
    }

    t = (lag - SPEED_FF_GATE_LAG_OFF_CM_S) /
        (SPEED_FF_GATE_LAG_ON_CM_S - SPEED_FF_GATE_LAG_OFF_CM_S);
    return t * t * (3.0f - 2.0f * t);
}

static float Control_CalcSpeedFeedForward(float target_speed, float current_speed,
                                          float target_accel,
                                          float ks, float kv, float ka)
{
    const float SPEED_FF_EPS = 0.5f;
    const float SPEED_FF_ACCEL_EPS = 0.001f;
    const float SPEED_FF_ACCEL_LIMIT = 500.0f;
    float ff_out = 0.0f;
    float accel_ff;
    float accel_gate;

    if ((fabsf(target_speed) < SPEED_FF_EPS) &&
        (fabsf(target_accel) < SPEED_FF_ACCEL_EPS)) {
        return 0.0f;
    }

    if (target_speed > SPEED_FF_EPS) {
        ff_out = ks + kv * target_speed;
    } else if (target_speed < -SPEED_FF_EPS) {
        ff_out = -ks + kv * target_speed;
    }

    accel_gate = Control_CalcSpeedAccelGate(target_speed, current_speed, target_accel);
    accel_ff = ka * target_accel * accel_gate;
    if (accel_ff > SPEED_FF_ACCEL_LIMIT) {
        accel_ff = SPEED_FF_ACCEL_LIMIT;
    } else if (accel_ff < -SPEED_FF_ACCEL_LIMIT) {
        accel_ff = -SPEED_FF_ACCEL_LIMIT;
    }

    ff_out += accel_ff;

    return ff_out;
}

static float Control_CalcLongitudinalPiecewiseFeedForward(
    float target_speed,
    float current_speed,
    float target_accel,
    const DirectionalFF_t *low_ff,
    Control_WheelIndex_t wheel,
    float normal_ks,
    float normal_kv,
    float normal_ka)
{
    const float SPEED_FF_EPS = 0.5f;
    const float FORWARD_LOW_MAX_CM_S = 20.0f;
    const float FORWARD_BLEND_END_CM_S = 35.0f;
    float abs_speed = fabsf(target_speed);
    float normal_ff = Control_CalcSpeedFeedForward(target_speed,
                                                   current_speed,
                                                   target_accel,
                                                   normal_ks,
                                                   normal_kv,
                                                   normal_ka);
    float low_ks;
    float low_kv;
    float low_ff_out;
    float sign;
    float alpha;

    // Below the existing FF dead zone, keep the original zero-speed/accel behavior.
    if (abs_speed < SPEED_FF_EPS) return normal_ff;
    if (abs_speed >= FORWARD_BLEND_END_CM_S) return normal_ff;

    if (!Control_GetDirectionalFeedForwardParam(low_ff, wheel, &low_ks, &low_kv))
    {
        return normal_ff;
    }

    sign = (target_speed >= 0.0f) ? 1.0f : -1.0f;
    low_ff_out = sign * (low_ks + low_kv * abs_speed);

    if (abs_speed <= FORWARD_LOW_MAX_CM_S) return low_ff_out;

    alpha = (abs_speed - FORWARD_LOW_MAX_CM_S) /
            (FORWARD_BLEND_END_CM_S - FORWARD_LOW_MAX_CM_S);
    return (1.0f - alpha) * low_ff_out + alpha * normal_ff;
}

static float Control_CalcLateralRightFeedForward(float target_speed,
                                                 float ks,
                                                 float kv,
                                                 float direction)
{
    const float SPEED_FF_EPS = 0.5f;
    float abs_target = fabsf(target_speed);

    if (abs_target < SPEED_FF_EPS) {
        return 0.0f;
    }

    return direction * (ks + kv * abs_target);
}

static float Control_CalcLateralLeftFeedForward(float target_speed,
                                                float ks,
                                                float kv,
                                                float direction)
{
    const float SPEED_FF_EPS = 0.5f;
    float abs_target = fabsf(target_speed);

    if (abs_target < SPEED_FF_EPS) {
        return 0.0f;
    }

    return direction * (ks + kv * abs_target);
}

static float Control_CalcLateralPiecewiseFeedForward(float target_speed,
                                                     float current_speed,
                                                     float target_accel,
                                                     const DirectionalFF_t *low_ff,
                                                     const DirectionalFF_t *high_ff,
                                                     Control_WheelIndex_t wheel,
                                                     float direction,
                                                     float ka,
                                                     float low_scale)
{
    const float SPEED_FF_EPS = 0.5f;
    const float LOW_SPEED_MAX = 30.0f;
    const float SPEED_FF_ACCEL_LIMIT = 500.0f;
    const DirectionalFF_t *selected_ff;
    float abs_target = fabsf(target_speed);
    float accel_ff;
    float steady_ff;
    float ks;
    float kv;
    uint8_t is_low_segment;

    if (abs_target < SPEED_FF_EPS) {
        return 0.0f;
    }

    is_low_segment = (abs_target <= LOW_SPEED_MAX) ? 1u : 0u;
    selected_ff = is_low_segment ? low_ff : high_ff;
    if (!Control_GetDirectionalFeedForwardParam(selected_ff, wheel, &ks, &kv)) {
        return 0.0f;
    }

    accel_ff = ka * target_accel *
        Control_CalcSpeedAccelGate(target_speed, current_speed, target_accel);
    if (accel_ff > SPEED_FF_ACCEL_LIMIT) {
        accel_ff = SPEED_FF_ACCEL_LIMIT;
    } else if (accel_ff < -SPEED_FF_ACCEL_LIMIT) {
        accel_ff = -SPEED_FF_ACCEL_LIMIT;
    }

    steady_ff = direction * (ks + kv * abs_target);
    if (is_low_segment) {
        steady_ff *= low_scale;
    }

    return steady_ff + accel_ff;
}

static float Control_CalcSpinFeedForward(float target_speed,
                                         float ks,
                                         float kv,
                                         float direction)
{
    const float SPEED_FF_EPS = 0.5f;
    float abs_target = fabsf(target_speed);

    if (abs_target < SPEED_FF_EPS) {
        return 0.0f;
    }

    return direction * (ks + kv * abs_target);
}

static float Control_UpdateSpinAlphaFeedForward(
    const Control_ChassisSnapshot_t *snapshot,
    uint8_t use_spin_ccw_ff,
    uint8_t use_spin_cw_ff)
{
    const float WZ_EPS_RAD_S = CHASSIS_WZ_LOCK_DEADBAND_RAD_S;
    const float WZ_RISE_EPS_RAD_S = 0.0001f;
    float wz_target;
    float wz_final;
    float alpha_z;
    float alpha_pwm = 0.0f;
    uint8_t target_started;
    uint8_t target_reversed;
    uint8_t target_decreased;
    uint8_t final_direction_ok;
    uint8_t final_increasing;

    // This feed-forward is only valid for a pure yaw-rate spin. In particular,
    // SPINSPD and every translation feed-forward path must remain unchanged.
    if (snapshot == NULL ||
        snapshot->mode != MODE_CHASSIS ||
        snapshot->yaw_mode != CHASSIS_YAW_RATE ||
        (!use_spin_ccw_ff && !use_spin_cw_ff))
    {
        s_spin_ff_last_wz_target_rad_s = 0.0f;
        s_spin_ff_last_wz_final_rad_s = 0.0f;
        s_spin_ff_startup_active = 0u;
        return 0.0f;
    }

    wz_target = snapshot->wz_user;
    // This is the yaw-rate loop output used by the mecanum inverse kinematics.
    wz_final = g_control_wz_final_rad_s;

    target_started =
        (fabsf(s_spin_ff_last_wz_target_rad_s) <= WZ_EPS_RAD_S) &&
        (fabsf(wz_target) > WZ_EPS_RAD_S);
    target_reversed =
        (fabsf(s_spin_ff_last_wz_target_rad_s) > WZ_EPS_RAD_S) &&
        (wz_target * s_spin_ff_last_wz_target_rad_s <= 0.0f);
    target_decreased =
        fabsf(wz_target) + WZ_RISE_EPS_RAD_S <
        fabsf(s_spin_ff_last_wz_target_rad_s);

    if (target_started)
    {
        s_spin_ff_startup_active = 1u;
    }
    else if (fabsf(wz_target) <= WZ_EPS_RAD_S ||
             target_reversed ||
             target_decreased)
    {
        // Never assist stopping, target reduction, or direction reversal.
        s_spin_ff_startup_active = 0u;
    }

    final_direction_ok =
        (wz_final * wz_target > 0.0f) &&
        ((fabsf(s_spin_ff_last_wz_final_rad_s) <= WZ_EPS_RAD_S) ||
         (wz_final * s_spin_ff_last_wz_final_rad_s > 0.0f));
    final_increasing =
        fabsf(wz_final) >
        fabsf(s_spin_ff_last_wz_final_rad_s) + WZ_RISE_EPS_RAD_S;

    if (s_spin_ff_startup_active && final_direction_ok && final_increasing)
    {
        alpha_z =
            (wz_final - s_spin_ff_last_wz_final_rad_s) /
            CHASSIS_YAW_RATE_PID_DT_S;

        // Wheel direction is applied by the CCW/CW branches below, so use the
        // acceleration magnitude here and bound both its input and PWM output.
        alpha_z = fabsf(alpha_z);
        if (alpha_z > SPIN_FF_ALPHA_LIMIT)
        {
            alpha_z = SPIN_FF_ALPHA_LIMIT;
        }

        alpha_pwm = SPIN_FF_KALPHA * alpha_z;
        if (alpha_pwm > SPIN_FF_ALPHA_PWM_LIMIT)
        {
            alpha_pwm = SPIN_FF_ALPHA_PWM_LIMIT;
        }
    }
    else if (s_spin_ff_startup_active &&
             fabsf(s_spin_ff_last_wz_final_rad_s) > WZ_EPS_RAD_S)
    {
        // Once wz_final stops growing, the startup phase is over. This avoids
        // re-triggering the boost later because of steady-state noise.
        s_spin_ff_startup_active = 0u;
    }

    s_spin_ff_last_wz_target_rad_s = wz_target;
    s_spin_ff_last_wz_final_rad_s = wz_final;
    return alpha_pwm;
}

static float Control_UpdateSpeedSlewTarget(float raw_target,
                                           float *slew_target,
                                           float *accel_out,
                                           float accel_cm_s2,
                                           float decel_cm_s2)
{
    float current;
    float delta;
    float max_step;
    float next;

    if (accel_out != NULL) *accel_out = 0.0f;
    if (slew_target == NULL) return raw_target;

    current = *slew_target;
    delta = raw_target - current;
    if (delta == 0.0f) return current;

    if ((current > 0.0f && raw_target < 0.0f) ||
        (current < 0.0f && raw_target > 0.0f))
    {
        max_step = decel_cm_s2 * SPEED_TARGET_RAMP_DT_S;
        if (fabsf(current) <= max_step)
        {
            *slew_target = 0.0f;
            if (accel_out != NULL) {
                *accel_out = (0.0f - current) / SPEED_TARGET_RAMP_DT_S;
            }
            return 0.0f;
        }
    }
    else if (fabsf(raw_target) > fabsf(current))
    {
        max_step = accel_cm_s2 * SPEED_TARGET_RAMP_DT_S;
    }
    else
    {
        max_step = decel_cm_s2 * SPEED_TARGET_RAMP_DT_S;
    }

    if (delta > max_step) delta = max_step;
    else if (delta < -max_step) delta = -max_step;

    next = current + delta;
    *slew_target = next;
    if (accel_out != NULL) {
        *accel_out = (next - current) / SPEED_TARGET_RAMP_DT_S;
    }
    return next;
}

static float Control_UpdateSpeedRampTarget(float raw_target,
                                           float *ramp_target,
                                           float accel_cm_s2,
                                           float decel_cm_s2)
{
    uint8_t ramp_enabled;

    __disable_irq();
    ramp_enabled = s_speed_target_ramp_enabled;
    __enable_irq();

    if (ramp_enabled)
    {
        return Control_UpdateSpeedSlewTarget(raw_target,
                                             ramp_target,
                                             NULL,
                                             accel_cm_s2,
                                             decel_cm_s2);
    }

    if (ramp_target != NULL)
    {
        *ramp_target = raw_target;
    }
    return raw_target;
}

static float Control_UpdateSpeedFeedForwardTarget(float raw_target,
                                                  float *ff_target,
                                                  float *ff_accel,
                                                  float accel_cm_s2,
                                                  float decel_cm_s2)
{
    return Control_UpdateSpeedSlewTarget(raw_target,
                                         ff_target,
                                         ff_accel,
                                         accel_cm_s2,
                                         decel_cm_s2);
}

void Control_GetWheelDebugData(uint8_t wheel,
                               float *pid_target_speed,
                               float *current_speed,
                               float *ff_pwm)
{
    float target = 0.0f;
    float current = 0.0f;
    float ff = 0.0f;

    switch (wheel)
    {
        case CONTROL_WHEEL_LF:
            target = s_dbg_pid_target_lf;
            current = info_lf.current_speed;
            ff = s_dbg_ff_pwm_lf;
            break;

        case CONTROL_WHEEL_RF:
            target = s_dbg_pid_target_rf;
            current = info_rf.current_speed;
            ff = s_dbg_ff_pwm_rf;
            break;

        case CONTROL_WHEEL_LB:
            target = s_dbg_pid_target_lb;
            current = info_lb.current_speed;
            ff = s_dbg_ff_pwm_lb;
            break;

        case CONTROL_WHEEL_RB:
            target = s_dbg_pid_target_rb;
            current = info_rb.current_speed;
            ff = s_dbg_ff_pwm_rb;
            break;

        default:
            break;
    }

    if (pid_target_speed != NULL) *pid_target_speed = target;
    if (current_speed != NULL) *current_speed = current;
    if (ff_pwm != NULL) *ff_pwm = ff;
}

void Control_GetWheelDebugData2(uint8_t wheel,
                                float *raw_target_speed,
                                float *pid_target_speed,
                                float *ff_target_speed,
                                float *current_speed,
                                float *ff_pwm,
                                float *pid_pwm,
                                float *final_pwm)
{
    float raw_target = 0.0f;
    float pid_target = 0.0f;
    float ff_target = 0.0f;
    float current = 0.0f;
    float ff = 0.0f;
    float pid = 0.0f;
    float final = 0.0f;

    switch (wheel)
    {
        case CONTROL_WHEEL_LF:
            raw_target = s_dbg_raw_target_lf;
            pid_target = s_dbg_pid_target_lf;
            ff_target = s_dbg_ff_target_lf;
            current = info_lf.current_speed;
            ff = s_dbg_ff_pwm_lf;
            pid = s_dbg_pid_pwm_lf;
            final = s_dbg_final_pwm_lf;
            break;

        case CONTROL_WHEEL_RF:
            raw_target = s_dbg_raw_target_rf;
            pid_target = s_dbg_pid_target_rf;
            ff_target = s_dbg_ff_target_rf;
            current = info_rf.current_speed;
            ff = s_dbg_ff_pwm_rf;
            pid = s_dbg_pid_pwm_rf;
            final = s_dbg_final_pwm_rf;
            break;

        case CONTROL_WHEEL_LB:
            raw_target = s_dbg_raw_target_lb;
            pid_target = s_dbg_pid_target_lb;
            ff_target = s_dbg_ff_target_lb;
            current = info_lb.current_speed;
            ff = s_dbg_ff_pwm_lb;
            pid = s_dbg_pid_pwm_lb;
            final = s_dbg_final_pwm_lb;
            break;

        case CONTROL_WHEEL_RB:
            raw_target = s_dbg_raw_target_rb;
            pid_target = s_dbg_pid_target_rb;
            ff_target = s_dbg_ff_target_rb;
            current = info_rb.current_speed;
            ff = s_dbg_ff_pwm_rb;
            pid = s_dbg_pid_pwm_rb;
            final = s_dbg_final_pwm_rb;
            break;

        default:
            break;
    }

    if (raw_target_speed != NULL) *raw_target_speed = raw_target;
    if (pid_target_speed != NULL) *pid_target_speed = pid_target;
    if (ff_target_speed != NULL) *ff_target_speed = ff_target;
    if (current_speed != NULL) *current_speed = current;
    if (ff_pwm != NULL) *ff_pwm = ff;
    if (pid_pwm != NULL) *pid_pwm = pid;
    if (final_pwm != NULL) *final_pwm = final;
}

static Control_WheelPwm_t Control_UpdateWheelPID(const Control_ChassisSnapshot_t *snapshot)
{
    Control_WheelPwm_t pwm;

        // -----------------------------------------------------------
    // 速度前馈参数：负载下地实测拟合结果
    // -----------------------------------------------------------
    //
    // 前馈模型形式：
    //     PWM_ff = Ks + Kv * target_speed
    //
    // 其中：
    //     Ks：克服静摩擦、地面阻力、电机启动阻力所需的基础 PWM
    //     Kv：速度斜率，表示目标速度每增加 1 cm/s，大约需要增加多少 PWM
    //
    // 数据来源：
    //     使用 LOADFF 600 50 100 进行负载下地开环测试。
    //     四轮同时给相同 PWM，小车沿前进方向直线运行。
    //     每档 PWM 跑 280 cm，只统计 40~240 cm 稳态区间内的四轮平均速度。
    //     重复测试 3 次后，对三次数据取平均。
    //
    // 拟合区间：
    //     主要采用 PWM = 700 ~ 1100 区间的数据进行线性拟合。
    //     该区间内 PWM-轮速关系基本接近线性。
    //
    // 注意：
    //     1. 这组参数是“下地负载 + 前进方向”的实测结果，
    //        比空载拟合更接近实际行驶工况。
    //
    //     2. 600~700 PWM 低速段受静摩擦、地面阻力、起步状态影响较大，
    //        线性不如中高速段稳定，因此当前参数优先保证 40~100 cm/s
    //        范围内的前馈效果。
    //
    //     3. 这组参数只作为速度环前馈的基础输出，
    //        最终 PWM 仍然由：
    //
    //            PWM_output = PWM_ff + PID_output
    //
    //        共同决定。前馈负责给一个大概正确的基础 PWM，
    //        PID 负责修正负载变化、地面差异、电池电压变化等误差。
    //
    //     4. 该参数主要适用于前进/后退方向。
    //        麦轮横移时滚子阻力更大，实际负载可能不同，
    //        后续如横移效果不理想，需要单独做横移方向修正或分方向前馈。
    //
    //     5. 如果后续更换电池、电机、轮子、驱动板、车重或地面材质，
    //        这组 Ks/Kv 可能需要重新标定。
    //
    // 拟合结果：
    //     LF：PWM ≈ 371 + 7.14 * v
    //     RF：PWM ≈ 383 + 7.09 * v
    //     LB：PWM ≈ 375 + 7.11 * v
    //     RB：PWM ≈ 380 + 7.02 * v
    //
    // v 的单位：cm/s
    // PWM 单位：电机 PWM 占空比命令值
    // -----------------------------------------------------------

    float speed_ff_ks[4];
    float speed_ff_kv[4];
    float speed_ff_ka[4];

    __disable_irq();
    for (int i = 0; i < 4; i++)
    {
        speed_ff_ks[i] = s_speed_ff_ks[i];
        speed_ff_kv[i] = s_speed_ff_kv[i];
        speed_ff_ka[i] = s_speed_ff_ka[i];
    }
    __enable_irq();

    const float SPEED_TARGET_ACCEL_LIMIT = 300;
    uint8_t use_spin_ccw_ff = Control_UseSpinCcwFeedForward(snapshot);
    uint8_t use_spin_cw_ff = Control_UseSpinCwFeedForward(snapshot);
    uint8_t use_spin_target_ramp = use_spin_ccw_ff || use_spin_cw_ff;
    uint8_t use_position_plan_target_ramp = ShortMove_IsActive();
    uint8_t use_lateral_right_ff = Control_UseLateralRightFeedForward(snapshot);
    uint8_t use_lateral_left_ff = Control_UseLateralLeftFeedForward(snapshot);
    uint8_t use_longitudinal_low_ff =
        Control_UsePureLongitudinalLowFeedForward(snapshot);
    const DirectionalFF_t *longitudinal_low_ff =
        (snapshot != NULL && snapshot->vx > 0.0f) ?
        &s_ff_x_forward_low : &s_ff_x_backward_low;
    // The slew helper applies accel only while wheel-speed magnitude grows.
    // Stopping, slowing down, and reversing continue to use ramp_decel.
    // 旋转斜坡优先且保持原值；位置规划接管期间使用更高的平移保护上限。
    float ramp_accel = use_spin_target_ramp ? SPIN_TARGET_RAMP_ACCEL_CM_S2 :
        (use_position_plan_target_ramp ? SHORT_MOVE_RAMP_ACCEL_CM_S2 :
                                         SPEED_TARGET_RAMP_ACCEL_CM_S2);
    float ramp_decel = use_spin_target_ramp ? SPIN_TARGET_RAMP_DECEL_CM_S2 :
        (use_position_plan_target_ramp ? SHORT_MOVE_RAMP_DECEL_CM_S2 :
                                         SPEED_TARGET_RAMP_DECEL_CM_S2);
    float spin_alpha_ff_pwm =
        Control_UpdateSpinAlphaFeedForward(snapshot,
                                           use_spin_ccw_ff,
                                           use_spin_cw_ff);
    float raw_target_lf = info_lf.target_speed;
    float raw_target_rf = info_rf.target_speed;
    float raw_target_lb = info_lb.target_speed;
    float raw_target_rb = info_rb.target_speed;

    if (fabsf(raw_target_lf) < SPEED_TARGET_DEADBAND_CM_S) raw_target_lf = 0.0f;
    if (fabsf(raw_target_rf) < SPEED_TARGET_DEADBAND_CM_S) raw_target_rf = 0.0f;
    if (fabsf(raw_target_lb) < SPEED_TARGET_DEADBAND_CM_S) raw_target_lb = 0.0f;
    if (fabsf(raw_target_rb) < SPEED_TARGET_DEADBAND_CM_S) raw_target_rb = 0.0f;

    float target_lf = Control_UpdateSpeedRampTarget(raw_target_lf,
                                                    &s_ramp_target_lf,
                                                    ramp_accel,
                                                    ramp_decel);
    float target_rf = Control_UpdateSpeedRampTarget(raw_target_rf,
                                                    &s_ramp_target_rf,
                                                    ramp_accel,
                                                    ramp_decel);
    float target_lb = Control_UpdateSpeedRampTarget(raw_target_lb,
                                                    &s_ramp_target_lb,
                                                    ramp_accel,
                                                    ramp_decel);
    float target_rb = Control_UpdateSpeedRampTarget(raw_target_rb,
                                                    &s_ramp_target_rb,
                                                    ramp_accel,
                                                    ramp_decel);

    float accel_lf = 0.0f;
    float accel_rf = 0.0f;
    float accel_lb = 0.0f;
    float accel_rb = 0.0f;
    float ff_target_lf = Control_UpdateSpeedFeedForwardTarget(raw_target_lf,
                                                              &s_ff_target_lf,
                                                              &accel_lf,
                                                              ramp_accel,
                                                              ramp_decel);
    float ff_target_rf = Control_UpdateSpeedFeedForwardTarget(raw_target_rf,
                                                              &s_ff_target_rf,
                                                              &accel_rf,
                                                              ramp_accel,
                                                              ramp_decel);
    float ff_target_lb = Control_UpdateSpeedFeedForwardTarget(raw_target_lb,
                                                              &s_ff_target_lb,
                                                              &accel_lb,
                                                              ramp_accel,
                                                              ramp_decel);
    float ff_target_rb = Control_UpdateSpeedFeedForwardTarget(raw_target_rb,
                                                              &s_ff_target_rb,
                                                              &accel_rb,
                                                              ramp_accel,
                                                              ramp_decel);

    if (accel_lf > SPEED_TARGET_ACCEL_LIMIT) accel_lf = SPEED_TARGET_ACCEL_LIMIT;
    else if (accel_lf < -SPEED_TARGET_ACCEL_LIMIT) accel_lf = -SPEED_TARGET_ACCEL_LIMIT;

    if (accel_rf > SPEED_TARGET_ACCEL_LIMIT) accel_rf = SPEED_TARGET_ACCEL_LIMIT;
    else if (accel_rf < -SPEED_TARGET_ACCEL_LIMIT) accel_rf = -SPEED_TARGET_ACCEL_LIMIT;

    if (accel_lb > SPEED_TARGET_ACCEL_LIMIT) accel_lb = SPEED_TARGET_ACCEL_LIMIT;
    else if (accel_lb < -SPEED_TARGET_ACCEL_LIMIT) accel_lb = -SPEED_TARGET_ACCEL_LIMIT;

    if (accel_rb > SPEED_TARGET_ACCEL_LIMIT) accel_rb = SPEED_TARGET_ACCEL_LIMIT;
    else if (accel_rb < -SPEED_TARGET_ACCEL_LIMIT) accel_rb = -SPEED_TARGET_ACCEL_LIMIT;

    float brake_lf_comp = 0.0f;
    float brake_rf_comp = 0.0f;
    float brake_lb_comp = 0.0f;
    float brake_rb_comp = 0.0f;
    uint8_t force_lf_zero = 0u;
    uint8_t force_rf_zero = 0u;
    uint8_t force_lb_zero = 0u;
    uint8_t force_rb_zero = 0u;

    Control_UpdateWheelBrake(raw_target_lf, info_lf.current_speed,
                             &s_last_raw_target_lf, &s_braking_lf,
                             &pid_lf, &brake_lf_comp, &force_lf_zero);
    Control_UpdateWheelBrake(raw_target_rf, info_rf.current_speed,
                             &s_last_raw_target_rf, &s_braking_rf,
                             &pid_rf, &brake_rf_comp, &force_rf_zero);
    Control_UpdateWheelBrake(raw_target_lb, info_lb.current_speed,
                             &s_last_raw_target_lb, &s_braking_lb,
                             &pid_lb, &brake_lb_comp, &force_lb_zero);
    Control_UpdateWheelBrake(raw_target_rb, info_rb.current_speed,
                             &s_last_raw_target_rb, &s_braking_rb,
                             &pid_rb, &brake_rb_comp, &force_rb_zero);

    float pid_lf_out;
    float pid_rf_out;
    float pid_lb_out;
    float pid_rb_out;
    Speed_PID_Gains_t gains_lf;
    Speed_PID_Gains_t gains_rf;
    Speed_PID_Gains_t gains_lb;
    Speed_PID_Gains_t gains_rb;

    // Schedule from the wheel target that actually enters the speed PID (cm/s).
    Control_GetScheduledSpeedPidGains(CONTROL_WHEEL_LF, target_lf, &gains_lf);
    Control_GetScheduledSpeedPidGains(CONTROL_WHEEL_RF, target_rf, &gains_rf);
    Control_GetScheduledSpeedPidGains(CONTROL_WHEEL_LB, target_lb, &gains_lb);
    Control_GetScheduledSpeedPidGains(CONTROL_WHEEL_RB, target_rb, &gains_rb);

    if (use_spin_ccw_ff || use_spin_cw_ff)
    {
        float spin_err_deadband = Control_GetSpinSpeedErrDeadband();
        pid_lf_out = PID_Calc_WithErrorDeadband(&pid_lf, target_lf, info_lf.current_speed,
                                                spin_err_deadband, &gains_lf);
        pid_rf_out = PID_Calc_WithErrorDeadband(&pid_rf, target_rf, info_rf.current_speed,
                                                spin_err_deadband, &gains_rf);
        pid_lb_out = PID_Calc_WithErrorDeadband(&pid_lb, target_lb, info_lb.current_speed,
                                                spin_err_deadband, &gains_lb);
        pid_rb_out = PID_Calc_WithErrorDeadband(&pid_rb, target_rb, info_rb.current_speed,
                                                spin_err_deadband, &gains_rb);
    }
    else
    {
        pid_lf_out = PID_Calc_WithGains(&pid_lf, target_lf, info_lf.current_speed, &gains_lf);
        pid_rf_out = PID_Calc_WithGains(&pid_rf, target_rf, info_rf.current_speed, &gains_rf);
        pid_lb_out = PID_Calc_WithGains(&pid_lb, target_lb, info_lb.current_speed, &gains_lb);
        pid_rb_out = PID_Calc_WithGains(&pid_rb, target_rb, info_rb.current_speed, &gains_rb);
    }

    pid_lf_out = Control_ApplyPlateauDamping(ff_target_lf, info_lf.current_speed,
                                             accel_lf, &s_last_ff_accel_lf,
                                             &s_plateau_damp_lf,
                                             s_braking_lf, &pid_lf, pid_lf_out);
    pid_rf_out = Control_ApplyPlateauDamping(ff_target_rf, info_rf.current_speed,
                                             accel_rf, &s_last_ff_accel_rf,
                                             &s_plateau_damp_rf,
                                             s_braking_rf, &pid_rf, pid_rf_out);
    pid_lb_out = Control_ApplyPlateauDamping(ff_target_lb, info_lb.current_speed,
                                             accel_lb, &s_last_ff_accel_lb,
                                             &s_plateau_damp_lb,
                                             s_braking_lb, &pid_lb, pid_lb_out);
    pid_rb_out = Control_ApplyPlateauDamping(ff_target_rb, info_rb.current_speed,
                                             accel_rb, &s_last_ff_accel_rb,
                                             &s_plateau_damp_rb,
                                             s_braking_rb, &pid_rb, pid_rb_out);

    float ff_lf;
    float ff_rf;
    float ff_lb;
    float ff_rb;

    if (use_spin_ccw_ff)
    {
        // CCW spin signs for WZ > 0: LF/LB negative, RF/RB positive; v uses abs(each wheel target).
        ff_lf = Control_CalcSpinFeedForward(ff_target_lf,
                                               s_ff_w_ccw.ks_lf,
                                               s_ff_w_ccw.kv_lf,
                                               -1.0f);
        ff_rf = Control_CalcSpinFeedForward(ff_target_rf,
                                               s_ff_w_ccw.ks_rf,
                                               s_ff_w_ccw.kv_rf,
                                               +1.0f);
        ff_lb = Control_CalcSpinFeedForward(ff_target_lb,
                                               s_ff_w_ccw.ks_lb,
                                               s_ff_w_ccw.kv_lb,
                                               -1.0f);
        ff_rb = Control_CalcSpinFeedForward(ff_target_rb,
                                               s_ff_w_ccw.ks_rb,
                                               s_ff_w_ccw.kv_rb,
                                               +1.0f);
        ff_lf -= spin_alpha_ff_pwm;
        ff_rf += spin_alpha_ff_pwm;
        ff_lb -= spin_alpha_ff_pwm;
        ff_rb += spin_alpha_ff_pwm;
    }
    else if (use_spin_cw_ff)
    {
        // CW spin signs for WZ < 0: LF/LB positive, RF/RB negative; v uses abs(each wheel target).
        ff_lf = Control_CalcSpinFeedForward(ff_target_lf,
                                               s_ff_w_cw.ks_lf,
                                               s_ff_w_cw.kv_lf,
                                               +1.0f);
        ff_rf = Control_CalcSpinFeedForward(ff_target_rf,
                                               s_ff_w_cw.ks_rf,
                                               s_ff_w_cw.kv_rf,
                                               -1.0f);
        ff_lb = Control_CalcSpinFeedForward(ff_target_lb,
                                               s_ff_w_cw.ks_lb,
                                               s_ff_w_cw.kv_lb,
                                               +1.0f);
        ff_rb = Control_CalcSpinFeedForward(ff_target_rb,
                                               s_ff_w_cw.ks_rb,
                                               s_ff_w_cw.kv_rb,
                                               -1.0f);
        ff_lf += spin_alpha_ff_pwm;
        ff_rf -= spin_alpha_ff_pwm;
        ff_lb += spin_alpha_ff_pwm;
        ff_rb -= spin_alpha_ff_pwm;
    }
    else if (use_lateral_right_ff)
    {
        // Right strafe signs: LF/RB positive, RF/LB negative; v uses abs(each wheel target).
        ff_lf = Control_CalcLateralPiecewiseFeedForward(ff_target_lf,
                                                       info_lf.current_speed,
                                                       accel_lf,
                                                       &s_ff_y_right_low,
                                                       &s_ff_y_right,
                                                       CONTROL_WHEEL_LF,
                                                       +1.0f,
                                                       s_ff_y_right_ka[CONTROL_WHEEL_LF],
                                                       s_ff_y_right_low_scale[CONTROL_WHEEL_LF]);
        ff_rf = Control_CalcLateralPiecewiseFeedForward(ff_target_rf,
                                                       info_rf.current_speed,
                                                       accel_rf,
                                                       &s_ff_y_right_low,
                                                       &s_ff_y_right,
                                                       CONTROL_WHEEL_RF,
                                                       -1.0f,
                                                       s_ff_y_right_ka[CONTROL_WHEEL_RF],
                                                       s_ff_y_right_low_scale[CONTROL_WHEEL_RF]);
        ff_lb = Control_CalcLateralPiecewiseFeedForward(ff_target_lb,
                                                       info_lb.current_speed,
                                                       accel_lb,
                                                       &s_ff_y_right_low,
                                                       &s_ff_y_right,
                                                       CONTROL_WHEEL_LB,
                                                       -1.0f,
                                                       s_ff_y_right_ka[CONTROL_WHEEL_LB],
                                                       s_ff_y_right_low_scale[CONTROL_WHEEL_LB]);
        ff_rb = Control_CalcLateralPiecewiseFeedForward(ff_target_rb,
                                                       info_rb.current_speed,
                                                       accel_rb,
                                                       &s_ff_y_right_low,
                                                       &s_ff_y_right,
                                                       CONTROL_WHEEL_RB,
                                                       +1.0f,
                                                       s_ff_y_right_ka[CONTROL_WHEEL_RB],
                                                       s_ff_y_right_low_scale[CONTROL_WHEEL_RB]);
    }
    else if (use_lateral_left_ff)
    {
        // Left strafe signs: LF/RB negative, RF/LB positive; v uses abs(each wheel target).
        ff_lf = Control_CalcLateralPiecewiseFeedForward(ff_target_lf,
                                                       info_lf.current_speed,
                                                       accel_lf,
                                                       &s_ff_y_left_low,
                                                       &s_ff_y_left,
                                                       CONTROL_WHEEL_LF,
                                                       -1.0f,
                                                       s_ff_y_left_ka[CONTROL_WHEEL_LF],
                                                       s_ff_y_left_low_scale[CONTROL_WHEEL_LF]);
        ff_rf = Control_CalcLateralPiecewiseFeedForward(ff_target_rf,
                                                       info_rf.current_speed,
                                                       accel_rf,
                                                       &s_ff_y_left_low,
                                                       &s_ff_y_left,
                                                       CONTROL_WHEEL_RF,
                                                       +1.0f,
                                                       s_ff_y_left_ka[CONTROL_WHEEL_RF],
                                                       s_ff_y_left_low_scale[CONTROL_WHEEL_RF]);
        ff_lb = Control_CalcLateralPiecewiseFeedForward(ff_target_lb,
                                                       info_lb.current_speed,
                                                       accel_lb,
                                                       &s_ff_y_left_low,
                                                       &s_ff_y_left,
                                                       CONTROL_WHEEL_LB,
                                                       +1.0f,
                                                       s_ff_y_left_ka[CONTROL_WHEEL_LB],
                                                       s_ff_y_left_low_scale[CONTROL_WHEEL_LB]);
        ff_rb = Control_CalcLateralPiecewiseFeedForward(ff_target_rb,
                                                       info_rb.current_speed,
                                                       accel_rb,
                                                       &s_ff_y_left_low,
                                                       &s_ff_y_left,
                                                       CONTROL_WHEEL_RB,
                                                       -1.0f,
                                                       s_ff_y_left_ka[CONTROL_WHEEL_RB],
                                                       s_ff_y_left_low_scale[CONTROL_WHEEL_RB]);
    }
    else if (use_longitudinal_low_ff)
    {
        ff_lf = Control_CalcLongitudinalPiecewiseFeedForward(
            ff_target_lf, info_lf.current_speed, accel_lf,
            longitudinal_low_ff, CONTROL_WHEEL_LF,
            speed_ff_ks[CONTROL_WHEEL_LF],
            speed_ff_kv[CONTROL_WHEEL_LF],
            speed_ff_ka[CONTROL_WHEEL_LF]);
        ff_rf = Control_CalcLongitudinalPiecewiseFeedForward(
            ff_target_rf, info_rf.current_speed, accel_rf,
            longitudinal_low_ff, CONTROL_WHEEL_RF,
            speed_ff_ks[CONTROL_WHEEL_RF],
            speed_ff_kv[CONTROL_WHEEL_RF],
            speed_ff_ka[CONTROL_WHEEL_RF]);
        ff_lb = Control_CalcLongitudinalPiecewiseFeedForward(
            ff_target_lb, info_lb.current_speed, accel_lb,
            longitudinal_low_ff, CONTROL_WHEEL_LB,
            speed_ff_ks[CONTROL_WHEEL_LB],
            speed_ff_kv[CONTROL_WHEEL_LB],
            speed_ff_ka[CONTROL_WHEEL_LB]);
        ff_rb = Control_CalcLongitudinalPiecewiseFeedForward(
            ff_target_rb, info_rb.current_speed, accel_rb,
            longitudinal_low_ff, CONTROL_WHEEL_RB,
            speed_ff_ks[CONTROL_WHEEL_RB],
            speed_ff_kv[CONTROL_WHEEL_RB],
            speed_ff_ka[CONTROL_WHEEL_RB]);
    }
    else
    {
        ff_lf = Control_CalcSpeedFeedForward(ff_target_lf, info_lf.current_speed, accel_lf,
                                             speed_ff_ks[CONTROL_WHEEL_LF],
                                             speed_ff_kv[CONTROL_WHEEL_LF],
                                             speed_ff_ka[CONTROL_WHEEL_LF]);
        ff_rf = Control_CalcSpeedFeedForward(ff_target_rf, info_rf.current_speed, accel_rf,
                                             speed_ff_ks[CONTROL_WHEEL_RF],
                                             speed_ff_kv[CONTROL_WHEEL_RF],
                                             speed_ff_ka[CONTROL_WHEEL_RF]);
        ff_lb = Control_CalcSpeedFeedForward(ff_target_lb, info_lb.current_speed, accel_lb,
                                             speed_ff_ks[CONTROL_WHEEL_LB],
                                             speed_ff_kv[CONTROL_WHEEL_LB],
                                             speed_ff_ka[CONTROL_WHEEL_LB]);
        ff_rb = Control_CalcSpeedFeedForward(ff_target_rb, info_rb.current_speed, accel_rb,
                                             speed_ff_ks[CONTROL_WHEEL_RB],
                                             speed_ff_kv[CONTROL_WHEEL_RB],
                                             speed_ff_ka[CONTROL_WHEEL_RB]);
    }

    s_dbg_pid_target_lf = target_lf;
    s_dbg_pid_target_rf = target_rf;
    s_dbg_pid_target_lb = target_lb;
    s_dbg_pid_target_rb = target_rb;

    s_dbg_raw_target_lf = raw_target_lf;
    s_dbg_raw_target_rf = raw_target_rf;
    s_dbg_raw_target_lb = raw_target_lb;
    s_dbg_raw_target_rb = raw_target_rb;

    s_dbg_ff_target_lf = ff_target_lf;
    s_dbg_ff_target_rf = ff_target_rf;
    s_dbg_ff_target_lb = ff_target_lb;
    s_dbg_ff_target_rb = ff_target_rb;

    s_dbg_ff_pwm_lf = ff_lf;
    s_dbg_ff_pwm_rf = ff_rf;
    s_dbg_ff_pwm_lb = ff_lb;
    s_dbg_ff_pwm_rb = ff_rb;

    s_dbg_pid_pwm_lf = pid_lf_out;
    s_dbg_pid_pwm_rf = pid_rf_out;
    s_dbg_pid_pwm_lb = pid_lb_out;
    s_dbg_pid_pwm_rb = pid_rb_out;

    if (force_lf_zero) PID_Reset(&pid_lf);
    if (force_rf_zero) PID_Reset(&pid_rf);
    if (force_lb_zero) PID_Reset(&pid_lb);
    if (force_rb_zero) PID_Reset(&pid_rb);

    pwm.lf = force_lf_zero ? 0.0f :
        Control_LimitWheelPwm(ff_lf + pid_lf_out + brake_lf_comp, pid_lf.max_output);
    pwm.rf = force_rf_zero ? 0.0f :
        Control_LimitWheelPwm(ff_rf + pid_rf_out + brake_rf_comp, pid_rf.max_output);
    pwm.lb = force_lb_zero ? 0.0f :
        Control_LimitWheelPwm(ff_lb + pid_lb_out + brake_lb_comp, pid_lb.max_output);
    pwm.rb = force_rb_zero ? 0.0f :
        Control_LimitWheelPwm(ff_rb + pid_rb_out + brake_rb_comp, pid_rb.max_output);

    s_dbg_final_pwm_lf = pwm.lf;
    s_dbg_final_pwm_rf = pwm.rf;
    s_dbg_final_pwm_lb = pwm.lb;
    s_dbg_final_pwm_rb = pwm.rb;

    if (!s_pid_output_suspended)
    {
        info_lf.current_pwm = pwm.lf;
        info_rf.current_pwm = pwm.rf;
        info_lb.current_pwm = pwm.lb;
        info_rb.current_pwm = pwm.rb;
    }

    return pwm;
}

static void Control_OutputWheelPWM(const Control_WheelPwm_t *pwm)
{
    if (pwm == NULL) return;

    // -----------------------------------------------------------
    // 第三步：输出 PWM
    // -----------------------------------------------------------
    // Stage: Motor PWM output
    if (!s_pid_output_suspended) {
        int16_t out_lf = (int16_t)pwm->lf;
        int16_t out_rf = (int16_t)pwm->rf;
        int16_t out_lb = (int16_t)pwm->lb;
        int16_t out_rb = (int16_t)pwm->rb;

        Forward_Preload_Apply(&out_lf, &out_rf, &out_lb, &out_rb);

        s_dbg_final_pwm_lf = (float)out_lf;
        s_dbg_final_pwm_rf = (float)out_rf;
        s_dbg_final_pwm_lb = (float)out_lb;
        s_dbg_final_pwm_rb = (float)out_rb;

        info_lf.current_pwm = out_lf;
        info_rf.current_pwm = out_rf;
        info_lb.current_pwm = out_lb;
        info_rb.current_pwm = out_rb;

        Motor_Set_PWM(out_lf, out_rf, out_lb, out_rb);
    }
    else
    {
        s_dbg_final_pwm_lf = 0.0f;
        s_dbg_final_pwm_rf = 0.0f;
        s_dbg_final_pwm_lb = 0.0f;
        s_dbg_final_pwm_rb = 0.0f;
    }
    // Motor_Set_PWM(800, 800, 800, 800);
}

// static void Control_OutputWheelPWM(const Control_WheelPwm_t *pwm)
// {
//     if (pwm == NULL) return;

//     // 正常闭环逻辑（临时注释掉）
//     // if (!s_pid_output_suspended) {
//     //     Motor_Set_PWM((int16_t)pwm->lf, (int16_t)pwm->rf, (int16_t)pwm->lb, (int16_t)pwm->rb);
//     // }

//     // =========================================================
//     // 【FFT测试专用：延时启动与自动停车脚本】
//     // 依赖全局变量 g_sys_ms (在 isr.c 中每10ms累加)
//     // =========================================================
    
//     // 阶段 1：上电前 5 秒 (0 ~ 5000ms)
//     // 作用：给你时间拔掉下载线，把车平稳放在赛道上，人退后
//     if (g_sys_ms < 5000) 
//     {
//         Motor_Set_PWM(0, 0, 0, 0); 
//     }
//     // 阶段 2：狂奔测试期 (5000ms ~ 12000ms)
//     // 作用：匀速开环跑 7 秒，抓取最纯正的机械噪音
//     else if (g_sys_ms >= 5000 && g_sys_ms < 12000) 
//     {
//         // 建议值：3000~4000，确保电机能转起来且速度不至于失控
//         Motor_Set_PWM(800, 800, 800, 800); 
//     }
//     // 阶段 3：测试结束，自动锁死 (> 12000ms)
//     // 作用：防止车跑得太远撞墙，安全回收
//     else 
//     {
//         Motor_Set_PWM(0, 0, 0, 0); 
//     }
// }

static void Control_LogSpeedLoopData(float target_vy)
{
// ================== [修改] 10ms 高频实验数据采集 ==================
        // Stage: Logging
        App_Log_Data_t log_data;
        log_data.timestamp   = g_sys_ms;
        
        // 【核心修改】：为了方便算 Q 矩阵，直接输出带符号的物理真实漂移速度 (deg/s)
        // 注意负号，匹配你的 IMU 硬件 Z 轴朝向
        log_data.raw_wz      = -(float)imu660ra_gyro_z / 16.4f;   
        
        log_data.cal_wz      = App_IMU660RA_GetWzDegS();
        log_data.bias_gz     = g_imu_data.bias_gz;
        log_data.temperature = imu660ra_temperature;       
        log_data.yaw         = App_IMU660RA_GetYawDeg();
        log_data.target_vy   = target_vy;
        log_data.speed_lf    = (int16_t)info_lf.current_speed;
        log_data.speed_rf    = (int16_t)info_rf.current_speed;
        log_data.speed_lb    = (int16_t)info_lb.current_speed;
        log_data.speed_rb    = (int16_t)info_rb.current_speed;
        log_data.odom_x      = g_odom.x_cm;
        log_data.odom_y      = g_odom.y_cm;

        // 【核心观测值】：编码器正解角速度 (用于算 R 矩阵)
        {
            float _enc_vx, _enc_vy, _enc_wz;
            Mecanum_SolveForward(
                info_lf.current_speed, info_rf.current_speed,
                info_lb.current_speed, info_rb.current_speed,
                MECANUM_K_CM, &_enc_vx, &_enc_vy, &_enc_wz);
            log_data.enc_wz = _enc_wz * MECANUM_RAD2DEG; // rad/s → deg/s
        }

        log_data.test_phase = 0; // 暂时用不到，填 0 即可
        // ===== [新增结束] =====

        App_Log_Add_Task(&log_data);
        Debug_YAW_Waveform(s_lock_yaw_target, App_IMU660RA_GetYawDeg(), s_last_yaw_output);
}

void Speed_Loop_Update(uint8_t ticks)
{
    Control_ChassisSnapshot_t snapshot;
    Control_WheelPwm_t pwm;

    Control_UpdateWheelFeedback(ticks);

    // Direct PWM mode has absolute output priority. While active, do not run
    // speed PID/feed-forward/ramp, heading/yaw-rate/position loops, or
    // MODE_CHASSIS inverse kinematics.
    if (Control_UpdateDirectPwm())
    {
        return;
    }

    Control_UpdateOdometryAndPositionLoop();

    /*
     * An active lateral START_PWM pulse owns the motor output before heading/
     * yaw-rate, inverse kinematics, ramp, feed-forward, and speed PID are
     * evaluated. Odometry and the position state continue updating, but their
     * corrections never reach the motors during the pulse. At 80 ms this
     * resets all four speed PIDs and lets the normal loop take over at once.
     */
    if (Control_UpdateActiveLateralStart())
    {
        return;
    }

    Control_TakeChassisSnapshot(&snapshot);
    if (Control_TryStartLateralPulse(&snapshot))
    {
        return;
    }

    if (!Control_UpdateWheelTargetFromSpinSpd()) {
        Control_UpdateWheelTargetFromChassis(&snapshot);
    } else {
        (void)Control_UpdateSpinStartupBoost(&snapshot, 0.0f, 0.0f, 0.0f);
    }
    pwm = Control_UpdateWheelPID(&snapshot);
    Control_OutputWheelPWM(&pwm);
    
    // 【修改】注释掉旧的日志采集
    // Control_LogSpeedLoopData(snapshot.vy);
    
    // Launch test owns high-rate CSV logging while it is running.
    if (LaunchTest_IsRunning())
    {
        App_Log_Launch_Data_t launch_log_data;
        LaunchTest_Update_10ms();
        LaunchTest_FillLog(&launch_log_data);
        App_Log_Add_Launch_Task(&launch_log_data);
    }
}


// ==================================================
// 函数名称：PID_Calc
// 功能描述：增量式 PID 控制器
// 输入参数：
//   *pid   : 具体的 PID 结构体指针 (某个轮子的参数)
//   target : 目标速度
//   current: 当前实际速度
// 返回值  : 计算出的 PWM 值
// ==================================================
static void Control_GetScheduledSpeedPidGains(Control_WheelIndex_t wheel,
                                               float target_speed,
                                               Speed_PID_Gains_t *gains)
{
    float high_kp;
    float high_ki;
    float high_kd;
    float abs_target_speed;
    float low0_kp;
    float low0_ki;
    float low0_kd;
    float low1_kp;
    float low1_ki;
    float low1_kd;
    Control_SpeedPidMode_t mode;

    if (gains == NULL) return;

    mode = s_speed_pid_mode;
    if (mode == CONTROL_SPEED_PID_MODE_AGGRESSIVE)
    {
        low0_kp = s_speed_pid_aggr_low0_kp;
        low0_ki = s_speed_pid_aggr_low0_ki;
        low0_kd = s_speed_pid_aggr_low0_kd;
        low1_kp = s_speed_pid_aggr_low1_kp;
        low1_ki = s_speed_pid_aggr_low1_ki;
        low1_kd = s_speed_pid_aggr_low1_kd;
    }
    else
    {
        low0_kp = s_speed_pid_low0_kp;
        low0_ki = s_speed_pid_low0_ki;
        low0_kd = s_speed_pid_low0_kd;
        low1_kp = s_speed_pid_low1_kp;
        low1_ki = s_speed_pid_low1_ki;
        low1_kd = s_speed_pid_low1_kd;
    }

    switch (wheel)
    {
        case CONTROL_WHEEL_LF:
            high_kp = pid_lf.Kp;
            high_ki = pid_lf.Ki;
            high_kd = pid_lf.Kd;
            break;

        case CONTROL_WHEEL_RF:
            high_kp = pid_rf.Kp;
            high_ki = pid_rf.Ki;
            high_kd = pid_rf.Kd;
            break;

        case CONTROL_WHEEL_LB:
            high_kp = pid_lb.Kp;
            high_ki = pid_lb.Ki;
            high_kd = pid_lb.Kd;
            break;

        case CONTROL_WHEEL_RB:
            high_kp = pid_rb.Kp;
            high_ki = pid_rb.Ki;
            high_kd = pid_rb.Kd;
            break;

        default:
            high_kp = low1_kp;
            high_ki = low1_ki;
            high_kd = low1_kd;
            break;
    }

    abs_target_speed = fabsf(target_speed);

    if (mode == CONTROL_SPEED_PID_MODE_AGGRESSIVE)
    {
        if (abs_target_speed <= SPEED_PID_LOW0_MAX_CM_S)
        {
            gains->kp = low0_kp;
            gains->ki = low0_ki;
            gains->kd = low0_kd;
        }
        else if (abs_target_speed < SPEED_PID_LOW1_MIN_CM_S)
        {
            float t = (abs_target_speed - SPEED_PID_LOW0_MAX_CM_S) /
                      (SPEED_PID_LOW1_MIN_CM_S - SPEED_PID_LOW0_MAX_CM_S);
            gains->kp = low0_kp + t * (low1_kp - low0_kp);
            gains->ki = low0_ki + t * (low1_ki - low0_ki);
            gains->kd = low0_kd + t * (low1_kd - low0_kd);
        }
        else if (abs_target_speed <= SPEED_PID_LOW1_MAX_CM_S)
        {
            gains->kp = low1_kp;
            gains->ki = low1_ki;
            gains->kd = low1_kd;
        }
        else if (abs_target_speed >= SPEED_PID_HIGH_MIN_CM_S)
        {
            gains->kp = high_kp;
            gains->ki = high_ki;
            gains->kd = high_kd;
        }
        else
        {
            float t = (abs_target_speed - SPEED_PID_LOW1_MAX_CM_S) /
                      (SPEED_PID_HIGH_MIN_CM_S - SPEED_PID_LOW1_MAX_CM_S);
            gains->kp = low1_kp + t * (high_kp - low1_kp);
            gains->ki = low1_ki + t * (high_ki - low1_ki);
            gains->kd = low1_kd + t * (high_kd - low1_kd);
        }
        return;
    }

    // --- 新增：极低速/停车平滑区 (0 ~ 3.0 cm/s) ---
    // 把你实测不震荡的参数写在这里
    float stop_kp = 44.83f;
    float stop_ki = 0.58f;
    float stop_kd = 0.0f;
    float stop_max_speed = 3.0f; // 3cm/s为分界线

    if (abs_target_speed <= stop_max_speed)
    {
        // 1. 极低速/停车区：使用温和参数，彻底屏蔽编码器噪声，消除震荡
        gains->kp = stop_kp;
        gains->ki = stop_ki;
        gains->kd = stop_kd;
    }
    else if (abs_target_speed <= SPEED_PID_LOW0_MAX_CM_S)
    {
        // 2. 爬行起步区 (3 ~ 10 cm/s)：线性插值过渡
        // low0 默认与极低速区一致，保留插值流程供后续调参使用
        float t = (abs_target_speed - stop_max_speed) / 
                  (SPEED_PID_LOW0_MAX_CM_S - stop_max_speed);
        
        gains->kp = stop_kp + t * (low0_kp - stop_kp);
        gains->ki = stop_ki + t * (low0_ki - stop_ki);
        gains->kd = stop_kd + t * (low0_kd - stop_kd);
    }
    else if (abs_target_speed < SPEED_PID_LOW1_MIN_CM_S)
    {
        float t = (abs_target_speed - SPEED_PID_LOW0_MAX_CM_S) /
                  (SPEED_PID_LOW1_MIN_CM_S - SPEED_PID_LOW0_MAX_CM_S);
        gains->kp = low0_kp + t * (low1_kp - low0_kp);
        gains->ki = low0_ki + t * (low1_ki - low0_ki);
        gains->kd = low0_kd + t * (low1_kd - low0_kd);
    }
    else if (abs_target_speed <= SPEED_PID_LOW1_MAX_CM_S)
    {
        gains->kp = low1_kp;
        gains->ki = low1_ki;
        gains->kd = low1_kd;
    }
    else if (abs_target_speed >= SPEED_PID_HIGH_MIN_CM_S)
    {
        gains->kp = high_kp;
        gains->ki = high_ki;
        gains->kd = high_kd;
    }
    else
    {
        float t = (abs_target_speed - SPEED_PID_LOW1_MAX_CM_S) /
                  (SPEED_PID_HIGH_MIN_CM_S - SPEED_PID_LOW1_MAX_CM_S);
        gains->kp = low1_kp + t * (high_kp - low1_kp);
        gains->ki = low1_ki + t * (high_ki - low1_ki);
        gains->kd = low1_kd + t * (high_kd - low1_kd);
    }
}

static float PID_Calc_WithGains(Speed_PID_t *pid,
                                float target,
                                float current,
                                const Speed_PID_Gains_t *gains)
{
    if (pid == NULL || gains == NULL) return 0.0f;

    if (target == 0.0f && fabsf(current) < 3.0f) {
        pid->output = 0.0f;
        pid->error_prev = 0.0f;
        pid->error_prev2 = 0.0f;
        return 0.0f;
    }

    float error = target - current;

    // 2. 增量式 PID 计算
    float p_term = gains->kp * (error - pid->error_prev);
    float i_term = gains->ki * error;
    float d_term = gains->kd * (error - 2.0f * pid->error_prev + pid->error_prev2);

    float output_increment = p_term + i_term + d_term;
    pid->output += output_increment;

    // 3. 更新历史误差
    pid->error_prev2 = pid->error_prev;
    pid->error_prev  = error;

    // 4. PID 内部输出限幅
    if (pid->output > pid->max_output) pid->output = pid->max_output;
    else if (pid->output < -pid->max_output) pid->output = -pid->max_output;

    // 5. 改良后的平滑死区补偿
    float final_output = pid->output;
    if (pid->dead_zone > 0.0f)
    {
        // 设定启动阈值，防止在0点附近正反向来回横跳
        float start_threshold = 10.0f; 
        
        if (final_output > start_threshold) {
            final_output += pid->dead_zone;
        }
        else if (final_output < -start_threshold) {
            final_output -= pid->dead_zone;
        }
        else {
            final_output = 0.0f; // 在零点微调区间不发力，交给静摩擦
        }
    }

    // 6. 最终安全限幅
    if (final_output > pid->max_output) final_output = pid->max_output;
    else if (final_output < -pid->max_output) final_output = -pid->max_output;

    return final_output;
}

float PID_Calc(Speed_PID_t *pid, float target, float current)
{
    Speed_PID_Gains_t gains;

    if (pid == NULL) return 0.0f;

    gains.kp = pid->Kp;
    gains.ki = pid->Ki;
    gains.kd = pid->Kd;
    return PID_Calc_WithGains(pid, target, current, &gains);
}

static float PID_Calc_WithErrorDeadband(Speed_PID_t *pid,
                                        float target,
                                        float current,
                                        float err_deadband,
                                        const Speed_PID_Gains_t *gains)
{
    if (pid == NULL || gains == NULL) return 0.0f;

    if (fabsf(target) <= SPEED_BRAKE_RAW_ZERO_EPS) {
        return PID_Calc_WithGains(pid, target, current, gains);
    }

    if (!(err_deadband > 0.0f)) {
        return PID_Calc_WithGains(pid, target, current, gains);
    }

    float error = target - current;
    if (fabsf(error) < err_deadband)
    {
        pid->error_prev2 = pid->error_prev;
        pid->error_prev = error;
        return pid->output;
    }

    return PID_Calc_WithGains(pid, target, current, gains);
}

float PID_Calc_YawRate(YawRate_PID_t *pid, float target_rad_s, float feedback_rad_s)
{
    if (pid == NULL) return 0.0f;

    float dead_zone = (pid->dead_zone > 0.0f) ? pid->dead_zone : 0.0f;
    float error = target_rad_s - feedback_rad_s;
    float active_error = (fabsf(error) < dead_zone) ? 0.0f : error;

    if (fabsf(target_rad_s) <= dead_zone && fabsf(feedback_rad_s) <= dead_zone)
    {
        pid->integral_sum = 0.0f;
        pid->error_prev = 0.0f;
        return 0.0f;
    }

    pid->integral_sum += active_error * CHASSIS_YAW_RATE_PID_DT_S;

    float i_limit = fabsf(pid->integral_limit);
    if (i_limit > 0.0f)
    {
        if (pid->integral_sum > i_limit) pid->integral_sum = i_limit;
        else if (pid->integral_sum < -i_limit) pid->integral_sum = -i_limit;
    }

    float derivative = (active_error - pid->error_prev) / CHASSIS_YAW_RATE_PID_DT_S;
    float correction =
        (pid->Kp * active_error) +
        (pid->Ki * pid->integral_sum) +
        (pid->Kd * derivative);
    float output = target_rad_s + correction;

    pid->error_prev = active_error;

    float max_output = fabsf(pid->max_output);
    if (max_output > 0.0f)
    {
        if (output > max_output) output = max_output;
        else if (output < -max_output) output = -max_output;
    }

    return output;
}


float PID_Calc_Heading(Heading_PID_t *pid, float target_angle, float current_angle)
{
    float error, active_error, p_term, d_term;
    float output;

    // 1. 计算误差
    error = Control_WrapAngleErrorDeg(target_angle - current_angle);
    active_error = error; // 引入活跃误差变量

    // 【核心修复】：死区处理，将当前活跃误差钳制为0，冻结积分和响应，但保留历史积分输出
    if (fabsf(error) < pid->dead_zone) {
        active_error = 0.0f; 
        // 绝对不要执行 pid->integral_sum = 0.0f;
    }

    // 2. 积分项 (位置式 PID 需要累加误差)
    pid->integral_sum += active_error;
    // 积分限幅 (抗饱和)
    if (pid->integral_sum > pid->integral_limit) pid->integral_sum = pid->integral_limit;
    else if (pid->integral_sum < -pid->integral_limit) pid->integral_sum = -pid->integral_limit;

    // 3. 计算各项
    p_term = pid->Kp * active_error;
    float i_term = pid->Ki * pid->integral_sum;
    d_term = pid->Kd * (active_error - pid->error_prev);

    // 4. 总输出
    output = p_term + i_term + d_term;
    
    // 5. 更新历史
    pid->error_prev = active_error;

    // 6. 输出限幅
    if (output > pid->max_output) output = pid->max_output;
    else if (output < -pid->max_output) output = -pid->max_output;

    return output;
}
