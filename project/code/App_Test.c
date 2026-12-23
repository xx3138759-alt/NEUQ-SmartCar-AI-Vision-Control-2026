/**
 * @file    App_Test.c
 * @brief   航向漂移自动化测试模块
 *
 * 测试路径设计（每圈 ~60秒，场地 2.7m x 1.9m）：
 *   Phase 1: 矩形顺时针  — 测试持续直线行驶 + 4次90°转弯
 *   Phase 2: 矩形逆时针  — 反方向，检测CW/CCW不对称漂移
 *   Phase 3: S型曲线      — 测试对角线运动、频繁变向
 *   Phase 4: 直线往返     — 纯直线最敏感于航向漂移
 *
 * 每圈回到起点后，串口输出本圈累计漂移角度。
 * 全部完成后输出总漂移和漂移率（°/min）。
 *
 * 接口调用链（与正常导航完全一致）：
 *   App_Test_Update() → Move_To() → Position_Loop_Update() → Chassis_SetVX/VY()
 *     → Speed_Loop_Update() [航向锁定 PID] → Mecanum_SolveInverse() → PID_Calc() → Motor PWM
 */

#include "App_Test.h"
#include "App_Control.h"
#include "App_Test_Spd1.h"
#include "App_Test_Inertia.h"
#include "App_Action.h"
#include "App_Posture.h"
#include "App_Orbit.h"
#include "Driver_Motor.h"
#include "Driver_Uart.h"
#include "Driver_Encoder.h"
#include "App_IMU660RA.h"
#include "mecanum.h"
#include "mecanum_config.h"
#include <math.h>
#include <stdio.h>

// ==================== 外部依赖 ====================
extern volatile uint32_t g_sys_ms;
extern Odometry_t g_odom;
// extern void WirelessUart_WriteString(char *str);
extern uint8_t g_nav_mode_enabled;
extern void Nav_ForceReset(void);
extern void Control_GetWheelDebugData2(uint8_t wheel,
                                       float *raw_target_speed,
                                       float *pid_target_speed,
                                       float *ff_target_speed,
                                       float *current_speed,
                                       float *ff_pwm,
                                       float *pid_pwm,
                                       float *final_pwm);

// ==================== 航点表 ====================
// 场地 270cm x 190cm，起点 (30,30) [SET 1 1]
// 安全边界：(30, 30) ~ (240, 160)

typedef struct {
    float x_cm;
    float y_cm;
    uint8_t phase;  // 1=矩形CW, 2=矩形CCW, 3=S曲线, 4=直线往返
} TestWP_t;

static const TestWP_t s_wp[] = {

    // ====== Phase 1: 矩形顺时针 (CW) ======
    // 起点(30,30) → 右下 → 右上 → 左上 → 回到起点
    {240.0f,  30.0f, 1},   // WP0:  直线 +X (210cm)
    {240.0f, 160.0f, 1},   // WP1:  直线 +Y (130cm)
    { 30.0f, 160.0f, 1},   // WP2:  直线 -X (210cm)
    { 30.0f,  30.0f, 1},   // WP3:  直线 -Y 回起点 (130cm)
    //                         小计: 680cm

    // ====== Phase 2: 矩形逆时针 (CCW) ======
    // 起点(30,30) → 左上 → 右上 → 右下 → 回到起点
    { 30.0f, 160.0f, 2},   // WP4:  直线 +Y
    {240.0f, 160.0f, 2},   // WP5:  直线 +X
    {240.0f,  30.0f, 2},   // WP6:  直线 -Y
    { 30.0f,  30.0f, 2},   // WP7:  直线 -X 回起点
    //                         小计: 680cm

    // ====== Phase 3: S型曲线 ======
    // 大幅对角线穿越，测试侧移/斜行能力
    { 90.0f, 160.0f, 3},   // WP8:  对角线（斜向右上）
    {180.0f,  30.0f, 3},   // WP9:  对角线（斜向右下）
    {240.0f, 160.0f, 3},   // WP10: 对角线（斜向右上）
    {135.0f,  95.0f, 3},   // WP11: 回中心
    //                         小计: ~580cm

    // ====== Phase 4: 直线往返 ======
    // 纯X方向往返，航向漂移最敏感的场景
    { 30.0f,  95.0f, 4},   // WP12: 左墙中点
    {240.0f,  95.0f, 4},   // WP13: 右墙中点 (210cm)
    { 30.0f,  95.0f, 4},   // WP14: 回左墙 (210cm)
    { 30.0f,  30.0f, 4},   // WP15: 回起点
    //                         小计: ~485cm
};

// 总计每圈: ~2425cm ≈ 24m，@40cm/s ≈ 60秒/圈

#define WP_COUNT   (sizeof(s_wp) / sizeof(s_wp[0]))

// ==================== 配置参数 ====================
#define ARRIVE_DIST_CM     6.0f     // 到达判定距离 (略大于位置环的4cm容差)
#define MIN_MOVE_MS        500      // 下发Move_To后至少等500ms才检测到达
#define WP_TIMEOUT_MS      30000    // 单个航点超时 30秒（防卡死）

// ==================== 状态机 ====================
typedef enum {
    TS_IDLE = 0,
    TS_RUNNING,
    TS_DONE
} TestState_t;

typedef enum {
    FF_TEST_IDLE = 0,
    FF_TEST_SETTLE,
    FF_TEST_SAMPLE,
    FF_TEST_DONE
} FF_TestState_t;

typedef enum {
    LOADFF_IDLE = 0,
    LOADFF_START_RUN,
    LOADFF_RUNNING,
    LOADFF_PRINT_RESULT,
    LOADFF_WAIT_PLACE,
    LOADFF_DONE
} LoadFF_State_t;

typedef enum {
    LATLOADFF_IDLE = 0,
    LATLOADFF_START_RUN,
    LATLOADFF_RUNNING,
    LATLOADFF_PRINT_RESULT,
    LATLOADFF_WAIT_PLACE,
    LATLOADFF_DONE
} LatLoadFF_State_t;

typedef enum {
    LATLOADFF_DIR_LEFT = 0,
    LATLOADFF_DIR_RIGHT
} LatLoadFF_Dir_t;

typedef enum {
    SPINFF_IDLE = 0,
    SPINFF_START_RUN,
    SPINFF_SETTLE,
    SPINFF_SAMPLE,
    SPINFF_PRINT_RESULT,
    SPINFF_WAIT_PLACE,
    SPINFF_DONE
} SpinFF_State_t;

typedef enum {
    SPINFF_DIR_POS = 0,
    SPINFF_DIR_NEG
} SpinFF_Dir_t;

typedef enum {
    LATSPDFIT_IDLE = 0,
    LATSPDFIT_WAIT_PLACE,
    LATSPDFIT_START_RUN,
    LATSPDFIT_SETTLE,
    LATSPDFIT_SAMPLE,
    LATSPDFIT_STOP,
    LATSPDFIT_STOP_HOLD,
    LATSPDFIT_PRINT_STEP,
    LATSPDFIT_NEXT_SPEED,
    LATSPDFIT_DONE
} LatSpdFit_State_t;

typedef struct {
    uint32_t n;
    float sum_x;
    float sum_y;
    float sum_xx;
    float sum_xy;
} LatSpdFit_Accum_t;

typedef enum {
    DZLOAD_IDLE = 0,
    DZLOAD_PREPARE,
    DZLOAD_APPLY_PWM,
    DZLOAD_OBSERVE,
    DZLOAD_PRINT_TRY,
    DZLOAD_WAIT_STOP,
    DZLOAD_DONE,
    DZLOAD_ABORT,
    DZLOAD_RECOVER
} DZLoad_State_t;

typedef enum {
    LAUNCH_TEST_IDLE = 0,
    LAUNCH_TEST_STATIC,
    LAUNCH_TEST_RUNNING,
    LAUNCH_TEST_STOPPING
} LaunchTest_State_t;

static TestState_t s_state = TS_IDLE;
static uint16_t    s_wp_idx = 0;          // 当前航点索引
static uint8_t     s_cycle = 0;           // 已完成圈数
static uint8_t     s_max_cycles = 5;      // 目标圈数
static uint32_t    s_move_start_ms = 0;   // 当前航点发出时间
static uint8_t     s_current_phase = 0;   // 当前阶段号 (供日志)
static float       s_yaw_at_start = 0.0f; // 测试开始时的 yaw
static float       s_yaw_at_cycle = 0.0f; // 本圈开始时的 yaw
static uint32_t    s_test_start_ms = 0;   // 测试开始的时间戳

// ==================== 接口实现 ====================

#define FF_TEST_SETTLE_MS        5000U
#define FF_TEST_SAMPLE_MS        5000U
#define FF_TEST_SAMPLE_PERIOD_MS 10U
#define FF_TEST_SPEED_MIN_CM_S   10.0f
#define FF_TEST_SPEED_MAX_CM_S   100.0f

#define LOADFF_PWM_MAX           10000
#define LOADFF_RUN_DIST_CM       280.0f
#define LOADFF_SAMPLE_START_CM   40.0f
#define LOADFF_SAMPLE_END_CM     240.0f
#define LOADFF_WAIT_MS           10000U
#define LOADFF_TIMEOUT_MS        20000U
#define LOADFF_SAMPLE_PERIOD_MS  10U
#define LOADFF_OVERSPEED_MARGIN  20.0f

#define SPINFF_SETTLE_MS         2000U
#define SPINFF_SAMPLE_MS         5000U
#define SPINFF_WAIT_MS           2000U
#define SPINFF_TIMEOUT_MS        20000U
#define SPINFF_SAMPLE_PERIOD_MS  10U
#define SPINFF_OVERSPEED_MARGIN  20.0f

#define LATSPDFIT_WAIT_PLACE_MS      5000U
#define LATSPDFIT_SETTLE_MS          1000U
#define LATSPDFIT_SAMPLE_MS          2500U
#define LATSPDFIT_STOP_HOLD_MS       800U
#define LATSPDFIT_SAMPLE_PERIOD_MS   10U
#define LATSPDFIT_RUN_TIMEOUT_MS     6000U
#define LATSPDFIT_MAX_RUN_DIST_CM    400.0f
#define LATSPDFIT_MIN_SAMPLE_COUNT   50U
#define LATSPDFIT_MIN_ABS_SPEED      2.0f
#define LATSPDFIT_PWM_MARGIN         100.0f
#define SPDFIT_MAX_SPEED_CM_S        120.0f
#define LATSPDFIT_FIT_DENOM_EPS      0.0001f
#define LATSPDFIT_WHEEL_COUNT        4U

#define DZLOAD_PWM_ABS_MAX             10000
#define DZLOAD_CMD_MAX_PWM             1500
#define DZLOAD_PREPARE_MS              300U
#define DZLOAD_OBSERVE_MS              1000U
#define DZLOAD_TRY_TIMEOUT_MS          1500U
#define DZLOAD_WAIT_STOP_MS            1000U
#define DZLOAD_RECOVER_MIN_MS          1000U
#define DZLOAD_RECOVER_MAX_MS          2000U
#define DZLOAD_SAMPLE_PERIOD_MS        10U
#define DZLOAD_MOVE_START_DIST_CM      1.5f
#define DZLOAD_SPIN_START_YAW_DEG      3.0f
#define DZLOAD_WHEEL_AVG_MIN_CM_S      1.5f
#define DZLOAD_RECOVER_STILL_CM_S      1.0f
#define DZLOAD_TRANSLATE_ABORT_DIST_CM 30.0f
#define DZLOAD_SPIN_ABORT_YAW_DEG      45.0f
#define DZLOAD_OVERSPEED_CM_S          80.0f

#define LAUNCH_TEST_STATIC_MS      1000U
#define LAUNCH_TEST_RUN_DIST_CM    280.0f
#define LAUNCH_TEST_STOP_MS        2000U
#define LAUNCH_TEST_PWM_MAX        10000

static FF_TestState_t s_ff_state = FF_TEST_IDLE;
static FF_TestWheel_t s_ff_wheel = FF_TEST_WHEEL_LF;
static int16_t        s_ff_pwm = 0;
static int16_t        s_ff_pwm_step = 0;
static int16_t        s_ff_pwm_max = 0;
static uint32_t       s_ff_phase_start_ms = 0;
static uint32_t       s_ff_last_sample_ms = 0;
static float          s_ff_speed_sum = 0.0f;
static uint32_t       s_ff_sample_count = 0;

static LoadFF_State_t s_loadff_state = LOADFF_IDLE;
static int16_t        s_loadff_pwm = 0;
static int16_t        s_loadff_step = 0;
static float          s_loadff_max_speed = 0.0f;
static float          s_loadff_start_x = 0.0f;
static float          s_loadff_start_y = 0.0f;
static uint32_t       s_loadff_run_start_ms = 0;
static uint32_t       s_loadff_wait_start_ms = 0;
static uint32_t       s_loadff_last_sample_ms = 0;
static float          s_loadff_lf_sum = 0.0f;
static float          s_loadff_rf_sum = 0.0f;
static float          s_loadff_lb_sum = 0.0f;
static float          s_loadff_rb_sum = 0.0f;
static float          s_loadff_lf_avg = 0.0f;
static float          s_loadff_rf_avg = 0.0f;
static float          s_loadff_lb_avg = 0.0f;
static float          s_loadff_rb_avg = 0.0f;
static uint32_t       s_loadff_sample_count = 0;
static uint8_t        s_loadff_finish_after_wait = 0;

static LatLoadFF_State_t s_latloadff_state = LATLOADFF_IDLE;
static LatLoadFF_Dir_t   s_latloadff_dir = LATLOADFF_DIR_LEFT;
static int16_t           s_latloadff_pwm = 0;
static int16_t           s_latloadff_step = 0;
static float             s_latloadff_max_speed = 0.0f;
static float             s_latloadff_start_x = 0.0f;
static float             s_latloadff_start_y = 0.0f;
static uint32_t          s_latloadff_run_start_ms = 0;
static uint32_t          s_latloadff_wait_start_ms = 0;
static uint32_t          s_latloadff_last_sample_ms = 0;
static float             s_latloadff_lf_sum = 0.0f;
static float             s_latloadff_rf_sum = 0.0f;
static float             s_latloadff_lb_sum = 0.0f;
static float             s_latloadff_rb_sum = 0.0f;
static float             s_latloadff_lf_avg = 0.0f;
static float             s_latloadff_rf_avg = 0.0f;
static float             s_latloadff_lb_avg = 0.0f;
static float             s_latloadff_rb_avg = 0.0f;
static uint32_t          s_latloadff_sample_count = 0;
static uint8_t           s_latloadff_finish_after_wait = 0;

static SpinFF_State_t s_spinff_state = SPINFF_IDLE;
static SpinFF_Dir_t   s_spinff_dir = SPINFF_DIR_POS;
static int16_t        s_spinff_pwm = 0;
static int16_t        s_spinff_step = 0;
static float          s_spinff_max_speed = 0.0f;
static uint32_t       s_spinff_phase_start_ms = 0;
static uint32_t       s_spinff_run_start_ms = 0;
static uint32_t       s_spinff_wait_start_ms = 0;
static uint32_t       s_spinff_last_sample_ms = 0;
static float          s_spinff_lf_sum = 0.0f;
static float          s_spinff_rf_sum = 0.0f;
static float          s_spinff_lb_sum = 0.0f;
static float          s_spinff_rb_sum = 0.0f;
static float          s_spinff_lf_avg = 0.0f;
static float          s_spinff_rf_avg = 0.0f;
static float          s_spinff_lb_avg = 0.0f;
static float          s_spinff_rb_avg = 0.0f;
static uint32_t       s_spinff_sample_count = 0;
static uint8_t        s_spinff_finish_after_wait = 0;

static LatSpdFit_State_t s_latspdfit_state = LATSPDFIT_IDLE;
static LatSpdFit_Dir_t   s_latspdfit_dir = LATSPDFIT_DIR_YL;
static float             s_latspdfit_start_vy = 0.0f;
static float             s_latspdfit_step_vy = 0.0f;
static float             s_latspdfit_max_vy = 0.0f;
static float             s_latspdfit_current_vy = 0.0f;
static float             s_latspdfit_start_x = 0.0f;
static float             s_latspdfit_start_y = 0.0f;
static uint32_t          s_latspdfit_phase_start_ms = 0U;
static uint32_t          s_latspdfit_run_start_ms = 0U;
static uint32_t          s_latspdfit_last_sample_ms = 0U;
static float             s_latspdfit_speed_sum[LATSPDFIT_WHEEL_COUNT] = {0.0f};
static float             s_latspdfit_pwm_sum[LATSPDFIT_WHEEL_COUNT] = {0.0f};
static float             s_latspdfit_speed_avg[LATSPDFIT_WHEEL_COUNT] = {0.0f};
static float             s_latspdfit_pwm_avg[LATSPDFIT_WHEEL_COUNT] = {0.0f};
static uint32_t          s_latspdfit_sample_count = 0U;
static const char       *s_latspdfit_skip_reason = NULL;
static LatSpdFit_Accum_t s_latspdfit_fit[LATSPDFIT_WHEEL_COUNT];
static uint8_t           s_latspdfit_spdfit_output = 0U;

static DZLoad_State_t s_dzload_state = DZLOAD_IDLE;
static DZLoad_Dir_t   s_dzload_dir = DZLOAD_DIR_VX_POS;
static int16_t        s_dzload_pwm = 0;
static int16_t        s_dzload_step = 0;
static int16_t        s_dzload_max_pwm = 0;
static uint32_t       s_dzload_phase_start_ms = 0;
static uint32_t       s_dzload_wait_start_ms = 0;
static uint32_t       s_dzload_last_sample_ms = 0;
static float          s_dzload_start_x = 0.0f;
static float          s_dzload_start_y = 0.0f;
static float          s_dzload_start_yaw = 0.0f;
static float          s_dzload_dist_cm = 0.0f;
static float          s_dzload_dyaw_deg = 0.0f;
static float          s_dzload_lf_sum = 0.0f;
static float          s_dzload_rf_sum = 0.0f;
static float          s_dzload_lb_sum = 0.0f;
static float          s_dzload_rb_sum = 0.0f;
static float          s_dzload_lf_avg = 0.0f;
static float          s_dzload_rf_avg = 0.0f;
static float          s_dzload_lb_avg = 0.0f;
static float          s_dzload_rb_avg = 0.0f;
static uint32_t       s_dzload_sample_count = 0;
static uint8_t        s_dzload_try_success = 0;
static const char    *s_dzload_abort_reason = "UNKNOWN";

static LaunchTest_State_t s_launch_state = LAUNCH_TEST_IDLE;
static uint16_t           s_launch_test_id = 0;
static int16_t            s_launch_pwm = 0;
static uint32_t           s_launch_phase_start_ms = 0;
static float              s_launch_start_x = 0.0f;
static float              s_launch_start_y = 0.0f;
static float              s_launch_forward_dist_cm = 0.0f;

static const char *App_Test_FF_WheelName(FF_TestWheel_t wheel);
static float App_Test_FF_GetWheelSpeed(FF_TestWheel_t wheel);
static void App_Test_FF_SetWheelPWM(FF_TestWheel_t wheel, int16_t pwm);
static uint8_t App_Test_FF_ReachedPwmLimit(void);
static void App_Test_FF_Finish(const char *message);
static void App_Test_LoadFF_SetPWM(int16_t pwm);
static void App_Test_LoadFF_ClearSamples(void);
static void App_Test_LoadFF_PrepareOpenLoop(void);
static void App_Test_LoadFF_Finish(const char *message);
static float App_Test_LoadFF_RunDistCm(void);
static float App_Test_LoadFF_MaxAbs4(float a, float b, float c, float d);
static void App_Test_LatLoadFF_SetPWM(int16_t pwm);
static void App_Test_LatLoadFF_ClearSamples(void);
static void App_Test_LatLoadFF_PrepareOpenLoop(void);
static void App_Test_LatLoadFF_Finish(const char *message);
static float App_Test_LatLoadFF_RunDistCm(void);
static float App_Test_LatLoadFF_MaxAbs4(float a, float b, float c, float d);
static void App_Test_LatLoadFF_StartCommon(LatLoadFF_Dir_t dir, int16_t start_pwm, int16_t step_pwm, float max_speed_cm_s);
static void App_Test_Lateral_ForceStop(void);
static void App_Test_SpinFF_SetPWM(int16_t pwm);
static void App_Test_SpinFF_ClearSamples(void);
static void App_Test_SpinFF_PrepareOpenLoop(void);
static void App_Test_SpinFF_Finish(const char *message);
static float App_Test_SpinFF_MaxAbs4(float a, float b, float c, float d);
static void App_Test_SpinFF_StartCommon(SpinFF_Dir_t dir, int16_t start_pwm, int16_t step_pwm, float max_speed_cm_s);
static const char *App_Test_LatSpdFit_DirName(LatSpdFit_Dir_t dir);
static const char *App_Test_LatSpdFit_StateName(LatSpdFit_State_t state);
static const char *App_Test_LatSpdFit_WheelName(uint8_t wheel);
static void App_Test_LatSpdFit_ClearStep(void);
static void App_Test_LatSpdFit_ClearFit(void);
static void App_Test_LatSpdFit_StopMotion(void);
static void App_Test_LatSpdFit_ApplyTarget(void);
static float App_Test_LatSpdFit_RunDistCm(void);
static void App_Test_LatSpdFit_SampleOnce(void);
static const char *App_Test_LatSpdFit_ValidateStep(void);
static void App_Test_LatSpdFit_AddFitPoint(void);
static void App_Test_LatSpdFit_PrintStep(void);
static void App_Test_LatSpdFit_PrintResults(void);
static void App_Test_LatSpdFit_StartCommon(LatSpdFit_Dir_t dir,
                                           float start_speed_cm_s,
                                           float step_speed_cm_s,
                                           float max_speed_cm_s,
                                           uint8_t spdfit_output);
static void App_Test_LatSpdFit_StopCommon(uint8_t spdfit_output);
static const char *App_Test_DZLoad_DirName(DZLoad_Dir_t dir);
static uint8_t App_Test_DZLoad_IsValidDir(DZLoad_Dir_t dir);
static uint8_t App_Test_DZLoad_IsSpinDir(DZLoad_Dir_t dir);
static void App_Test_DZLoad_SetPWM(DZLoad_Dir_t dir, int16_t pwm);
static void App_Test_DZLoad_ClearSamples(void);
static void App_Test_DZLoad_PrepareOpenLoop(void);
static void App_Test_DZLoad_Finish(const char *message);
static void App_Test_DZLoad_StopOtherTests(void);
static float App_Test_DZLoad_RunDistCm(void);
static float App_Test_DZLoad_WrapDeltaDeg(float delta_deg);
static float App_Test_DZLoad_YawDeltaDeg(void);
static void App_Test_DZLoad_UpdateAverages(void);
static uint8_t App_Test_DZLoad_WheelCountAbove(void);
static uint8_t App_Test_DZLoad_CheckSuccess(void);
static void App_Test_DZLoad_PrintTry(void);
static void App_Test_DZLoad_RequestAbort(const char *reason);
static void App_Test_DZLoad_HoldRecoverOutput(void);
static uint8_t App_Test_DZLoad_IsStill(void);
static void App_Test_DZLoad_EnterRecover(const char *message);
static void LaunchTest_SetPWM(int16_t pwm);
static void LaunchTest_Finish(const char *message);
static float LaunchTest_RunDistCm(void);

void App_Test_Init(void)
{
    s_state = TS_IDLE;
    s_current_phase = 0;
    s_ff_state = FF_TEST_IDLE;
    s_loadff_state = LOADFF_IDLE;
    s_latloadff_state = LATLOADFF_IDLE;
    s_spinff_state = SPINFF_IDLE;
    s_latspdfit_state = LATSPDFIT_IDLE;
    s_dzload_state = DZLOAD_IDLE;
    s_launch_state = LAUNCH_TEST_IDLE;
}

void App_Test_Start(uint8_t num_cycles)
{
    if (s_state == TS_RUNNING) return; // 防止重复启动

    if (App_Test_LatSpdFit_IsRunning())
    {
        App_Test_LatSpdFit_Stop();
    }

    // 1. 关闭自主导航，抢占控制权
    g_nav_mode_enabled = 0;
    Nav_ForceReset();
    Move_Stop();

    // 2. 设置参数
    s_max_cycles = (num_cycles > 0 && num_cycles <= 20) ? num_cycles : 5;
    s_cycle = 0;
    s_wp_idx = 0;

    // 3. 使用启动测试时的当前里程计，不自动假定车辆位于某个格中心。
    s_yaw_at_start  = App_IMU660RA_GetYawDeg();
    s_yaw_at_cycle  = s_yaw_at_start;
    s_test_start_ms = g_sys_ms;

    // 4. 发出第一个航点
    s_current_phase = s_wp[0].phase;
    Move_To(s_wp[0].x_cm, s_wp[0].y_cm);
    s_move_start_ms = g_sys_ms;

    s_state = TS_RUNNING;

    // 5. 串口报告
    char buf[96];
    sprintf(buf, "\r\n[TEST] === START === cycles=%d yaw0=%.2f pos=(%.1f,%.1f)\r\n",
            s_max_cycles, s_yaw_at_start, g_odom.x_cm, g_odom.y_cm);
    WirelessUart_WriteString(buf);
    WirelessUart_WriteString("[TEST] started with current odometry; no automatic odometry reset\r\n");
}

void App_Test_Stop(void)
{
    Move_Stop();
    Chassis_ClearTarget();

    float final_yaw = App_IMU660RA_GetYawDeg();
    float total_drift = final_yaw - s_yaw_at_start;
    float elapsed_s = (float)(g_sys_ms - s_test_start_ms) / 1000.0f;
    float drift_per_min = (elapsed_s > 1.0f) ? (total_drift / elapsed_s * 60.0f) : 0.0f;

    char buf[128];
    sprintf(buf,
        "\r\n[TEST] === DONE === cycles=%d time=%.1fs drift=%.2f deg (%.3f deg/min)\r\n",
        s_cycle, elapsed_s, total_drift, drift_per_min);
    WirelessUart_WriteString(buf);

    s_state = TS_IDLE;
    s_current_phase = 0;
}

void App_Test_Update(void)
{
    if (s_state != TS_RUNNING) return;

    uint32_t elapsed = g_sys_ms - s_move_start_ms;

    // --- 超时保护：单个航点30秒到不了就跳过 ---
    if (elapsed > WP_TIMEOUT_MS)
    {
        char buf[80];
        sprintf(buf, "[TEST] WP%d TIMEOUT, skip\r\n", s_wp_idx);
        WirelessUart_WriteString(buf);
        goto advance_wp;
    }

    // --- 最短移动时间保护 ---
    if (elapsed < MIN_MOVE_MS) return;

    // --- 到达检测 ---
    {
        float dx = s_wp[s_wp_idx].x_cm - g_odom.x_cm;
        float dy = s_wp[s_wp_idx].y_cm - g_odom.y_cm;
        float dist = sqrtf(dx * dx + dy * dy);
        if (dist > ARRIVE_DIST_CM) return; // 还没到
    }

advance_wp:
    // ======== 到达当前航点，前进到下一个 ========
    s_wp_idx++;

    // --- 检查是否完成一圈 ---
    if (s_wp_idx >= WP_COUNT)
    {
        s_cycle++;
        float now_yaw = App_IMU660RA_GetYawDeg();
        float cycle_drift = now_yaw - s_yaw_at_cycle;

        char buf[96];
        sprintf(buf, "[TEST] Cycle %d/%d done | drift=%.2f deg | yaw=%.2f\r\n",
                s_cycle, s_max_cycles, cycle_drift, now_yaw);
        WirelessUart_WriteString(buf);

        s_yaw_at_cycle = now_yaw;

        // 全部圈数跑完
        if (s_cycle >= s_max_cycles)
        {
            App_Test_Stop();
            s_state = TS_DONE;
            return;
        }

        s_wp_idx = 0; // 下一圈从头开始
    }

    // --- 发出下一个航点 ---
    s_current_phase = s_wp[s_wp_idx].phase;
    Move_To(s_wp[s_wp_idx].x_cm, s_wp[s_wp_idx].y_cm);
    s_move_start_ms = g_sys_ms;
}

uint8_t App_Test_IsRunning(void)
{
    return (s_state == TS_RUNNING) ? 1 : 0;
}

uint8_t App_Test_GetPhase(void)
{
    return s_current_phase;
}

static const char *App_Test_FF_WheelName(FF_TestWheel_t wheel)
{
    switch (wheel)
    {
        case FF_TEST_WHEEL_LF: return "LF";
        case FF_TEST_WHEEL_RF: return "RF";
        case FF_TEST_WHEEL_LB: return "LB";
        case FF_TEST_WHEEL_RB: return "RB";
        default: return "UNK";
    }
}

static float App_Test_FF_GetWheelSpeed(FF_TestWheel_t wheel)
{
    switch (wheel)
    {
        case FF_TEST_WHEEL_LF: return info_lf.current_speed;
        case FF_TEST_WHEEL_RF: return info_rf.current_speed;
        case FF_TEST_WHEEL_LB: return info_lb.current_speed;
        case FF_TEST_WHEEL_RB: return info_rb.current_speed;
        default: return 0.0f;
    }
}

static void App_Test_FF_SetWheelPWM(FF_TestWheel_t wheel, int16_t pwm)
{
    int16_t lf = 0;
    int16_t rf = 0;
    int16_t lb = 0;
    int16_t rb = 0;

    switch (wheel)
    {
        case FF_TEST_WHEEL_LF: lf = pwm; break;
        case FF_TEST_WHEEL_RF: rf = pwm; break;
        case FF_TEST_WHEEL_LB: lb = pwm; break;
        case FF_TEST_WHEEL_RB: rb = pwm; break;
        default: break;
    }

    info_lf.current_pwm = (float)lf;
    info_rf.current_pwm = (float)rf;
    info_lb.current_pwm = (float)lb;
    info_rb.current_pwm = (float)rb;

    Motor_Set_PWM(lf, rf, lb, rb);
}

static uint8_t App_Test_FF_ReachedPwmLimit(void)
{
    if (s_ff_pwm_step > 0)
    {
        return (s_ff_pwm >= s_ff_pwm_max) ? 1U : 0U;
    }

    if (s_ff_pwm_step < 0)
    {
        return (s_ff_pwm <= s_ff_pwm_max) ? 1U : 0U;
    }

    return 1U;
}

static void App_Test_FF_Finish(const char *message)
{
    Move_Stop();
    Chassis_ClearTarget();
    App_Test_FF_SetWheelPWM(s_ff_wheel, 0);
    Control_Suspend_PID(0);

    s_ff_state = FF_TEST_IDLE;
    s_ff_speed_sum = 0.0f;
    s_ff_sample_count = 0;

    if (message != NULL)
    {
        WirelessUart_WriteString(message);
    }
}

void App_Test_FF_Start(FF_TestWheel_t wheel, int16_t pwm_start, int16_t pwm_step, int16_t pwm_max)
{
    char buf[96];

    if (wheel > FF_TEST_WHEEL_RB || pwm_step == 0)
    {
        WirelessUart_WriteString("[FF_TEST] BAD_PARAM\r\n");
        return;
    }

    if ((pwm_step > 0 && pwm_start > pwm_max) ||
        (pwm_step < 0 && pwm_start < pwm_max))
    {
        WirelessUart_WriteString("[FF_TEST] BAD_PARAM\r\n");
        return;
    }

    if (App_Test_LatSpdFit_IsRunning())
    {
        App_Test_LatSpdFit_Stop();
    }

    if (App_Test_LoadFF_IsRunning())
    {
        App_Test_LoadFF_Stop();
    }

    if (App_Test_LatLoadFF_IsRunning())
    {
        App_Test_LatLoadFF_Stop();
    }

    if (s_ff_state != FF_TEST_IDLE)
    {
        App_Test_FF_Finish("[FF_TEST] STOP\r\n");
    }

    g_nav_mode_enabled = 0;
    Nav_ForceReset();
    Move_Stop();
    Chassis_ClearTarget();
    Control_Suspend_PID(1);

    s_ff_wheel = wheel;
    s_ff_pwm = pwm_start;
    s_ff_pwm_step = pwm_step;
    s_ff_pwm_max = pwm_max;
    s_ff_phase_start_ms = g_sys_ms;
    s_ff_last_sample_ms = g_sys_ms;
    s_ff_speed_sum = 0.0f;
    s_ff_sample_count = 0;
    s_ff_state = FF_TEST_SETTLE;

    App_Test_FF_SetWheelPWM(s_ff_wheel, s_ff_pwm);

    sprintf(buf, "[FF_TEST] START wheel=%s start=%d step=%d max=%d\r\n",
            App_Test_FF_WheelName(s_ff_wheel), s_ff_pwm, s_ff_pwm_step, s_ff_pwm_max);
    WirelessUart_WriteString(buf);
}

void App_Test_FF_Stop(void)
{
    App_Test_FF_Finish("[FF_TEST] STOP\r\n");
}

void App_Test_FF_Update(void)
{
    if (s_ff_state == FF_TEST_IDLE)
    {
        return;
    }

    if (s_ff_state == FF_TEST_DONE)
    {
        App_Test_FF_Finish("[FF_TEST] DONE\r\n");
        return;
    }

    App_Test_FF_SetWheelPWM(s_ff_wheel, s_ff_pwm);

    if (s_ff_state == FF_TEST_SETTLE)
    {
        if ((uint32_t)(g_sys_ms - s_ff_phase_start_ms) >= FF_TEST_SETTLE_MS)
        {
            s_ff_state = FF_TEST_SAMPLE;
            s_ff_phase_start_ms = g_sys_ms;
            s_ff_last_sample_ms = g_sys_ms;
            s_ff_speed_sum = 0.0f;
            s_ff_sample_count = 0;
        }
        return;
    }

    if (s_ff_state == FF_TEST_SAMPLE)
    {
        if ((uint32_t)(g_sys_ms - s_ff_last_sample_ms) >= FF_TEST_SAMPLE_PERIOD_MS)
        {
            s_ff_speed_sum += App_Test_FF_GetWheelSpeed(s_ff_wheel);
            s_ff_sample_count++;
            s_ff_last_sample_ms = g_sys_ms;
        }

        if ((uint32_t)(g_sys_ms - s_ff_phase_start_ms) >= FF_TEST_SAMPLE_MS)
        {
            float avg_speed;
            const char *prefix;
            char buf[96];

            if (s_ff_sample_count == 0)
            {
                s_ff_speed_sum = App_Test_FF_GetWheelSpeed(s_ff_wheel);
                s_ff_sample_count = 1;
            }

            avg_speed = s_ff_speed_sum / (float)s_ff_sample_count;
            prefix = (fabsf(avg_speed) < FF_TEST_SPEED_MIN_CM_S) ? "FFSKIP" : "FFTEST";

            sprintf(buf, "%s,%s,%d,%.3f,%lu\r\n",
                    prefix,
                    App_Test_FF_WheelName(s_ff_wheel),
                    s_ff_pwm,
                    avg_speed,
                    (unsigned long)s_ff_sample_count);
            WirelessUart_WriteString(buf);

            if (fabsf(avg_speed) >= FF_TEST_SPEED_MAX_CM_S || App_Test_FF_ReachedPwmLimit())
            {
                s_ff_state = FF_TEST_DONE;
                App_Test_FF_Finish("[FF_TEST] DONE\r\n");
                return;
            }

            {
                int32_t next_pwm = (int32_t)s_ff_pwm + (int32_t)s_ff_pwm_step;

                if (s_ff_pwm_step > 0 && next_pwm > s_ff_pwm_max)
                {
                    next_pwm = s_ff_pwm_max;
                }
                else if (s_ff_pwm_step < 0 && next_pwm < s_ff_pwm_max)
                {
                    next_pwm = s_ff_pwm_max;
                }

                s_ff_pwm = (int16_t)next_pwm;
            }

            s_ff_state = FF_TEST_SETTLE;
            s_ff_phase_start_ms = g_sys_ms;
            s_ff_last_sample_ms = g_sys_ms;
            s_ff_speed_sum = 0.0f;
            s_ff_sample_count = 0;
            App_Test_FF_SetWheelPWM(s_ff_wheel, s_ff_pwm);
        }
    }
}

uint8_t App_Test_FF_IsRunning(void)
{
    return (s_ff_state == FF_TEST_SETTLE || s_ff_state == FF_TEST_SAMPLE) ? 1U : 0U;
}

static void App_Test_LoadFF_SetPWM(int16_t pwm)
{
    info_lf.current_pwm = (float)pwm;
    info_rf.current_pwm = (float)pwm;
    info_lb.current_pwm = (float)pwm;
    info_rb.current_pwm = (float)pwm;

    Motor_Set_PWM(pwm, pwm, pwm, pwm);
}

static void App_Test_LoadFF_ClearSamples(void)
{
    s_loadff_lf_sum = 0.0f;
    s_loadff_rf_sum = 0.0f;
    s_loadff_lb_sum = 0.0f;
    s_loadff_rb_sum = 0.0f;
    s_loadff_lf_avg = 0.0f;
    s_loadff_rf_avg = 0.0f;
    s_loadff_lb_avg = 0.0f;
    s_loadff_rb_avg = 0.0f;
    s_loadff_sample_count = 0;
}

static void App_Test_LoadFF_PrepareOpenLoop(void)
{
    g_nav_mode_enabled = 0;
    Nav_ForceReset();
    App_Action_Stop();
    App_Posture_Stop();
    Move_Stop();
    Chassis_ClearTarget();
    Control_SetMode(MODE_WHEEL);
    Control_Suspend_PID(1);

    info_lf.target_speed = 0.0f;
    info_rf.target_speed = 0.0f;
    info_lb.target_speed = 0.0f;
    info_rb.target_speed = 0.0f;
}

static void App_Test_LoadFF_Finish(const char *message)
{
    App_Test_LoadFF_SetPWM(0);
    Move_Stop();
    Chassis_ClearTarget();
    Control_Suspend_PID(0);
    App_Test_LoadFF_ClearSamples();

    s_loadff_state = LOADFF_IDLE;
    s_loadff_finish_after_wait = 0;

    if (message != NULL)
    {
        WirelessUart_WriteString(message);
    }
}

static float App_Test_LoadFF_RunDistCm(void)
{
    float dx = g_odom.x_cm - s_loadff_start_x;
    float dy = g_odom.y_cm - s_loadff_start_y;
    return sqrtf(dx * dx + dy * dy);
}

static float App_Test_LoadFF_MaxAbs4(float a, float b, float c, float d)
{
    float max_abs = fabsf(a);
    float v = fabsf(b);
    if (v > max_abs) max_abs = v;
    v = fabsf(c);
    if (v > max_abs) max_abs = v;
    v = fabsf(d);
    if (v > max_abs) max_abs = v;
    return max_abs;
}

void App_Test_LoadFF_Start(int16_t start_pwm, int16_t step_pwm, float max_speed_cm_s)
{
    char buf[128];

    if (start_pwm <= 0 || start_pwm > LOADFF_PWM_MAX ||
        step_pwm <= 0 || step_pwm > LOADFF_PWM_MAX ||
        max_speed_cm_s <= 0.0f ||
        isnan(max_speed_cm_s) || isinf(max_speed_cm_s))
    {
        WirelessUart_WriteString("ERR BAD_PARAM\r\n");
        return;
    }

    if (App_Test_LatSpdFit_IsRunning())
    {
        App_Test_LatSpdFit_Stop();
    }

    if (s_loadff_state != LOADFF_IDLE)
    {
        App_Test_LoadFF_Finish("[LOADFF] STOP\r\n");
    }

    if (App_Test_FF_IsRunning())
    {
        App_Test_FF_Stop();
    }

    if (App_Test_IsRunning())
    {
        App_Test_Stop();
    }

    App_Test_Spd1_Stop();
    App_Test_Spd1_Clear_OPWM();
    App_Test_Inertia_Stop();
    App_Test_LoadFF_PrepareOpenLoop();

    s_loadff_pwm = start_pwm;
    s_loadff_step = step_pwm;
    s_loadff_max_speed = max_speed_cm_s;
    s_loadff_finish_after_wait = 0;
    App_Test_LoadFF_ClearSamples();
    s_loadff_state = LOADFF_START_RUN;

    sprintf(buf,
            "[LOADFF] START start_pwm=%d step=%d max_speed=%.1f run=280 sample=40~240 wait=5000ms\r\n",
            (int)s_loadff_pwm,
            (int)s_loadff_step,
            s_loadff_max_speed);
    WirelessUart_WriteString(buf);
}

void App_Test_LoadFF_Stop(void)
{
    App_Test_LoadFF_Finish("[LOADFF] STOP\r\n");
}

void App_Test_LoadFF_Update(void)
{
    uint32_t now = g_sys_ms;

    if (s_loadff_state == LOADFF_IDLE)
    {
        return;
    }

    if (s_loadff_state == LOADFF_START_RUN)
    {
        App_Test_LoadFF_PrepareOpenLoop();
        App_Test_LoadFF_ClearSamples();
        s_loadff_start_x = g_odom.x_cm;
        s_loadff_start_y = g_odom.y_cm;
        s_loadff_run_start_ms = now;
        s_loadff_last_sample_ms = now;
        App_Test_LoadFF_SetPWM(s_loadff_pwm);
        s_loadff_state = LOADFF_RUNNING;
        return;
    }

    if (s_loadff_state == LOADFF_RUNNING)
    {
        float run_dist_cm;
        float overspeed_limit = s_loadff_max_speed + LOADFF_OVERSPEED_MARGIN;

        App_Test_LoadFF_PrepareOpenLoop();
        App_Test_LoadFF_SetPWM(s_loadff_pwm);

        if (fabsf(info_lf.current_speed) > overspeed_limit ||
            fabsf(info_rf.current_speed) > overspeed_limit ||
            fabsf(info_lb.current_speed) > overspeed_limit ||
            fabsf(info_rb.current_speed) > overspeed_limit)
        {
            App_Test_LoadFF_Finish("LOADFF_ABORT,OVERSPEED\r\n");
            return;
        }

        run_dist_cm = App_Test_LoadFF_RunDistCm();

        if (run_dist_cm >= LOADFF_SAMPLE_START_CM && run_dist_cm <= LOADFF_SAMPLE_END_CM &&
            (uint32_t)(now - s_loadff_last_sample_ms) >= LOADFF_SAMPLE_PERIOD_MS)
        {
            s_loadff_lf_sum += info_lf.current_speed;
            s_loadff_rf_sum += info_rf.current_speed;
            s_loadff_lb_sum += info_lb.current_speed;
            s_loadff_rb_sum += info_rb.current_speed;
            s_loadff_sample_count++;
            s_loadff_last_sample_ms = now;
        }

        if (run_dist_cm >= LOADFF_RUN_DIST_CM)
        {
            App_Test_LoadFF_SetPWM(0);
            s_loadff_state = LOADFF_PRINT_RESULT;
            return;
        }

        if ((uint32_t)(now - s_loadff_run_start_ms) >= LOADFF_TIMEOUT_MS)
        {
            char buf[48];
            App_Test_LoadFF_SetPWM(0);
            sprintf(buf, "LOADFF_TIMEOUT,%d\r\n", (int)s_loadff_pwm);
            WirelessUart_WriteString(buf);
            s_loadff_finish_after_wait = 0;
            s_loadff_wait_start_ms = now;
            s_loadff_state = LOADFF_WAIT_PLACE;
            return;
        }

        return;
    }

    if (s_loadff_state == LOADFF_PRINT_RESULT)
    {
        char buf[128];

        App_Test_LoadFF_SetPWM(0);

        if (s_loadff_sample_count == 0)
        {
            sprintf(buf, "LOADFFSKIP,%d,0,0,0,0,0\r\n", (int)s_loadff_pwm);
            WirelessUart_WriteString(buf);
        }
        else
        {
            s_loadff_lf_avg = s_loadff_lf_sum / (float)s_loadff_sample_count;
            s_loadff_rf_avg = s_loadff_rf_sum / (float)s_loadff_sample_count;
            s_loadff_lb_avg = s_loadff_lb_sum / (float)s_loadff_sample_count;
            s_loadff_rb_avg = s_loadff_rb_sum / (float)s_loadff_sample_count;

            sprintf(buf, "LOADFF,%d,%.3f,%.3f,%.3f,%.3f,%lu\r\n",
                    (int)s_loadff_pwm,
                    s_loadff_lf_avg,
                    s_loadff_rf_avg,
                    s_loadff_lb_avg,
                    s_loadff_rb_avg,
                    (unsigned long)s_loadff_sample_count);
            WirelessUart_WriteString(buf);
        }

        s_loadff_finish_after_wait =
            (App_Test_LoadFF_MaxAbs4(s_loadff_lf_avg,
                                     s_loadff_rf_avg,
                                     s_loadff_lb_avg,
                                     s_loadff_rb_avg) >= s_loadff_max_speed) ? 1U : 0U;
        s_loadff_wait_start_ms = now;
        s_loadff_state = LOADFF_WAIT_PLACE;
        return;
    }

    if (s_loadff_state == LOADFF_WAIT_PLACE)
    {
        App_Test_LoadFF_PrepareOpenLoop();
        App_Test_LoadFF_SetPWM(0);

        if ((uint32_t)(now - s_loadff_wait_start_ms) < LOADFF_WAIT_MS)
        {
            return;
        }

        if (s_loadff_finish_after_wait)
        {
            s_loadff_state = LOADFF_DONE;
            return;
        }

        {
            int32_t next_pwm = (int32_t)s_loadff_pwm + (int32_t)s_loadff_step;
            if (next_pwm > LOADFF_PWM_MAX)
            {
                s_loadff_state = LOADFF_DONE;
                return;
            }

            s_loadff_pwm = (int16_t)next_pwm;
        }

        s_loadff_state = LOADFF_START_RUN;
        return;
    }

    if (s_loadff_state == LOADFF_DONE)
    {
        App_Test_LoadFF_Finish("[LOADFF] DONE\r\n");
    }
}

uint8_t App_Test_LoadFF_IsRunning(void)
{
    return (s_loadff_state != LOADFF_IDLE) ? 1U : 0U;
}

static void App_Test_LatLoadFF_SetPWM(int16_t pwm)
{
    int16_t lf = 0;
    int16_t rf = 0;
    int16_t lb = 0;
    int16_t rb = 0;

    if (s_latloadff_dir == LATLOADFF_DIR_LEFT)
    {
        lf = (int16_t)(-pwm);
        rf = pwm;
        lb = pwm;
        rb = (int16_t)(-pwm);
    }
    else
    {
        lf = pwm;
        rf = (int16_t)(-pwm);
        lb = (int16_t)(-pwm);
        rb = pwm;
    }

    info_lf.current_pwm = (float)lf;
    info_rf.current_pwm = (float)rf;
    info_lb.current_pwm = (float)lb;
    info_rb.current_pwm = (float)rb;

    Motor_Set_PWM(lf, rf, lb, rb);
}

static void App_Test_LatLoadFF_ClearSamples(void)
{
    s_latloadff_lf_sum = 0.0f;
    s_latloadff_rf_sum = 0.0f;
    s_latloadff_lb_sum = 0.0f;
    s_latloadff_rb_sum = 0.0f;
    s_latloadff_lf_avg = 0.0f;
    s_latloadff_rf_avg = 0.0f;
    s_latloadff_lb_avg = 0.0f;
    s_latloadff_rb_avg = 0.0f;
    s_latloadff_sample_count = 0;
}

static void App_Test_LatLoadFF_PrepareOpenLoop(void)
{
    g_nav_mode_enabled = 0;
    Nav_ForceReset();
    App_Action_Stop();
    App_Posture_Stop();
    Move_Stop();
    Chassis_ClearTarget();
    Control_SetMode(MODE_WHEEL);
    Control_Suspend_PID(1);

    info_lf.target_speed = 0.0f;
    info_rf.target_speed = 0.0f;
    info_lb.target_speed = 0.0f;
    info_rb.target_speed = 0.0f;
}

static void App_Test_LatLoadFF_Finish(const char *message)
{
    App_Test_LatLoadFF_SetPWM(0);
    Move_Stop();
    Chassis_ClearTarget();
    Control_Suspend_PID(0);
    App_Test_LatLoadFF_ClearSamples();

    s_latloadff_state = LATLOADFF_IDLE;
    s_latloadff_finish_after_wait = 0;

    if (message != NULL)
    {
        WirelessUart_WriteString(message);
    }
}

static float App_Test_LatLoadFF_RunDistCm(void)
{
    float dx = g_odom.x_cm - s_latloadff_start_x;
    float dy = g_odom.y_cm - s_latloadff_start_y;
    return sqrtf(dx * dx + dy * dy);
}

static float App_Test_LatLoadFF_MaxAbs4(float a, float b, float c, float d)
{
    float max_abs = fabsf(a);
    float v = fabsf(b);
    if (v > max_abs) max_abs = v;
    v = fabsf(c);
    if (v > max_abs) max_abs = v;
    v = fabsf(d);
    if (v > max_abs) max_abs = v;
    return max_abs;
}

static void App_Test_LatLoadFF_StartCommon(LatLoadFF_Dir_t dir, int16_t start_pwm, int16_t step_pwm, float max_speed_cm_s)
{
    char buf[128];

    if (start_pwm <= 0 || start_pwm > LOADFF_PWM_MAX ||
        step_pwm <= 0 || step_pwm > LOADFF_PWM_MAX ||
        max_speed_cm_s <= 0.0f ||
        isnan(max_speed_cm_s) || isinf(max_speed_cm_s))
    {
        WirelessUart_WriteString("ERR BAD_PARAM\r\n");
        return;
    }

    if (App_Test_LatSpdFit_IsRunning())
    {
        App_Test_LatSpdFit_Stop();
    }

    if (s_latloadff_state != LATLOADFF_IDLE)
    {
        App_Test_LatLoadFF_Finish("[LOADFF] STOP\r\n");
    }

    if (App_Test_LoadFF_IsRunning())
    {
        App_Test_LoadFF_Stop();
    }

    if (App_Test_FF_IsRunning())
    {
        App_Test_FF_Stop();
    }

    if (App_Test_IsRunning())
    {
        App_Test_Stop();
    }

    App_Test_Spd1_Stop();
    App_Test_Spd1_Clear_OPWM();
    App_Test_Inertia_Stop();
    App_Test_Lateral_ForceStop();

    if (s_launch_state != LAUNCH_TEST_IDLE)
    {
        LaunchTest_Finish("[LCH] STOP\r\n");
    }

    s_latloadff_dir = dir;
    App_Test_LatLoadFF_PrepareOpenLoop();

    s_latloadff_pwm = start_pwm;
    s_latloadff_step = step_pwm;
    s_latloadff_max_speed = max_speed_cm_s;
    s_latloadff_finish_after_wait = 0;
    App_Test_LatLoadFF_ClearSamples();
    s_latloadff_state = LATLOADFF_START_RUN;

    sprintf(buf,
            "[LOADFF] START start_pwm=%d step=%d max_speed=%.1f run=280 sample=40~240 wait=5000ms\r\n",
            (int)s_latloadff_pwm,
            (int)s_latloadff_step,
            s_latloadff_max_speed);
    WirelessUart_WriteString(buf);
}

void App_Test_LatLoadFF_StartLeft(int16_t start_pwm, int16_t step_pwm, float max_speed_cm_s)
{
    App_Test_LatLoadFF_StartCommon(LATLOADFF_DIR_LEFT, start_pwm, step_pwm, max_speed_cm_s);
}

void App_Test_LatLoadFF_StartRight(int16_t start_pwm, int16_t step_pwm, float max_speed_cm_s)
{
    App_Test_LatLoadFF_StartCommon(LATLOADFF_DIR_RIGHT, start_pwm, step_pwm, max_speed_cm_s);
}

void App_Test_LatLoadFF_Stop(void)
{
    App_Test_LatLoadFF_Finish("[LOADFF] STOP\r\n");
}

void App_Test_LatLoadFF_Update(void)
{
    uint32_t now = g_sys_ms;

    if (s_latloadff_state == LATLOADFF_IDLE)
    {
        return;
    }

    if (s_latloadff_state == LATLOADFF_START_RUN)
    {
        App_Test_LatLoadFF_PrepareOpenLoop();
        App_Test_LatLoadFF_ClearSamples();
        s_latloadff_start_x = g_odom.x_cm;
        s_latloadff_start_y = g_odom.y_cm;
        s_latloadff_run_start_ms = now;
        s_latloadff_last_sample_ms = now;
        App_Test_LatLoadFF_SetPWM(s_latloadff_pwm);
        s_latloadff_state = LATLOADFF_RUNNING;
        return;
    }

    if (s_latloadff_state == LATLOADFF_RUNNING)
    {
        float run_dist_cm;
        float overspeed_limit = s_latloadff_max_speed + LOADFF_OVERSPEED_MARGIN;

        App_Test_LatLoadFF_PrepareOpenLoop();
        App_Test_LatLoadFF_SetPWM(s_latloadff_pwm);

        if (fabsf(info_lf.current_speed) > overspeed_limit ||
            fabsf(info_rf.current_speed) > overspeed_limit ||
            fabsf(info_lb.current_speed) > overspeed_limit ||
            fabsf(info_rb.current_speed) > overspeed_limit)
        {
            App_Test_LatLoadFF_Finish("LOADFF_ABORT,OVERSPEED\r\n");
            return;
        }

        run_dist_cm = App_Test_LatLoadFF_RunDistCm();

        if (run_dist_cm >= LOADFF_SAMPLE_START_CM && run_dist_cm <= LOADFF_SAMPLE_END_CM &&
            (uint32_t)(now - s_latloadff_last_sample_ms) >= LOADFF_SAMPLE_PERIOD_MS)
        {
            s_latloadff_lf_sum += info_lf.current_speed;
            s_latloadff_rf_sum += info_rf.current_speed;
            s_latloadff_lb_sum += info_lb.current_speed;
            s_latloadff_rb_sum += info_rb.current_speed;
            s_latloadff_sample_count++;
            s_latloadff_last_sample_ms = now;
        }

        if (run_dist_cm >= LOADFF_RUN_DIST_CM)
        {
            App_Test_LatLoadFF_SetPWM(0);
            s_latloadff_state = LATLOADFF_PRINT_RESULT;
            return;
        }

        if ((uint32_t)(now - s_latloadff_run_start_ms) >= LOADFF_TIMEOUT_MS)
        {
            char buf[48];
            App_Test_LatLoadFF_SetPWM(0);
            sprintf(buf, "LOADFF_TIMEOUT,%d\r\n", (int)s_latloadff_pwm);
            WirelessUart_WriteString(buf);
            s_latloadff_finish_after_wait = 0;
            s_latloadff_wait_start_ms = now;
            s_latloadff_state = LATLOADFF_WAIT_PLACE;
            return;
        }

        return;
    }

    if (s_latloadff_state == LATLOADFF_PRINT_RESULT)
    {
        char buf[128];

        App_Test_LatLoadFF_SetPWM(0);

        if (s_latloadff_sample_count == 0)
        {
            sprintf(buf, "LOADFFSKIP,%d,0,0,0,0,0\r\n", (int)s_latloadff_pwm);
            WirelessUart_WriteString(buf);
        }
        else
        {
            s_latloadff_lf_avg = s_latloadff_lf_sum / (float)s_latloadff_sample_count;
            s_latloadff_rf_avg = s_latloadff_rf_sum / (float)s_latloadff_sample_count;
            s_latloadff_lb_avg = s_latloadff_lb_sum / (float)s_latloadff_sample_count;
            s_latloadff_rb_avg = s_latloadff_rb_sum / (float)s_latloadff_sample_count;

            sprintf(buf, "LOADFF,%d,%.3f,%.3f,%.3f,%.3f,%lu\r\n",
                    (int)s_latloadff_pwm,
                    s_latloadff_lf_avg,
                    s_latloadff_rf_avg,
                    s_latloadff_lb_avg,
                    s_latloadff_rb_avg,
                    (unsigned long)s_latloadff_sample_count);
            WirelessUart_WriteString(buf);
        }

        s_latloadff_finish_after_wait =
            (App_Test_LatLoadFF_MaxAbs4(s_latloadff_lf_avg,
                                        s_latloadff_rf_avg,
                                        s_latloadff_lb_avg,
                                        s_latloadff_rb_avg) >= s_latloadff_max_speed) ? 1U : 0U;
        s_latloadff_wait_start_ms = now;
        s_latloadff_state = LATLOADFF_WAIT_PLACE;
        return;
    }

    if (s_latloadff_state == LATLOADFF_WAIT_PLACE)
    {
        App_Test_LatLoadFF_PrepareOpenLoop();
        App_Test_LatLoadFF_SetPWM(0);

        if ((uint32_t)(now - s_latloadff_wait_start_ms) < LOADFF_WAIT_MS)
        {
            return;
        }

        if (s_latloadff_finish_after_wait)
        {
            s_latloadff_state = LATLOADFF_DONE;
            return;
        }

        {
            int32_t next_pwm = (int32_t)s_latloadff_pwm + (int32_t)s_latloadff_step;
            if (next_pwm > LOADFF_PWM_MAX)
            {
                s_latloadff_state = LATLOADFF_DONE;
                return;
            }

            s_latloadff_pwm = (int16_t)next_pwm;
        }

        s_latloadff_state = LATLOADFF_START_RUN;
        return;
    }

    if (s_latloadff_state == LATLOADFF_DONE)
    {
        App_Test_LatLoadFF_Finish("[LOADFF] DONE\r\n");
    }
}

uint8_t App_Test_LatLoadFF_IsRunning(void)
{
    return (s_latloadff_state != LATLOADFF_IDLE) ? 1U : 0U;
}

static void App_Test_SpinFF_SetPWM(int16_t pwm)
{
    int16_t lf = 0;
    int16_t rf = 0;
    int16_t lb = 0;
    int16_t rb = 0;

    if (s_spinff_dir == SPINFF_DIR_POS)
    {
        lf = (int16_t)(-pwm);
        rf = pwm;
        lb = (int16_t)(-pwm);
        rb = pwm;
    }
    else
    {
        lf = pwm;
        rf = (int16_t)(-pwm);
        lb = pwm;
        rb = (int16_t)(-pwm);
    }

    info_lf.current_pwm = (float)lf;
    info_rf.current_pwm = (float)rf;
    info_lb.current_pwm = (float)lb;
    info_rb.current_pwm = (float)rb;

    Motor_Set_PWM(lf, rf, lb, rb);
}

static void App_Test_SpinFF_ClearSamples(void)
{
    s_spinff_lf_sum = 0.0f;
    s_spinff_rf_sum = 0.0f;
    s_spinff_lb_sum = 0.0f;
    s_spinff_rb_sum = 0.0f;
    s_spinff_lf_avg = 0.0f;
    s_spinff_rf_avg = 0.0f;
    s_spinff_lb_avg = 0.0f;
    s_spinff_rb_avg = 0.0f;
    s_spinff_sample_count = 0;
}

static void App_Test_SpinFF_PrepareOpenLoop(void)
{
    g_nav_mode_enabled = 0;
    Nav_ForceReset();
    App_Action_Stop();
    App_Posture_Stop();
    Move_Stop();
    Chassis_ClearTarget();
    Control_SetMode(MODE_WHEEL);
    Control_Suspend_PID(1);

    info_lf.target_speed = 0.0f;
    info_rf.target_speed = 0.0f;
    info_lb.target_speed = 0.0f;
    info_rb.target_speed = 0.0f;
}

static void App_Test_SpinFF_Finish(const char *message)
{
    App_Test_SpinFF_SetPWM(0);
    Move_Stop();
    Chassis_ClearTarget();
    Control_Suspend_PID(0);
    App_Test_SpinFF_ClearSamples();

    s_spinff_state = SPINFF_IDLE;
    s_spinff_finish_after_wait = 0;

    if (message != NULL)
    {
        WirelessUart_WriteString(message);
    }
}

static float App_Test_SpinFF_MaxAbs4(float a, float b, float c, float d)
{
    float max_abs = fabsf(a);
    float v = fabsf(b);
    if (v > max_abs) max_abs = v;
    v = fabsf(c);
    if (v > max_abs) max_abs = v;
    v = fabsf(d);
    if (v > max_abs) max_abs = v;
    return max_abs;
}

static void App_Test_SpinFF_StartCommon(SpinFF_Dir_t dir, int16_t start_pwm, int16_t step_pwm, float max_speed_cm_s)
{
    char buf[128];

    if (start_pwm <= 0 || start_pwm > LOADFF_PWM_MAX ||
        step_pwm <= 0 || step_pwm > LOADFF_PWM_MAX ||
        max_speed_cm_s <= 0.0f ||
        isnan(max_speed_cm_s) || isinf(max_speed_cm_s))
    {
        WirelessUart_WriteString("ERR BAD_PARAM\r\n");
        return;
    }

    if (App_Test_LatSpdFit_IsRunning())
    {
        App_Test_LatSpdFit_Stop();
    }

    if (s_spinff_state != SPINFF_IDLE)
    {
        App_Test_SpinFF_Finish("[SPINFF] STOP\r\n");
    }

    if (App_Test_LoadFF_IsRunning())
    {
        App_Test_LoadFF_Stop();
    }

    if (App_Test_LatLoadFF_IsRunning())
    {
        App_Test_LatLoadFF_Stop();
    }

    if (App_Test_FF_IsRunning())
    {
        App_Test_FF_Stop();
    }

    if (App_Test_IsRunning())
    {
        App_Test_Stop();
    }

    App_Test_Spd1_Stop();
    App_Test_Spd1_Clear_OPWM();
    App_Test_Inertia_Stop();
    App_Test_Lateral_ForceStop();

    if (s_launch_state != LAUNCH_TEST_IDLE)
    {
        LaunchTest_Finish("[LCH] STOP\r\n");
    }

    s_spinff_dir = dir;
    App_Test_SpinFF_PrepareOpenLoop();

    s_spinff_pwm = start_pwm;
    s_spinff_step = step_pwm;
    s_spinff_max_speed = max_speed_cm_s;
    s_spinff_finish_after_wait = 0;
    App_Test_SpinFF_ClearSamples();
    s_spinff_state = SPINFF_START_RUN;

    sprintf(buf,
            "[SPINFF] START dir=%s start_pwm=%d step=%d max_speed=%.1f settle=%ums sample=%ums wait=%ums\r\n",
            (s_spinff_dir == SPINFF_DIR_POS) ? "POS" : "NEG",
            (int)s_spinff_pwm,
            (int)s_spinff_step,
            s_spinff_max_speed,
            (unsigned int)SPINFF_SETTLE_MS,
            (unsigned int)SPINFF_SAMPLE_MS,
            (unsigned int)SPINFF_WAIT_MS);
    WirelessUart_WriteString(buf);
}

void App_Test_SpinFF_StartPos(int16_t start_pwm, int16_t step_pwm, float max_speed_cm_s)
{
    App_Test_SpinFF_StartCommon(SPINFF_DIR_POS, start_pwm, step_pwm, max_speed_cm_s);
}

void App_Test_SpinFF_StartNeg(int16_t start_pwm, int16_t step_pwm, float max_speed_cm_s)
{
    App_Test_SpinFF_StartCommon(SPINFF_DIR_NEG, start_pwm, step_pwm, max_speed_cm_s);
}

void App_Test_SpinFF_Stop(void)
{
    App_Test_SpinFF_Finish("[SPINFF] STOP\r\n");
}

void App_Test_SpinFF_Update(void)
{
    uint32_t now = g_sys_ms;

    if (s_spinff_state == SPINFF_IDLE)
    {
        return;
    }

    if (s_spinff_state == SPINFF_START_RUN)
    {
        App_Test_SpinFF_PrepareOpenLoop();
        App_Test_SpinFF_ClearSamples();
        s_spinff_phase_start_ms = now;
        s_spinff_run_start_ms = now;
        s_spinff_last_sample_ms = now;
        App_Test_SpinFF_SetPWM(s_spinff_pwm);
        s_spinff_state = SPINFF_SETTLE;
        return;
    }

    if (s_spinff_state == SPINFF_SETTLE)
    {
        float overspeed_limit = s_spinff_max_speed + SPINFF_OVERSPEED_MARGIN;

        App_Test_SpinFF_PrepareOpenLoop();
        App_Test_SpinFF_SetPWM(s_spinff_pwm);

        if (fabsf(info_lf.current_speed) > overspeed_limit ||
            fabsf(info_rf.current_speed) > overspeed_limit ||
            fabsf(info_lb.current_speed) > overspeed_limit ||
            fabsf(info_rb.current_speed) > overspeed_limit)
        {
            App_Test_SpinFF_Finish("SPINFF_ABORT,OVERSPEED\r\n");
            return;
        }

        if ((uint32_t)(now - s_spinff_run_start_ms) >= SPINFF_TIMEOUT_MS)
        {
            char buf[48];
            App_Test_SpinFF_SetPWM(0);
            sprintf(buf, "SPINFF_TIMEOUT,%d\r\n", (int)s_spinff_pwm);
            WirelessUart_WriteString(buf);
            s_spinff_finish_after_wait = 0;
            s_spinff_wait_start_ms = now;
            s_spinff_state = SPINFF_WAIT_PLACE;
            return;
        }

        if ((uint32_t)(now - s_spinff_phase_start_ms) >= SPINFF_SETTLE_MS)
        {
            App_Test_SpinFF_ClearSamples();
            s_spinff_phase_start_ms = now;
            s_spinff_last_sample_ms = now;
            s_spinff_state = SPINFF_SAMPLE;
        }

        return;
    }

    if (s_spinff_state == SPINFF_SAMPLE)
    {
        float overspeed_limit = s_spinff_max_speed + SPINFF_OVERSPEED_MARGIN;

        App_Test_SpinFF_PrepareOpenLoop();
        App_Test_SpinFF_SetPWM(s_spinff_pwm);

        if (fabsf(info_lf.current_speed) > overspeed_limit ||
            fabsf(info_rf.current_speed) > overspeed_limit ||
            fabsf(info_lb.current_speed) > overspeed_limit ||
            fabsf(info_rb.current_speed) > overspeed_limit)
        {
            App_Test_SpinFF_Finish("SPINFF_ABORT,OVERSPEED\r\n");
            return;
        }

        if ((uint32_t)(now - s_spinff_last_sample_ms) >= SPINFF_SAMPLE_PERIOD_MS)
        {
            s_spinff_lf_sum += info_lf.current_speed;
            s_spinff_rf_sum += info_rf.current_speed;
            s_spinff_lb_sum += info_lb.current_speed;
            s_spinff_rb_sum += info_rb.current_speed;
            s_spinff_sample_count++;
            s_spinff_last_sample_ms = now;
        }

        if ((uint32_t)(now - s_spinff_phase_start_ms) >= SPINFF_SAMPLE_MS)
        {
            App_Test_SpinFF_SetPWM(0);
            s_spinff_state = SPINFF_PRINT_RESULT;
            return;
        }

        if ((uint32_t)(now - s_spinff_run_start_ms) >= SPINFF_TIMEOUT_MS)
        {
            char buf[48];
            App_Test_SpinFF_SetPWM(0);
            sprintf(buf, "SPINFF_TIMEOUT,%d\r\n", (int)s_spinff_pwm);
            WirelessUart_WriteString(buf);
            s_spinff_finish_after_wait = 0;
            s_spinff_wait_start_ms = now;
            s_spinff_state = SPINFF_WAIT_PLACE;
            return;
        }

        return;
    }

    if (s_spinff_state == SPINFF_PRINT_RESULT)
    {
        char buf[128];

        App_Test_SpinFF_SetPWM(0);

        if (s_spinff_sample_count == 0)
        {
            sprintf(buf, "SPINFFSKIP,%d,0,0,0,0,0\r\n", (int)s_spinff_pwm);
            WirelessUart_WriteString(buf);
        }
        else
        {
            s_spinff_lf_avg = s_spinff_lf_sum / (float)s_spinff_sample_count;
            s_spinff_rf_avg = s_spinff_rf_sum / (float)s_spinff_sample_count;
            s_spinff_lb_avg = s_spinff_lb_sum / (float)s_spinff_sample_count;
            s_spinff_rb_avg = s_spinff_rb_sum / (float)s_spinff_sample_count;

            sprintf(buf, "SPINFF,%d,%.3f,%.3f,%.3f,%.3f,%lu\r\n",
                    (int)s_spinff_pwm,
                    s_spinff_lf_avg,
                    s_spinff_rf_avg,
                    s_spinff_lb_avg,
                    s_spinff_rb_avg,
                    (unsigned long)s_spinff_sample_count);
            WirelessUart_WriteString(buf);
        }

        s_spinff_finish_after_wait =
            (App_Test_SpinFF_MaxAbs4(s_spinff_lf_avg,
                                     s_spinff_rf_avg,
                                     s_spinff_lb_avg,
                                     s_spinff_rb_avg) >= s_spinff_max_speed) ? 1U : 0U;
        s_spinff_wait_start_ms = now;
        s_spinff_state = SPINFF_WAIT_PLACE;
        return;
    }

    if (s_spinff_state == SPINFF_WAIT_PLACE)
    {
        App_Test_SpinFF_PrepareOpenLoop();
        App_Test_SpinFF_SetPWM(0);

        if ((uint32_t)(now - s_spinff_wait_start_ms) < SPINFF_WAIT_MS)
        {
            return;
        }

        if (s_spinff_finish_after_wait)
        {
            s_spinff_state = SPINFF_DONE;
            return;
        }

        {
            int32_t next_pwm = (int32_t)s_spinff_pwm + (int32_t)s_spinff_step;
            if (next_pwm > LOADFF_PWM_MAX)
            {
                s_spinff_state = SPINFF_DONE;
                return;
            }

            s_spinff_pwm = (int16_t)next_pwm;
        }

        s_spinff_state = SPINFF_START_RUN;
        return;
    }

    if (s_spinff_state == SPINFF_DONE)
    {
        App_Test_SpinFF_Finish("[SPINFF] DONE\r\n");
    }
}

uint8_t App_Test_SpinFF_IsRunning(void)
{
    return (s_spinff_state != SPINFF_IDLE) ? 1U : 0U;
}

static const char *App_Test_LatSpdFit_DirName(LatSpdFit_Dir_t dir)
{
    switch (dir)
    {
        case LATSPDFIT_DIR_YL:     return "YL";
        case LATSPDFIT_DIR_YR:     return "YR";
        case LATSPDFIT_DIR_VX_POS: return "VX+";
        case LATSPDFIT_DIR_VX_NEG: return "VX-";
        default:                   return "?";
    }
}

static const char *App_Test_LatSpdFit_StateName(LatSpdFit_State_t state)
{
    switch (state)
    {
        case LATSPDFIT_IDLE:         return "IDLE";
        case LATSPDFIT_WAIT_PLACE:   return "WAIT_PLACE";
        case LATSPDFIT_START_RUN:    return "START_RUN";
        case LATSPDFIT_SETTLE:       return "SETTLE";
        case LATSPDFIT_SAMPLE:       return "SAMPLE";
        case LATSPDFIT_STOP:         return "STOP";
        case LATSPDFIT_STOP_HOLD:    return "STOP_HOLD";
        case LATSPDFIT_PRINT_STEP:   return "PRINT_STEP";
        case LATSPDFIT_NEXT_SPEED:   return "NEXT_SPEED";
        case LATSPDFIT_DONE:         return "DONE";
        default:                     return "UNKNOWN";
    }
}

static const char *App_Test_LatSpdFit_WheelName(uint8_t wheel)
{
    static const char *const names[LATSPDFIT_WHEEL_COUNT] = {
        "LF", "RF", "LB", "RB"
    };

    return (wheel < LATSPDFIT_WHEEL_COUNT) ? names[wheel] : "?";
}

static void App_Test_LatSpdFit_ClearStep(void)
{
    uint8_t wheel;

    for (wheel = 0U; wheel < LATSPDFIT_WHEEL_COUNT; wheel++)
    {
        s_latspdfit_speed_sum[wheel] = 0.0f;
        s_latspdfit_pwm_sum[wheel] = 0.0f;
        s_latspdfit_speed_avg[wheel] = 0.0f;
        s_latspdfit_pwm_avg[wheel] = 0.0f;
    }

    s_latspdfit_sample_count = 0U;
    s_latspdfit_skip_reason = NULL;
}

static void App_Test_LatSpdFit_ClearFit(void)
{
    uint8_t wheel;

    for (wheel = 0U; wheel < LATSPDFIT_WHEEL_COUNT; wheel++)
    {
        s_latspdfit_fit[wheel].n = 0U;
        s_latspdfit_fit[wheel].sum_x = 0.0f;
        s_latspdfit_fit[wheel].sum_y = 0.0f;
        s_latspdfit_fit[wheel].sum_xx = 0.0f;
        s_latspdfit_fit[wheel].sum_xy = 0.0f;
    }
}

static void App_Test_LatSpdFit_StopMotion(void)
{
    Chassis_ClearTarget();
    Move_Stop();

    // LATSPDFIT 每档结束后不让速度环继续做零速刹车，
    // 否则刚从横移速度切到 0 目标时容易出现反向 PWM 震荡。
    Control_Suspend_PID(1);

    info_lf.target_speed = 0.0f;
    info_rf.target_speed = 0.0f;
    info_lb.target_speed = 0.0f;
    info_rb.target_speed = 0.0f;

    info_lf.current_pwm = 0.0f;
    info_rf.current_pwm = 0.0f;
    info_lb.current_pwm = 0.0f;
    info_rb.current_pwm = 0.0f;

    Motor_Set_PWM(0, 0, 0, 0);
}

static void App_Test_LatSpdFit_ApplyTarget(void)
{
    float vx = 0.0f;
    float vy = 0.0f;

    switch (s_latspdfit_dir)
    {
        case LATSPDFIT_DIR_VX_POS:
            vx = s_latspdfit_current_vy;
            break;

        case LATSPDFIT_DIR_VX_NEG:
            vx = -s_latspdfit_current_vy;
            break;

        case LATSPDFIT_DIR_YL:
            vy = s_latspdfit_current_vy;
            break;

        case LATSPDFIT_DIR_YR:
            vy = -s_latspdfit_current_vy;
            break;

        default:
            break;
    }

    Control_SetMode(MODE_CHASSIS);
    Chassis_SetYawFree();
    Chassis_SetTarget(vx, vy, 0.0f);

    // 开始本档闭环采样时，再恢复速度环输出。
    Control_Suspend_PID(0);
}

static float App_Test_LatSpdFit_RunDistCm(void)
{
    float dx = g_odom.x_cm - s_latspdfit_start_x;
    float dy = g_odom.y_cm - s_latspdfit_start_y;
    return sqrtf(dx * dx + dy * dy);
}

static void App_Test_LatSpdFit_SampleOnce(void)
{
    uint8_t wheel;

    for (wheel = 0U; wheel < LATSPDFIT_WHEEL_COUNT; wheel++)
    {
        float current_speed = 0.0f;
        float final_pwm = 0.0f;

        Control_GetWheelDebugData2(wheel,
                                   NULL,
                                   NULL,
                                   NULL,
                                   &current_speed,
                                   NULL,
                                   NULL,
                                   &final_pwm);
        s_latspdfit_speed_sum[wheel] += current_speed;
        s_latspdfit_pwm_sum[wheel] += final_pwm;
    }

    s_latspdfit_sample_count++;
}

static const char *App_Test_LatSpdFit_ValidateStep(void)
{
    static const float yl_sign[LATSPDFIT_WHEEL_COUNT] = {
        -1.0f, +1.0f, +1.0f, -1.0f
    };
    static const float yr_sign[LATSPDFIT_WHEEL_COUNT] = {
        +1.0f, -1.0f, -1.0f, +1.0f
    };
    static const float vx_pos_sign[LATSPDFIT_WHEEL_COUNT] = {
        +1.0f, +1.0f, +1.0f, +1.0f
    };
    static const float vx_neg_sign[LATSPDFIT_WHEEL_COUNT] = {
        -1.0f, -1.0f, -1.0f, -1.0f
    };
    const float *expected_sign = yl_sign;
    float max_pwm[LATSPDFIT_WHEEL_COUNT];
    uint8_t wheel;

    switch (s_latspdfit_dir)
    {
        case LATSPDFIT_DIR_YR:
            expected_sign = yr_sign;
            break;

        case LATSPDFIT_DIR_VX_POS:
            expected_sign = vx_pos_sign;
            break;

        case LATSPDFIT_DIR_VX_NEG:
            expected_sign = vx_neg_sign;
            break;

        case LATSPDFIT_DIR_YL:
        default:
            expected_sign = yl_sign;
            break;
    }

    if (s_latspdfit_sample_count <= LATSPDFIT_MIN_SAMPLE_COUNT)
    {
        return "SAMPLE_COUNT";
    }

    max_pwm[CONTROL_WHEEL_LF] = fabsf(pid_lf.max_output);
    max_pwm[CONTROL_WHEEL_RF] = fabsf(pid_rf.max_output);
    max_pwm[CONTROL_WHEEL_LB] = fabsf(pid_lb.max_output);
    max_pwm[CONTROL_WHEEL_RB] = fabsf(pid_rb.max_output);

    for (wheel = 0U; wheel < LATSPDFIT_WHEEL_COUNT; wheel++)
    {
        if (isnan(s_latspdfit_speed_avg[wheel]) ||
            isinf(s_latspdfit_speed_avg[wheel]) ||
            isnan(s_latspdfit_pwm_avg[wheel]) ||
            isinf(s_latspdfit_pwm_avg[wheel]))
        {
            return "BAD_DATA";
        }
    }

    for (wheel = 0U; wheel < LATSPDFIT_WHEEL_COUNT; wheel++)
    {
        if (fabsf(s_latspdfit_speed_avg[wheel]) <= LATSPDFIT_MIN_ABS_SPEED)
        {
            return "SPEED_LOW";
        }
    }

    for (wheel = 0U; wheel < LATSPDFIT_WHEEL_COUNT; wheel++)
    {
        if (max_pwm[wheel] <= LATSPDFIT_PWM_MARGIN ||
            fabsf(s_latspdfit_pwm_avg[wheel]) >=
                (max_pwm[wheel] - LATSPDFIT_PWM_MARGIN))
        {
            return "PWM_SAT";
        }
    }

    for (wheel = 0U; wheel < LATSPDFIT_WHEEL_COUNT; wheel++)
    {
        if (s_latspdfit_speed_avg[wheel] * expected_sign[wheel] <= 0.0f)
        {
            return "SPEED_DIR";
        }
    }

    return NULL;
}

static void App_Test_LatSpdFit_AddFitPoint(void)
{
    uint8_t wheel;

    for (wheel = 0U; wheel < LATSPDFIT_WHEEL_COUNT; wheel++)
    {
        float x = fabsf(s_latspdfit_speed_avg[wheel]);
        float y = fabsf(s_latspdfit_pwm_avg[wheel]);
        LatSpdFit_Accum_t *fit = &s_latspdfit_fit[wheel];

        fit->n++;
        fit->sum_x += x;
        fit->sum_y += y;
        fit->sum_xx += x * x;
        fit->sum_xy += x * y;
    }
}

static void App_Test_LatSpdFit_PrintStep(void)
{
    char buf[224];
    const char *reason = s_latspdfit_skip_reason;
    uint8_t wheel;

    if (s_latspdfit_sample_count > 0U)
    {
        float count = (float)s_latspdfit_sample_count;
        for (wheel = 0U; wheel < LATSPDFIT_WHEEL_COUNT; wheel++)
        {
            s_latspdfit_speed_avg[wheel] =
                s_latspdfit_speed_sum[wheel] / count;
            s_latspdfit_pwm_avg[wheel] =
                s_latspdfit_pwm_sum[wheel] / count;
        }
    }

    if (reason == NULL)
    {
        reason = App_Test_LatSpdFit_ValidateStep();
    }

    if (reason != NULL)
    {
        if (s_latspdfit_spdfit_output)
        {
            sprintf(buf,
                    "SPDFIT_SKIP,%s,%.2f,%s,%lu\r\n",
                    App_Test_LatSpdFit_DirName(s_latspdfit_dir),
                    s_latspdfit_current_vy,
                    reason,
                    (unsigned long)s_latspdfit_sample_count);
        }
        else
        {
            sprintf(buf,
                    "LATSPDFITSKIP,%s,%.2f,%s,%lu\r\n",
                    App_Test_LatSpdFit_DirName(s_latspdfit_dir),
                    s_latspdfit_current_vy,
                    reason,
                    (unsigned long)s_latspdfit_sample_count);
        }
        WirelessUart_WriteString(buf);
        return;
    }

    sprintf(buf,
            s_latspdfit_spdfit_output ?
                "SPDFIT,%s,%.2f,%.2f,%.2f,%.2f,%.2f,"
                "%.1f,%.1f,%.1f,%.1f,%lu\r\n" :
                "LATSPDFIT,%s,%.2f,%.2f,%.2f,%.2f,%.2f,"
                "%.1f,%.1f,%.1f,%.1f,%lu\r\n",
            App_Test_LatSpdFit_DirName(s_latspdfit_dir),
            s_latspdfit_current_vy,
            s_latspdfit_speed_avg[CONTROL_WHEEL_LF],
            s_latspdfit_speed_avg[CONTROL_WHEEL_RF],
            s_latspdfit_speed_avg[CONTROL_WHEEL_LB],
            s_latspdfit_speed_avg[CONTROL_WHEEL_RB],
            s_latspdfit_pwm_avg[CONTROL_WHEEL_LF],
            s_latspdfit_pwm_avg[CONTROL_WHEEL_RF],
            s_latspdfit_pwm_avg[CONTROL_WHEEL_LB],
            s_latspdfit_pwm_avg[CONTROL_WHEEL_RB],
            (unsigned long)s_latspdfit_sample_count);
    WirelessUart_WriteString(buf);
    App_Test_LatSpdFit_AddFitPoint();
}

static void App_Test_LatSpdFit_PrintResults(void)
{
    float ks[LATSPDFIT_WHEEL_COUNT] = {0.0f};
    float kv[LATSPDFIT_WHEEL_COUNT] = {0.0f};
    uint8_t valid[LATSPDFIT_WHEEL_COUNT] = {0U};
    const char *dir = App_Test_LatSpdFit_DirName(s_latspdfit_dir);
    const char *ff_group =
        (s_latspdfit_dir == LATSPDFIT_DIR_VX_POS) ? "XPL" :
        (s_latspdfit_dir == LATSPDFIT_DIR_VX_NEG) ? "XML" : dir;
    char buf[128];
    uint8_t wheel;

    for (wheel = 0U; wheel < LATSPDFIT_WHEEL_COUNT; wheel++)
    {
        LatSpdFit_Accum_t *fit = &s_latspdfit_fit[wheel];
        float n = (float)fit->n;
        float denominator =
            n * fit->sum_xx - fit->sum_x * fit->sum_x;

        if (fit->n < 2U || fabsf(denominator) < LATSPDFIT_FIT_DENOM_EPS)
        {
            continue;
        }

        kv[wheel] =
            (n * fit->sum_xy - fit->sum_x * fit->sum_y) / denominator;
        ks[wheel] = (fit->sum_y - kv[wheel] * fit->sum_x) / n;
        valid[wheel] = 1U;

        sprintf(buf,
                s_latspdfit_spdfit_output ?
                    "SPDFIT_RESULT,%s,%s,KS=%.3f,KV=%.3f,N=%lu\r\n" :
                    "LATSPDFIT_RESULT,%s,%s,KS=%.3f,KV=%.3f,N=%lu\r\n",
                dir,
                App_Test_LatSpdFit_WheelName(wheel),
                ks[wheel],
                kv[wheel],
                (unsigned long)fit->n);
        WirelessUart_WriteString(buf);
    }

    for (wheel = 0U; wheel < LATSPDFIT_WHEEL_COUNT; wheel++)
    {
        if (!valid[wheel])
        {
            continue;
        }

        sprintf(buf,
                "FF %s %s KS:%.3f\r\n",
                ff_group,
                App_Test_LatSpdFit_WheelName(wheel),
                ks[wheel]);
        WirelessUart_WriteString(buf);
        sprintf(buf,
                "FF %s %s KV:%.3f\r\n",
                ff_group,
                App_Test_LatSpdFit_WheelName(wheel),
                kv[wheel]);
        WirelessUart_WriteString(buf);
    }
}

static void App_Test_LatSpdFit_StartCommon(LatSpdFit_Dir_t dir,
                                           float start_speed_cm_s,
                                           float step_speed_cm_s,
                                           float max_speed_cm_s,
                                           uint8_t spdfit_output)
{
    char buf[160];

    if ((dir != LATSPDFIT_DIR_YL &&
         dir != LATSPDFIT_DIR_YR &&
         dir != LATSPDFIT_DIR_VX_POS &&
         dir != LATSPDFIT_DIR_VX_NEG) ||
        start_speed_cm_s <= 0.0f ||
        step_speed_cm_s <= 0.0f ||
        max_speed_cm_s <= 0.0f ||
        start_speed_cm_s > max_speed_cm_s ||
        max_speed_cm_s > SPDFIT_MAX_SPEED_CM_S ||
        isnan(start_speed_cm_s) || isinf(start_speed_cm_s) ||
        isnan(step_speed_cm_s) || isinf(step_speed_cm_s) ||
        isnan(max_speed_cm_s) || isinf(max_speed_cm_s))
    {
        WirelessUart_WriteString("ERR BAD_PARAM\r\n");
        return;
    }

    if (App_Test_LatSpdFit_IsRunning())
    {
        App_Test_LatSpdFit_StopCommon(s_latspdfit_spdfit_output);
    }

    App_Test_StopAllMotorOverrides();
    g_nav_mode_enabled = 0U;
    Nav_ForceReset();
    Move_Stop();
    App_Action_Stop();
    App_Posture_Stop();
    App_Orbit_Stop();

    s_latspdfit_dir = dir;
    s_latspdfit_start_vy = start_speed_cm_s;
    s_latspdfit_step_vy = step_speed_cm_s;
    s_latspdfit_max_vy = max_speed_cm_s;
    s_latspdfit_current_vy = start_speed_cm_s;
    s_latspdfit_spdfit_output = spdfit_output;
    App_Test_LatSpdFit_ClearStep();
    App_Test_LatSpdFit_ClearFit();

    App_Test_LatSpdFit_StopMotion();
    Control_SetMode(MODE_CHASSIS);
    Chassis_SetYawFree();
    Control_Suspend_PID(0);

    s_latspdfit_phase_start_ms = g_sys_ms;
    s_latspdfit_state = LATSPDFIT_WAIT_PLACE;

    sprintf(buf,
            spdfit_output ?
                "[SPDFIT] START DIR=%s START=%.2f STEP=%.2f MAX=%.2f "
                "WAIT=%lums\r\n" :
                "[LATSPDFIT] START DIR=%s START=%.2f STEP=%.2f MAX=%.2f "
                "WAIT=%lums\r\n",
            App_Test_LatSpdFit_DirName(s_latspdfit_dir),
            s_latspdfit_start_vy,
            s_latspdfit_step_vy,
            s_latspdfit_max_vy,
            (unsigned long)LATSPDFIT_WAIT_PLACE_MS);
    WirelessUart_WriteString(buf);
}

void App_Test_LatSpdFit_Start(LatSpdFit_Dir_t dir,
                              float start_vy_cm_s,
                              float step_vy_cm_s,
                              float max_vy_cm_s)
{
    if (dir != LATSPDFIT_DIR_YL && dir != LATSPDFIT_DIR_YR)
    {
        WirelessUart_WriteString("ERR BAD_PARAM\r\n");
        return;
    }

    App_Test_LatSpdFit_StartCommon(dir,
                                   start_vy_cm_s,
                                   step_vy_cm_s,
                                   max_vy_cm_s,
                                   0U);
}

void App_Test_SpdFit_Start(SpdFit_Dir_t dir,
                           float start_speed_cm_s,
                           float step_speed_cm_s,
                           float max_speed_cm_s)
{
    App_Test_LatSpdFit_StartCommon(dir,
                                   start_speed_cm_s,
                                   step_speed_cm_s,
                                   max_speed_cm_s,
                                   1U);
}

static void App_Test_LatSpdFit_StopCommon(uint8_t spdfit_output)
{
    App_Test_LatSpdFit_StopMotion();
    s_latspdfit_state = LATSPDFIT_IDLE;
    s_latspdfit_skip_reason = NULL;
    WirelessUart_WriteString(spdfit_output ?
                             "[SPDFIT] STOP\r\n" :
                             "[LATSPDFIT] STOP\r\n");
}

void App_Test_LatSpdFit_Stop(void)
{
    App_Test_LatSpdFit_StopCommon(0U);
}

void App_Test_SpdFit_Stop(void)
{
    App_Test_LatSpdFit_StopCommon(1U);
}

void App_Test_LatSpdFit_Update(void)
{
    uint32_t now = g_sys_ms;

    if (s_latspdfit_state == LATSPDFIT_IDLE)
    {
        return;
    }

    if (s_latspdfit_state == LATSPDFIT_WAIT_PLACE)
    {
        if ((uint32_t)(now - s_latspdfit_phase_start_ms) >=
            LATSPDFIT_WAIT_PLACE_MS)
        {
            s_latspdfit_state = LATSPDFIT_START_RUN;
        }
        return;
    }

    if (s_latspdfit_state == LATSPDFIT_START_RUN)
    {
        App_Test_LatSpdFit_ClearStep();
        s_latspdfit_start_x = g_odom.x_cm;
        s_latspdfit_start_y = g_odom.y_cm;
        s_latspdfit_run_start_ms = now;
        s_latspdfit_phase_start_ms = now;
        s_latspdfit_last_sample_ms = now;
        App_Test_LatSpdFit_ApplyTarget();
        s_latspdfit_state = LATSPDFIT_SETTLE;
        return;
    }

    if (s_latspdfit_state == LATSPDFIT_SETTLE ||
        s_latspdfit_state == LATSPDFIT_SAMPLE)
    {
        App_Test_LatSpdFit_ApplyTarget();

        if (App_Test_LatSpdFit_RunDistCm() > LATSPDFIT_MAX_RUN_DIST_CM)
        {
            s_latspdfit_skip_reason = "DIST_LIMIT";
            s_latspdfit_state = LATSPDFIT_STOP;
            return;
        }

        if ((uint32_t)(now - s_latspdfit_run_start_ms) >=
            LATSPDFIT_RUN_TIMEOUT_MS)
        {
            s_latspdfit_skip_reason = "TIMEOUT";
            s_latspdfit_state = LATSPDFIT_STOP;
            return;
        }
    }

    if (s_latspdfit_state == LATSPDFIT_SETTLE)
    {
        if ((uint32_t)(now - s_latspdfit_phase_start_ms) >=
            LATSPDFIT_SETTLE_MS)
        {
            s_latspdfit_phase_start_ms = now;
            s_latspdfit_last_sample_ms = now;
            s_latspdfit_state = LATSPDFIT_SAMPLE;
        }
        return;
    }

    if (s_latspdfit_state == LATSPDFIT_SAMPLE)
    {
        if ((uint32_t)(now - s_latspdfit_last_sample_ms) >=
            LATSPDFIT_SAMPLE_PERIOD_MS)
        {
            App_Test_LatSpdFit_SampleOnce();
            s_latspdfit_last_sample_ms = now;
        }

        if ((uint32_t)(now - s_latspdfit_phase_start_ms) >=
            LATSPDFIT_SAMPLE_MS)
        {
            s_latspdfit_state = LATSPDFIT_STOP;
        }
        return;
    }

    if (s_latspdfit_state == LATSPDFIT_STOP)
    {
        App_Test_LatSpdFit_StopMotion();
        s_latspdfit_phase_start_ms = now;
        s_latspdfit_state = LATSPDFIT_STOP_HOLD;
        return;
    }

    if (s_latspdfit_state == LATSPDFIT_STOP_HOLD)
    {
        App_Test_LatSpdFit_StopMotion();

        if ((uint32_t)(now - s_latspdfit_phase_start_ms) >= LATSPDFIT_STOP_HOLD_MS)
        {
            s_latspdfit_state = LATSPDFIT_PRINT_STEP;
        }

        return;
    }

    if (s_latspdfit_state == LATSPDFIT_PRINT_STEP)
    {
        App_Test_LatSpdFit_PrintStep();
        s_latspdfit_state = LATSPDFIT_NEXT_SPEED;
        return;
    }

    if (s_latspdfit_state == LATSPDFIT_NEXT_SPEED)
    {
        float next_vy = s_latspdfit_current_vy + s_latspdfit_step_vy;

        if (next_vy > s_latspdfit_max_vy + 0.0001f)
        {
            s_latspdfit_state = LATSPDFIT_DONE;
        }
        else
        {
            s_latspdfit_current_vy = next_vy;
            App_Test_LatSpdFit_ClearStep();
            s_latspdfit_phase_start_ms = now;
            s_latspdfit_state = LATSPDFIT_WAIT_PLACE;
        }
        return;
    }

    if (s_latspdfit_state == LATSPDFIT_DONE)
    {
        App_Test_LatSpdFit_StopMotion();
        App_Test_LatSpdFit_PrintResults();
        s_latspdfit_state = LATSPDFIT_IDLE;
        WirelessUart_WriteString(s_latspdfit_spdfit_output ?
                                 "[SPDFIT] DONE\r\n" :
                                 "[LATSPDFIT] DONE\r\n");
    }
}

void App_Test_SpdFit_Update(void)
{
    App_Test_LatSpdFit_Update();
}

void App_Test_LatSpdFit_Get(void)
{
    char buf[224];

    sprintf(buf,
            "LATSPDFIT_STATUS,RUNNING=%u,DIR=%s,VY=%.2f,"
            "START=%.2f,STEP=%.2f,MAX=%.2f,STATE=%s,N=%lu\r\n",
            (unsigned int)App_Test_LatSpdFit_IsRunning(),
            App_Test_LatSpdFit_DirName(s_latspdfit_dir),
            s_latspdfit_current_vy,
            s_latspdfit_start_vy,
            s_latspdfit_step_vy,
            s_latspdfit_max_vy,
            App_Test_LatSpdFit_StateName(s_latspdfit_state),
            (unsigned long)s_latspdfit_sample_count);
    WirelessUart_WriteString(buf);
}

void App_Test_SpdFit_Get(void)
{
    char buf[224];

    sprintf(buf,
            "SPDFIT_STATUS,RUNNING=%u,DIR=%s,SPEED=%.2f,"
            "START=%.2f,STEP=%.2f,MAX=%.2f,STATE=%s,N=%lu\r\n",
            (unsigned int)App_Test_LatSpdFit_IsRunning(),
            App_Test_LatSpdFit_DirName(s_latspdfit_dir),
            s_latspdfit_current_vy,
            s_latspdfit_start_vy,
            s_latspdfit_step_vy,
            s_latspdfit_max_vy,
            App_Test_LatSpdFit_StateName(s_latspdfit_state),
            (unsigned long)s_latspdfit_sample_count);
    WirelessUart_WriteString(buf);
}

uint8_t App_Test_LatSpdFit_IsRunning(void)
{
    return (s_latspdfit_state != LATSPDFIT_IDLE) ? 1U : 0U;
}

uint8_t App_Test_SpdFit_IsRunning(void)
{
    return App_Test_LatSpdFit_IsRunning();
}

static const char *App_Test_DZLoad_DirName(DZLoad_Dir_t dir)
{
    switch (dir)
    {
        case DZLOAD_DIR_VX_POS: return "VX+";
        case DZLOAD_DIR_VX_NEG: return "VX-";
        case DZLOAD_DIR_VY_POS: return "VY+";
        case DZLOAD_DIR_VY_NEG: return "VY-";
        case DZLOAD_DIR_WZ_POS: return "WZ+";
        case DZLOAD_DIR_WZ_NEG: return "WZ-";
        default:                return "UNK";
    }
}

static uint8_t App_Test_DZLoad_IsValidDir(DZLoad_Dir_t dir)
{
    return (dir >= DZLOAD_DIR_VX_POS && dir <= DZLOAD_DIR_WZ_NEG) ? 1U : 0U;
}

static uint8_t App_Test_DZLoad_IsSpinDir(DZLoad_Dir_t dir)
{
    return (dir == DZLOAD_DIR_WZ_POS || dir == DZLOAD_DIR_WZ_NEG) ? 1U : 0U;
}

static void App_Test_DZLoad_SetPWM(DZLoad_Dir_t dir, int16_t pwm)
{
    int16_t p = pwm;
    int16_t lf = 0;
    int16_t rf = 0;
    int16_t lb = 0;
    int16_t rb = 0;

    if (p < 0)
    {
        p = (int16_t)(-p);
    }
    if (p > DZLOAD_PWM_ABS_MAX)
    {
        p = DZLOAD_PWM_ABS_MAX;
    }

    switch (dir)
    {
        case DZLOAD_DIR_VX_POS:
            lf = p; rf = p; lb = p; rb = p;
            break;
        case DZLOAD_DIR_VX_NEG:
            lf = (int16_t)(-p); rf = (int16_t)(-p);
            lb = (int16_t)(-p); rb = (int16_t)(-p);
            break;
        case DZLOAD_DIR_VY_POS:
            lf = (int16_t)(-p); rf = p; lb = p; rb = (int16_t)(-p);
            break;
        case DZLOAD_DIR_VY_NEG:
            lf = p; rf = (int16_t)(-p); lb = (int16_t)(-p); rb = p;
            break;
        case DZLOAD_DIR_WZ_POS:
            lf = (int16_t)(-p); rf = p; lb = (int16_t)(-p); rb = p;
            break;
        case DZLOAD_DIR_WZ_NEG:
            lf = p; rf = (int16_t)(-p); lb = p; rb = (int16_t)(-p);
            break;
        default:
            break;
    }

    info_lf.current_pwm = (float)lf;
    info_rf.current_pwm = (float)rf;
    info_lb.current_pwm = (float)lb;
    info_rb.current_pwm = (float)rb;

    Motor_Set_PWM(lf, rf, lb, rb);
}

static void App_Test_DZLoad_ClearSamples(void)
{
    s_dzload_lf_sum = 0.0f;
    s_dzload_rf_sum = 0.0f;
    s_dzload_lb_sum = 0.0f;
    s_dzload_rb_sum = 0.0f;
    s_dzload_lf_avg = 0.0f;
    s_dzload_rf_avg = 0.0f;
    s_dzload_lb_avg = 0.0f;
    s_dzload_rb_avg = 0.0f;
    s_dzload_sample_count = 0;
    s_dzload_dist_cm = 0.0f;
    s_dzload_dyaw_deg = 0.0f;
    s_dzload_try_success = 0;
}

static void App_Test_DZLoad_PrepareOpenLoop(void)
{
    g_nav_mode_enabled = 0;
    Nav_ForceReset();
    App_Action_Stop();
    App_Posture_Stop();
    App_Orbit_Stop();
    Move_Stop();
    Chassis_ClearTarget();
    Control_SetMode(MODE_WHEEL);
    Control_Suspend_PID(1);

    info_lf.target_speed = 0.0f;
    info_rf.target_speed = 0.0f;
    info_lb.target_speed = 0.0f;
    info_rb.target_speed = 0.0f;
}

static void App_Test_DZLoad_Finish(const char *message)
{
    App_Test_DZLoad_HoldRecoverOutput();
    Move_Stop();
    Chassis_ClearTarget();
    Control_SetMode(MODE_WHEEL);
    Control_ResetSpeedPidState();
    Control_Suspend_PID(0);
    App_Test_DZLoad_ClearSamples();

    s_dzload_state = DZLOAD_IDLE;
    s_dzload_abort_reason = "UNKNOWN";

    if (message != NULL)
    {
        WirelessUart_WriteString(message);
    }
}

static void App_Test_DZLoad_StopOtherTests(void)
{
    if (App_Test_FF_IsRunning())
    {
        App_Test_FF_Stop();
    }
    if (App_Test_LoadFF_IsRunning())
    {
        App_Test_LoadFF_Stop();
    }
    if (App_Test_LatLoadFF_IsRunning())
    {
        App_Test_LatLoadFF_Stop();
    }
    if (App_Test_SpinFF_IsRunning())
    {
        App_Test_SpinFF_Stop();
    }
    if (App_Test_LatSpdFit_IsRunning())
    {
        App_Test_LatSpdFit_Stop();
    }
    if (App_Test_IsRunning())
    {
        App_Test_Stop();
    }

    App_Test_Spd1_Stop();
    App_Test_Spd1_Clear_OPWM();
    App_Test_Inertia_Stop();
    App_Test_Lateral_ForceStop();

    if (s_launch_state != LAUNCH_TEST_IDLE)
    {
        LaunchTest_Finish("[LCH] STOP\r\n");
    }
}

static float App_Test_DZLoad_RunDistCm(void)
{
    float dx = g_odom.x_cm - s_dzload_start_x;
    float dy = g_odom.y_cm - s_dzload_start_y;
    return sqrtf(dx * dx + dy * dy);
}

static float App_Test_DZLoad_WrapDeltaDeg(float delta_deg)
{
    while (delta_deg > 180.0f)
    {
        delta_deg -= 360.0f;
    }
    while (delta_deg < -180.0f)
    {
        delta_deg += 360.0f;
    }
    return delta_deg;
}

static float App_Test_DZLoad_YawDeltaDeg(void)
{
    return App_Test_DZLoad_WrapDeltaDeg(App_IMU660RA_GetYawDeg() - s_dzload_start_yaw);
}

static void App_Test_DZLoad_UpdateAverages(void)
{
    s_dzload_dist_cm = App_Test_DZLoad_RunDistCm();
    s_dzload_dyaw_deg = App_Test_DZLoad_YawDeltaDeg();

    if (s_dzload_sample_count == 0)
    {
        s_dzload_lf_avg = 0.0f;
        s_dzload_rf_avg = 0.0f;
        s_dzload_lb_avg = 0.0f;
        s_dzload_rb_avg = 0.0f;
        return;
    }

    s_dzload_lf_avg = s_dzload_lf_sum / (float)s_dzload_sample_count;
    s_dzload_rf_avg = s_dzload_rf_sum / (float)s_dzload_sample_count;
    s_dzload_lb_avg = s_dzload_lb_sum / (float)s_dzload_sample_count;
    s_dzload_rb_avg = s_dzload_rb_sum / (float)s_dzload_sample_count;
}

static uint8_t App_Test_DZLoad_WheelCountAbove(void)
{
    uint8_t count = 0;

    if (fabsf(s_dzload_lf_avg) >= DZLOAD_WHEEL_AVG_MIN_CM_S) count++;
    if (fabsf(s_dzload_rf_avg) >= DZLOAD_WHEEL_AVG_MIN_CM_S) count++;
    if (fabsf(s_dzload_lb_avg) >= DZLOAD_WHEEL_AVG_MIN_CM_S) count++;
    if (fabsf(s_dzload_rb_avg) >= DZLOAD_WHEEL_AVG_MIN_CM_S) count++;

    return count;
}

static uint8_t App_Test_DZLoad_CheckSuccess(void)
{
    uint8_t wheel_ok = (App_Test_DZLoad_WheelCountAbove() >= 3U) ? 1U : 0U;

    if (!wheel_ok)
    {
        return 0U;
    }

    if (App_Test_DZLoad_IsSpinDir(s_dzload_dir))
    {
        return (fabsf(s_dzload_dyaw_deg) >= DZLOAD_SPIN_START_YAW_DEG) ? 1U : 0U;
    }

    return (s_dzload_dist_cm >= DZLOAD_MOVE_START_DIST_CM) ? 1U : 0U;
}

static void App_Test_DZLoad_PrintTry(void)
{
    char buf[192];

    sprintf(buf,
            "DZTRY,%s,%d,%s,dist=%.2f,dyaw=%.2f,lf=%.2f,rf=%.2f,lb=%.2f,rb=%.2f\r\n",
            App_Test_DZLoad_DirName(s_dzload_dir),
            (int)s_dzload_pwm,
            s_dzload_try_success ? "YES" : "NO",
            s_dzload_dist_cm,
            s_dzload_dyaw_deg,
            s_dzload_lf_avg,
            s_dzload_rf_avg,
            s_dzload_lb_avg,
            s_dzload_rb_avg);
    WirelessUart_WriteString(buf);
}

static void App_Test_DZLoad_RequestAbort(const char *reason)
{
    s_dzload_abort_reason = (reason != NULL) ? reason : "UNKNOWN";
    App_Test_DZLoad_SetPWM(s_dzload_dir, 0);
    s_dzload_state = DZLOAD_ABORT;
}

static void App_Test_DZLoad_HoldRecoverOutput(void)
{
    Motor_Set_PWM(0, 0, 0, 0);
    Control_Suspend_PID(1);

    info_lf.target_speed = 0.0f;
    info_rf.target_speed = 0.0f;
    info_lb.target_speed = 0.0f;
    info_rb.target_speed = 0.0f;

    info_lf.current_pwm = 0.0f;
    info_rf.current_pwm = 0.0f;
    info_lb.current_pwm = 0.0f;
    info_rb.current_pwm = 0.0f;
}

static uint8_t App_Test_DZLoad_IsStill(void)
{
    return (fabsf(info_lf.current_speed) < DZLOAD_RECOVER_STILL_CM_S &&
            fabsf(info_rf.current_speed) < DZLOAD_RECOVER_STILL_CM_S &&
            fabsf(info_lb.current_speed) < DZLOAD_RECOVER_STILL_CM_S &&
            fabsf(info_rb.current_speed) < DZLOAD_RECOVER_STILL_CM_S) ? 1U : 0U;
}

static void App_Test_DZLoad_EnterRecover(const char *message)
{
    App_Test_DZLoad_HoldRecoverOutput();
    Move_Stop();
    Chassis_ClearTarget();
    Control_SetMode(MODE_WHEEL);
    Control_Suspend_PID(1);

    s_dzload_phase_start_ms = g_sys_ms;
    s_dzload_state = DZLOAD_RECOVER;

    if (message != NULL)
    {
        WirelessUart_WriteString(message);
    }
}

void App_Test_DZLoad_Start(DZLoad_Dir_t dir, int16_t start_pwm, int16_t step_pwm, int16_t max_pwm)
{
    char buf[160];

    if (!App_Test_DZLoad_IsValidDir(dir) ||
        start_pwm <= 0 || step_pwm <= 0 || max_pwm <= 0 ||
        start_pwm > max_pwm ||
        start_pwm > DZLOAD_CMD_MAX_PWM ||
        step_pwm > DZLOAD_CMD_MAX_PWM ||
        max_pwm > DZLOAD_CMD_MAX_PWM ||
        max_pwm > DZLOAD_PWM_ABS_MAX)
    {
        WirelessUart_WriteString("ERR DZLOAD BAD_PARAM\r\n");
        return;
    }

    if (s_dzload_state != DZLOAD_IDLE)
    {
        App_Test_DZLoad_EnterRecover("[DZLOAD] RESTART\r\n");
        return;
    }

    App_Test_DZLoad_StopOtherTests();

    s_dzload_dir = dir;
    s_dzload_pwm = start_pwm;
    s_dzload_step = step_pwm;
    s_dzload_max_pwm = max_pwm;
    s_dzload_phase_start_ms = g_sys_ms;
    s_dzload_wait_start_ms = 0;
    s_dzload_last_sample_ms = 0;
    s_dzload_abort_reason = "UNKNOWN";
    App_Test_DZLoad_ClearSamples();
    App_Test_DZLoad_PrepareOpenLoop();
    App_Test_DZLoad_SetPWM(s_dzload_dir, 0);
    s_dzload_state = DZLOAD_PREPARE;

    sprintf(buf,
            "[DZLOAD] START dir=%s start_pwm=%d step=%d max_pwm=%d observe=%ums wait=%ums\r\n",
            App_Test_DZLoad_DirName(s_dzload_dir),
            (int)s_dzload_pwm,
            (int)s_dzload_step,
            (int)s_dzload_max_pwm,
            (unsigned int)DZLOAD_OBSERVE_MS,
            (unsigned int)DZLOAD_WAIT_STOP_MS);
    WirelessUart_WriteString(buf);
}

void App_Test_DZLoad_Stop(void)
{
    if (s_dzload_state == DZLOAD_IDLE)
    {
        App_Test_DZLoad_HoldRecoverOutput();
        Control_ResetSpeedPidState();
        Control_Suspend_PID(0);
        WirelessUart_WriteString("DZLOAD_STOP\r\n");
        return;
    }

    App_Test_DZLoad_EnterRecover("DZLOAD_STOP\r\n");
}

uint8_t App_Test_DZLoad_IsRunning(void)
{
    return (s_dzload_state != DZLOAD_IDLE) ? 1U : 0U;
}

void App_Test_DZLoad_Update(void)
{
    uint32_t now = g_sys_ms;

    if (s_dzload_state == DZLOAD_IDLE)
    {
        return;
    }

    if (s_dzload_state == DZLOAD_PREPARE)
    {
        App_Test_DZLoad_PrepareOpenLoop();
        App_Test_DZLoad_SetPWM(s_dzload_dir, 0);

        if ((uint32_t)(now - s_dzload_phase_start_ms) >= DZLOAD_PREPARE_MS)
        {
            s_dzload_state = DZLOAD_APPLY_PWM;
        }
        return;
    }

    if (s_dzload_state == DZLOAD_APPLY_PWM)
    {
        App_Test_DZLoad_PrepareOpenLoop();
        App_Test_DZLoad_ClearSamples();
        s_dzload_start_x = g_odom.x_cm;
        s_dzload_start_y = g_odom.y_cm;
        s_dzload_start_yaw = App_IMU660RA_GetYawDeg();
        s_dzload_phase_start_ms = now;
        s_dzload_last_sample_ms = now;
        App_Test_DZLoad_SetPWM(s_dzload_dir, s_dzload_pwm);
        s_dzload_state = DZLOAD_OBSERVE;
        return;
    }

    if (s_dzload_state == DZLOAD_OBSERVE)
    {
        uint32_t elapsed_ms = (uint32_t)(now - s_dzload_phase_start_ms);

        App_Test_DZLoad_PrepareOpenLoop();
        App_Test_DZLoad_SetPWM(s_dzload_dir, s_dzload_pwm);

        if (fabsf(info_lf.current_speed) > DZLOAD_OVERSPEED_CM_S ||
            fabsf(info_rf.current_speed) > DZLOAD_OVERSPEED_CM_S ||
            fabsf(info_lb.current_speed) > DZLOAD_OVERSPEED_CM_S ||
            fabsf(info_rb.current_speed) > DZLOAD_OVERSPEED_CM_S)
        {
            App_Test_DZLoad_RequestAbort("OVERSPEED");
            return;
        }

        s_dzload_dist_cm = App_Test_DZLoad_RunDistCm();
        s_dzload_dyaw_deg = App_Test_DZLoad_YawDeltaDeg();

        if (!App_Test_DZLoad_IsSpinDir(s_dzload_dir) &&
            s_dzload_dist_cm > DZLOAD_TRANSLATE_ABORT_DIST_CM)
        {
            App_Test_DZLoad_RequestAbort("DIST_LIMIT");
            return;
        }

        if (App_Test_DZLoad_IsSpinDir(s_dzload_dir) &&
            fabsf(s_dzload_dyaw_deg) > DZLOAD_SPIN_ABORT_YAW_DEG)
        {
            App_Test_DZLoad_RequestAbort("YAW_LIMIT");
            return;
        }

        if ((uint32_t)(now - s_dzload_last_sample_ms) >= DZLOAD_SAMPLE_PERIOD_MS)
        {
            s_dzload_lf_sum += info_lf.current_speed;
            s_dzload_rf_sum += info_rf.current_speed;
            s_dzload_lb_sum += info_lb.current_speed;
            s_dzload_rb_sum += info_rb.current_speed;
            s_dzload_sample_count++;
            s_dzload_last_sample_ms = now;
        }

        if (elapsed_ms >= DZLOAD_OBSERVE_MS || elapsed_ms >= DZLOAD_TRY_TIMEOUT_MS)
        {
            App_Test_DZLoad_SetPWM(s_dzload_dir, 0);
            App_Test_DZLoad_UpdateAverages();
            s_dzload_try_success = App_Test_DZLoad_CheckSuccess();
            s_dzload_state = DZLOAD_PRINT_TRY;
        }
        return;
    }

    if (s_dzload_state == DZLOAD_PRINT_TRY)
    {
        App_Test_DZLoad_SetPWM(s_dzload_dir, 0);
        App_Test_DZLoad_PrintTry();

        if (s_dzload_try_success)
        {
            char buf[64];
            sprintf(buf, "DZRESULT,%s,PSTART=%d\r\n",
                    App_Test_DZLoad_DirName(s_dzload_dir),
                    (int)s_dzload_pwm);
            WirelessUart_WriteString(buf);
            App_Test_DZLoad_EnterRecover(NULL);
            return;
        }

        if (s_dzload_pwm >= s_dzload_max_pwm)
        {
            char buf[64];
            sprintf(buf, "DZRESULT,%s,FAIL\r\n",
                    App_Test_DZLoad_DirName(s_dzload_dir));
            WirelessUart_WriteString(buf);
            App_Test_DZLoad_EnterRecover(NULL);
            return;
        }

        s_dzload_wait_start_ms = now;
        s_dzload_state = DZLOAD_WAIT_STOP;
        return;
    }

    if (s_dzload_state == DZLOAD_WAIT_STOP)
    {
        App_Test_DZLoad_PrepareOpenLoop();
        App_Test_DZLoad_SetPWM(s_dzload_dir, 0);

        if ((uint32_t)(now - s_dzload_wait_start_ms) < DZLOAD_WAIT_STOP_MS)
        {
            return;
        }

        {
            int32_t next_pwm = (int32_t)s_dzload_pwm + (int32_t)s_dzload_step;
            if (next_pwm > s_dzload_max_pwm)
            {
                next_pwm = s_dzload_max_pwm;
            }
            s_dzload_pwm = (int16_t)next_pwm;
        }

        s_dzload_state = DZLOAD_APPLY_PWM;
        return;
    }

    if (s_dzload_state == DZLOAD_DONE)
    {
        App_Test_DZLoad_EnterRecover(NULL);
        return;
    }

    if (s_dzload_state == DZLOAD_ABORT)
    {
        char buf[64];
        sprintf(buf, "DZLOAD_ABORT,%s\r\n", s_dzload_abort_reason);
        App_Test_DZLoad_EnterRecover(buf);
        return;
    }

    if (s_dzload_state == DZLOAD_RECOVER)
    {
        uint32_t elapsed_ms = (uint32_t)(now - s_dzload_phase_start_ms);

        App_Test_DZLoad_HoldRecoverOutput();

        if (elapsed_ms < DZLOAD_RECOVER_MIN_MS)
        {
            return;
        }

        if (App_Test_DZLoad_IsStill() || elapsed_ms >= DZLOAD_RECOVER_MAX_MS)
        {
            App_Test_DZLoad_Finish(NULL);
        }
    }
}

static void LaunchTest_SetPWM(int16_t pwm)
{
    info_lf.current_pwm = (float)pwm;
    info_rf.current_pwm = (float)pwm;
    info_lb.current_pwm = (float)pwm;
    info_rb.current_pwm = (float)pwm;

    Motor_Set_PWM(pwm, pwm, pwm, pwm);
}

static float LaunchTest_RunDistCm(void)
{
    float dx = g_odom.x_cm - s_launch_start_x;
    float dy = g_odom.y_cm - s_launch_start_y;
    return sqrtf(dx * dx + dy * dy);
}

static void LaunchTest_Finish(const char *message)
{
    LaunchTest_SetPWM(0);
    Move_Stop();
    Chassis_ClearTarget();
    Control_Suspend_PID(0);
    s_launch_state = LAUNCH_TEST_IDLE;

    if (message != NULL)
    {
        WirelessUart_WriteString(message);
    }
}

void LaunchTest_Start(uint16_t test_id, int16_t pwm)
{
    char buf[128];

    if (pwm <= 0 || pwm > LAUNCH_TEST_PWM_MAX)
    {
        WirelessUart_WriteString("ERR LCH BAD_PARAM\r\n");
        return;
    }

    if (App_Test_LatSpdFit_IsRunning())
    {
        App_Test_LatSpdFit_Stop();
    }

    if (App_Test_FF_IsRunning())
    {
        App_Test_FF_Stop();
    }

    if (App_Test_LoadFF_IsRunning())
    {
        App_Test_LoadFF_Stop();
    }

    if (App_Test_LatLoadFF_IsRunning())
    {
        App_Test_LatLoadFF_Stop();
    }

    if (App_Test_IsRunning())
    {
        App_Test_Stop();
    }

    App_Test_Spd1_Stop();
    App_Test_Spd1_Clear_OPWM();
    App_Test_Inertia_Stop();

    if (s_launch_state != LAUNCH_TEST_IDLE)
    {
        LaunchTest_Finish("[LCH] RESTART\r\n");
    }

    App_Test_LoadFF_PrepareOpenLoop();

    s_launch_test_id = test_id;
    s_launch_pwm = pwm;
    s_launch_phase_start_ms = g_sys_ms;
    s_launch_start_x = g_odom.x_cm;
    s_launch_start_y = g_odom.y_cm;
    s_launch_forward_dist_cm = 0.0f;
    s_launch_state = LAUNCH_TEST_STATIC;

    LaunchTest_SetPWM(0);

    sprintf(buf,
            "[LCH] START id=%u pwm=%d static=%ums run=%.0fcm stop=%ums\r\n",
            (unsigned int)s_launch_test_id,
            (int)s_launch_pwm,
            (unsigned int)LAUNCH_TEST_STATIC_MS,
            LAUNCH_TEST_RUN_DIST_CM,
            (unsigned int)LAUNCH_TEST_STOP_MS);
    WirelessUart_WriteString(buf);
}

uint8_t LaunchTest_IsRunning(void)
{
    return (s_launch_state != LAUNCH_TEST_IDLE) ? 1U : 0U;
}

void LaunchTest_Update_10ms(void)
{
    uint32_t now = g_sys_ms;

    if (s_launch_state == LAUNCH_TEST_IDLE)
    {
        return;
    }

    App_Test_LoadFF_PrepareOpenLoop();

    if (s_launch_state == LAUNCH_TEST_STATIC)
    {
        LaunchTest_SetPWM(0);
        s_launch_forward_dist_cm = 0.0f;

        if ((uint32_t)(now - s_launch_phase_start_ms) >= LAUNCH_TEST_STATIC_MS)
        {
            s_launch_start_x = g_odom.x_cm;
            s_launch_start_y = g_odom.y_cm;
            s_launch_phase_start_ms = now;
            s_launch_state = LAUNCH_TEST_RUNNING;
            LaunchTest_SetPWM(s_launch_pwm);
        }
        return;
    }

    if (s_launch_state == LAUNCH_TEST_RUNNING)
    {
        s_launch_forward_dist_cm = LaunchTest_RunDistCm();

        if (s_launch_forward_dist_cm >= LAUNCH_TEST_RUN_DIST_CM)
        {
            LaunchTest_SetPWM(0);
            s_launch_phase_start_ms = now;
            s_launch_state = LAUNCH_TEST_STOPPING;
            return;
        }

        LaunchTest_SetPWM(s_launch_pwm);
        return;
    }

    if (s_launch_state == LAUNCH_TEST_STOPPING)
    {
        LaunchTest_SetPWM(0);
        s_launch_forward_dist_cm = LaunchTest_RunDistCm();

        if ((uint32_t)(now - s_launch_phase_start_ms) >= LAUNCH_TEST_STOP_MS)
        {
            char buf[96];
            sprintf(buf, "[LCH] DONE id=%u dist=%.1fcm\r\n",
                    (unsigned int)s_launch_test_id,
                    s_launch_forward_dist_cm);
            LaunchTest_Finish(buf);
        }
    }
}

void LaunchTest_FillLog(App_Log_Launch_Data_t *data)
{
    float actual_lf;
    float actual_rf;
    float actual_lb;
    float actual_rb;
    float chassis_vx = 0.0f;
    float chassis_vy = 0.0f;
    float chassis_wz = 0.0f;

    if (data == NULL)
    {
        return;
    }

    actual_lf = Driver_Encoder_GetSpeedLF();
    actual_rf = Driver_Encoder_GetSpeedRF();
    actual_lb = Driver_Encoder_GetSpeedLB();
    actual_rb = Driver_Encoder_GetSpeedRB();

    Mecanum_SolveForward(actual_lf, actual_rf, actual_lb, actual_rb,
                         MECANUM_K_CM, &chassis_vx, &chassis_vy, &chassis_wz);

    data->timestamp_ms = g_sys_ms;
    data->test_id = s_launch_test_id;
    data->test_pwm = s_launch_pwm;
    data->pwm_lf = (int16_t)info_lf.current_pwm;
    data->pwm_rf = (int16_t)info_rf.current_pwm;
    data->pwm_lb = (int16_t)info_lb.current_pwm;
    data->pwm_rb = (int16_t)info_rb.current_pwm;
    data->actual_speed_lf = actual_lf;
    data->actual_speed_rf = actual_rf;
    data->actual_speed_lb = actual_lb;
    data->actual_speed_rb = actual_rb;
    data->filtered_speed_lf = info_lf.current_speed;
    data->filtered_speed_rf = info_rf.current_speed;
    data->filtered_speed_lb = info_lb.current_speed;
    data->filtered_speed_rb = info_rb.current_speed;
    data->chassis_vx = chassis_vx;
    data->chassis_vy = chassis_vy;
    data->chassis_wz = chassis_wz;
    data->forward_dist_cm = s_launch_forward_dist_cm;
    data->yaw_deg = App_IMU660RA_GetYawDeg();
    data->gyro_z_deg_s = App_IMU660RA_GetWzDegS();
}

// ==================== 侧向测试状态机 ====================
typedef enum {
    LAT_STATE_IDLE = 0,
    LAT_STATE_MOVING,
    LAT_STATE_WAITING
} LatTest_State_t;

static LatTest_State_t s_lat_state = LAT_STATE_IDLE;
static LatTest_Dir_t   s_lat_dir = LAT_DIR_LEFT;
static int             s_lat_counter = 0;       // 剩余次数
static int             s_lat_total_iters = 0;   // 总次数
static uint32_t        s_lat_wait_stamp = 0;
static float           s_lat_target_x = 0.0f;
static float           s_lat_target_y = 0.0f;
static float           s_lat_start_x = 0.0f;
static float           s_lat_start_y = 0.0f;

void App_Test_Lateral_Start(LatTest_Dir_t dir, int iterations)
{
    if (App_Test_LatSpdFit_IsRunning())
    {
        App_Test_LatSpdFit_Stop();
    }

    // 抢占控制权并停下当前动作
    g_nav_mode_enabled = 0;
    Nav_ForceReset();
    Move_Stop();

    s_lat_dir = dir;
    s_lat_total_iters = (iterations > 0) ? iterations : 15; // 传入0则默认15次
    s_lat_counter = s_lat_total_iters;
    
    // 记录初始坐标
    s_lat_start_x = g_odom.x_cm;
    s_lat_start_y = g_odom.y_cm;
    
    // 目标坐标初始化为当前点
    s_lat_target_x = s_lat_start_x;
    s_lat_target_y = s_lat_start_y;

    // 先进入等待状态，但把时间戳往回拨2秒，以便立即触发第一次移动
    s_lat_state = LAT_STATE_WAITING; 
    s_lat_wait_stamp = g_sys_ms - 2000; 

    char buf[128];
    // 日志明确标注坐标系映射，防止以后再晕
    sprintf(buf, "\r\n[LAT_TEST] START | Dir: %s | Iter: %d | StartPos: (%.1f, %.1f)\r\n", 
            dir == LAT_DIR_LEFT ? "LEFT(-X)" : "RIGHT(+X)", 
            s_lat_total_iters, s_lat_start_x, s_lat_start_y);
    WirelessUart_WriteString(buf);
}

void App_Test_Lateral_Update(void)
{
    if (s_lat_state == LAT_STATE_IDLE) return;

    if (s_lat_state == LAT_STATE_MOVING)
    {
        // 判定是否到达目标点
        float dx = s_lat_target_x - g_odom.x_cm;
        float dy = s_lat_target_y - g_odom.y_cm;
        float dist = sqrtf(dx*dx + dy*dy);

        // 到达判定：容忍度 + 0.5cm 裕量防死锁
        if (dist <= g_pos_param.dist_tolerance + 0.5f)
        {
            Move_Stop(); // 到达后刹车

            // 计算总累计行程
            float walk_x = g_odom.x_cm - s_lat_start_x;
            float walk_y = g_odom.y_cm - s_lat_start_y;
            float current_yaw = App_IMU660RA_GetYawDeg();

            char buf[128];
            int current_idx = s_lat_total_iters - s_lat_counter + 1;
            
            // 打印核心调试信息：执行次数、当前里程坐标、累计位移、IMU角度
            sprintf(buf, "[LAT_TEST] ARRIVED %d/%d | Odom=(%.1f, %.1f) | Walk=(%.1f, %.1f) | Yaw=%.2f\r\n", 
                    current_idx, s_lat_total_iters,
                    g_odom.x_cm, g_odom.y_cm,
                    walk_x, walk_y,
                    current_yaw);
            WirelessUart_WriteString(buf);

            s_lat_counter--;
            if (s_lat_counter <= 0)
            {
                WirelessUart_WriteString("\r\n[LAT_TEST] DONE.\r\n");
                s_lat_state = LAT_STATE_IDLE;
            }
            else
            {
                // 重置等待时间戳
                s_lat_wait_stamp = g_sys_ms;
                s_lat_state = LAT_STATE_WAITING;
            }
        }
    }
    else if (s_lat_state == LAT_STATE_WAITING)
    {
        // 间隔 2 秒
        if (g_sys_ms - s_lat_wait_stamp >= 2000)
        {
            // 【核心修正】：车头朝+Y，侧移只动地图的 X 轴！Y轴目标死死锁住防止斜移！
            if (s_lat_dir == LAT_DIR_LEFT) {
                s_lat_target_x -= 20.0f; // 向左 = 地图 -X
            } else {
                s_lat_target_x += 20.0f; // 向右 = 地图 +X
            }

            char buf[64];
            sprintf(buf, "[LAT_TEST] GOING to (%.1f, %.1f)...\r\n", s_lat_target_x, s_lat_target_y);
            WirelessUart_WriteString(buf);

            Move_To(s_lat_target_x, s_lat_target_y);
            s_lat_state = LAT_STATE_MOVING;
        }
    }
}

static void App_Test_Lateral_ForceStop(void)
{
    if (s_lat_state == LAT_STATE_IDLE)
    {
        return;
    }

    Move_Stop();
    s_lat_state = LAT_STATE_IDLE;
    s_lat_counter = 0;
}

void App_Test_StopAllMotorOverrides(void)
{
    if (App_Test_FF_IsRunning())
    {
        App_Test_FF_Stop();
    }
    if (App_Test_LoadFF_IsRunning())
    {
        App_Test_LoadFF_Stop();
    }
    if (App_Test_LatLoadFF_IsRunning())
    {
        App_Test_LatLoadFF_Stop();
    }
    if (App_Test_SpinFF_IsRunning())
    {
        App_Test_SpinFF_Stop();
    }
    if (App_Test_LatSpdFit_IsRunning())
    {
        App_Test_LatSpdFit_Stop();
    }
    if (App_Test_DZLoad_IsRunning())
    {
        // The normal DZLOAD STOP enters a timed recovery state. A manual
        // motion takeover must cancel that state immediately.
        App_Test_DZLoad_Finish(NULL);
    }
    if (App_Test_IsRunning())
    {
        App_Test_Stop();
    }

    App_Test_Spd1_Stop();
    App_Test_Spd1_Clear_OPWM();
    App_Test_Inertia_Stop();
    App_Test_Lateral_ForceStop();

    if (s_launch_state != LAUNCH_TEST_IDLE)
    {
        LaunchTest_Finish("[LCH] STOP\r\n");
    }
}
