#include "Return_Home.h"
#include "App_Control.h"
#include "App_IMU660RA.h"
#include "App_Odometry.h"
#include "Driver_Uart.h"
#include "Map_Perception.h"
#include "Vision_Calib.h"
#include "Fine_Adjust.h" // 记得在文件头部包含头文件
#include <math.h>
#include <stdio.h>

// ==================== 迭代日志：关间恢复流程 2026-06-06 ====================
// 需求：一关完成后，不再直接回发车区并开启下一关。
// 旧流程：face0 -> go0205 -> 在 Return_Home.c 内部做 HOME0205 视觉重定位 -> 回发车区 -> 出0205 -> AUTO。
//
// ==================== 迭代日志：视觉校准模块独立化接入 2026-06-07 ====================
// 问题：0205 视觉校准原来写死在 Return_Home.c 里，变量还使用 near/附近点，容易误解成
// “里程计只要够近就能启动校准”。实际调试定义是：
//   1. 里程计/位置闭环先导航到校准点，并认为“我已经到了”；
//   2. 视觉读取高精度坐标，指出里程计到达后的真实偏差；
//   3. 底盘按视觉误差做一次修正；
//   4. 旧流程曾在最后提交里程计；当前已移除该写入。
//
// 本次修改：
//   - Return_Home.c 不再保存 HOME0205 采样、平均、误差修正细节；
//   - 返航默认校准点交给 Vision_Calib 模块管理，当前默认 (2.46, 5.43)，仍兼容 H0205 调参；
//   - 关间恢复只负责：face0 -> 启动返航视觉校准模块 -> 等待模块完成 -> 回发车区 -> 出0205 -> AUTO；
//   - 日志统一用 [VCAL] 表示校准模块，用 [INTER]/[HOME] 表示返航大流程。
// ==========================================================================

#define RH_FORCE_ZONE1_DIRECT_MOV        1U

#define RH_GRID_0205_R                   2
#define RH_GRID_0205_C                   5
#define RH_0205_X_CM                     GRID_ROW_TO_X_CM(RH_GRID_0205_R)
#define RH_0205_Y_CM                     GRID_COL_TO_Y_CM(RH_GRID_0205_C)

#define RH_HOME1_X_CM                    GRID_ROW_TO_X_CM(0)
#define RH_HOME1_Y_CM                    ((GRID_COL_TO_Y_CM(5) + GRID_COL_TO_Y_CM(6)) / 2.0f)

#define RH_MOVE_TOLERANCE_CM             5.0f
#define RH_MOVE_STABLE_COUNT             2U
#define RH_HOME_WAIT_MS                  1000U

#define RH_FACE_ZERO_TARGET_DEG          0.0f
#define RH_FACE_ZERO_TOL_DEG             2.0f
#define RH_FACE_ZERO_STABLE_COUNT        3U
#define RH_FACE_ZERO_MAX_MS              4000U

#define RH_RETURN_CALIB_DEFAULT_X_GRID   2.46f
#define RH_RETURN_CALIB_DEFAULT_Y_GRID   5.43f

// 移动心跳最多 1s 一条，避免无线串口被 HOME 长日志刷爆。
#define RH_MOTION_PRINT_PERIOD_MS        1000U
#define RH_DIRECT_MOVE_MAX_MS            9000U

static uint8_t s_fa_retry_count = 0;
#define RH_FA_MAX_RETRIES        1       // 最多允许重试 1 次 (总共走 2 次)
#define RH_FA_VISION_SETTLE_MS   800U    // 停车后等待 800ms 让视觉坐标稳定下来

typedef enum {
    RH_PHASE_IDLE = 0,
    RH_PHASE_DIRECT_HOME,
    RH_PHASE_INTER_FACE_0,

    // --- 新增：转完 0 度后，强行刹车静置阶段 ---
    RH_PHASE_INTER_FACE_0_SETTLE,

    // --- 新增：用里程计粗略跑回0205 ---
    RH_PHASE_INTER_GOTO_0205,
    // --- 新增：Fine_Adjust 微调替换旧的 Vision_Calib ---
    RH_PHASE_INTER_FA_SETTLE,       // 阶段 1：停车后静置，收集稳定视觉帧
    RH_PHASE_INTER_FA_EXEC,         // 阶段 2：调用 Fine_Adjust 移动
    RH_PHASE_INTER_FA_CHECK_WAIT,   // 阶段 3：移动完成后静置，等待视觉刷新
    RH_PHASE_INTER_FA_CHECK,        // 阶段 4：判断是否真正居中，决定重试或校准

    RH_PHASE_INTER_VISION_CALIB,
    RH_PHASE_INTER_RETURN_HOME,
    RH_PHASE_INTER_HOME_WAIT,
    RH_PHASE_INTER_EXIT_0205
} ReturnHome_Phase_t;

static ReturnHome_State_t s_rh_state = RH_IDLE;
static ReturnHome_Phase_t s_rh_phase = RH_PHASE_IDLE;

static int8_t s_rh_tgt_row = -1;
static int8_t s_rh_tgt_col = -1;
static float s_rh_tgt_x_cm = 0.0f;
static float s_rh_tgt_y_cm = 0.0f;

static uint8_t s_motion_ok_count = 0;
static uint32_t s_last_motion_print_ms = 0;
static uint32_t s_phase_ts_ms = 0;
static uint32_t s_stuck_start_ms = 0;

static float s_face_target_yaw_deg = 0.0f;
static uint8_t s_face_ok_count = 0;

static uint8_t s_auto_restart_request = 0;


extern volatile uint32_t g_sys_ms;
extern uint8_t g_nav_mode_enabled;

static void rh_update_fa_settle(void);
static void rh_update_fa_exec(void);
static void rh_update_fa_check_wait(void);
static void rh_update_fa_check(void);
static void rh_start_face_0_settle(const char *reason);
static void rh_update_face_0_settle(void);

static float rh_absf(float x)
{
    return (x >= 0.0f) ? x : -x;
}

static float rh_wrap_deg_180(float deg)
{
    while (deg > 180.0f) deg -= 360.0f;
    while (deg < -180.0f) deg += 360.0f;
    return deg;
}

static int8_t rh_clamp_cell(int v, int max_v)
{
    if (v < 0) return 0;
    if (v >= max_v) return (int8_t)(max_v - 1);
    return (int8_t)v;
}

static float rh_odom_grid_x(void)
{
    return g_odom.x_cm / GRID_SIZE_CM;
}

static float rh_odom_grid_y(void)
{
    return g_odom.y_cm / GRID_SIZE_CM;
}

static int8_t rh_odom_cell_row(void)
{
    return rh_clamp_cell((int)floorf(rh_odom_grid_x()), GRID_ROWS);
}

static int8_t rh_odom_cell_col(void)
{
    return rh_clamp_cell((int)floorf(rh_odom_grid_y()), GRID_COLS);
}

static const char *rh_phase_name(ReturnHome_Phase_t phase)
{
    switch (phase) {
    case RH_PHASE_DIRECT_HOME:          return "DIRECT_HOME";
    case RH_PHASE_INTER_FACE_0:         return "INTER_FACE_0";
    case RH_PHASE_INTER_VISION_CALIB:   return "INTER_VISION_CALIB";
    case RH_PHASE_INTER_RETURN_HOME:    return "INTER_RETURN_HOME";
    case RH_PHASE_INTER_HOME_WAIT:      return "INTER_HOME_WAIT";
    case RH_PHASE_INTER_EXIT_0205:      return "INTER_EXIT_0205";
    default:                            return "IDLE";
    }
}

static void rh_clear_map_flag(void)
{
    __disable_irq();
    g_map_state.is_valid = 0;
    g_map_state.need_print = 0;
    __enable_irq();
}

void Return_Home_Set0205CalibGrid(float x_grid, float y_grid)
{
    Vision_Calib_SetReturnHomeTarget(x_grid, y_grid);
}

void Return_Home_Get0205CalibGrid(float *x_grid, float *y_grid)
{
    Vision_Calib_GetReturnHomeTarget(x_grid, y_grid);
}

static void rh_start_move_target(ReturnHome_Phase_t phase,
                                 int8_t row,
                                 int8_t col,
                                 float target_x_cm,
                                 float target_y_cm,
                                 const char *tag)
{
    s_rh_phase = phase;
    s_rh_state = RH_FOLLOWING;
    s_rh_tgt_row = row;
    s_rh_tgt_col = col;
    s_rh_tgt_x_cm = target_x_cm;
    s_rh_tgt_y_cm = target_y_cm;
    s_motion_ok_count = 0;
    s_last_motion_print_ms = 0;
    s_stuck_start_ms = 0;
    s_phase_ts_ms = g_sys_ms;

    Move_To(target_x_cm, target_y_cm);

    char buf[240];
    sprintf(buf,
            "[HOME] %s phase=%s | 里程计:cell=(%02d,%02d) grid=(%.2f,%.2f) cm=(%.1f,%.1f) -> target=(%02d,%02d)/(%.1f,%.1f)\r\n",
            tag,
            rh_phase_name(phase),
            rh_odom_cell_row(), rh_odom_cell_col(),
            rh_odom_grid_x(), rh_odom_grid_y(),
            g_odom.x_cm, g_odom.y_cm,
            row, col, target_x_cm, target_y_cm);
    WirelessUart_WriteString(buf);
}

static void rh_start_return_home_after_vcal(const char *reason)
{
    char buf[260];
    float cx = 0.0f;
    float cy = 0.0f;

    Move_Stop();
    Chassis_ClearTarget();
    g_nav_mode_enabled = 0;
    rh_clear_map_flag();
    Vision_Calib_GetReturnHomeTarget(&cx, &cy);

    sprintf(buf,
            "[INTER] VCAL_DONE reason=%s return_calib=(%.2f,%.2f) | odom_grid=(%.2f,%.2f) cm=(%.1f,%.1f) -> return HOME1.\r\n",
            (reason != NULL) ? reason : "unknown",
            cx, cy,
            rh_odom_grid_x(), rh_odom_grid_y(),
            g_odom.x_cm, g_odom.y_cm);
    WirelessUart_WriteString(buf);

    rh_start_move_target(RH_PHASE_INTER_RETURN_HOME,
                         0,
                         5,
                         RH_HOME1_X_CM,
                         RH_HOME1_Y_CM,
                         "INTER_RETURN_HOME_START");
}

// 替换原来的 rh_start_fa_settle_after_face_zero
static void rh_start_goto_0205_after_face_zero(const char *reason)
{
    char buf[220];

    sprintf(buf, "[INTER] FACE0_DONE reason=%s yaw=%.1f -> 准备用里程计先跑回 0205 附近.\r\n", 
            reason, App_IMU660RA_GetYawDeg());
    WirelessUart_WriteString(buf);

    // 直接复用你写好的底层函数，跑向 0205
    rh_start_move_target(RH_PHASE_INTER_GOTO_0205,
                         RH_GRID_0205_R,
                         RH_GRID_0205_C,
                         RH_0205_X_CM,
                         RH_0205_Y_CM,
                         "INTER_GOTO_0205_START");
}
static void rh_start_face_zero(void)
{
    float current_yaw = App_IMU660RA_GetYawDeg();
    float diff_to_zero = rh_wrap_deg_180(RH_FACE_ZERO_TARGET_DEG - current_yaw);

    s_rh_phase = RH_PHASE_INTER_FACE_0;
    s_rh_state = RH_PLANNING;
    s_phase_ts_ms = g_sys_ms;
    s_face_ok_count = 0;
    s_face_target_yaw_deg = current_yaw + diff_to_zero;

    Move_Stop();
    Chassis_ClearTarget();
    g_nav_mode_enabled = 0;
    Chassis_SetYawTarget(s_face_target_yaw_deg);

    char buf[200];
    sprintf(buf,
            "[INTER] FACE0_START yaw=%.1f target=%.1f diff=%.1f tol=%.1f stable=%u max=%ums.\r\n",
            current_yaw,
            s_face_target_yaw_deg,
            diff_to_zero,
            RH_FACE_ZERO_TOL_DEG,
            (unsigned int)RH_FACE_ZERO_STABLE_COUNT,
            (unsigned int)RH_FACE_ZERO_MAX_MS);
    WirelessUart_WriteString(buf);
}

static void rh_update_face_zero(void)
{
    char buf[180];
    float current_yaw = App_IMU660RA_GetYawDeg();
    float err = rh_wrap_deg_180(s_face_target_yaw_deg - current_yaw);
    uint32_t elapsed = g_sys_ms - s_phase_ts_ms;

    g_nav_mode_enabled = 0;

    if (rh_absf(err) <= RH_FACE_ZERO_TOL_DEG) {
        if (s_face_ok_count < 250) s_face_ok_count++;
    } else {
        s_face_ok_count = 0;
    }

    if (s_face_ok_count >= RH_FACE_ZERO_STABLE_COUNT) {
        sprintf(buf,
                "[INTER] FACE0_LOCK yaw=%.1f err=%.1f stable=%u/%u.\r\n",
                current_yaw, err, s_face_ok_count, (unsigned int)RH_FACE_ZERO_STABLE_COUNT);
        WirelessUart_WriteString(buf);
        
        // 改为调用静置
        rh_start_face_0_settle("aligned");
        return;
    }

    if (elapsed >= RH_FACE_ZERO_MAX_MS) {
        sprintf(buf,
                "[INTER] FACE0_TIMEOUT yaw=%.1f err=%.1f stable=%u/%u, force settle.\r\n",
                current_yaw, err, s_face_ok_count, (unsigned int)RH_FACE_ZERO_STABLE_COUNT);
        WirelessUart_WriteString(buf);
        
        // 改为调用静置
        rh_start_face_0_settle("timeout");
        return;
    }
}

static void rh_update_inter_vcal(void)
{
    Vision_Calib_Update();

    if (Vision_Calib_IsDone()) {
        rh_start_return_home_after_vcal(Vision_Calib_GetFinishReason());
        return;
    }

    if (Vision_Calib_IsFailed()) {
        s_rh_state = RH_FAILED;
        s_rh_phase = RH_PHASE_IDLE;
        WirelessUart_WriteString("[INTER] VCAL_FAILED: return-home stopped to avoid blind recovery.\r\n");
        return;
    }
}

void Return_Home_Init(void)
{
    s_rh_state = RH_IDLE;
    s_rh_phase = RH_PHASE_IDLE;
    s_auto_restart_request = 0;
    s_face_ok_count = 0;
    s_last_motion_print_ms = 0;
    Vision_Calib_SetReturnHomeTarget(RH_RETURN_CALIB_DEFAULT_X_GRID, RH_RETURN_CALIB_DEFAULT_Y_GRID);
}

void Return_Home_Stop(void)
{
    if (s_rh_state != RH_IDLE) {
        Move_Stop();
        Chassis_ClearTarget();
        g_nav_mode_enabled = 0;
        if (s_rh_phase == RH_PHASE_INTER_VISION_CALIB) {
            Vision_Calib_Stop();
        }
        s_rh_state = RH_IDLE;
        s_rh_phase = RH_PHASE_IDLE;
        s_auto_restart_request = 0;
        s_face_ok_count = 0;
        WirelessUart_WriteString("[HOME] Return Home / InterRound Stopped.\r\n");
    }
}

ReturnHome_State_t Return_Home_GetState(void)
{
    return s_rh_state;
}

uint8_t Return_Home_ConsumeAutoRestartRequest(void)
{
    if (!s_auto_restart_request) return 0;
    s_auto_restart_request = 0;
    s_rh_state = RH_IDLE;
    s_rh_phase = RH_PHASE_IDLE;
    return 1;
}

static void rh_start_direct_home(ReturnHome_Zone_t zone)
{
#if RH_FORCE_ZONE1_DIRECT_MOV
    (void)zone;
    rh_start_move_target(RH_PHASE_DIRECT_HOME,
                         0,
                         (int8_t)roundf((RH_HOME1_Y_CM - GRID_OFFSET_CM) / GRID_SIZE_CM),
                         RH_HOME1_X_CM,
                         RH_HOME1_Y_CM,
                         "FORCE_ZONE1_DIRECT_MOV");
#else
    (void)zone;
    s_rh_state = RH_FAILED;
    WirelessUart_WriteString("[HOME] ERR: non-direct return mode disabled in current build.\r\n");
#endif
}

static void rh_start_inter_round(void)
{
    g_nav_mode_enabled = 0;
    rh_clear_map_flag();
    s_auto_restart_request = 0;

    WirelessUart_WriteString("[INTER] START: push done -> face0 -> VCAL(return target) -> home wait1s -> exit0205 -> AUTO.\r\n");
    rh_start_face_zero();
}

void Return_Home_Start(ReturnHome_Zone_t zone)
{
    if (zone == RH_ZONE_AUTO) {
        rh_start_inter_round();
    } else {
        rh_start_direct_home(zone);
    }
}

void Return_Home_StartFixedOrder(void)
{
    /* Fixed order owns every post-arrival action. */
    rh_start_direct_home(RH_ZONE_1);
}

static void rh_on_motion_arrived(const char *arrive_reason)
{
    char buf[240];

    Move_Stop();
    Chassis_ClearTarget();
    g_nav_mode_enabled = 0;

    sprintf(buf,
            "[HOME] ARRIVED phase=%s reason=%s | 里程计:cell=(%02d,%02d) grid=(%.2f,%.2f) cm=(%.1f,%.1f)\r\n",
            rh_phase_name(s_rh_phase), arrive_reason,
            rh_odom_cell_row(), rh_odom_cell_col(),
            rh_odom_grid_x(), rh_odom_grid_y(),
            g_odom.x_cm, g_odom.y_cm);
    WirelessUart_WriteString(buf);

    // ====== 新增：到达 0205 后，启动微调静置 ======
    if (s_rh_phase == RH_PHASE_INTER_GOTO_0205) {
        s_rh_phase = RH_PHASE_INTER_FA_SETTLE;
        s_rh_state = RH_PLANNING; 
        s_phase_ts_ms = g_sys_ms;
        s_fa_retry_count = 0;
        WirelessUart_WriteString("[INTER] GOTO_0205_DONE: 粗略回到 0205 附近，停车静置等待视觉稳定...\r\n");
        return;
    }
    // ===============================================

    if (s_rh_phase == RH_PHASE_DIRECT_HOME) {
        s_rh_state = RH_ARRIVED;
        s_rh_phase = RH_PHASE_IDLE;
        WirelessUart_WriteString("[HOME] Arrived Exactly. Chassis stopped; caller owns handoff.\r\n");
        return;
    }

    if (s_rh_phase == RH_PHASE_INTER_RETURN_HOME) {
        s_rh_phase = RH_PHASE_INTER_HOME_WAIT;
        s_rh_state = RH_PLANNING;
        s_phase_ts_ms = g_sys_ms;
        WirelessUart_WriteString("[INTER] HOME_REACHED: no home visual align, stop 1000ms then exit to 0205.\r\n");
        return;
    }

    if (s_rh_phase == RH_PHASE_INTER_EXIT_0205) {
        rh_clear_map_flag();
        s_auto_restart_request = 1;
        s_rh_state = RH_ARRIVED;
        s_rh_phase = RH_PHASE_IDLE;
        sprintf(buf,
                "[INTER] EXIT_0205_DONE: odometry unchanged=(%.1f,%.1f), request AUTO restart.\r\n",
                g_odom.x_cm,
                g_odom.y_cm);
        WirelessUart_WriteString(buf);
        return;
    }

    s_rh_state = RH_ARRIVED;
    s_rh_phase = RH_PHASE_IDLE;
}

static uint32_t rh_current_motion_max_ms(void)
{
    return RH_DIRECT_MOVE_MAX_MS;
}

static void rh_update_motion(void)
{
    char buf[240];
    float dx = s_rh_tgt_x_cm - g_odom.x_cm;
    float dy = s_rh_tgt_y_cm - g_odom.y_cm;
    float dist = sqrtf(dx * dx + dy * dy);
    float cur_speed = sqrtf(g_odom.vx_global * g_odom.vx_global + g_odom.vy_global * g_odom.vy_global);
    uint32_t elapsed = g_sys_ms - s_phase_ts_ms;

    if (dist <= RH_MOVE_TOLERANCE_CM) {
        if (s_motion_ok_count < 250) s_motion_ok_count++;
    } else {
        s_motion_ok_count = 0;
    }

    if (s_last_motion_print_ms == 0 || (g_sys_ms - s_last_motion_print_ms) >= RH_MOTION_PRINT_PERIOD_MS) {
        s_last_motion_print_ms = g_sys_ms;
        sprintf(buf,
                "[HOME] MOVING phase=%s dist=%.1f ok=%u/%u t=%ums | 里程计:cell=(%02d,%02d) grid=(%.2f,%.2f) cm=(%.1f,%.1f)\r\n",
                rh_phase_name(s_rh_phase),
                dist,
                s_motion_ok_count,
                (unsigned int)RH_MOVE_STABLE_COUNT,
                (unsigned int)elapsed,
                rh_odom_cell_row(), rh_odom_cell_col(),
                rh_odom_grid_x(), rh_odom_grid_y(),
                g_odom.x_cm, g_odom.y_cm);
        // WirelessUart_WriteString(buf);  // 比赛模式：不周期打印返航移动详情。
    }

    if (s_motion_ok_count >= RH_MOVE_STABLE_COUNT) {
        rh_on_motion_arrived("exact");
        return;
    }

    if (dist <= RH_MOVE_TOLERANCE_CM + 3.0f && cur_speed < 1.0f) {
        if (s_stuck_start_ms == 0) {
            s_stuck_start_ms = g_sys_ms;
        } else if ((g_sys_ms - s_stuck_start_ms) > 400U) {
            rh_on_motion_arrived("settle_fallback");
            return;
        }
    } else {
        s_stuck_start_ms = 0;
    }

    if (elapsed >= rh_current_motion_max_ms()) {
        rh_on_motion_arrived("timeout_fallback");
        return;
    }
}

void Return_Home_Update(void)
{
    if (s_rh_state == RH_IDLE || s_rh_state == RH_ARRIVED || s_rh_state == RH_FAILED) return;

    if (s_rh_phase == RH_PHASE_INTER_FACE_0) {
        rh_update_face_zero();
        return;
    }

    // --- 新增：旋转完成后的静置轮询 ---
    if (s_rh_phase == RH_PHASE_INTER_FACE_0_SETTLE) {
        rh_update_face_0_settle();
        return;
    }
    // ----------------------------------

   // ========== 新增：微调四大金刚 ==========
    if (s_rh_phase == RH_PHASE_INTER_FA_SETTLE) {
        rh_update_fa_settle();
        return;
    }
    if (s_rh_phase == RH_PHASE_INTER_FA_EXEC) {
        rh_update_fa_exec();
        return;
    }
    if (s_rh_phase == RH_PHASE_INTER_FA_CHECK_WAIT) {
        rh_update_fa_check_wait();
        return;
    }
    if (s_rh_phase == RH_PHASE_INTER_FA_CHECK) {
        rh_update_fa_check();
        return;
    }
    // =======================================

    if (s_rh_phase == RH_PHASE_INTER_HOME_WAIT) {
        Chassis_ClearTarget();
        g_nav_mode_enabled = 0;
        if ((g_sys_ms - s_phase_ts_ms) >= RH_HOME_WAIT_MS) {
            WirelessUart_WriteString("[INTER] HOME_WAIT_DONE: direct exit to calibrated 0205.\r\n");
            rh_start_move_target(RH_PHASE_INTER_EXIT_0205,
                                 RH_GRID_0205_R,
                                 RH_GRID_0205_C,
                                 RH_0205_X_CM,
                                 RH_0205_Y_CM,
                                 "INTER_EXIT_0205_START");
        }
        return;
    }

    if (s_rh_state == RH_FOLLOWING) {
        rh_update_motion();
    }
}



// 1. 等待视觉稳定并触发微调
static void rh_update_fa_settle(void)
{
    // 等待 800ms，确保摄像头抓到静止的高精度帧
    if ((g_sys_ms - s_phase_ts_ms) >= RH_FA_VISION_SETTLE_MS) {
        WirelessUart_WriteString("[INTER] 视觉已稳定，启动 Fine_Adjust 去 0205...\r\n");
        
        // 调用你现成的接口，强制目标为 (2, 5)
        if (FineAdjust_StartVisionMoveToCell(RH_GRID_0205_R, RH_GRID_0205_C)) {
            s_rh_phase = RH_PHASE_INTER_FA_EXEC;
        } else {
            WirelessUart_WriteString("[INTER] 微调启动失败，里程计保持不变并继续回发车区。\r\n");
            rh_start_move_target(RH_PHASE_INTER_RETURN_HOME, 0, 5, RH_HOME1_X_CM, RH_HOME1_Y_CM, "INTER_RETURN_HOME_START");
        }
    }
}

// 2. 监控微调执行过程
static void rh_update_fa_exec(void)
{
    /*
     * FineAdjust_Update 已经由 main 统一调用。
     * 此处只读取状态，不重复驱动底层状态机。
     */
    
    FineAdjust_CtrlState_t fa_state = FineAdjust_GetCtrlState();
    
    if (fa_state == FA_CTRL_DONE) {
        WirelessUart_WriteString("[INTER] 微调位置环已停止，等待视觉再次确认...\r\n");
        s_rh_phase = RH_PHASE_INTER_FA_CHECK_WAIT;
        s_phase_ts_ms = g_sys_ms;
    } 
    else if (fa_state == FA_CTRL_FAILED) {
        WirelessUart_WriteString("[INTER] 微调执行失败或超时，里程计保持不变并继续回发车区。\r\n");
        rh_start_move_target(RH_PHASE_INTER_RETURN_HOME, 0, 5, RH_HOME1_X_CM, RH_HOME1_Y_CM, "INTER_RETURN_HOME_START");
    }
}

// 3. 微调到达后，静置等待视觉数据刷新
static void rh_update_fa_check_wait(void)
{
    if ((g_sys_ms - s_phase_ts_ms) >= RH_FA_VISION_SETTLE_MS) {
        s_rh_phase = RH_PHASE_INTER_FA_CHECK;
    }
}

// 4. 判断是否居中并决定是否重试；本模块不再提交里程计。
static void rh_update_fa_check(void)
{
    // 调用 FineAdjust 的检查接口计算位置误差并返回枚举。
    FineAdjust_Result_t res = FineAdjust_DebugCheck(RH_GRID_0205_R, RH_GRID_0205_C);
    
    if (res == FA_CENTER_OK || res == FA_NEED_CALIB_ONLY || s_fa_retry_count >= RH_FA_MAX_RETRIES) {
        char buf[128];
        sprintf(buf, "[INTER] 0205 微调检查结束，重试次数: %d/%d；里程计保持不变并回发车区。\r\n", s_fa_retry_count, RH_FA_MAX_RETRIES);
        WirelessUart_WriteString(buf);

        // 走后续原流程
        rh_start_move_target(RH_PHASE_INTER_RETURN_HOME, 0, 5, RH_HOME1_X_CM, RH_HOME1_Y_CM, "INTER_RETURN_HOME_START");
    } else {
        // 没到达，且还有重试次数
        s_fa_retry_count++;
        char buf[128];
        sprintf(buf, "[INTER] 未完全居中，启动第 %d 次补充微调...\r\n", s_fa_retry_count);
        WirelessUart_WriteString(buf);
        
        if (FineAdjust_StartVisionMoveToCell(RH_GRID_0205_R, RH_GRID_0205_C)) {
            s_rh_phase = RH_PHASE_INTER_FA_EXEC;
        } else {
            WirelessUart_WriteString("[INTER] 补充微调启动失败，里程计保持不变并继续回发车区。\r\n");
            rh_start_move_target(RH_PHASE_INTER_RETURN_HOME, 0, 5, RH_HOME1_X_CM, RH_HOME1_Y_CM, "INTER_RETURN_HOME_START");
        }
    }
}

// 1. 进入旋转静置阶段
static void rh_start_face_0_settle(const char *reason)
{
    char buf[128];
    
    // 强制清除底盘目标，斩断所有动力输出，让机械惯性自然衰减
    Chassis_ClearTarget(); 
    g_nav_mode_enabled = 0;
    
    s_rh_phase = RH_PHASE_INTER_FACE_0_SETTLE;
    s_rh_state = RH_PLANNING;
    s_phase_ts_ms = g_sys_ms; 
    
    sprintf(buf, "[INTER] FACE0_DONE reason=%s -> 刹车静置，等待机械旋转彻底停稳...\r\n", reason);
    WirelessUart_WriteString(buf);
}

// 2. 维持静置状态，超时后触发 GOTO_0205
static void rh_update_face_0_settle(void)
{
    // 等待 600ms（可根据实车底盘晃动情况适当增减，如 500-800ms）
    if ((g_sys_ms - s_phase_ts_ms) >= 100U) {
        // 静置完成，启动前往 0205
        rh_start_goto_0205_after_face_zero("settle_done");
    }
}
