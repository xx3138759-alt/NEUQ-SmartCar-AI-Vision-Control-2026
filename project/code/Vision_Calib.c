#include "Vision_Calib.h"
#include "App_Control.h"
#include "App_Odometry.h"
#include "Driver_Uart.h"
#include "Map_Perception.h"
#include "Vision_Position.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// ============================================================================
// 视觉校准模块 2026-06-07
// V20: 将 V19 的“15s 单帧分轴锁存闭环”改为更稳的“两轮2秒平均分轴微调”。
//   1) 上电出发区预走到 0205 后，收集2帧视觉坐标，自动学习返航视觉目标；
//   2) 返航校准时，里程计导航目标固定为 0205 中心，即 (2.50, 5.50)；
//   3) 到达后先采样2秒视觉坐标，求平均值；
//   4) 用平均视觉坐标与“上电学到的视觉目标”做差，先X后Y分轴移动，不走斜线；
//   5) 第一轮微调后，再采样2秒，再做第二轮更小的分轴微调；
//   6) 完成后保持里程计不变，再交还 Return_Home 回发车区。
// ============================================================================

#define VCAL_RETURN_ODOM_X_GRID          2.50f
#define VCAL_RETURN_ODOM_Y_GRID          5.50f

#define VCAL_RETURN_DEFAULT_X_GRID       2.51f
#define VCAL_RETURN_DEFAULT_Y_GRID       5.52f
#define VCAL_RETURN_MIN_X_GRID           1.50f
#define VCAL_RETURN_MAX_X_GRID           3.50f
#define VCAL_RETURN_MIN_Y_GRID           4.50f
#define VCAL_RETURN_MAX_Y_GRID           6.50f

#define VCAL_DEBUG_MIN_X_GRID            0.00f
#define VCAL_DEBUG_MAX_X_GRID            ((float)MAP_ROWS)
#define VCAL_DEBUG_MIN_Y_GRID            0.00f
#define VCAL_DEBUG_MAX_Y_GRID            ((float)MAP_COLS)

#define VCAL_MOVE_TOLERANCE_CM           1.0f
#define VCAL_MOVE_STABLE_COUNT           2U
#define VCAL_ODOM_GOTO_MAX_MS            9000U
#define VCAL_AXIS_MOVE_MAX_MS            4500U

#define VCAL_SAMPLE_WINDOW_MS            2000U
#define VCAL_ROUND_COUNT                 2U
#define VCAL_ROUND1_GAIN                 0.60f
#define VCAL_ROUND2_GAIN                 0.40f
#define VCAL_ROUND1_STEP_MAX_CM          4.0f
#define VCAL_ROUND2_STEP_MAX_CM          2.0f
#define VCAL_AXIS_STEP_SKIP_CM           0.30f

#define VCAL_BOOT_LEARN_REQUIRED_FRAMES  2U

#define VCAL_MOTION_PRINT_PERIOD_MS      1000U
#define VCAL_VISUAL_WAIT_PRINT_MS        1000U
#define VCAL_VISUAL_MAX_AGE_MS           800U

extern volatile uint32_t g_sys_ms;
extern uint8_t g_nav_mode_enabled;

typedef enum {
    VCAL_FAIL_STOP_AND_REPORT = 0,
    VCAL_FAIL_CONTINUE_WITHOUT_ODOM_WRITE
} VisionCalib_FailPolicy_t;

typedef struct {
    float odom_target_x_grid, odom_target_y_grid;       // 里程计要导航到的点
    float odom_target_x_cm, odom_target_y_cm;
    float visual_target_x_grid, visual_target_y_grid;   // 视觉希望看到的目标坐标
    float reference_x_grid, reference_y_grid;           // 仅用于调试显示的参考目标
    VisionCalib_Source_t source;
    VisionCalib_FailPolicy_t fail_policy;
} VisionCalib_Target_t;

typedef VisionPosition_Snapshot_t VisionCalib_VisualSnap_t;

static VisionCalib_State_t s_vcal_state = VCAL_STATE_IDLE;
static VisionCalib_Target_t s_vcal_target;

// 返航视觉目标：默认只是兜底。正常情况下，上电预走到 0205 后会自动学习覆盖它。
static float s_return_visual_target_x_grid = VCAL_RETURN_DEFAULT_X_GRID;
static float s_return_visual_target_y_grid = VCAL_RETURN_DEFAULT_Y_GRID;
static uint8_t s_return_visual_target_learned = 0;

// 上电学习返航视觉目标用
static uint8_t s_learn_done = 0;
static uint8_t s_learn_count = 0;
static float s_learn_sum_x_grid = 0.0f;
static float s_learn_sum_y_grid = 0.0f;
static uint32_t s_learn_last_print_ms = 0;
static uint32_t s_learn_last_position_frame_count = 0;

// 当前 VCAL 流程运行上下文
static uint32_t s_state_start_ms = 0;
static uint32_t s_last_motion_print_ms = 0;
static uint32_t s_last_visual_print_ms = 0;
static uint32_t s_stuck_start_ms = 0;
static uint32_t s_sample_start_ms = 0;

static uint8_t s_motion_ok_count = 0;
static uint16_t s_sample_count = 0;
static uint8_t s_round_index = 0;
static uint32_t s_sample_last_position_frame_count = 0;

static float s_sample_sum_x_grid = 0.0f;
static float s_sample_sum_y_grid = 0.0f;
static float s_round_avg_x_grid = 0.0f;
static float s_round_avg_y_grid = 0.0f;
static float s_round_err_x_cm = 0.0f;
static float s_round_err_y_cm = 0.0f;
static float s_round_step_x_cm = 0.0f;
static float s_round_step_y_cm = 0.0f;

static float s_last_visual_x_grid = 0.0f;
static float s_last_visual_y_grid = 0.0f;
static float s_axis_target_x_cm = 0.0f;
static float s_axis_target_y_cm = 0.0f;
static char s_current_axis = '-';

static const char *s_finish_reason = "none";

static uint8_t vcal_is_bad_float(float x) { return (isnan(x) || isinf(x)) ? 1U : 0U; }
static float vcal_absf(float x) { return (x >= 0.0f) ? x : -x; }
static float vcal_clampf(float x, float lo, float hi) { if (x < lo) return lo; if (x > hi) return hi; return x; }
static int8_t vcal_clamp_cell(int v, int max_v) { if (v < 0) return 0; if (v >= max_v) return (int8_t)(max_v - 1); return (int8_t)v; }
static float vcal_odom_grid_x(void) { return g_odom.x_cm / GRID_SIZE_CM; }
static float vcal_odom_grid_y(void) { return g_odom.y_cm / GRID_SIZE_CM; }
static int8_t vcal_odom_cell_row(void) { return vcal_clamp_cell((int)floorf(vcal_odom_grid_x()), MAP_ROWS); }
static int8_t vcal_odom_cell_col(void) { return vcal_clamp_cell((int)floorf(vcal_odom_grid_y()), MAP_COLS); }

static const char *vcal_source_name(VisionCalib_Source_t s)
{
    if (s == VCAL_SOURCE_SERIAL_DEBUG) return "SERIAL_DEBUG";
    if (s == VCAL_SOURCE_RETURN_HOME) return "RETURN_HOME";
    return "NONE";
}

static const char *vcal_state_name(VisionCalib_State_t st)
{
    switch (st) {
    case VCAL_STATE_IDLE: return "IDLE";
    case VCAL_STATE_ODOM_GOTO_TARGET: return "ODOM_GOTO_TARGET";
    case VCAL_STATE_SAMPLE_VISUAL_ROUND: return "SAMPLE_VISUAL_ROUND";
    case VCAL_STATE_AXIS_X_MOVING: return "AXIS_X_MOVING";
    case VCAL_STATE_AXIS_Y_MOVING: return "AXIS_Y_MOVING";
    case VCAL_STATE_DONE: return "DONE";
    case VCAL_STATE_FAILED: return "FAILED";
    default: return "UNKNOWN";
    }
}

static const char *vcal_axis_name(char axis)
{
    if (axis == 'X') return "X";
    if (axis == 'Y') return "Y";
    return "-";
}

static uint8_t vcal_take_visual_snap(VisionCalib_VisualSnap_t *snap)
{
    memset(snap, 0, sizeof(*snap));
    (void)VisionPosition_GetSnapshot(snap);
    return snap->is_valid;
}

static void vcal_stop_chassis(void)
{
    Move_Stop();
    Chassis_ClearTarget();
    g_nav_mode_enabled = 0;
}

static void vcal_reset_motion_watch(void)
{
    s_motion_ok_count = 0;
    s_last_motion_print_ms = 0;
    s_stuck_start_ms = 0;
    s_state_start_ms = g_sys_ms;
}

static void vcal_reset_runtime_context(void)
{
    s_last_visual_print_ms = 0;
    s_sample_start_ms = 0;
    s_sample_count = 0;
    s_round_index = 0;
    s_sample_last_position_frame_count = 0;
    s_sample_sum_x_grid = 0.0f;
    s_sample_sum_y_grid = 0.0f;
    s_round_avg_x_grid = 0.0f;
    s_round_avg_y_grid = 0.0f;
    s_round_err_x_cm = 0.0f;
    s_round_err_y_cm = 0.0f;
    s_round_step_x_cm = 0.0f;
    s_round_step_y_cm = 0.0f;
    s_last_visual_x_grid = 0.0f;
    s_last_visual_y_grid = 0.0f;
    s_axis_target_x_cm = s_vcal_target.odom_target_x_cm;
    s_axis_target_y_cm = s_vcal_target.odom_target_y_cm;
    s_current_axis = '-';
}

static uint8_t vcal_validate_debug_target(float x, float y)
{
    if (vcal_is_bad_float(x) || vcal_is_bad_float(y)) return 0;
    if (x < VCAL_DEBUG_MIN_X_GRID || x >= VCAL_DEBUG_MAX_X_GRID) return 0;
    if (y < VCAL_DEBUG_MIN_Y_GRID || y >= VCAL_DEBUG_MAX_Y_GRID) return 0;
    return 1;
}

static void vcal_load_target(float odom_x, float odom_y,
                             float visual_x, float visual_y,
                             float reference_x, float reference_y,
                             VisionCalib_Source_t src,
                             VisionCalib_FailPolicy_t policy)
{
    s_vcal_target.odom_target_x_grid = odom_x;
    s_vcal_target.odom_target_y_grid = odom_y;
    s_vcal_target.odom_target_x_cm = odom_x * GRID_SIZE_CM;
    s_vcal_target.odom_target_y_cm = odom_y * GRID_SIZE_CM;

    s_vcal_target.visual_target_x_grid = visual_x;
    s_vcal_target.visual_target_y_grid = visual_y;

    s_vcal_target.reference_x_grid = reference_x;
    s_vcal_target.reference_y_grid = reference_y;

    s_vcal_target.source = src;
    s_vcal_target.fail_policy = policy;
}

static void vcal_finish_without_odom_write(const char *reason)
{
    char b[420];
    vcal_stop_chassis();
    s_finish_reason = reason;
    s_vcal_state = VCAL_STATE_DONE;

    sprintf(b,
            "\r\n[VCAL] DONE reason=%s | odometry_unchanged=(%.1f,%.1f) reference=(%.3f,%.3f) | visual_target=(%.3f,%.3f) last_avg=(%.3f,%.3f) err_cm=(%+.2f,%+.2f)\r\n",
            reason,
            g_odom.x_cm, g_odom.y_cm,
            s_vcal_target.reference_x_grid, s_vcal_target.reference_y_grid,
            s_vcal_target.visual_target_x_grid, s_vcal_target.visual_target_y_grid,
            s_round_avg_x_grid, s_round_avg_y_grid,
            s_round_err_x_cm, s_round_err_y_cm);
    WirelessUart_WriteString(b);
}

static void vcal_fail_or_continue(const char *reason)
{
    char b[420];
    if (s_vcal_target.fail_policy == VCAL_FAIL_CONTINUE_WITHOUT_ODOM_WRITE) {
        sprintf(b,
                "\r\n[VCAL] CONTINUE_WITHOUT_ODOM_OVERWRITE reason=%s | 返航流程继续，里程计保持(%.1f,%.1f)。 reference=(%.3f,%.3f) visual_target=(%.3f,%.3f)\r\n",
                reason,
                g_odom.x_cm, g_odom.y_cm,
                s_vcal_target.reference_x_grid, s_vcal_target.reference_y_grid,
                s_vcal_target.visual_target_x_grid, s_vcal_target.visual_target_y_grid);
        WirelessUart_WriteString(b);
        vcal_finish_without_odom_write(reason);
        return;
    }

    vcal_stop_chassis();
    s_finish_reason = reason;
    s_vcal_state = VCAL_STATE_FAILED;
    sprintf(b,
            "\r\n[VCAL] FAILED reason=%s | 调试模式不假提交。 round=%u n=%u last_visual=(%.3f,%.3f) last_avg=(%.3f,%.3f) err_cm=(%+.2f,%+.2f)\r\n",
            reason,
            (unsigned int)s_round_index,
            (unsigned int)s_sample_count,
            s_last_visual_x_grid, s_last_visual_y_grid,
            s_round_avg_x_grid, s_round_avg_y_grid,
            s_round_err_x_cm, s_round_err_y_cm);
    WirelessUart_WriteString(b);
}

static float vcal_limit_step_by_round(float step_cm, uint8_t round)
{
    float max_cm = (round == 1U) ? VCAL_ROUND1_STEP_MAX_CM : VCAL_ROUND2_STEP_MAX_CM;
    if (step_cm > max_cm) return max_cm;
    if (step_cm < -max_cm) return -max_cm;
    if (vcal_absf(step_cm) < VCAL_AXIS_STEP_SKIP_CM) return 0.0f;
    return step_cm;
}

static float vcal_gain_by_round(uint8_t round)
{
    return (round == 1U) ? VCAL_ROUND1_GAIN : VCAL_ROUND2_GAIN;
}

static void vcal_start_odom_goto_target(void)
{
    char b[620];
    vcal_stop_chassis();
    vcal_reset_motion_watch();
    vcal_reset_runtime_context();
    s_finish_reason = "running";
    s_vcal_state = VCAL_STATE_ODOM_GOTO_TARGET;

    Move_To(s_vcal_target.odom_target_x_cm, s_vcal_target.odom_target_y_cm);

    sprintf(b,
            "\r\n========== [VCAL] 阶段1/5：里程计导航到校准物理点 =========="
            "\r\n[VCAL][1] source=%s odom_target=(%.3f,%.3f)/(%.1f,%.1f) visual_target=(%.3f,%.3f) reference=(%.3f,%.3f)"
            "\r\n[VCAL][1] 目的：使用当前里程计运动到校准物理点；之后用2秒视觉平均值做分轴微调，全程不提交里程计。\r\n",
            vcal_source_name(s_vcal_target.source),
            s_vcal_target.odom_target_x_grid, s_vcal_target.odom_target_y_grid,
            s_vcal_target.odom_target_x_cm, s_vcal_target.odom_target_y_cm,
            s_vcal_target.visual_target_x_grid, s_vcal_target.visual_target_y_grid,
            s_vcal_target.reference_x_grid, s_vcal_target.reference_y_grid);
    WirelessUart_WriteString(b);
}

static void vcal_start_sample_round(uint8_t round, const char *reason)
{
    VisionPosition_Snapshot_t position;
    char b[540];
    vcal_stop_chassis();
    (void)VisionPosition_GetSnapshot(&position);

    s_round_index = round;
    s_sample_start_ms = g_sys_ms;
    s_last_visual_print_ms = 0;
    s_sample_count = 0;
    s_sample_sum_x_grid = 0.0f;
    s_sample_sum_y_grid = 0.0f;
    s_sample_last_position_frame_count = position.valid_frame_count;
    s_vcal_state = VCAL_STATE_SAMPLE_VISUAL_ROUND;

    sprintf(b,
            "\r\n========== [VCAL] 阶段2/5：ROUND%u 视觉采样2秒 =========="
            "\r\n[VCAL][S%u] start reason=%s | 目标视觉坐标=(%.3f,%.3f)，本轮先收集2秒视觉坐标求平均，不立即移动。\r\n",
            (unsigned int)round,
            (unsigned int)round,
            reason,
            s_vcal_target.visual_target_x_grid,
            s_vcal_target.visual_target_y_grid);
    WirelessUart_WriteString(b);
}

static void vcal_start_axis_move(char axis)
{
    float step_x = 0.0f;
    float step_y = 0.0f;
    char b[360];

    if (axis == 'X') {
        step_x = s_round_step_x_cm;
        s_vcal_state = VCAL_STATE_AXIS_X_MOVING;
    } else {
        step_y = s_round_step_y_cm;
        s_vcal_state = VCAL_STATE_AXIS_Y_MOVING;
    }

    s_current_axis = axis;
    s_axis_target_x_cm = g_odom.x_cm + step_x;
    s_axis_target_y_cm = g_odom.y_cm + step_y;

    vcal_reset_motion_watch();

    sprintf(b,
            "[VCAL][M%u] %s_MOVE_START | step_cm=(%+.2f,%+.2f) from_odom=(%.1f,%.1f) target_cm=(%.1f,%.1f) | 分轴移动，不斜线走。\r\n",
            (unsigned int)s_round_index,
            vcal_axis_name(axis),
            step_x, step_y,
            g_odom.x_cm, g_odom.y_cm,
            s_axis_target_x_cm, s_axis_target_y_cm);
    WirelessUart_WriteString(b);

    Move_To(s_axis_target_x_cm, s_axis_target_y_cm);
}

static void vcal_finish_round_and_continue(void)
{
    if (s_round_index < VCAL_ROUND_COUNT) {
        vcal_start_sample_round((uint8_t)(s_round_index + 1U), "round_axis_move_done");
        return;
    }

    vcal_finish_without_odom_write("two_round_avg_axis_adjust_done");
}

static void vcal_start_round_axis_moves_or_finish(void)
{
    char b[460];

    sprintf(b,
            "\r\n========== [VCAL] 阶段3/5：ROUND%u 平均值计算完成，准备X/Y分轴微调 =========="
            "\r\n[VCAL][C%u] avg_visual=(%.3f,%.3f) visual_target=(%.3f,%.3f) err_cm=(%+.2f,%+.2f) gain=%.2f"
            "\r\n[VCAL][C%u] step_x=%+.2fcm step_y=%+.2fcm | 本轮固定顺序：先X后Y；小于%.2fcm的轴跳过。\r\n",
            (unsigned int)s_round_index,
            (unsigned int)s_round_index,
            s_round_avg_x_grid, s_round_avg_y_grid,
            s_vcal_target.visual_target_x_grid, s_vcal_target.visual_target_y_grid,
            s_round_err_x_cm, s_round_err_y_cm,
            vcal_gain_by_round(s_round_index),
            (unsigned int)s_round_index,
            s_round_step_x_cm, s_round_step_y_cm,
            VCAL_AXIS_STEP_SKIP_CM);
    WirelessUart_WriteString(b);

    if (vcal_absf(s_round_step_x_cm) >= VCAL_AXIS_STEP_SKIP_CM) {
        vcal_start_axis_move('X');
        return;
    }

    WirelessUart_WriteString("[VCAL] X_SKIP: 本轮X修正量太小，跳过X轴。\r\n");

    if (vcal_absf(s_round_step_y_cm) >= VCAL_AXIS_STEP_SKIP_CM) {
        vcal_start_axis_move('Y');
        return;
    }

    WirelessUart_WriteString("[VCAL] Y_SKIP: 本轮Y修正量太小，本轮无需移动。\r\n");
    vcal_finish_round_and_continue();
}

static void vcal_update_odom_goto_target(void)
{
    char b[320];
    float dx = s_vcal_target.odom_target_x_cm - g_odom.x_cm;
    float dy = s_vcal_target.odom_target_y_cm - g_odom.y_cm;
    float dist = sqrtf(dx * dx + dy * dy);
    float speed = sqrtf(g_odom.vx_global * g_odom.vx_global + g_odom.vy_global * g_odom.vy_global);
    uint32_t t = g_sys_ms - s_state_start_ms;
    g_nav_mode_enabled = 0;

    if (dist <= VCAL_MOVE_TOLERANCE_CM) {
        if (s_motion_ok_count < 250U) s_motion_ok_count++;
    } else {
        s_motion_ok_count = 0;
    }

    if (s_last_motion_print_ms == 0U || (g_sys_ms - s_last_motion_print_ms) >= VCAL_MOTION_PRINT_PERIOD_MS) {
        s_last_motion_print_ms = g_sys_ms;
        sprintf(b,
                "[VCAL][1] moving dist=%.1fcm ok=%u/%u t=%ums | odom_cell=(%02d,%02d) grid=(%.3f,%.3f) cm=(%.1f,%.1f)\r\n",
                dist,
                (unsigned int)s_motion_ok_count,
                (unsigned int)VCAL_MOVE_STABLE_COUNT,
                (unsigned int)t,
                vcal_odom_cell_row(), vcal_odom_cell_col(),
                vcal_odom_grid_x(), vcal_odom_grid_y(),
                g_odom.x_cm, g_odom.y_cm);
        // WirelessUart_WriteString(b);  // 比赛模式：不周期打印校准移动详情。
    }

    if (s_motion_ok_count >= VCAL_MOVE_STABLE_COUNT) {
        vcal_start_sample_round(1U, "odom_arrived_1cm_stable");
        return;
    }

    if (dist <= VCAL_MOVE_TOLERANCE_CM + 3.0f && speed < 1.0f) {
        if (s_stuck_start_ms == 0U) s_stuck_start_ms = g_sys_ms;
        else if ((g_sys_ms - s_stuck_start_ms) > 400U) {
            vcal_start_sample_round(1U, "odom_settle_fallback");
            return;
        }
    } else {
        s_stuck_start_ms = 0;
    }

    if (t >= VCAL_ODOM_GOTO_MAX_MS) {
        vcal_start_sample_round(1U, "odom_timeout_fallback");
    }
}

static void vcal_update_sample_round(void)
{
    VisionCalib_VisualSnap_t snap;
    char b[480];
    uint32_t t = g_sys_ms - s_sample_start_ms;
    uint8_t has_position;
    uint8_t position_fresh;
    g_nav_mode_enabled = 0;

    has_position = vcal_take_visual_snap(&snap);
    position_fresh =
        (has_position &&
         (uint32_t)(g_sys_ms - snap.last_update_ms) < VCAL_VISUAL_MAX_AGE_MS) ? 1U : 0U;
    if (position_fresh && snap.valid_frame_count != s_sample_last_position_frame_count) {
        float visual_x_grid = (float)snap.x_centi_grid / 100.0f;
        float visual_y_grid = (float)snap.y_centi_grid / 100.0f;
        uint16_t visual_row = snap.x_centi_grid / 100U;
        uint16_t visual_col = snap.y_centi_grid / 100U;
        uint32_t age_ms = (uint32_t)(g_sys_ms - snap.last_update_ms);

        s_sample_sum_x_grid += visual_x_grid;
        s_sample_sum_y_grid += visual_y_grid;
        if (s_sample_count < 65000U) s_sample_count++;

        s_last_visual_x_grid = visual_x_grid;
        s_last_visual_y_grid = visual_y_grid;
        s_sample_last_position_frame_count = snap.valid_frame_count;

        sprintf(b,
                "[VCAL][S%u] sample n=%u t=%ums/%ums | centi_grid=(%u,%u) visual_cell=(%02u,%02u) visual_grid=(%.3f,%.3f) frame=%u age=%ums\r\n",
                (unsigned int)s_round_index,
                (unsigned int)s_sample_count,
                (unsigned int)t,
                (unsigned int)VCAL_SAMPLE_WINDOW_MS,
                (unsigned int)snap.x_centi_grid,
                (unsigned int)snap.y_centi_grid,
                (unsigned int)visual_row,
                (unsigned int)visual_col,
                visual_x_grid,
                visual_y_grid,
                (unsigned int)snap.valid_frame_count,
                (unsigned int)age_ms);
        // WirelessUart_WriteString(b);  // 比赛模式：不逐帧打印校准采样。
    } else if (s_last_visual_print_ms == 0U || (g_sys_ms - s_last_visual_print_ms) >= VCAL_VISUAL_WAIT_PRINT_MS) {
        s_last_visual_print_ms = g_sys_ms;
        if (!has_position) {
            sprintf(b,
                    "[VCAL][S%u] wait_visual t=%ums/%ums | no_position_frame\r\n",
                    (unsigned int)s_round_index,
                    (unsigned int)t,
                    (unsigned int)VCAL_SAMPLE_WINDOW_MS);
        } else if (!position_fresh) {
            sprintf(b,
                    "[VCAL][S%u] wait_visual t=%ums/%ums | stale_position frame=%u age=%ums\r\n",
                    (unsigned int)s_round_index,
                    (unsigned int)t,
                    (unsigned int)VCAL_SAMPLE_WINDOW_MS,
                    (unsigned int)snap.valid_frame_count,
                    (unsigned int)(g_sys_ms - snap.last_update_ms));
        } else {
            sprintf(b,
                    "[VCAL][S%u] wait_visual t=%ums/%ums | waiting_new_position current_frame=%u last_consumed=%u age=%ums\r\n",
                    (unsigned int)s_round_index,
                    (unsigned int)t,
                    (unsigned int)VCAL_SAMPLE_WINDOW_MS,
                    (unsigned int)snap.valid_frame_count,
                    (unsigned int)s_sample_last_position_frame_count,
                    (unsigned int)(g_sys_ms - snap.last_update_ms));
        }
        // WirelessUart_WriteString(b);  // 比赛模式：不周期打印等待视觉心跳。
    }

    if (t < VCAL_SAMPLE_WINDOW_MS) {
        return;
    }

    if (s_sample_count == 0U) {
        vcal_fail_or_continue("sample_2s_no_visual_frame");
        return;
    }

    s_round_avg_x_grid = s_sample_sum_x_grid / (float)s_sample_count;
    s_round_avg_y_grid = s_sample_sum_y_grid / (float)s_sample_count;

    s_round_err_x_cm = (s_vcal_target.visual_target_x_grid - s_round_avg_x_grid) * GRID_SIZE_CM;
    s_round_err_y_cm = (s_vcal_target.visual_target_y_grid - s_round_avg_y_grid) * GRID_SIZE_CM;

    s_round_step_x_cm = vcal_limit_step_by_round(s_round_err_x_cm * vcal_gain_by_round(s_round_index), s_round_index);
    s_round_step_y_cm = vcal_limit_step_by_round(s_round_err_y_cm * vcal_gain_by_round(s_round_index), s_round_index);

    vcal_start_round_axis_moves_or_finish();
}

static void vcal_on_axis_move_arrived(const char *reason)
{
    char b[220];
    vcal_stop_chassis();

    sprintf(b,
            "[VCAL][M%u] %s_MOVE_DONE reason=%s | odom_grid=(%.3f,%.3f) cm=(%.1f,%.1f)\r\n",
            (unsigned int)s_round_index,
            vcal_axis_name(s_current_axis),
            reason,
            vcal_odom_grid_x(), vcal_odom_grid_y(),
            g_odom.x_cm, g_odom.y_cm);
    WirelessUart_WriteString(b);

    if (s_current_axis == 'X') {
        if (vcal_absf(s_round_step_y_cm) >= VCAL_AXIS_STEP_SKIP_CM) {
            vcal_start_axis_move('Y');
        } else {
            WirelessUart_WriteString("[VCAL] Y_SKIP: 本轮Y修正量太小，跳过Y轴。\r\n");
            vcal_finish_round_and_continue();
        }
        return;
    }

    vcal_finish_round_and_continue();
}

static void vcal_update_axis_moving(void)
{
    char b[360];
    float dx = s_axis_target_x_cm - g_odom.x_cm;
    float dy = s_axis_target_y_cm - g_odom.y_cm;
    float dist = sqrtf(dx * dx + dy * dy);
    float speed = sqrtf(g_odom.vx_global * g_odom.vx_global + g_odom.vy_global * g_odom.vy_global);
    uint32_t t = g_sys_ms - s_state_start_ms;
    g_nav_mode_enabled = 0;

    if (dist <= VCAL_MOVE_TOLERANCE_CM) {
        if (s_motion_ok_count < 250U) s_motion_ok_count++;
    } else {
        s_motion_ok_count = 0;
    }

    if (s_last_motion_print_ms == 0U || (g_sys_ms - s_last_motion_print_ms) >= VCAL_MOTION_PRINT_PERIOD_MS) {
        s_last_motion_print_ms = g_sys_ms;
        sprintf(b,
                "[VCAL][M%u] %s_MOVING dist=%.1fcm ok=%u/%u t=%ums | odom_grid=(%.3f,%.3f) target_cm=(%.1f,%.1f) remain_cm=(%.1f,%.1f)\r\n",
                (unsigned int)s_round_index,
                vcal_axis_name(s_current_axis),
                dist,
                (unsigned int)s_motion_ok_count,
                (unsigned int)VCAL_MOVE_STABLE_COUNT,
                (unsigned int)t,
                vcal_odom_grid_x(), vcal_odom_grid_y(),
                s_axis_target_x_cm, s_axis_target_y_cm,
                dx, dy);
        // WirelessUart_WriteString(b);  // 比赛模式：不周期打印轴向移动详情。
    }

    if (s_motion_ok_count >= VCAL_MOVE_STABLE_COUNT) {
        vcal_on_axis_move_arrived("arrived_1cm_stable");
        return;
    }

    if (dist <= VCAL_MOVE_TOLERANCE_CM + 3.0f && speed < 1.0f) {
        if (s_stuck_start_ms == 0U) s_stuck_start_ms = g_sys_ms;
        else if ((g_sys_ms - s_stuck_start_ms) > 400U) {
            vcal_on_axis_move_arrived("settle_fallback");
            return;
        }
    } else {
        s_stuck_start_ms = 0;
    }

    if (t >= VCAL_AXIS_MOVE_MAX_MS) {
        vcal_fail_or_continue("axis_move_timeout");
    }
}

void Vision_Calib_Init(void)
{
    s_vcal_state = VCAL_STATE_IDLE;
    s_return_visual_target_x_grid = VCAL_RETURN_DEFAULT_X_GRID;
    s_return_visual_target_y_grid = VCAL_RETURN_DEFAULT_Y_GRID;
    s_return_visual_target_learned = 0;
    s_finish_reason = "init";
    vcal_load_target(VCAL_RETURN_ODOM_X_GRID, VCAL_RETURN_ODOM_Y_GRID,
                     s_return_visual_target_x_grid, s_return_visual_target_y_grid,
                     VCAL_RETURN_ODOM_X_GRID, VCAL_RETURN_ODOM_Y_GRID,
                     VCAL_SOURCE_NONE, VCAL_FAIL_STOP_AND_REPORT);
    vcal_reset_motion_watch();
    vcal_reset_runtime_context();
    Vision_Calib_ResetReturnHomeLearn();
}

void Vision_Calib_Update(void)
{
    switch (s_vcal_state) {
    case VCAL_STATE_ODOM_GOTO_TARGET:
        vcal_update_odom_goto_target();
        break;
    case VCAL_STATE_SAMPLE_VISUAL_ROUND:
        vcal_update_sample_round();
        break;
    case VCAL_STATE_AXIS_X_MOVING:
    case VCAL_STATE_AXIS_Y_MOVING:
        vcal_update_axis_moving();
        break;
    default:
        break;
    }
}

void Vision_Calib_Stop(void)
{
    if (Vision_Calib_IsBusy()) {
        vcal_stop_chassis();
        s_finish_reason = "stopped";
        s_vcal_state = VCAL_STATE_IDLE;
        WirelessUart_WriteString("[VCAL] STOP: stopped by caller.\r\n");
    }
}

uint8_t Vision_Calib_IsBusy(void)
{
    return (s_vcal_state == VCAL_STATE_ODOM_GOTO_TARGET ||
            s_vcal_state == VCAL_STATE_SAMPLE_VISUAL_ROUND ||
            s_vcal_state == VCAL_STATE_AXIS_X_MOVING ||
            s_vcal_state == VCAL_STATE_AXIS_Y_MOVING) ? 1U : 0U;
}

uint8_t Vision_Calib_IsDone(void) { return (s_vcal_state == VCAL_STATE_DONE) ? 1U : 0U; }
uint8_t Vision_Calib_IsFailed(void) { return (s_vcal_state == VCAL_STATE_FAILED) ? 1U : 0U; }
VisionCalib_State_t Vision_Calib_GetState(void) { return s_vcal_state; }
const char *Vision_Calib_GetStateName(void) { return vcal_state_name(s_vcal_state); }
const char *Vision_Calib_GetFinishReason(void) { return s_finish_reason; }

uint8_t Vision_Calib_StartDebug(float x, float y)
{
    if (Vision_Calib_IsBusy()) {
        WirelessUart_WriteString("ERR VCAL BUSY\r\n");
        return 0;
    }
    if (!vcal_validate_debug_target(x, y)) {
        WirelessUart_WriteString("ERR VCAL BAD_DEBUG_TARGET range:x[0,16) y[0,12)\r\n");
        return 0;
    }

    // 调试模式：运动目标、视觉目标和参考目标都使用串口给定的同一个高精度点。
    vcal_load_target(x, y, x, y, x, y, VCAL_SOURCE_SERIAL_DEBUG, VCAL_FAIL_STOP_AND_REPORT);
    vcal_start_odom_goto_target();
    return 1;
}

uint8_t Vision_Calib_StartReturnHome(void)
{
    if (Vision_Calib_IsBusy()) {
        WirelessUart_WriteString("ERR VCAL BUSY\r\n");
        return 0;
    }

    // 返航模式：里程计回到 0205 中心；视觉对齐到“上电时学到的视觉目标”；完成或失败均不提交里程计。
    vcal_load_target(VCAL_RETURN_ODOM_X_GRID, VCAL_RETURN_ODOM_Y_GRID,
                     s_return_visual_target_x_grid, s_return_visual_target_y_grid,
                     VCAL_RETURN_ODOM_X_GRID, VCAL_RETURN_ODOM_Y_GRID,
                     VCAL_SOURCE_RETURN_HOME, VCAL_FAIL_CONTINUE_WITHOUT_ODOM_WRITE);
    vcal_start_odom_goto_target();
    return 1;
}

void Vision_Calib_SetReturnHomeTarget(float x, float y)
{
    if (vcal_is_bad_float(x) || vcal_is_bad_float(y)) return;

    __disable_irq();
    s_return_visual_target_x_grid = vcal_clampf(x, VCAL_RETURN_MIN_X_GRID, VCAL_RETURN_MAX_X_GRID);
    s_return_visual_target_y_grid = vcal_clampf(y, VCAL_RETURN_MIN_Y_GRID, VCAL_RETURN_MAX_Y_GRID);
    s_return_visual_target_learned = 1U;
    __enable_irq();
}

void Vision_Calib_GetReturnHomeTarget(float *x, float *y)
{
    __disable_irq();
    if (x) *x = s_return_visual_target_x_grid;
    if (y) *y = s_return_visual_target_y_grid;
    __enable_irq();
}

void Vision_Calib_ResetReturnHomeLearn(void)
{
    VisionPosition_Snapshot_t position;

    (void)VisionPosition_GetSnapshot(&position);
    __disable_irq();
    s_learn_done = 0;
    s_learn_count = 0;
    s_learn_sum_x_grid = 0.0f;
    s_learn_sum_y_grid = 0.0f;
    s_learn_last_print_ms = 0;
    s_learn_last_position_frame_count = position.valid_frame_count;
    __enable_irq();

    WirelessUart_WriteString("[VCAL_LEARN] RESET: 将在0205中心收集2帧视觉坐标，作为返航视觉目标。\r\n");
}

uint8_t Vision_Calib_UpdateReturnHomeLearn(void)
{
    VisionCalib_VisualSnap_t snap;
    char b[360];
    uint8_t has_position;
    uint8_t position_fresh;

    if (s_learn_done) return 1;

    // 只允许在里程计已经被正式 SET 到 0205 中心附近时学习。
    // 这样可以避免上电预动作前的旧地图/脏地图被误当成返航校准目标。
    if (vcal_absf(vcal_odom_grid_x() - VCAL_RETURN_ODOM_X_GRID) > 0.15f ||
        vcal_absf(vcal_odom_grid_y() - VCAL_RETURN_ODOM_Y_GRID) > 0.15f) {
        return 0;
    }

    has_position = vcal_take_visual_snap(&snap);
    position_fresh =
        (has_position &&
         (uint32_t)(g_sys_ms - snap.last_update_ms) < VCAL_VISUAL_MAX_AGE_MS) ? 1U : 0U;
    if (position_fresh && snap.valid_frame_count != s_learn_last_position_frame_count) {
        float visual_x_grid = (float)snap.x_centi_grid / 100.0f;
        float visual_y_grid = (float)snap.y_centi_grid / 100.0f;
        uint16_t visual_row = snap.x_centi_grid / 100U;
        uint16_t visual_col = snap.y_centi_grid / 100U;
        uint32_t age_ms = (uint32_t)(g_sys_ms - snap.last_update_ms);

        s_learn_sum_x_grid += visual_x_grid;
        s_learn_sum_y_grid += visual_y_grid;
        if (s_learn_count < 250U) s_learn_count++;
        s_learn_last_position_frame_count = snap.valid_frame_count;

        sprintf(b,
                "[VCAL_LEARN] sample %u/%u | centi_grid=(%u,%u) visual_cell=(%02u,%02u) visual_grid=(%.3f,%.3f) frame=%u age=%ums\r\n",
                (unsigned int)s_learn_count,
                (unsigned int)VCAL_BOOT_LEARN_REQUIRED_FRAMES,
                (unsigned int)snap.x_centi_grid,
                (unsigned int)snap.y_centi_grid,
                (unsigned int)visual_row,
                (unsigned int)visual_col,
                visual_x_grid,
                visual_y_grid,
                (unsigned int)snap.valid_frame_count,
                (unsigned int)age_ms);
        WirelessUart_WriteString(b);

        if (s_learn_count >= VCAL_BOOT_LEARN_REQUIRED_FRAMES) {
            float avg_x = s_learn_sum_x_grid / (float)s_learn_count;
            float avg_y = s_learn_sum_y_grid / (float)s_learn_count;

            Vision_Calib_SetReturnHomeTarget(avg_x, avg_y);
            s_learn_done = 1U;

            sprintf(b,
                    "[VCAL_LEARN] DONE: return_visual_target=(%.3f,%.3f)，返航时视觉会对齐这个坐标；完成后里程计仍提交到0205中心(2.500,5.500)。\r\n",
                    avg_x,
                    avg_y);
            WirelessUart_WriteString(b);
            return 1;
        }
    } else {
        uint32_t now = g_sys_ms;
        if (s_learn_last_print_ms == 0U || (now - s_learn_last_print_ms) >= VCAL_VISUAL_WAIT_PRINT_MS) {
            s_learn_last_print_ms = now;
            if (!has_position) {
                // WirelessUart_WriteString("[VCAL_LEARN] wait_visual | no_position_frame\r\n");
            } else if (!position_fresh) {
                sprintf(b,
                        "[VCAL_LEARN] wait_visual | stale_position frame=%u age=%ums\r\n",
                        (unsigned int)snap.valid_frame_count,
                        (unsigned int)(now - snap.last_update_ms));
                // WirelessUart_WriteString(b);
            } else {
                sprintf(b,
                        "[VCAL_LEARN] wait_visual | waiting_new_position current_frame=%u last_consumed=%u age=%ums\r\n",
                        (unsigned int)snap.valid_frame_count,
                        (unsigned int)s_learn_last_position_frame_count,
                        (unsigned int)(now - snap.last_update_ms));
                // WirelessUart_WriteString(b);
            }
        }
    }

    return 0;
}

uint8_t Vision_Calib_IsReturnHomeLearnDone(void)
{
    return s_learn_done ? 1U : 0U;
}

// ============================================================================
// 串口命令解析
// ============================================================================
static char *vcal_ltrim_ascii(char *s) { while (*s == ' ' || *s == '\t') s++; return s; }
static void vcal_rtrim_ascii_inplace(char *s)
{
    size_t n = strlen(s);
    while (n > 0U) {
        char c = s[n - 1U];
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
            s[n - 1U] = '\0';
            n--;
        } else {
            break;
        }
    }
}
static void vcal_upper_ascii_inplace(char *s) { for (; *s; s++) if (*s >= 'a' && *s <= 'z') *s = (char)(*s - ('a' - 'A')); }
static uint8_t vcal_is_digit(char c) { return (c >= '0' && c <= '9') ? 1U : 0U; }

static uint8_t vcal_parse_grid_code_4(const char *tok, float *x, float *y)
{
    int gx, gy;
    if (!tok || strlen(tok) != 4U) return 0;
    if (!vcal_is_digit(tok[0]) || !vcal_is_digit(tok[1]) || !vcal_is_digit(tok[2]) || !vcal_is_digit(tok[3])) return 0;
    gx = (tok[0] - '0') * 10 + (tok[1] - '0');
    gy = (tok[2] - '0') * 10 + (tok[3] - '0');
    if (x) *x = (float)gx + 0.50f;
    if (y) *y = (float)gy + 0.50f;
    return 1;
}

static char *vcal_cut_first_token(char *s, char **tok)
{
    char *p = vcal_ltrim_ascii(s);
    char *t = p;
    while (*p && *p != ' ' && *p != '\t') p++;
    if (*p) {
        *p = '\0';
        p++;
    }
    vcal_rtrim_ascii_inplace(t);
    if (tok) *tok = t;
    return vcal_ltrim_ascii(p);
}

static uint8_t vcal_parse_target_args(char *args, float *x, float *y)
{
    char *first, *rest, *end;
    float tx, ty;
    args = vcal_ltrim_ascii(args);
    vcal_rtrim_ascii_inplace(args);
    if (*args == '\0') return 0;

    rest = vcal_cut_first_token(args, &first);
    if (*rest == '\0' && vcal_parse_grid_code_4(first, x, y)) return 1;

    tx = strtof(first, &end);
    if (end == first || vcal_is_bad_float(tx)) return 0;

    ty = strtof(rest, &end);
    if (end == rest || vcal_is_bad_float(ty)) return 0;

    if (x) *x = tx;
    if (y) *y = ty;
    return 1;
}

static void vcal_reply_status(void)
{
    char out[620];
    float rx = 0.0f, ry = 0.0f;
    Vision_Calib_GetReturnHomeTarget(&rx, &ry);
    sprintf(out,
            "OK VCAL state=%s source=%s finish=%s odom_target=(%.3f,%.3f) visual_target=(%.3f,%.3f) return_visual=(%.3f,%.3f) learned=%u round=%u n=%u avg=(%.3f,%.3f) err_cm=(%+.2f,%+.2f) step=(%+.2f,%+.2f)\r\n",
            Vision_Calib_GetStateName(),
            vcal_source_name(s_vcal_target.source),
            s_finish_reason,
            s_vcal_target.odom_target_x_grid,
            s_vcal_target.odom_target_y_grid,
            s_vcal_target.visual_target_x_grid,
            s_vcal_target.visual_target_y_grid,
            rx, ry,
            (unsigned int)s_return_visual_target_learned,
            (unsigned int)s_round_index,
            (unsigned int)s_sample_count,
            s_round_avg_x_grid, s_round_avg_y_grid,
            s_round_err_x_cm, s_round_err_y_cm,
            s_round_step_x_cm, s_round_step_y_cm);
    WirelessUart_WriteString(out);
}

static uint8_t vcal_handle_h0205_command(char *args)
{
    char out[240];
    char *p = vcal_ltrim_ascii(args);
    char *colon;
    float x = 0.0f, y = 0.0f;

    vcal_rtrim_ascii_inplace(p);
    if (*p == '\0') {
        Vision_Calib_GetReturnHomeTarget(&x, &y);
        sprintf(out, "OK H0205 RETURN_VISUAL_TARGET=(%.3f,%.3f) alias=VCAL RETURN GET\r\n", x, y);
        WirelessUart_WriteString(out);
        return 1;
    }

    colon = strchr(p, ':');
    if (colon) {
        char *name = p;
        char *val;
        char *end;
        float v;
        *colon = '\0';
        vcal_rtrim_ascii_inplace(name);
        vcal_upper_ascii_inplace(name);
        val = vcal_ltrim_ascii(colon + 1);
        v = strtof(val, &end);
        if (end == val || vcal_is_bad_float(v)) {
            WirelessUart_WriteString("ERR H0205 BAD_VALUE\r\n");
            return 1;
        }
        Vision_Calib_GetReturnHomeTarget(&x, &y);
        if (0 == strcmp(name, "X") || 0 == strcmp(name, "GX") || 0 == strcmp(name, "ROW")) x = v;
        else if (0 == strcmp(name, "Y") || 0 == strcmp(name, "GY") || 0 == strcmp(name, "COL")) y = v;
        else {
            WirelessUart_WriteString("ERR H0205 BAD_PARAM\r\n");
            return 1;
        }
        Vision_Calib_SetReturnHomeTarget(x, y);
        Vision_Calib_GetReturnHomeTarget(&x, &y);
        sprintf(out, "OK H0205 RETURN_VISUAL_TARGET=(%.3f,%.3f)\r\n", x, y);
        WirelessUart_WriteString(out);
        return 1;
    }

    {
        char *first;
        char *rest = vcal_cut_first_token(p, &first);
        vcal_upper_ascii_inplace(first);
        if (0 == strcmp(first, "GET")) {
            Vision_Calib_GetReturnHomeTarget(&x, &y);
            sprintf(out, "OK H0205 RETURN_VISUAL_TARGET=(%.3f,%.3f)\r\n", x, y);
            WirelessUart_WriteString(out);
            return 1;
        }
        if (0 == strcmp(first, "SET")) {
            if (!vcal_parse_target_args(rest, &x, &y)) {
                WirelessUart_WriteString("ERR H0205 BAD_SET use:H0205 SET 2.51 5.52\r\n");
                return 1;
            }
            Vision_Calib_SetReturnHomeTarget(x, y);
            Vision_Calib_GetReturnHomeTarget(&x, &y);
            sprintf(out, "OK H0205 RETURN_VISUAL_TARGET=(%.3f,%.3f)\r\n", x, y);
            WirelessUart_WriteString(out);
            return 1;
        }
    }

    WirelessUart_WriteString("ERR H0205 BAD_FORMAT\r\n");
    return 1;
}

static uint8_t vcal_handle_return_subcommand(char *args)
{
    char *first, *rest, out[260];
    float x = 0.0f, y = 0.0f;
    args = vcal_ltrim_ascii(args);
    vcal_rtrim_ascii_inplace(args);

    if (*args == '\0') {
        Vision_Calib_GetReturnHomeTarget(&x, &y);
        sprintf(out, "OK VCAL RETURN visual_target=(%.3f,%.3f) learned=%u odom_target=(2.500,5.500) commit=(2.500,5.500)\r\n", x, y, (unsigned int)s_return_visual_target_learned);
        WirelessUart_WriteString(out);
        return 1;
    }

    rest = vcal_cut_first_token(args, &first);
    vcal_upper_ascii_inplace(first);

    if (0 == strcmp(first, "GET")) {
        Vision_Calib_GetReturnHomeTarget(&x, &y);
        sprintf(out, "OK VCAL RETURN visual_target=(%.3f,%.3f) learned=%u odom_target=(2.500,5.500) commit=(2.500,5.500)\r\n", x, y, (unsigned int)s_return_visual_target_learned);
        WirelessUart_WriteString(out);
        return 1;
    }

    if (0 == strcmp(first, "SET")) {
        if (!vcal_parse_target_args(rest, &x, &y)) {
            WirelessUart_WriteString("ERR VCAL RETURN BAD_SET use:VCAL RETURN SET 2.51 5.52\r\n");
            return 1;
        }
        Vision_Calib_SetReturnHomeTarget(x, y);
        Vision_Calib_GetReturnHomeTarget(&x, &y);
        sprintf(out, "OK VCAL RETURN visual_target=(%.3f,%.3f) learned=manual\r\n", x, y);
        WirelessUart_WriteString(out);
        return 1;
    }

    if (0 == strcmp(first, "START") || 0 == strcmp(first, "ON")) {
        Vision_Calib_StartReturnHome();
        return 1;
    }

    if (0 == strcmp(first, "LEARN_RESET")) {
        Vision_Calib_ResetReturnHomeLearn();
        WirelessUart_WriteString("OK VCAL RETURN LEARN_RESET\r\n");
        return 1;
    }

    WirelessUart_WriteString("ERR VCAL RETURN BAD_PARAM\r\n");
    return 1;
}

static uint8_t vcal_handle_vcal_command(char *args)
{
    char *first, *rest;
    float x = 0.0f, y = 0.0f;

    args = vcal_ltrim_ascii(args);
    vcal_rtrim_ascii_inplace(args);

    if (*args == '\0') {
        vcal_reply_status();
        return 1;
    }

    rest = vcal_cut_first_token(args, &first);
    vcal_upper_ascii_inplace(first);

    if (0 == strcmp(first, "GET") || 0 == strcmp(first, "STATUS")) {
        vcal_reply_status();
        return 1;
    }

    if (0 == strcmp(first, "STOP") || 0 == strcmp(first, "OFF")) {
        Vision_Calib_Stop();
        WirelessUart_WriteString("OK VCAL STOP\r\n");
        return 1;
    }

    if (0 == strcmp(first, "RETURN") || 0 == strcmp(first, "HOME")) {
        return vcal_handle_return_subcommand(rest);
    }

    if (0 == strcmp(first, "START") || 0 == strcmp(first, "ON")) {
        if (!vcal_parse_target_args(rest, &x, &y)) {
            WirelessUart_WriteString("ERR VCAL BAD_START use:VCAL START 2.50 5.50 or VCAL START 0205\r\n");
            return 1;
        }
        Vision_Calib_StartDebug(x, y);
        return 1;
    }

    {
        char merged[80];
        if (*rest == '\0') sprintf(merged, "%s", first);
        else sprintf(merged, "%s %s", first, rest);
        if (vcal_parse_target_args(merged, &x, &y)) {
            Vision_Calib_StartDebug(x, y);
            return 1;
        }
    }

    WirelessUart_WriteString("ERR VCAL BAD_PARAM\r\n");
    return 1;
}

uint8_t Vision_Calib_Tune_HandleCommand(const char *obj_upper, char *args)
{
    if (!obj_upper || !args) return 0;

    if (0 == strcmp(obj_upper, "VCAL") || 0 == strcmp(obj_upper, "CAL")) {
        return vcal_handle_vcal_command(args);
    }

    if (0 == strcmp(obj_upper, "H0205") || 0 == strcmp(obj_upper, "HOME0205")) {
        return vcal_handle_h0205_command(args);
    }

    return 0;
}
