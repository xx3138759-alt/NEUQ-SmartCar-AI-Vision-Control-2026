#include "Logic_RaceOrder.h"

#include "App_Control.h"
#include "App_Action.h"
#include "App_IMU.h"
#include "App_IMU660RA.h"
#include "App_Odometry.h"
#include "App_Orbit.h"
#include "App_Posture.h"
#include "Departure_Zone_Action.h"
#include "Driver_Uart.h"
#include "Fine_Adjust.h"
#include "Fine_Move_Control.h"
#include "Logic_Stage2.h"
#include "Map_Perception.h"
#include "Nav_Control.h"
#include "RaceFlow.h"
#include "Return_Home.h"
#include "Vision_Position.h"
#include "Vision_Request.h"
#include "mecanum_config.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define RACE_BOOT_TEMP_X_CM             0.0f
#define RACE_BOOT_TEMP_Y_CM             0.0f
#define RACE_BOOT_BACK_TARGET_X_CM      0.0f
#define RACE_BOOT_BACK_TARGET_Y_CM    (-12.0f)
#define RACE_BOOT_RIGHT_TARGET_X_CM    40.0f
#define RACE_BOOT_RIGHT_TARGET_Y_CM   (-12.0f)
#define RACE_BOOT_0205_X_CM             GRID_ROW_TO_X_CM(RACE_BOOT_GRID_R)
#define RACE_BOOT_0205_Y_CM             GRID_COL_TO_Y_CM(RACE_BOOT_GRID_C)

#define RACE_BOOT_MOVE_TOLERANCE_CM     3.0f
#define RACE_BOOT_MOVE_STABLE_COUNT     2U
#define RACE_BOOT_BACK_MAX_MS        2200U
#define RACE_BOOT_RIGHT_MAX_MS       3500U
#define RACE_BOOT_DIRECT_MAX_MS      6000U
#define RACE_0205_SETTLE_MS           100U
#define RACE_0205_NEAR_CM               8.0f
#define RACE_0205_FINE_MAX_ROUNDS       5U
#define RACE_0205_JUDGE_RETRY_MAX       3U
#define RACE_0205_REPOSITION_MAX        3U

#define RACE_POSITION_RETRY_MAX         3U
#define RACE_BOOT_MAP_RETRY_MAX         8U
#define RACE_FINISH_MAP_RETRY_MAX       8U
#define RACE_RETURN_HOME_RETRY_MAX      2U
#define RACE_RETRY_QUICK_LIMIT          5U
#define RACE_RETRY_QUICK_MS           300U
#define RACE_RETRY_SLOW_MS            1200U
#define RACE_FORCED_HOME_HOLD_MS      3000U
#define RACE_STAGE1_STALL_MS         12000U
#define RACE_STAGE2_STALL_MS         15000U
#define RACE_VISION_TRANSACTION_MAX_MS 15000U
#define RACE_STUCK_ODOM_MIN_CM           8.0f
#define RACE_STUCK_VISUAL_MAX_CM         3.0f
#define RACE_STUCK_ESCAPE_MOVE_MS     4000U
#define RACE_STUCK_ESCAPE_MAX            5U
#define RACE_STUCK_POSITION_RETRY_MAX     3U

typedef enum {
    RACE_BOOT_STEP_IDLE = 0,
    RACE_BOOT_STEP_TEMP_SET,
    RACE_BOOT_STEP_BACK_MOVING,
    RACE_BOOT_STEP_RIGHT_MOVING,
    RACE_BOOT_STEP_DIRECT_0205_MOVING,
    RACE_BOOT_STEP_0205_SETTLE,
    RACE_BOOT_STEP_0205_ALIGN_JUDGE_START,
    RACE_BOOT_STEP_0205_ALIGN_JUDGE_WAIT,
    RACE_BOOT_STEP_0205_ALIGN_MOVE_START,
    RACE_BOOT_STEP_0205_ALIGN_MOVE_WAIT,
    RACE_BOOT_STEP_0205_ALIGN_ODOM_CALIB,
    RACE_BOOT_STEP_MAP_REQUEST,
    RACE_BOOT_STEP_MAP_WAIT,
    RACE_BOOT_STEP_START_STAGE
} Race_Boot_Step_t;

typedef enum {
    RACE_FINISH_STEP_IDLE = 0,
    RACE_FINISH_STEP_MAP_START,
    RACE_FINISH_STEP_MAP_WAIT,
    RACE_FINISH_STEP_RETRY_POS_START,
    RACE_FINISH_STEP_RETRY_POS_WAIT,
    RACE_FINISH_STEP_RETRY_ODOM_CALIB,
    RACE_FINISH_STEP_RETRY_RESTART
} Race_Finish_Step_t;

typedef enum {
    RACE_HOME_STEP_IDLE = 0,
    RACE_HOME_STEP_FORCED_HOLD,
    RACE_HOME_STEP_POS_START,
    RACE_HOME_STEP_POS_WAIT,
    RACE_HOME_STEP_POS_ODOM_CALIB
} Race_Home_Step_t;

typedef enum {
    RACE_STUCK_STEP_IDLE = 0,
    RACE_STUCK_STEP_VERIFY_START,
    RACE_STUCK_STEP_VERIFY_WAIT,
    RACE_STUCK_STEP_ESCAPE_START,
    RACE_STUCK_STEP_ESCAPE_MOVING,
    RACE_STUCK_STEP_ESCAPE_VERIFY_START,
    RACE_STUCK_STEP_ESCAPE_VERIFY_WAIT
} Race_Stuck_Step_t;

static Race_Order_State_t s_race_order_state = RACE_ORDER_WAIT_START;
static Race_Boot_Step_t s_boot_step = RACE_BOOT_STEP_IDLE;
static Race_Finish_Step_t s_finish_step = RACE_FINISH_STEP_IDLE;
static Race_Home_Step_t s_home_step = RACE_HOME_STEP_IDLE;

static uint8_t s_current_stage;
static uint8_t s_boot_handoff_done;
static uint8_t s_arrive_count;
static uint32_t s_state_ts_ms;

static uint8_t s_finish_retry_used;
static uint8_t s_finish_forced_home;
static uint8_t s_finish_map_valid;
static uint8_t s_finish_map_request_retry;
static uint8_t s_finish_pos_request_retry;
static uint8_t s_finish_request_valid;
static uint8_t s_finish_request_row;
static uint8_t s_finish_request_col;
static uint8_t s_finish_map_car_row;
static uint8_t s_finish_map_car_col;
static char s_finish_map_snapshot[MAP_ROWS][MAP_COLS];
static Map_ThreeFrameResult_t s_finish_map_result;
static VisionPosition_ThreeFrameResult_t s_finish_position_result;

static uint8_t s_home_pos_request_retry;
static uint8_t s_return_home_retry;
static Departure_Zone_Task_t s_home_zone_task;
static VisionPosition_ThreeFrameResult_t s_home_position_result;
static Race_HomeAfterAction_t s_home_after_action;
static uint8_t s_home_hold_required;
static uint8_t s_fallback_home_active;
static uint8_t s_fallback_stage;
static char s_fallback_reason[160];
static uint32_t s_watchdog_last_progress_ms;
static uint32_t s_watchdog_last_nav_progress;
static uint32_t s_watchdog_last_stage2_progress;
static uint8_t s_watchdog_stage;
static float s_watchdog_odom_x;
static float s_watchdog_odom_y;
static uint8_t s_watchdog_visual_valid;
static float s_watchdog_visual_x;
static float s_watchdog_visual_y;
static Race_Stuck_Step_t s_stuck_step = RACE_STUCK_STEP_IDLE;
static uint8_t s_stuck_escape_attempt;
static uint8_t s_stuck_position_retry;
static uint32_t s_stuck_step_ms;
static float s_stuck_saved_target_x;
static float s_stuck_saved_target_y;
static float s_stuck_trusted_x;
static float s_stuck_trusted_y;
static float s_stuck_escape_target_x;
static float s_stuck_escape_target_y;
static VisionPosition_ThreeFrameResult_t s_stuck_position_result;

static uint8_t s_boot_fine_rounds;
static uint8_t s_boot_judge_retry;
static uint8_t s_boot_reposition_count;
static uint8_t s_boot_map_request_retry;
static FineAdjust_VisionJudgeResult_t s_boot_judge_result;
static FineMove_Result_t s_boot_move_result;
static Map_ThreeFrameResult_t s_boot_map_result;

extern volatile uint32_t g_sys_ms;
extern uint8_t g_nav_mode_enabled;

static void Race_Finish(void);
static void Race_ReleaseVisionOwner(VisionRequest_Owner_t owner);

static float Race_AbsF(float value)
{
    return (value >= 0.0f) ? value : -value;
}

static uint8_t Race_IsFinitePosition(float x_cm, float y_cm)
{
    return (!isnan(x_cm) && !isinf(x_cm) &&
            !isnan(y_cm) && !isinf(y_cm) &&
            x_cm >= 0.0f && y_cm >= 0.0f &&
            x_cm < (float)MAP_ROWS * GRID_SIZE_CM &&
            y_cm < (float)MAP_COLS * GRID_SIZE_CM) ? 1U : 0U;
}

static uint8_t Race_IsNearCm(float x_cm, float y_cm, float tolerance_cm)
{
    return (Race_AbsF(g_odom.x_cm - x_cm) <= tolerance_cm &&
            Race_AbsF(g_odom.y_cm - y_cm) <= tolerance_cm) ? 1U : 0U;
}

static uint32_t Race_RetryDelay(uint8_t retry_count)
{
    return (retry_count < RACE_RETRY_QUICK_LIMIT) ?
        RACE_RETRY_QUICK_MS : RACE_RETRY_SLOW_MS;
}

static const char *Race_NavFailureText(Nav_MissionFailReason_t reason)
{
    switch (reason) {
    case NAV_MISSION_FAIL_MAP_SNAPSHOT: return "地图快照不可用";
    case NAV_MISSION_FAIL_FINE_ADJUST_EXHAUSTED: return "微调次数耗尽";
    case NAV_MISSION_FAIL_VISUAL_ODOM_DIVERGENCE: return "视觉与里程计偏离";
    case NAV_MISSION_FAIL_NAV: return "路径规划或导航失败";
    case NAV_MISSION_FAIL_NONE:
    default: return "导航返回失败且未提供细分原因";
    }
}

static void Race_StopMotion(void)
{
    Move_Stop();
    Chassis_ClearTarget();
    g_nav_mode_enabled = 0U;
}

static void Race_ResetStallWatchdog(uint8_t stage)
{
    VisionPosition_Snapshot_t visual;

    Race_ReleaseVisionOwner(VISION_REQUEST_OWNER_RACE_STUCK);
    s_watchdog_stage = stage;
    s_watchdog_last_progress_ms = g_sys_ms;
    s_watchdog_last_nav_progress = Nav_Get_ProgressCounter();
    s_watchdog_last_stage2_progress =
        Logic_Stage2_GetProgressCounter();
    __disable_irq();
    s_watchdog_odom_x = g_odom.x_cm;
    s_watchdog_odom_y = g_odom.y_cm;
    __enable_irq();
    s_stuck_step = RACE_STUCK_STEP_IDLE;
    s_stuck_escape_attempt = 0U;
    s_stuck_position_retry = 0U;
    s_stuck_step_ms = 0U;
    memset(&s_stuck_position_result, 0, sizeof(s_stuck_position_result));

    if (VisionPosition_GetSnapshot(&visual) &&
        visual.valid_frame_count > 0U) {
        s_watchdog_visual_valid = 1U;
        s_watchdog_visual_x =
            ((float)visual.x_centi_grid * GRID_SIZE_CM) / 100.0f;
        s_watchdog_visual_y =
            ((float)visual.y_centi_grid * GRID_SIZE_CM) / 100.0f;
    } else {
        s_watchdog_visual_valid = 0U;
        s_watchdog_visual_x = 0.0f;
        s_watchdog_visual_y = 0.0f;
    }
}

static uint8_t Race_IsAllowedStageWait(uint8_t stage)
{
    FineAdjust_JudgeState_t judge_state = FineAdjust_JudgeGetState();

    if (VisionRequest_IsBusy() ||
        FineMove_IsBusy() || FineAdjust_IsBusy() ||
        judge_state == FA_JUDGE_STATE_SETTLING ||
        judge_state == FA_JUDGE_STATE_WAITING_RESULT) {
        return 1U;
    }
    if (stage >= 2U && Logic_Stage2_IsWatchdogWaitAllowed()) return 1U;
    return 0U;
}

static void Race_ResumeAfterStuckCheck(uint8_t stage, const char *reason)
{
    char line[256];

    snprintf(line, sizeof(line),
             "[赛][卡墙复核] 未形成卡墙证据，恢复原导航目标(%.2f,%.2f) | 原因=%s\r\n",
             s_stuck_saved_target_x, s_stuck_saved_target_y,
             reason != NULL ? reason : "-");
    WirelessUart_WriteString(line);
    s_stuck_step = RACE_STUCK_STEP_IDLE;
    g_nav_mode_enabled = 1U;
    Move_To(s_stuck_saved_target_x, s_stuck_saved_target_y);
    Race_ResetStallWatchdog(stage);
}

static void Race_StuckRequestRetry(uint8_t stage, uint8_t escape_phase,
                                   const char *reason)
{
    char line[256];

    Race_ReleaseVisionOwner(VISION_REQUEST_OWNER_RACE_STUCK);
    if (s_stuck_position_retry < 255U) s_stuck_position_retry++;
    snprintf(line, sizeof(line),
             "[赛][卡墙视觉] %s重试%u/%u | 原因=%s\r\n",
             escape_phase ? "脱困结果" : "卡墙确认",
             (unsigned int)s_stuck_position_retry,
             (unsigned int)RACE_STUCK_POSITION_RETRY_MAX,
             reason != NULL ? reason : "-");
    WirelessUart_WriteString(line);

    if (s_stuck_position_retry < RACE_STUCK_POSITION_RETRY_MAX) {
        s_stuck_step_ms = g_sys_ms;
        s_stuck_step = escape_phase ?
            RACE_STUCK_STEP_ESCAPE_VERIFY_START :
            RACE_STUCK_STEP_VERIFY_START;
        return;
    }

    s_stuck_position_retry = 0U;
    if (!escape_phase) {
        Race_ResumeAfterStuckCheck(stage,
            "高精度坐标连续不可用，不能据此误判卡墙");
    } else if (s_stuck_escape_attempt >= RACE_STUCK_ESCAPE_MAX) {
        Race_StartFallbackHome(stage,
            "卡墙脱困五次后仍无法取得位置变化证据");
    } else {
        /* No visual result is not proof of movement.  Reset to the last
         * trusted pose and extend the bounded reverse by one more cell. */
        Odometry_Set_CM(s_stuck_trusted_x, s_stuck_trusted_y);
        s_stuck_step = RACE_STUCK_STEP_ESCAPE_START;
    }
}

static void Race_StartStuckPositionRequest(uint8_t stage,
                                           uint8_t escape_phase)
{
    VisionRequest_StartResult_t start_result;
    int row;
    int col;
    float request_x;
    float request_y;

    if (VisionRequest_IsBusy()) return;

    if (escape_phase || s_stuck_position_retry == 0U) {
        request_x = s_watchdog_visual_valid ?
            s_stuck_trusted_x : g_odom.x_cm;
        request_y = s_watchdog_visual_valid ?
            s_stuck_trusted_y : g_odom.y_cm;
    } else {
        /* If a normally moving car has travelled far since the last visual
         * anchor, retry at the odometry cell before giving up the check. */
        request_x = g_odom.x_cm;
        request_y = g_odom.y_cm;
    }
    row = (int)floorf(request_x / GRID_SIZE_CM);
    col = (int)floorf(request_y / GRID_SIZE_CM);
    if (row < 0 || row >= MAP_ROWS || col < 0 || col >= MAP_COLS) {
        row = RACE_BOOT_GRID_R;
        col = RACE_BOOT_GRID_C;
    }

    start_result = VisionRequest_StartPositionAt(
        VISION_REQUEST_OWNER_RACE_STUCK,
        (uint8_t)row, (uint8_t)col);
    if (start_result == VISION_REQUEST_START_ACCEPTED) {
        s_stuck_step_ms = g_sys_ms;
        s_stuck_step = escape_phase ?
            RACE_STUCK_STEP_ESCAPE_VERIFY_WAIT :
            RACE_STUCK_STEP_VERIFY_WAIT;
    } else if (start_result == VISION_REQUEST_START_REJECTED) {
        Race_StuckRequestRetry(stage, escape_phase,
                               "高精度坐标请求格被拒绝");
    }
}

static uint8_t Race_TakeStuckPosition(uint8_t stage, uint8_t escape_phase)
{
    VisionRequest_Status_t status = VisionRequest_GetStatus();

    if (VisionRequest_GetOwner() != VISION_REQUEST_OWNER_RACE_STUCK) {
        Race_StuckRequestRetry(stage, escape_phase,
                               "高精度坐标事务所有者丢失");
        return 0U;
    }
    if (status == VISION_REQUEST_COLLECTING) {
        if ((uint32_t)(g_sys_ms - s_stuck_step_ms) >
            RACE_VISION_TRANSACTION_MAX_MS) {
            Race_StuckRequestRetry(stage, escape_phase,
                                   "高精度坐标事务超时");
        }
        return 0U;
    }
    if (status == VISION_REQUEST_FAILED) {
        Race_StuckRequestRetry(stage, escape_phase,
                               "高精度坐标事务失败");
        return 0U;
    }
    if (status != VISION_REQUEST_DONE ||
        !VisionRequest_TakePositionResult(
            VISION_REQUEST_OWNER_RACE_STUCK,
            &s_stuck_position_result) ||
        !s_stuck_position_result.success ||
        !Race_IsFinitePosition(s_stuck_position_result.final_x_cm,
                               s_stuck_position_result.final_y_cm)) {
        Race_StuckRequestRetry(stage, escape_phase,
                               "高精度坐标结果无法领取或非法");
        return 0U;
    }
    s_stuck_position_retry = 0U;
    return 1U;
}

static uint8_t Race_UpdateStuckRecovery(uint8_t stage)
{
    float dx;
    float dy;
    float visual_move;
    float odom_move;
    float target_dx;
    float target_dy;
    float escape_distance;
    float dist;
    uint8_t active;
    char line[320];

    if (s_stuck_step == RACE_STUCK_STEP_IDLE) return 0U;

    switch (s_stuck_step) {
    case RACE_STUCK_STEP_VERIFY_START:
        Move_Stop();
        g_nav_mode_enabled = 1U;
        Race_StartStuckPositionRequest(stage, 0U);
        return 1U;

    case RACE_STUCK_STEP_VERIFY_WAIT:
        if (!Race_TakeStuckPosition(stage, 0U)) return 1U;
        dx = g_odom.x_cm - s_watchdog_odom_x;
        dy = g_odom.y_cm - s_watchdog_odom_y;
        odom_move = sqrtf(dx * dx + dy * dy);
        if (s_watchdog_visual_valid) {
            dx = s_stuck_position_result.final_x_cm - s_watchdog_visual_x;
            dy = s_stuck_position_result.final_y_cm - s_watchdog_visual_y;
            visual_move = sqrtf(dx * dx + dy * dy);
        } else {
            visual_move = GRID_SIZE_CM;
        }

        if (!s_watchdog_visual_valid ||
            odom_move < RACE_STUCK_ODOM_MIN_CM ||
            visual_move > RACE_STUCK_VISUAL_MAX_CM) {
            s_watchdog_visual_valid = 1U;
            s_watchdog_visual_x = s_stuck_position_result.final_x_cm;
            s_watchdog_visual_y = s_stuck_position_result.final_y_cm;
            Race_ResumeAfterStuckCheck(stage,
                "视觉位置与里程计变化不满足同时卡墙条件");
            return 1U;
        }

        s_stuck_trusted_x = s_stuck_position_result.final_x_cm;
        s_stuck_trusted_y = s_stuck_position_result.final_y_cm;
        Odometry_Set_CM(s_stuck_trusted_x, s_stuck_trusted_y);
        s_stuck_escape_attempt = 0U;
        snprintf(line, sizeof(line),
                 "[赛][确认卡墙] 里程变化=%.2fcm 视觉变化=%.2fcm，"
                 "开始反向逐格脱困，最多%u格\r\n",
                 odom_move, visual_move,
                 (unsigned int)RACE_STUCK_ESCAPE_MAX);
        WirelessUart_WriteString(line);
        s_stuck_step = RACE_STUCK_STEP_ESCAPE_START;
        return 1U;

    case RACE_STUCK_STEP_ESCAPE_START:
        target_dx = s_stuck_saved_target_x - s_stuck_trusted_x;
        target_dy = s_stuck_saved_target_y - s_stuck_trusted_y;
        if (s_stuck_escape_attempt < 255U) s_stuck_escape_attempt++;
        escape_distance = GRID_SIZE_CM *
            (float)s_stuck_escape_attempt;
        s_stuck_escape_target_x = s_stuck_trusted_x;
        s_stuck_escape_target_y = s_stuck_trusted_y;
        if (fabsf(target_dx) >= fabsf(target_dy)) {
            s_stuck_escape_target_x -=
                (target_dx >= 0.0f ? escape_distance : -escape_distance);
        } else {
            s_stuck_escape_target_y -=
                (target_dy >= 0.0f ? escape_distance : -escape_distance);
        }
        if (s_stuck_escape_target_x < GRID_OFFSET_CM)
            s_stuck_escape_target_x = GRID_OFFSET_CM;
        if (s_stuck_escape_target_y < GRID_OFFSET_CM)
            s_stuck_escape_target_y = GRID_OFFSET_CM;
        if (s_stuck_escape_target_x > GRID_ROW_TO_X_CM(MAP_ROWS - 1))
            s_stuck_escape_target_x = GRID_ROW_TO_X_CM(MAP_ROWS - 1);
        if (s_stuck_escape_target_y > GRID_COL_TO_Y_CM(MAP_COLS - 1))
            s_stuck_escape_target_y = GRID_COL_TO_Y_CM(MAP_COLS - 1);

        Odometry_Set_CM(s_stuck_trusted_x, s_stuck_trusted_y);
        Move_To(s_stuck_escape_target_x, s_stuck_escape_target_y);
        g_nav_mode_enabled = 1U;
        s_stuck_step_ms = g_sys_ms;
        s_stuck_step = RACE_STUCK_STEP_ESCAPE_MOVING;
        snprintf(line, sizeof(line),
                 "[赛][卡墙脱困] 第%u/%u次 | 可信(%.2f,%.2f) "
                 "反向目标(%.2f,%.2f)\r\n",
                 (unsigned int)s_stuck_escape_attempt,
                 (unsigned int)RACE_STUCK_ESCAPE_MAX,
                 s_stuck_trusted_x, s_stuck_trusted_y,
                 s_stuck_escape_target_x, s_stuck_escape_target_y);
        WirelessUart_WriteString(line);
        return 1U;

    case RACE_STUCK_STEP_ESCAPE_MOVING:
        Control_GetPositionDebug(NULL, NULL, NULL, NULL, NULL, NULL,
                                 &dist, &active);
        if (active && dist > g_pos_param.dist_tolerance &&
            (uint32_t)(g_sys_ms - s_stuck_step_ms) <
                RACE_STUCK_ESCAPE_MOVE_MS) return 1U;
        Move_Stop();
        g_nav_mode_enabled = 1U;
        s_stuck_position_retry = 0U;
        s_stuck_step = RACE_STUCK_STEP_ESCAPE_VERIFY_START;
        return 1U;

    case RACE_STUCK_STEP_ESCAPE_VERIFY_START:
        Race_StartStuckPositionRequest(stage, 1U);
        return 1U;

    case RACE_STUCK_STEP_ESCAPE_VERIFY_WAIT:
        if (!Race_TakeStuckPosition(stage, 1U)) return 1U;
        dx = s_stuck_position_result.final_x_cm - s_stuck_trusted_x;
        dy = s_stuck_position_result.final_y_cm - s_stuck_trusted_y;
        visual_move = sqrtf(dx * dx + dy * dy);
        if (visual_move >= GRID_SIZE_CM * 0.5f) {
            Odometry_Set_CM(s_stuck_position_result.final_x_cm,
                            s_stuck_position_result.final_y_cm);
            snprintf(line, sizeof(line),
                     "[赛][卡墙脱困成功] 第%u次视觉移动%.2fcm，重新取图规划\r\n",
                     (unsigned int)s_stuck_escape_attempt, visual_move);
            WirelessUart_WriteString(line);
            s_stuck_step = RACE_STUCK_STEP_IDLE;
            Nav_ReplanAfterStuckRecovery();
            Race_ResetStallWatchdog(stage);
            return 1U;
        }

        snprintf(line, sizeof(line),
                 "[赛][卡墙脱困未动] 第%u/%u次视觉仅变化%.2fcm\r\n",
                 (unsigned int)s_stuck_escape_attempt,
                 (unsigned int)RACE_STUCK_ESCAPE_MAX, visual_move);
        WirelessUart_WriteString(line);
        Odometry_Set_CM(s_stuck_trusted_x, s_stuck_trusted_y);
        if (s_stuck_escape_attempt >= RACE_STUCK_ESCAPE_MAX) {
            Race_StartFallbackHome(stage,
                "确认卡墙且反向逐格脱困至五格仍失败");
        } else {
            s_stuck_step = RACE_STUCK_STEP_ESCAPE_START;
        }
        return 1U;

    case RACE_STUCK_STEP_IDLE:
    default:
        return 0U;
    }
}

static uint8_t Race_CheckStageStallWatchdog(uint8_t stage)
{
    uint32_t nav_progress = Nav_Get_ProgressCounter();
    uint32_t stage2_progress = Logic_Stage2_GetProgressCounter();
    uint32_t stall_limit = (stage == 1U) ?
        RACE_STAGE1_STALL_MS : RACE_STAGE2_STALL_MS;
    float target_x;
    float target_y;
    float odom_x;
    float odom_y;
    float dx;
    float dy;
    float odom_move;
    uint8_t position_active;
    VisionPosition_Snapshot_t visual;
    char line[384];

    if (s_watchdog_stage != stage) Race_ResetStallWatchdog(stage);
    if (nav_progress != s_watchdog_last_nav_progress ||
        stage2_progress != s_watchdog_last_stage2_progress) {
        s_watchdog_last_nav_progress = nav_progress;
        s_watchdog_last_stage2_progress = stage2_progress;
        s_watchdog_last_progress_ms = g_sys_ms;
        __disable_irq();
        s_watchdog_odom_x = g_odom.x_cm;
        s_watchdog_odom_y = g_odom.y_cm;
        __enable_irq();
        /* Freeze the visual baseline at this logical progress point.  Do not
         * continuously move it forward while a long segment is executing;
         * the later high-precision sample must be compared with the start of
         * this no-progress window. */
        if (VisionPosition_GetSnapshot(&visual) &&
            visual.valid_frame_count > 0U) {
            s_watchdog_visual_valid = 1U;
            s_watchdog_visual_x =
                ((float)visual.x_centi_grid * GRID_SIZE_CM) / 100.0f;
            s_watchdog_visual_y =
                ((float)visual.y_centi_grid * GRID_SIZE_CM) / 100.0f;
        }
        return 0U;
    }
    if (Race_IsAllowedStageWait(stage)) {
        s_watchdog_last_progress_ms = g_sys_ms;
        return 0U;
    }

    Control_GetPositionDebug(&target_x, &target_y, &odom_x, &odom_y,
                             NULL, NULL, NULL, &position_active);
    if (!position_active ||
        (uint32_t)(g_sys_ms - s_watchdog_last_progress_ms) < stall_limit) {
        return 0U;
    }
    dx = odom_x - s_watchdog_odom_x;
    dy = odom_y - s_watchdog_odom_y;
    odom_move = sqrtf(dx * dx + dy * dy);
    if (odom_move < RACE_STUCK_ODOM_MIN_CM) return 0U;

    snprintf(line, sizeof(line),
             "[赛][卡墙疑似] 第%u关状态长期无进展且里程已变化%.2fcm | "
             "race_state=%d nav_state=%d stage2_state=%d progress_age=%lums，"
             "暂停运动并请求新高精度坐标确认\r\n",
             (unsigned int)stage, odom_move, (int)s_race_order_state,
             Nav_Get_StateCode(), (int)Logic_Stage2_GetState(),
             (unsigned long)(g_sys_ms - s_watchdog_last_progress_ms));
    WirelessUart_WriteString(line);
    s_stuck_saved_target_x = target_x;
    s_stuck_saved_target_y = target_y;
    s_stuck_position_retry = 0U;
    s_stuck_step_ms = g_sys_ms;
    if (s_watchdog_visual_valid) {
        s_stuck_trusted_x = s_watchdog_visual_x;
        s_stuck_trusted_y = s_watchdog_visual_y;
    } else {
        s_stuck_trusted_x = odom_x;
        s_stuck_trusted_y = odom_y;
    }
    Move_Stop();
    g_nav_mode_enabled = 1U;
    s_stuck_step = RACE_STUCK_STEP_VERIFY_START;
    return 1U;
}

static void Race_ClearMapFlag(void)
{
    __disable_irq();
    g_map_state.is_valid = 0U;
    g_map_state.need_print = 0U;
    __enable_irq();
}

static void Race_PublishMap(const char map[MAP_ROWS][MAP_COLS])
{
    int row;
    int col;

    __disable_irq();
    for (row = 0; row < MAP_ROWS; row++) {
        for (col = 0; col < MAP_COLS; col++) {
            g_map_state.grid[row][col] = map[row][col];
        }
    }
    g_map_state.is_valid = 1U;
    g_map_state.need_print = 0U;
    __enable_irq();
}

static uint8_t Race_FindUniqueCar(const char map[MAP_ROWS][MAP_COLS],
                                  uint8_t *out_row,
                                  uint8_t *out_col)
{
    uint8_t count = 0U;
    int row;
    int col;

    for (row = 0; row < MAP_ROWS; row++) {
        for (col = 0; col < MAP_COLS; col++) {
            if (map[row][col] == 'C') {
                if (count == 0U) {
                    *out_row = (uint8_t)row;
                    *out_col = (uint8_t)col;
                }
                if (count < 255U) count++;
            }
        }
    }
    return (count == 1U) ? 1U : 0U;
}

static uint8_t Race_OdomToCell(uint8_t *out_row, uint8_t *out_col)
{
    float x_cm;
    float y_cm;
    int row;
    int col;

    __disable_irq();
    x_cm = g_odom.x_cm;
    y_cm = g_odom.y_cm;
    __enable_irq();
    if (!Race_IsFinitePosition(x_cm, y_cm)) return 0U;

    row = (int)floorf(x_cm / GRID_SIZE_CM);
    col = (int)floorf(y_cm / GRID_SIZE_CM);
    if (row < 0 || row >= MAP_ROWS || col < 0 || col >= MAP_COLS) return 0U;
    *out_row = (uint8_t)row;
    *out_col = (uint8_t)col;
    return 1U;
}

static uint8_t Race_GetCurrentCell(uint8_t *out_row, uint8_t *out_col)
{
    char map[MAP_ROWS][MAP_COLS];

    if (Map_Get_Snapshot(map) == 1U &&
        Race_FindUniqueCar(map, out_row, out_col)) {
        return 1U;
    }
    return Race_OdomToCell(out_row, out_col);
}

static uint8_t Race_IsTaskMapEmpty(
    const char map[MAP_ROWS][MAP_COLS], Map_FrameSummary_t *summary)
{
    Map_FrameSummary_t local;
    int row;
    int col;

    memset(&local, 0, sizeof(local));
    for (row = 0; row < MAP_ROWS; row++) {
        for (col = 0; col < MAP_COLS; col++) {
            char cell = map[row][col];
            if (cell == 'C' && local.car_count < 255U) local.car_count++;
            else if (cell == '$' && local.box_count < 255U) local.box_count++;
            else if (cell == '.' && local.target_count < 255U) local.target_count++;
            else if ((cell == 't' || cell == '*') && local.bomb_count < 255U) {
                local.bomb_count++;
            }
        }
    }
    local.is_valid = 1U;
    if (summary != NULL) *summary = local;
    return (local.box_count == 0U &&
            local.target_count == 0U && local.bomb_count == 0U) ? 1U : 0U;
}

static uint8_t Race_IsMissionMapValid(const Map_ThreeFrameResult_t *result)
{
    Map_FrameSummary_t summary;

    if (result == NULL || !result->success ||
        !Map_SummarizeGrid(result->final_grid, &summary)) return 0U;

    /* C and target counts are recoverable semantic ambiguity.  A target may
     * be hidden by C, including the single target of a one-box scene. */
    return (summary.is_valid && summary.box_count > 0U) ? 1U : 0U;
}

static void Race_ReleaseVisionOwner(VisionRequest_Owner_t owner)
{
    VisionRequest_Status_t status;

    if (VisionRequest_GetOwner() != owner) return;
    status = VisionRequest_GetStatus();
    if (status == VISION_REQUEST_COLLECTING) {
        (void)VisionRequest_Cancel(owner);
    } else if (status == VISION_REQUEST_DONE || status == VISION_REQUEST_FAILED) {
        (void)VisionRequest_Release(owner);
    }
}

static void Race_ResetAnyVisionTransaction(void)
{
    VisionRequest_Owner_t owner = VisionRequest_GetOwner();
    if (owner != VISION_REQUEST_OWNER_NONE) Race_ReleaseVisionOwner(owner);
}

static void Race_ResetAnyFineMove(void)
{
    FineMove_Owner_t owner = FineMove_GetOwner();
    FineMove_State_t state = FineMove_GetState();

    if (owner == FINE_MOVE_OWNER_NONE) return;
    if (state == FINE_MOVE_STATE_MOVING) {
        (void)FineMove_Cancel(owner);
        (void)FineMove_Release(owner);
    } else if (state == FINE_MOVE_STATE_DONE || state == FINE_MOVE_STATE_FAILED) {
        (void)FineMove_Release(owner);
    }
}

static void Race_ResetRaceTransactions(void)
{
    Race_ResetAnyVisionTransaction();
    if (FineAdjust_IsBusy()) {
        FineAdjust_Stop();
        if (FineAdjust_IsBusy()) FineAdjust_Stop();
    }
    Race_ResetAnyFineMove();
    App_Action_Stop();
    App_Posture_Stop();
    App_Orbit_Stop();
}

static void Race_ResetFinishContext(void)
{
    Race_ReleaseVisionOwner(VISION_REQUEST_OWNER_RACE_FINISH);
    s_finish_step = RACE_FINISH_STEP_IDLE;
    s_finish_retry_used = 0U;
    s_finish_forced_home = 0U;
    s_finish_map_valid = 0U;
    s_finish_map_request_retry = 0U;
    s_finish_pos_request_retry = 0U;
    s_finish_request_valid = 0U;
    s_finish_request_row = 0U;
    s_finish_request_col = 0U;
    s_finish_map_car_row = 0U;
    s_finish_map_car_col = 0U;
    memset(s_finish_map_snapshot, 0, sizeof(s_finish_map_snapshot));
    memset(&s_finish_map_result, 0, sizeof(s_finish_map_result));
    memset(&s_finish_position_result, 0, sizeof(s_finish_position_result));
}

static void Race_ResetHomeContext(void)
{
    Race_ReleaseVisionOwner(VISION_REQUEST_OWNER_RACE_HOME);
    s_home_step = RACE_HOME_STEP_IDLE;
    s_home_pos_request_retry = 0U;
    s_return_home_retry = 0U;
    s_home_after_action = RACE_HOME_AFTER_NONE;
    s_home_hold_required = 0U;
    s_fallback_home_active = 0U;
    s_fallback_stage = 0U;
    memset(s_fallback_reason, 0, sizeof(s_fallback_reason));
    memset(&s_home_zone_task, 0, sizeof(s_home_zone_task));
    memset(&s_home_position_result, 0, sizeof(s_home_position_result));
}

static const char *Race_HomeHandoffReason(void)
{
    if (s_fallback_home_active && s_fallback_reason[0] != '\0') {
        return s_fallback_reason;
    }
    if (s_finish_forced_home) return "完成复核要求强制返航交接";
    return "关卡正常完成返航";
}

static void Race_ResetBootContext(void)
{
    Race_ReleaseVisionOwner(VISION_REQUEST_OWNER_RACE_0205);
    if (FineAdjust_JudgeGetState() != FA_JUDGE_STATE_IDLE) {
        (void)FineAdjust_JudgeCancel(FA_JUDGE_CALLER_RACE_0205);
    }
    if (FineMove_GetOwner() == FINE_MOVE_OWNER_RACE_0205) {
        FineMove_State_t state = FineMove_GetState();
        if (state == FINE_MOVE_STATE_MOVING) {
            (void)FineMove_Cancel(FINE_MOVE_OWNER_RACE_0205);
            (void)FineMove_Release(FINE_MOVE_OWNER_RACE_0205);
        } else if (state == FINE_MOVE_STATE_DONE || state == FINE_MOVE_STATE_FAILED) {
            (void)FineMove_Release(FINE_MOVE_OWNER_RACE_0205);
        }
    }
    s_boot_fine_rounds = 0U;
    s_boot_judge_retry = 0U;
    s_boot_reposition_count = 0U;
    s_boot_map_request_retry = 0U;
    memset(&s_boot_judge_result, 0, sizeof(s_boot_judge_result));
    memset(&s_boot_move_result, 0, sizeof(s_boot_move_result));
    memset(&s_boot_map_result, 0, sizeof(s_boot_map_result));
}

static void Race_StartStage(uint8_t stage, uint8_t is_retry)
{
    Race_StopMotion();
    Nav_ForceReset();
    Race_ResetAnyVisionTransaction();
    Race_ResetAnyFineMove();
    Nav_Set_AutoReturnOnStageComplete(0U);
    Nav_Set_StopAfterFirstSegment(0U);
    if (!is_retry) Race_ResetFinishContext();

    if (stage == 1U) {
        Nav_Set_BombPriorityEnable(0U);
        Logic_Set_GameMode(GAME_MODE_STAGE1);
        s_race_order_state = RACE_ORDER_STAGE1_RUNNING;
    } else if (stage == 2U) {
        Logic_Stage2_ConfigNextStart(0U, 0U, 0U);
        Logic_Set_GameMode(GAME_MODE_STAGE2);
        s_race_order_state = RACE_ORDER_STAGE2_RUNNING;
    } else {
        Logic_Stage2_ConfigNextStart(0U, 1U, 0U);
        Logic_Set_GameMode(GAME_MODE_STAGE3);
        s_race_order_state = RACE_ORDER_STAGE3_RUNNING;
    }
    Race_ResetStallWatchdog(stage);
    (void)is_retry;
}

static void Race_StartBootTo0205(uint8_t stage, Race_Order_State_t state)
{
    char line[320];

    s_current_stage = stage;
    s_race_order_state = state;
    s_arrive_count = 0U;
    s_state_ts_ms = g_sys_ms;
    Race_StopMotion();
    Logic_Set_GameMode(GAME_MODE_IDLE);
    Nav_ForceReset();
    Race_ResetAnyVisionTransaction();
    Race_ResetAnyFineMove();
    Race_ResetFinishContext();
    Race_ResetHomeContext();
    Race_ResetBootContext();
    Race_ResetStallWatchdog(0U);
    Race_ClearMapFlag();

    if (stage == 1U) {
        s_boot_step = RACE_BOOT_STEP_TEMP_SET;
        WirelessUart_WriteString("[赛]比赛启动 | 前往0205基准点\r\n");
    } else {
        s_boot_step = RACE_BOOT_STEP_DIRECT_0205_MOVING;
        Move_To(RACE_BOOT_0205_X_CM, RACE_BOOT_0205_Y_CM);
        snprintf(line, sizeof(line),
                 "[赛]前往0205基准点 | 关卡%u 实际(%.2f,%.2f) 目标(%.2f,%.2f)\r\n",
                 (unsigned int)stage, g_odom.x_cm, g_odom.y_cm,
                 RACE_BOOT_0205_X_CM, RACE_BOOT_0205_Y_CM);
        WirelessUart_WriteString(line);
    }
}

static void Race_BootArrived0205(void)
{
    char line[160];

    Race_StopMotion();
    s_boot_handoff_done = 1U;
    s_boot_step = RACE_BOOT_STEP_0205_SETTLE;
    s_boot_judge_retry = 0U;
    s_arrive_count = 0U;
    s_state_ts_ms = g_sys_ms;
    snprintf(line, sizeof(line),
             "[赛]到达0205附近，停车稳定%lums后开始视觉对标\r\n",
             (unsigned long)RACE_0205_SETTLE_MS);
    WirelessUart_WriteString(line);
}

static uint8_t Race_TryUseLastBootMap(const char *reason)
{
    char cached[MAP_ROWS][MAP_COLS];
    Map_SnapshotInfo_t info;
    Map_FrameSummary_t summary;
    char line[320];

    if (!Map_GetCachedSnapshot(cached, &info) ||
        !Map_SummarizeGrid(cached, &summary) ||
        summary.box_count == 0U) {
        return 0U;
    }

    Race_PublishMap(cached);
    s_boot_step = RACE_BOOT_STEP_START_STAGE;
    snprintf(line, sizeof(line),
             "[赛]第%u关启动地图融合重试耗尽，采用最后结构合法帧 | "
             "frame=%lu age=%lums 车%u 箱%u 目标%u 炸弹%u 原因=%s\r\n",
             (unsigned int)s_current_stage,
             (unsigned long)info.frame_count,
             (unsigned long)info.age_ms,
             (unsigned int)summary.car_count,
             (unsigned int)summary.box_count,
             (unsigned int)summary.target_count,
             (unsigned int)summary.bomb_count,
             reason != NULL ? reason : "-");
    WirelessUart_WriteString(line);
    return 1U;
}

static void Race_ScheduleBootMapRetry(const char *reason)
{
    char line[320];

    if (s_boot_map_request_retry < 255U) s_boot_map_request_retry++;
    if (s_boot_map_request_retry >= RACE_BOOT_MAP_RETRY_MAX) {
        if (Race_TryUseLastBootMap(reason)) return;
        snprintf(line, sizeof(line),
                 "[赛]第%u关启动地图请求耗尽且没有结构合法帧 | %u/%u 原因=%s，执行保底返航\r\n",
                 (unsigned int)s_current_stage,
                 (unsigned int)s_boot_map_request_retry,
                 (unsigned int)RACE_BOOT_MAP_RETRY_MAX,
                 reason != NULL ? reason : "-");
        WirelessUart_WriteString(line);
        Race_StartFallbackHome(s_current_stage,
                               "关卡启动地图完全不可用");
        return;
    }
    Race_StopMotion();
    s_state_ts_ms = g_sys_ms;
    s_boot_step = RACE_BOOT_STEP_MAP_REQUEST;
    snprintf(line, sizeof(line),
             "[赛]第%u关地图请求重试%u/%u，等待%lums | 原因=%s\r\n",
             (unsigned int)s_current_stage,
             (unsigned int)s_boot_map_request_retry,
             (unsigned int)RACE_BOOT_MAP_RETRY_MAX,
             (unsigned long)Race_RetryDelay(s_boot_map_request_retry), reason);
    WirelessUart_WriteString(line);
}

static void Race_BootProceedToMap(const char *reason)
{
    char line[320];

    Race_StopMotion();
    Race_ClearMapFlag();
    s_boot_map_request_retry = 0U;
    s_state_ts_ms = g_sys_ms;
    s_boot_step = RACE_BOOT_STEP_MAP_REQUEST;
    snprintf(line, sizeof(line),
             "[赛]0205视觉对标未完成，保留当前里程并继续获取地图 | 原因=%s\r\n",
             reason);
    WirelessUart_WriteString(line);
}

static void Race_Handle0205JudgeFailure(const char *reason)
{
    char line[320];

    if (s_boot_judge_retry < 255U) s_boot_judge_retry++;
    snprintf(line, sizeof(line),
             "[赛]0205对标失败，重试%u/%u | 原因=%s\r\n",
             (unsigned int)s_boot_judge_retry,
             (unsigned int)RACE_0205_JUDGE_RETRY_MAX, reason);
    WirelessUart_WriteString(line);

    if (s_boot_judge_retry <= RACE_0205_JUDGE_RETRY_MAX) {
        s_state_ts_ms = g_sys_ms;
        s_boot_step = RACE_BOOT_STEP_0205_ALIGN_JUDGE_START;
        return;
    }
    if (Race_IsNearCm(RACE_BOOT_0205_X_CM, RACE_BOOT_0205_Y_CM,
                      RACE_0205_NEAR_CM)) {
        Race_BootProceedToMap("视觉判断重试耗尽，但里程计仍接近0205");
        return;
    }
    if (s_boot_reposition_count < RACE_0205_REPOSITION_MAX) {
        s_boot_reposition_count++;
        s_boot_judge_retry = 0U;
        s_arrive_count = 0U;
        s_state_ts_ms = g_sys_ms;
        s_boot_step = RACE_BOOT_STEP_DIRECT_0205_MOVING;
        Move_To(RACE_BOOT_0205_X_CM, RACE_BOOT_0205_Y_CM);
        WirelessUart_WriteString("[赛]里程计位置未接近0205，重新定位后再次对标\r\n");
        return;
    }
    Race_BootProceedToMap("重新定位次数已达上限，不写入无效视觉坐标");
}

static void Race_UpdateBootTo0205(void)
{
    char line[320];

    switch (s_boot_step) {
    case RACE_BOOT_STEP_TEMP_SET:
        Race_StopMotion();
        Odometry_Set_CM(RACE_BOOT_TEMP_X_CM, RACE_BOOT_TEMP_Y_CM);
        Move_To(RACE_BOOT_BACK_TARGET_X_CM, RACE_BOOT_BACK_TARGET_Y_CM);
        s_boot_step = RACE_BOOT_STEP_BACK_MOVING;
        s_arrive_count = 0U;
        s_state_ts_ms = g_sys_ms;
        return;

    case RACE_BOOT_STEP_BACK_MOVING:
        if (Race_IsNearCm(RACE_BOOT_BACK_TARGET_X_CM,
                          RACE_BOOT_BACK_TARGET_Y_CM,
                          RACE_BOOT_MOVE_TOLERANCE_CM)) {
            if (s_arrive_count < 255U) s_arrive_count++;
        } else s_arrive_count = 0U;
        if (s_arrive_count >= RACE_BOOT_MOVE_STABLE_COUNT ||
            (uint32_t)(g_sys_ms - s_state_ts_ms) >= RACE_BOOT_BACK_MAX_MS) {
            Move_To(RACE_BOOT_RIGHT_TARGET_X_CM, RACE_BOOT_RIGHT_TARGET_Y_CM);
            s_boot_step = RACE_BOOT_STEP_RIGHT_MOVING;
            s_arrive_count = 0U;
            s_state_ts_ms = g_sys_ms;
        }
        return;

    case RACE_BOOT_STEP_RIGHT_MOVING:
        if (Race_IsNearCm(RACE_BOOT_RIGHT_TARGET_X_CM,
                          RACE_BOOT_RIGHT_TARGET_Y_CM,
                          RACE_BOOT_MOVE_TOLERANCE_CM)) {
            if (s_arrive_count < 255U) s_arrive_count++;
        } else s_arrive_count = 0U;
        if (s_arrive_count >= RACE_BOOT_MOVE_STABLE_COUNT ||
            (uint32_t)(g_sys_ms - s_state_ts_ms) >= RACE_BOOT_RIGHT_MAX_MS) {
            Race_BootArrived0205();
        }
        return;

    case RACE_BOOT_STEP_DIRECT_0205_MOVING:
        if (Race_IsNearCm(RACE_BOOT_0205_X_CM, RACE_BOOT_0205_Y_CM,
                          RACE_BOOT_MOVE_TOLERANCE_CM)) {
            if (s_arrive_count < 255U) s_arrive_count++;
        } else s_arrive_count = 0U;
        if (s_arrive_count >= RACE_BOOT_MOVE_STABLE_COUNT ||
            (uint32_t)(g_sys_ms - s_state_ts_ms) >= RACE_BOOT_DIRECT_MAX_MS) {
            Race_BootArrived0205();
        }
        return;

    case RACE_BOOT_STEP_0205_SETTLE:
        Race_StopMotion();
        if ((uint32_t)(g_sys_ms - s_state_ts_ms) >= RACE_0205_SETTLE_MS) {
            s_boot_step = RACE_BOOT_STEP_0205_ALIGN_JUDGE_START;
            s_state_ts_ms = 0U;
        }
        return;

    case RACE_BOOT_STEP_0205_ALIGN_JUDGE_START: {
        FineAdjust_JudgeStartResult_t start_result;
        Race_StopMotion();
        if (s_state_ts_ms != 0U &&
            (uint32_t)(g_sys_ms - s_state_ts_ms) < RACE_RETRY_QUICK_MS) return;
        start_result = FineAdjust_JudgeStart(
            FA_JUDGE_CALLER_RACE_0205, RACE_BOOT_GRID_R, RACE_BOOT_GRID_C);
        if (start_result == FA_JUDGE_START_ACCEPTED) {
            s_boot_step = RACE_BOOT_STEP_0205_ALIGN_JUDGE_WAIT;
        } else {
            Race_Handle0205JudgeFailure("视觉判断模块忙或拒绝启动");
        }
        return;
    }

    case RACE_BOOT_STEP_0205_ALIGN_JUDGE_WAIT: {
        FineAdjust_JudgeState_t state = FineAdjust_JudgeGetState();
        if (state != FA_JUDGE_STATE_DONE && state != FA_JUDGE_STATE_FAILED) return;
        if (!FineAdjust_JudgeTakeResult(FA_JUDGE_CALLER_RACE_0205,
                                        &s_boot_judge_result)) {
            Race_Handle0205JudgeFailure("无法领取视觉判断结果");
            return;
        }
        if (s_boot_judge_result.result == FA_JUDGE_NO_ADJUST) {
            if (s_boot_judge_result.visual_row == RACE_BOOT_GRID_R &&
                s_boot_judge_result.visual_col == RACE_BOOT_GRID_C &&
                Race_IsFinitePosition(s_boot_judge_result.visual_x_cm,
                                      s_boot_judge_result.visual_y_cm)) {
                s_boot_step = RACE_BOOT_STEP_0205_ALIGN_ODOM_CALIB;
            } else {
                Race_Handle0205JudgeFailure("居中结果的格坐标或视觉坐标无效");
            }
        } else if (s_boot_judge_result.result == FA_JUDGE_NEED_ADJUST) {
            if (s_boot_fine_rounds < RACE_0205_FINE_MAX_ROUNDS) {
                snprintf(line, sizeof(line),
                         "[赛]0205未居中 | 差(%.2f,%.2f)cm，开始第%u次微调\r\n",
                         s_boot_judge_result.error_x_cm,
                         s_boot_judge_result.error_y_cm,
                         (unsigned int)(s_boot_fine_rounds + 1U));
                WirelessUart_WriteString(line);
                s_boot_step = RACE_BOOT_STEP_0205_ALIGN_MOVE_START;
            } else {
                Race_BootProceedToMap("微调达到次数上限仍未居中");
            }
        } else if (s_boot_judge_result.result == FA_JUDGE_TARGET_MISMATCH) {
            Race_Handle0205JudgeFailure("视觉识别格与0205不一致");
        } else {
            Race_Handle0205JudgeFailure("三帧坐标无有效结果");
        }
        return;
    }

    case RACE_BOOT_STEP_0205_ALIGN_MOVE_START: {
        FineMove_Command_t command;
        FineMove_StartResult_t start_result;
        command.target_row = RACE_BOOT_GRID_R;
        command.target_col = RACE_BOOT_GRID_C;
        command.delta_x_cm = s_boot_judge_result.error_x_cm;
        command.delta_y_cm = s_boot_judge_result.error_y_cm;
        start_result = FineMove_Start(FINE_MOVE_OWNER_RACE_0205, &command);
        if (start_result == FINE_MOVE_START_ACCEPTED) {
            s_boot_fine_rounds++;
            s_boot_step = RACE_BOOT_STEP_0205_ALIGN_MOVE_WAIT;
        } else {
            Race_Handle0205JudgeFailure("微调控制模块拒绝启动");
        }
        return;
    }

    case RACE_BOOT_STEP_0205_ALIGN_MOVE_WAIT: {
        FineMove_State_t state = FineMove_GetState();
        if (state != FINE_MOVE_STATE_DONE && state != FINE_MOVE_STATE_FAILED) return;
        if (!FineMove_TakeResult(FINE_MOVE_OWNER_RACE_0205,
                                 &s_boot_move_result) ||
            !s_boot_move_result.success) {
            Race_Handle0205JudgeFailure("微调运动失败");
            return;
        }
        s_boot_judge_retry = 0U;
        s_state_ts_ms = 0U;
        snprintf(line, sizeof(line), "[赛]0205第%u次微调完成，重新确认\r\n",
                 (unsigned int)s_boot_fine_rounds);
        WirelessUart_WriteString(line);
        s_boot_step = RACE_BOOT_STEP_0205_ALIGN_JUDGE_START;
        return;
    }

    case RACE_BOOT_STEP_0205_ALIGN_ODOM_CALIB: {
        float old_x;
        float old_y;
        Race_StopMotion();
        __disable_irq();
        old_x = g_odom.x_cm;
        old_y = g_odom.y_cm;
        __enable_irq();
        Odometry_Set_CM(s_boot_judge_result.visual_x_cm,
                        s_boot_judge_result.visual_y_cm);
        snprintf(line, sizeof(line),
                 "[赛]0205对标完成 | %s视觉(%.2f,%.2f) 里程(%.2f,%.2f)->(%.2f,%.2f)\r\n",
                 s_boot_fine_rounds ? "微调后 " : "",
                 s_boot_judge_result.visual_x_cm,
                 s_boot_judge_result.visual_y_cm,
                 old_x, old_y, s_boot_judge_result.visual_x_cm,
                 s_boot_judge_result.visual_y_cm);
        WirelessUart_WriteString(line);
        Race_ClearMapFlag();
        s_boot_map_request_retry = 0U;
        s_state_ts_ms = 0U;
        s_boot_step = RACE_BOOT_STEP_MAP_REQUEST;
        return;
    }

    case RACE_BOOT_STEP_MAP_REQUEST: {
        VisionRequest_StartResult_t start_result;
        Race_StopMotion();
        if (s_state_ts_ms != 0U &&
            (uint32_t)(g_sys_ms - s_state_ts_ms) <
                Race_RetryDelay(s_boot_map_request_retry)) return;
        Race_ClearMapFlag();
        start_result = VisionRequest_StartMapAt(
            VISION_REQUEST_OWNER_RACE_0205,
            RACE_BOOT_GRID_R, RACE_BOOT_GRID_C);
        if (start_result == VISION_REQUEST_START_ACCEPTED) {
            s_state_ts_ms = g_sys_ms;
            s_boot_step = RACE_BOOT_STEP_MAP_WAIT;
        } else if (start_result == VISION_REQUEST_START_BUSY) {
            s_state_ts_ms = g_sys_ms;
            WirelessUart_WriteString(
                "[赛]启动地图模块忙，等待后重试且不消耗地图次数\r\n");
        } else {
            Race_ScheduleBootMapRetry("地图请求格或事务启动被拒绝");
        }
        return;
    }

    case RACE_BOOT_STEP_MAP_WAIT: {
        VisionRequest_Status_t status = VisionRequest_GetStatus();
        if (VisionRequest_GetOwner() != VISION_REQUEST_OWNER_RACE_0205 ||
            (uint32_t)(g_sys_ms - s_state_ts_ms) >
                RACE_VISION_TRANSACTION_MAX_MS) {
            Race_ReleaseVisionOwner(VISION_REQUEST_OWNER_RACE_0205);
            Race_ScheduleBootMapRetry("地图事务丢失或总等待超时");
            return;
        }
        if (status == VISION_REQUEST_DONE) {
            if (!VisionRequest_TakeMapResult(VISION_REQUEST_OWNER_RACE_0205,
                                             &s_boot_map_result)) {
                Race_ScheduleBootMapRetry("无法领取地图结果");
            } else if (!Race_IsMissionMapValid(&s_boot_map_result)) {
                Race_ScheduleBootMapRetry("任务地图内容无效");
            } else {
                Race_PublishMap(s_boot_map_result.final_grid);
                s_boot_step = RACE_BOOT_STEP_START_STAGE;
            }
        } else if (status == VISION_REQUEST_FAILED) {
            (void)VisionRequest_Release(VISION_REQUEST_OWNER_RACE_0205);
            Race_ScheduleBootMapRetry("三帧地图请求失败");
        }
        return;
    }

    case RACE_BOOT_STEP_START_STAGE:
        s_boot_step = RACE_BOOT_STEP_IDLE;
        Race_StartStage(s_current_stage, 0U);
        return;

    case RACE_BOOT_STEP_IDLE:
    default:
        return;
    }
}

static void Race_StartReturnHome(uint8_t stage)
{
    s_current_stage = stage;
    Race_StopMotion();
    Logic_Set_GameMode(GAME_MODE_IDLE);
    Nav_ForceReset();
    Race_ResetHomeContext();
    s_home_after_action = (stage == 1U) ?
        RACE_HOME_AFTER_START_STAGE2 :
        ((stage == 2U) ? RACE_HOME_AFTER_START_STAGE3 :
                         RACE_HOME_AFTER_FINISH);
    s_home_hold_required =
        (s_finish_forced_home || stage == 3U) ? 1U : 0U;
    Race_ResetStallWatchdog(0U);
    Return_Home_StartFixedOrder();
    if (stage == 1U) s_race_order_state = RACE_ORDER_STAGE1_RETURN_HOME;
    else if (stage == 2U) s_race_order_state = RACE_ORDER_STAGE2_RETURN_HOME;
    else s_race_order_state = RACE_ORDER_STAGE3_RETURN_HOME;
    WirelessUart_WriteString("[赛]直接返回起点\r\n");
}

void Race_StartFallbackHome(uint8_t stage, const char *reason)
{
    char line[384];
    char reason_copy[160];
    Race_Order_State_t trigger_race_state = s_race_order_state;
    int trigger_nav_state = Nav_Get_StateCode();
    Logic_Stage2_State_t trigger_stage2_state = Logic_Stage2_GetState();

    if (s_fallback_home_active) {
        snprintf(line, sizeof(line),
                 "[赛][保底返航] 忽略重复接管 | 原关卡=%u 当前race_state=%d 原因=%s\r\n",
                 (unsigned int)s_fallback_stage,
                 (int)s_race_order_state, s_fallback_reason);
        WirelessUart_WriteString(line);
        return;
    }
    if (stage < 1U || stage > 3U) stage = s_current_stage;
    if (stage < 1U || stage > 3U) stage = 3U;
    snprintf(reason_copy, sizeof(reason_copy), "%s",
             reason != NULL ? reason : "未提供故障原因");

    Race_StopMotion();
    Logic_Stage2_Stop();
    Logic_Set_GameMode(GAME_MODE_IDLE);
    Nav_ForceReset();
    Race_ResetRaceTransactions();
    Return_Home_Stop();
    Race_ResetFinishContext();
    Race_ResetHomeContext();

    s_current_stage = stage;
    s_fallback_home_active = 1U;
    s_fallback_stage = stage;
    snprintf(s_fallback_reason, sizeof(s_fallback_reason), "%s",
             reason_copy);
    s_home_after_action = (stage == 1U) ?
        RACE_HOME_AFTER_START_STAGE2 :
        ((stage == 2U) ? RACE_HOME_AFTER_START_STAGE3 :
                         RACE_HOME_AFTER_FINISH);
    s_home_hold_required = 1U;
    s_finish_forced_home = 1U;
    Nav_Set_StopAfterFirstSegment(0U);
    Nav_Set_AutoReturnOnStageComplete(0U);
    g_nav_mode_enabled = 0U;
    Race_ResetStallWatchdog(0U);

    Return_Home_StartFixedOrder();
    if (stage == 1U) s_race_order_state = RACE_ORDER_STAGE1_RETURN_HOME;
    else if (stage == 2U) s_race_order_state = RACE_ORDER_STAGE2_RETURN_HOME;
    else s_race_order_state = RACE_ORDER_STAGE3_RETURN_HOME;

    snprintf(line, sizeof(line),
             "[赛][保底返航] 第%u关无法继续 | trigger_race_state=%d trigger_nav_state=%d trigger_stage2_state=%d 原因=%s | 返回发车区后停车3秒并执行视觉复核\r\n",
             (unsigned int)stage, (int)trigger_race_state,
             trigger_nav_state, (int)trigger_stage2_state,
             s_fallback_reason);
    WirelessUart_WriteString(line);
}

static void Race_BeginFinishVerify(uint8_t stage)
{
    uint8_t row;
    uint8_t col;

    s_current_stage = stage;
    if (Race_GetCurrentCell(&row, &col)) {
        s_finish_request_valid = 1U;
        s_finish_request_row = row;
        s_finish_request_col = col;
    } else {
        s_finish_request_valid = 0U;
    }

    Race_StopMotion();
    Nav_ForceReset();
    Race_ReleaseVisionOwner(VISION_REQUEST_OWNER_RACE_FINISH);
    Race_ClearMapFlag();
    s_finish_map_request_retry = 0U;
    s_finish_pos_request_retry = 0U;
    s_finish_step = RACE_FINISH_STEP_MAP_START;
    s_state_ts_ms = 0U;
    if (stage == 1U) s_race_order_state = RACE_ORDER_STAGE1_FINISH_VERIFY;
    else s_race_order_state = RACE_ORDER_STAGE2_FINISH_VERIFY;
}

static void Race_ProcessFinishMap(
    const char map[MAP_ROWS][MAP_COLS],
    const Map_FrameSummary_t *summary,
    const char *source)
{
    uint8_t empty;
    char line[320];

    if (map == NULL || summary == NULL) return;
    empty = Race_IsTaskMapEmpty(map, NULL);
    snprintf(line, sizeof(line),
             "[赛]第%u关完成复核第%u轮 | 来源=%s 地图%s "
             "车%u 箱%u 目标%u 炸弹%u\r\n",
             (unsigned int)s_current_stage,
             (unsigned int)(s_finish_retry_used ? 2U : 1U),
             source != NULL ? source : "FUSED",
             empty ? "为空" : "仍有任务元素",
             (unsigned int)summary->car_count,
             (unsigned int)summary->box_count,
             (unsigned int)summary->target_count,
             (unsigned int)summary->bomb_count);
    WirelessUart_WriteString(line);

    if (empty) {
        s_finish_forced_home = 0U;
        Race_StartReturnHome(s_current_stage);
        return;
    }
    if (s_finish_retry_used) {
        s_finish_forced_home = 1U;
        Race_StartReturnHome(s_current_stage);
        return;
    }

    memcpy(s_finish_map_snapshot, map, sizeof(s_finish_map_snapshot));
    s_finish_map_valid = 1U;
    if (!Race_FindUniqueCar(s_finish_map_snapshot,
                            &s_finish_map_car_row,
                            &s_finish_map_car_col) &&
        !Race_OdomToCell(&s_finish_map_car_row,
                         &s_finish_map_car_col)) {
        s_finish_map_car_row = RACE_BOOT_GRID_R;
        s_finish_map_car_col = RACE_BOOT_GRID_C;
    }
    snprintf(line, sizeof(line),
             "[赛]第%u关首次复核地图非空 | 粗格(%02u,%02u) "
             "C数量=%u，随后请求高精度坐标；C歧义不触发返航\r\n",
             (unsigned int)s_current_stage,
             (unsigned int)s_finish_map_car_row,
             (unsigned int)s_finish_map_car_col,
             (unsigned int)summary->car_count);
    WirelessUart_WriteString(line);
    s_finish_pos_request_retry = 0U;
    s_state_ts_ms = 0U;
    s_finish_step = RACE_FINISH_STEP_RETRY_POS_START;
}

static void Race_ScheduleFinishMapRetry(const char *reason)
{
    char line[320];
    if (s_finish_map_request_retry < 255U) s_finish_map_request_retry++;
    if (s_finish_map_request_retry >= RACE_FINISH_MAP_RETRY_MAX) {
        char cached[MAP_ROWS][MAP_COLS];
        Map_SnapshotInfo_t info;
        Map_FrameSummary_t summary;
        if (Map_GetCachedSnapshot(cached, &info) &&
            Map_SummarizeGrid(cached, &summary)) {
            snprintf(line, sizeof(line),
                     "[赛]完成复核融合重试耗尽，采用最后结构合法帧 "
                     "frame=%lu age=%lums\r\n",
                     (unsigned long)info.frame_count,
                     (unsigned long)info.age_ms);
            WirelessUart_WriteString(line);
            Race_ProcessFinishMap(cached, &summary, "LAST_FRAME");
            return;
        }
        snprintf(line, sizeof(line),
                 "[赛]第%u关完成复核地图请求耗尽 | %u/%u 原因=%s\r\n",
                 (unsigned int)s_current_stage,
                 (unsigned int)s_finish_map_request_retry,
                 (unsigned int)RACE_FINISH_MAP_RETRY_MAX,
                 reason != NULL ? reason : "-");
        WirelessUart_WriteString(line);
        Race_StartFallbackHome(s_current_stage,
                               "关卡完成复核完全没有可用地图");
        return;
    }
    Race_StopMotion();
    s_state_ts_ms = g_sys_ms;
    s_finish_step = RACE_FINISH_STEP_MAP_START;
    snprintf(line, sizeof(line),
             "[赛]第%u关完成复核第%u轮 | 地图重试%u/%u 等待%lums 原因=%s\r\n",
             (unsigned int)s_current_stage,
             (unsigned int)(s_finish_retry_used ? 2U : 1U),
             (unsigned int)s_finish_map_request_retry,
             (unsigned int)RACE_FINISH_MAP_RETRY_MAX,
             (unsigned long)Race_RetryDelay(s_finish_map_request_retry), reason);
    WirelessUart_WriteString(line);
}

static void Race_RestartCurrentStage(void)
{
    char line[320];

    if (!s_finish_map_valid) {
        Race_StartReturnHome(s_current_stage);
        return;
    }
    Race_PublishMap(s_finish_map_snapshot);
    s_finish_retry_used = 1U;
    snprintf(line, sizeof(line),
             "[赛]第%u关完成复核失败 | 重新发布保存地图并重启本关，重试1/1\r\n",
             (unsigned int)s_current_stage);
    WirelessUart_WriteString(line);
    Race_StartStage(s_current_stage, 1U);
}

static void Race_ScheduleFinishPositionRetry(const char *reason)
{
    char line[320];
    if (s_finish_pos_request_retry < 255U) s_finish_pos_request_retry++;
    snprintf(line, sizeof(line),
             "[赛]终点坐标复核重试%u/%u | 原因=%s\r\n",
             (unsigned int)s_finish_pos_request_retry,
             (unsigned int)RACE_POSITION_RETRY_MAX,
             reason != NULL ? reason : "-");
    WirelessUart_WriteString(line);
    if (s_finish_pos_request_retry >= RACE_POSITION_RETRY_MAX) {
        WirelessUart_WriteString("[赛]终点坐标复核重试耗尽，保留里程计并用保存地图重试\r\n");
        s_finish_step = RACE_FINISH_STEP_RETRY_RESTART;
    } else {
        s_state_ts_ms = g_sys_ms;
        s_finish_step = RACE_FINISH_STEP_RETRY_POS_START;
    }
}

static void Race_UpdateFinishVerify(void)
{
    char line[320];

    switch (s_finish_step) {
    case RACE_FINISH_STEP_MAP_START: {
        VisionRequest_StartResult_t start_result;
        Race_StopMotion();
        if (s_state_ts_ms != 0U &&
            (uint32_t)(g_sys_ms - s_state_ts_ms) <
                Race_RetryDelay(s_finish_map_request_retry)) return;
        if (!s_finish_request_valid) {
            s_finish_request_valid = Race_GetCurrentCell(
                &s_finish_request_row, &s_finish_request_col);
            if (!s_finish_request_valid) {
                s_finish_request_row = RACE_BOOT_GRID_R;
                s_finish_request_col = RACE_BOOT_GRID_C;
                s_finish_request_valid = 1U;
            }
        }
        if (s_finish_map_request_retry >= RACE_RETRY_QUICK_LIMIT) {
            s_finish_request_row = RACE_BOOT_GRID_R;
            s_finish_request_col = RACE_BOOT_GRID_C;
        }
        Race_ClearMapFlag();
        start_result = VisionRequest_StartMapAt(
            VISION_REQUEST_OWNER_RACE_FINISH,
            s_finish_request_row, s_finish_request_col);
        if (start_result == VISION_REQUEST_START_ACCEPTED) {
            s_state_ts_ms = g_sys_ms;
            s_finish_step = RACE_FINISH_STEP_MAP_WAIT;
        } else if (start_result == VISION_REQUEST_START_BUSY) {
            s_state_ts_ms = g_sys_ms;
            WirelessUart_WriteString(
                "[赛]完成复核地图模块忙，等待后重试且不消耗次数\r\n");
        } else {
            Race_ScheduleFinishMapRetry("地图请求模块忙或拒绝启动");
        }
        return;
    }

    case RACE_FINISH_STEP_MAP_WAIT: {
        VisionRequest_Status_t status = VisionRequest_GetStatus();
        if (VisionRequest_GetOwner() != VISION_REQUEST_OWNER_RACE_FINISH ||
            (uint32_t)(g_sys_ms - s_state_ts_ms) >
                RACE_VISION_TRANSACTION_MAX_MS) {
            Race_ReleaseVisionOwner(VISION_REQUEST_OWNER_RACE_FINISH);
            Race_ScheduleFinishMapRetry("完成复核地图事务丢失或总等待超时");
            return;
        }
        if (status == VISION_REQUEST_DONE) {
            Map_FrameSummary_t summary;
            if (!VisionRequest_TakeMapResult(VISION_REQUEST_OWNER_RACE_FINISH,
                                             &s_finish_map_result) ||
                 !s_finish_map_result.success ||
                !Map_SummarizeGrid(s_finish_map_result.final_grid,
                                   &summary)) {
                Race_ScheduleFinishMapRetry("无法领取有效地图结果");
                return;
            }
            Race_ProcessFinishMap(s_finish_map_result.final_grid,
                                  &summary, "FUSED");
        } else if (status == VISION_REQUEST_FAILED) {
            (void)VisionRequest_Release(VISION_REQUEST_OWNER_RACE_FINISH);
            Race_ScheduleFinishMapRetry("三帧地图请求失败");
        }
        return;
    }

    case RACE_FINISH_STEP_RETRY_POS_START: {
        VisionRequest_StartResult_t start_result;
        Race_StopMotion();
        if (s_state_ts_ms != 0U &&
            (uint32_t)(g_sys_ms - s_state_ts_ms) < RACE_RETRY_QUICK_MS) return;
        start_result = VisionRequest_StartPositionAt(
            VISION_REQUEST_OWNER_RACE_FINISH,
            s_finish_map_car_row, s_finish_map_car_col);
        if (start_result == VISION_REQUEST_START_ACCEPTED) {
            s_state_ts_ms = g_sys_ms;
            s_finish_step = RACE_FINISH_STEP_RETRY_POS_WAIT;
        } else {
            Race_ScheduleFinishPositionRetry("坐标请求模块忙或拒绝启动");
        }
        return;
    }

    case RACE_FINISH_STEP_RETRY_POS_WAIT: {
        VisionRequest_Status_t status = VisionRequest_GetStatus();
        if (VisionRequest_GetOwner() != VISION_REQUEST_OWNER_RACE_FINISH ||
            (uint32_t)(g_sys_ms - s_state_ts_ms) >
                RACE_VISION_TRANSACTION_MAX_MS) {
            Race_ReleaseVisionOwner(VISION_REQUEST_OWNER_RACE_FINISH);
            Race_ScheduleFinishPositionRetry("终点坐标事务丢失或总等待超时");
            return;
        }
        if (status == VISION_REQUEST_DONE) {
            if (!VisionRequest_TakePositionResult(
                    VISION_REQUEST_OWNER_RACE_FINISH,
                    &s_finish_position_result) ||
                !s_finish_position_result.success ||
                s_finish_position_result.final_grid_x != s_finish_map_car_row ||
                s_finish_position_result.final_grid_y != s_finish_map_car_col ||
                !Race_IsFinitePosition(s_finish_position_result.final_x_cm,
                                       s_finish_position_result.final_y_cm)) {
                Race_ScheduleFinishPositionRetry("坐标结果无效或所属格不一致");
            } else {
                s_finish_step = RACE_FINISH_STEP_RETRY_ODOM_CALIB;
            }
        } else if (status == VISION_REQUEST_FAILED) {
            (void)VisionRequest_Release(VISION_REQUEST_OWNER_RACE_FINISH);
            Race_ScheduleFinishPositionRetry("三帧坐标请求失败");
        }
        return;
    }

    case RACE_FINISH_STEP_RETRY_ODOM_CALIB: {
        float old_x;
        float old_y;
        Race_StopMotion();
        __disable_irq();
        old_x = g_odom.x_cm;
        old_y = g_odom.y_cm;
        __enable_irq();
        Odometry_Set_CM(s_finish_position_result.final_x_cm,
                        s_finish_position_result.final_y_cm);
        snprintf(line, sizeof(line),
                 "[赛]终点坐标校准 | 里程(%.2f,%.2f)->(%.2f,%.2f)\r\n",
                 old_x, old_y,
                 s_finish_position_result.final_x_cm,
                 s_finish_position_result.final_y_cm);
        WirelessUart_WriteString(line);
        s_finish_step = RACE_FINISH_STEP_RETRY_RESTART;
        return;
    }

    case RACE_FINISH_STEP_RETRY_RESTART:
        Race_RestartCurrentStage();
        return;

    case RACE_FINISH_STEP_IDLE:
    default:
        return;
    }
}

static uint8_t Race_HomePositionValid(
    const VisionPosition_ThreeFrameResult_t *result)
{
    Departure_Zone_VisualPose_t pose;
    Departure_Zone_Task_t task;

    if (result == NULL || !result->success ||
        !Race_IsFinitePosition(result->final_x_cm, result->final_y_cm)) return 0U;
    memset(&pose, 0, sizeof(pose));
    pose.valid = 1U;
    pose.coarse_row = (int8_t)result->final_grid_x;
    pose.coarse_col = (int8_t)result->final_grid_y;
    pose.visual_grid_row = result->final_x_grid;
    pose.visual_grid_col = result->final_y_grid;
    if (!Departure_Zone_Action_BuildTask(&pose, &task)) return 0U;
    return (task.zone == DZ_ZONE_1) ? 1U : 0U;
}

void Race_CompleteHomeHandoff(void)
{
    Race_HomeAfterAction_t action = s_home_after_action;
    uint8_t source_stage = s_current_stage;
    int handoff_state = (int)s_race_order_state;
    char handoff_reason[160];
    char line[320];

    snprintf(handoff_reason, sizeof(handoff_reason), "%s",
             Race_HomeHandoffReason());

    Race_ReleaseVisionOwner(VISION_REQUEST_OWNER_RACE_HOME);
    s_home_step = RACE_HOME_STEP_IDLE;
    s_home_after_action = RACE_HOME_AFTER_NONE;
    s_home_hold_required = 0U;
    s_fallback_home_active = 0U;
    s_fallback_stage = 0U;
    memset(s_fallback_reason, 0, sizeof(s_fallback_reason));

    if (action == RACE_HOME_AFTER_START_STAGE2) {
        snprintf(line, sizeof(line),
                 "[赛]继续启动第二关 | 来源关卡=%u handoff_state=%d 原因=%s\r\n",
                 (unsigned int)source_stage, handoff_state, handoff_reason);
        WirelessUart_WriteString(line);
        Race_StartBootTo0205(2U, RACE_ORDER_BOOT_TO_0205_STAGE2);
    } else if (action == RACE_HOME_AFTER_START_STAGE3) {
        snprintf(line, sizeof(line),
                 "[赛]继续启动第三关 | 来源关卡=%u handoff_state=%d 原因=%s\r\n",
                 (unsigned int)source_stage, handoff_state, handoff_reason);
        WirelessUart_WriteString(line);
        Race_StartBootTo0205(3U, RACE_ORDER_BOOT_TO_0205_STAGE3);
    } else if (action == RACE_HOME_AFTER_FINISH) {
        snprintf(line, sizeof(line),
                 "[赛]第三关返航交接完成，比赛结束 | handoff_state=%d 原因=%s\r\n",
                 handoff_state, handoff_reason);
        WirelessUart_WriteString(line);
        Race_Finish();
    } else {
        WirelessUart_WriteString(
            "[赛]返航交接动作缺失，按安全策略结束比赛\r\n");
        Race_Finish();
    }
}

static void Race_ScheduleHomePositionRetry(const char *reason)
{
    char line[320];
    if (s_home_pos_request_retry < 255U) s_home_pos_request_retry++;
    snprintf(line, sizeof(line),
             "[赛]发车区视觉复核重试%u/%u | 原因=%s\r\n",
             (unsigned int)s_home_pos_request_retry,
             (unsigned int)RACE_POSITION_RETRY_MAX,
             reason != NULL ? reason : "-");
    WirelessUart_WriteString(line);
    if (s_home_pos_request_retry >= RACE_POSITION_RETRY_MAX) {
        snprintf(line, sizeof(line),
                 "[赛]发车区视觉复核耗尽，保留返程里程并继续交接 | 第%u关 race_state=%d 原因=%s\r\n",
                 (unsigned int)s_current_stage, (int)s_race_order_state,
                 reason != NULL ? reason : "-");
        WirelessUart_WriteString(line);
        Race_CompleteHomeHandoff();
    } else {
        s_state_ts_ms = g_sys_ms;
        s_home_step = RACE_HOME_STEP_POS_START;
    }
}

static void Race_UpdateHomeHandoff(void)
{
    char line[512];

    switch (s_home_step) {
    case RACE_HOME_STEP_FORCED_HOLD:
        Race_StopMotion();
        if ((uint32_t)(g_sys_ms - s_state_ts_ms) >= RACE_FORCED_HOME_HOLD_MS) {
            snprintf(line, sizeof(line),
                     "[赛]发车区强制停车3秒完成 | 第%u关 race_state=%d 原因=%s\r\n",
                     (unsigned int)s_current_stage, (int)s_race_order_state,
                     Race_HomeHandoffReason());
            WirelessUart_WriteString(line);
            s_home_step = RACE_HOME_STEP_POS_START;
            s_home_pos_request_retry = 0U;
            s_state_ts_ms = 0U;
        }
        return;

    case RACE_HOME_STEP_POS_START: {
        VisionRequest_StartResult_t start_result;
        Race_StopMotion();
        if (s_state_ts_ms != 0U &&
            (uint32_t)(g_sys_ms - s_state_ts_ms) < RACE_RETRY_QUICK_MS) return;
        if (!Departure_Zone_Action_GetTask(DZ_ZONE_1, &s_home_zone_task)) {
            Race_ScheduleHomePositionRetry("发车区没有可用校准格");
            return;
        }
        start_result = VisionRequest_StartPositionAt(
            VISION_REQUEST_OWNER_RACE_HOME,
            (uint8_t)s_home_zone_task.anchor.x,
            (uint8_t)s_home_zone_task.anchor.y);
        if (start_result == VISION_REQUEST_START_ACCEPTED) {
            snprintf(line, sizeof(line),
                     "[赛]开始发车区视觉复核 | 第%u关 race_state=%d 重试=%u/%u 原因=%s\r\n",
                     (unsigned int)s_current_stage, (int)s_race_order_state,
                     (unsigned int)s_home_pos_request_retry,
                     (unsigned int)RACE_POSITION_RETRY_MAX,
                     Race_HomeHandoffReason());
            WirelessUart_WriteString(line);
            s_state_ts_ms = g_sys_ms;
            s_home_step = RACE_HOME_STEP_POS_WAIT;
        } else {
            Race_ScheduleHomePositionRetry("坐标请求模块忙或拒绝启动");
        }
        return;
    }

    case RACE_HOME_STEP_POS_WAIT: {
        VisionRequest_Status_t status = VisionRequest_GetStatus();
        if (VisionRequest_GetOwner() != VISION_REQUEST_OWNER_RACE_HOME ||
            (uint32_t)(g_sys_ms - s_state_ts_ms) >
                RACE_VISION_TRANSACTION_MAX_MS) {
            Race_ReleaseVisionOwner(VISION_REQUEST_OWNER_RACE_HOME);
            Race_ScheduleHomePositionRetry(
                "发车区视觉事务丢失或总等待超时");
            return;
        }
        if (status == VISION_REQUEST_DONE) {
            if (!VisionRequest_TakePositionResult(VISION_REQUEST_OWNER_RACE_HOME,
                                                  &s_home_position_result) ||
                !Race_HomePositionValid(&s_home_position_result)) {
                Race_ScheduleHomePositionRetry("视觉坐标不在发车区");
            } else {
                s_home_step = RACE_HOME_STEP_POS_ODOM_CALIB;
            }
        } else if (status == VISION_REQUEST_FAILED) {
            (void)VisionRequest_Release(VISION_REQUEST_OWNER_RACE_HOME);
            Race_ScheduleHomePositionRetry("三帧坐标请求失败");
        }
        return;
    }

    case RACE_HOME_STEP_POS_ODOM_CALIB: {
        float old_x;
        float old_y;
        Race_StopMotion();
        __disable_irq();
        old_x = g_odom.x_cm;
        old_y = g_odom.y_cm;
        __enable_irq();
        Odometry_Set_CM(s_home_position_result.final_x_cm,
                        s_home_position_result.final_y_cm);
        snprintf(line, sizeof(line),
                 "[赛]发车区视觉校准完成 | 第%u关 race_state=%d 格(%.3f,%.3f) 坐标(%.2f,%.2f) 里程(%.2f,%.2f)->(%.2f,%.2f) 原因=%s\r\n",
                 (unsigned int)s_current_stage, (int)s_race_order_state,
                 s_home_position_result.final_x_grid,
                 s_home_position_result.final_y_grid,
                 s_home_position_result.final_x_cm,
                 s_home_position_result.final_y_cm,
                 old_x, old_y,
                 s_home_position_result.final_x_cm,
                 s_home_position_result.final_y_cm,
                 Race_HomeHandoffReason());
        WirelessUart_WriteString(line);
        Race_CompleteHomeHandoff();
        return;
    }

    case RACE_HOME_STEP_IDLE:
    default:
        return;
    }
}

static void Race_Finish(void)
{
    Race_StopMotion();
    Logic_Stage2_Stop();
    Logic_Set_GameMode(GAME_MODE_IDLE);
    Nav_ForceReset();
    Race_ResetRaceTransactions();
    Return_Home_Stop();
    Race_ResetFinishContext();
    Race_ResetHomeContext();
    Race_ResetStallWatchdog(0U);
    Nav_Set_StopAfterFirstSegment(0U);
    Nav_Set_AutoReturnOnStageComplete(1U);
    Nav_Set_BombPriorityEnable(STAGE3_BOMB_FIRST_ENABLE);
    s_race_order_state = RACE_ORDER_FINISHED;
    WirelessUart_WriteString("[赛]比赛流程已安全结束\r\n");
}

static void Race_UpdateReturnHome(void)
{
    ReturnHome_State_t state = Return_Home_GetState();

    if (state == RH_PLANNING || state == RH_FOLLOWING) {
        Return_Home_Update();
        state = Return_Home_GetState();
    }
    if (state == RH_ARRIVED) {
        Return_Home_Stop();
        Race_StopMotion();
        if (s_fallback_home_active) {
            char line[320];
            snprintf(line, sizeof(line),
                     "[赛]保底返航到达发车区 | 第%u关 race_state=%d 原因=%s\r\n",
                     (unsigned int)s_fallback_stage,
                     (int)s_race_order_state, s_fallback_reason);
            WirelessUart_WriteString(line);
        } else {
            WirelessUart_WriteString("[赛]正常返航到达发车区\r\n");
        }

        if (s_home_hold_required) {
            char line[320];
            snprintf(line, sizeof(line),
                     "[赛]发车区强制停车3秒 | 第%u关 race_state=%d 原因=%s，停车结束后执行视觉复核\r\n",
                     (unsigned int)s_current_stage, (int)s_race_order_state,
                     Race_HomeHandoffReason());
            WirelessUart_WriteString(line);
            s_home_step = RACE_HOME_STEP_FORCED_HOLD;
            s_state_ts_ms = g_sys_ms;
        } else {
            WirelessUart_WriteString(
                "[赛]返航到达发车区，开始视觉复核交接\r\n");
            s_home_step = RACE_HOME_STEP_POS_START;
            s_state_ts_ms = 0U;
        }
        s_home_pos_request_retry = 0U;
        if (s_home_after_action == RACE_HOME_AFTER_START_STAGE2) {
            s_race_order_state = RACE_ORDER_HOME_TO_STAGE2;
        } else if (s_home_after_action == RACE_HOME_AFTER_START_STAGE3) {
            s_race_order_state = RACE_ORDER_HOME_TO_STAGE3;
        } else {
            s_race_order_state = RACE_ORDER_HOME_TO_FINISH;
        }
    } else if (state == RH_FAILED) {
        if (s_return_home_retry < RACE_RETURN_HOME_RETRY_MAX) {
            s_return_home_retry++;
            WirelessUart_WriteString(
                "[赛]返回发车区失败，执行有界直接返程重试\r\n");
            Return_Home_Stop();
            Return_Home_StartFixedOrder();
        } else {
            WirelessUart_WriteString(
                "[赛]返回发车区重试耗尽，按安全策略结束比赛\r\n");
            Race_Finish();
        }
    }
}

void Logic_RaceOrder_Init(void)
{
    s_race_order_state = RACE_ORDER_WAIT_START;
    s_boot_step = RACE_BOOT_STEP_IDLE;
    s_current_stage = 0U;
    s_boot_handoff_done = 0U;
    s_arrive_count = 0U;
    s_state_ts_ms = 0U;
    Race_ResetFinishContext();
    Race_ResetHomeContext();
    Race_ResetBootContext();
    Race_ResetStallWatchdog(0U);
    Nav_Set_StopAfterFirstSegment(0U);
}

Race_Order_State_t Logic_RaceOrder_GetState(void)
{
    return s_race_order_state;
}

uint8_t Logic_RaceOrder_IsActive(void)
{
    return (s_race_order_state != RACE_ORDER_WAIT_START &&
            s_race_order_state != RACE_ORDER_FINISHED) ? 1U : 0U;
}

uint8_t Logic_RaceOrder_BootHandoffDone(void)
{
    return s_boot_handoff_done;
}

void Logic_RaceOrder_StopForManual(void)
{
    Race_ResetRaceTransactions();
    Logic_Stage2_Stop();
    Logic_Set_GameMode(GAME_MODE_IDLE);
    Nav_ForceReset();
    Return_Home_Stop();
    s_boot_step = RACE_BOOT_STEP_IDLE;
    s_finish_step = RACE_FINISH_STEP_IDLE;
    s_home_step = RACE_HOME_STEP_IDLE;
    s_home_after_action = RACE_HOME_AFTER_NONE;
    s_home_hold_required = 0U;
    s_fallback_home_active = 0U;
    s_fallback_stage = 0U;
    memset(s_fallback_reason, 0, sizeof(s_fallback_reason));
    Race_ResetStallWatchdog(0U);
    s_race_order_state = RACE_ORDER_FINISHED;
}

void Logic_RaceOrder_Update(void)
{
    if (!Race_Flow_IsFixedOrder()) return;

    switch (s_race_order_state) {
    case RACE_ORDER_WAIT_START:
        g_nav_mode_enabled = 0U;
        if (!App_IMU660RA_IsCalibrated() || !App_IMU_IsStartRequested()) return;
        WirelessUart_WriteString("[赛]比赛流程启动\r\n");
        Race_StartBootTo0205(1U, RACE_ORDER_BOOT_TO_0205_STAGE1);
        return;

    case RACE_ORDER_BOOT_TO_0205_STAGE1:
    case RACE_ORDER_BOOT_TO_0205_STAGE2:
    case RACE_ORDER_BOOT_TO_0205_STAGE3:
        Race_UpdateBootTo0205();
        return;

    case RACE_ORDER_STAGE1_RUNNING: {
        int mission_status;
        if (Race_UpdateStuckRecovery(1U)) return;
        Logic_Global_Update();
#if RACE_TEST_STOP_AFTER_STAGE1_FIRST_SEGMENT
        if (Nav_Get_FirstSegmentDone()) {
            Race_StopMotion();
            Nav_ForceReset();
            s_race_order_state = RACE_ORDER_STAGE1_FIRST_SEGMENT_HOLD;
            WirelessUart_WriteString(
                "[赛]测试模式：第一关首段完成，保持停车\r\n");
            return;
        }
#endif
        mission_status = Nav_Get_Mission_Status();
        if (mission_status == 1) {
            Race_BeginFinishVerify(1U);
        } else if (mission_status < 0) {
            Race_StartFallbackHome(
                1U, Race_NavFailureText(Nav_Get_Mission_FailReason()));
        } else {
            (void)Race_CheckStageStallWatchdog(1U);
        }
        return;
    }

    case RACE_ORDER_STAGE1_FIRST_SEGMENT_HOLD:
        return;

    case RACE_ORDER_STAGE1_FINISH_VERIFY:
    case RACE_ORDER_STAGE2_FINISH_VERIFY:
        Race_UpdateFinishVerify();
        return;

    case RACE_ORDER_STAGE1_RETURN_HOME:
    case RACE_ORDER_STAGE2_RETURN_HOME:
    case RACE_ORDER_STAGE3_RETURN_HOME:
        Race_UpdateReturnHome();
        return;

    case RACE_ORDER_HOME_TO_STAGE2:
    case RACE_ORDER_HOME_TO_STAGE3:
    case RACE_ORDER_HOME_TO_FINISH:
        Race_UpdateHomeHandoff();
        return;

    case RACE_ORDER_STAGE2_RUNNING:
        if (Race_UpdateStuckRecovery(2U)) return;
        Logic_Global_Update();
        if (Logic_Stage2_GetResult() == STAGE2_RESULT_SUCCESS) {
            Race_BeginFinishVerify(2U);
        } else if (Logic_Stage2_GetResult() == STAGE2_RESULT_INCOMPLETE &&
                   Logic_Stage2_IsTerminal()) {
            Race_StartFallbackHome(2U,
                                    Logic_Stage2_GetFailureReason());
        } else {
            (void)Race_CheckStageStallWatchdog(2U);
        }
        return;

    case RACE_ORDER_STAGE3_RUNNING:
        if (Race_UpdateStuckRecovery(3U)) return;
        Logic_Global_Update();
        if (Logic_Stage2_GetResult() == STAGE2_RESULT_SUCCESS) {
            WirelessUart_WriteString("[赛]第三关完成，返回起点\r\n");
            Race_StartReturnHome(3U);
        } else if (Logic_Stage2_GetResult() == STAGE2_RESULT_INCOMPLETE &&
                   Logic_Stage2_IsTerminal()) {
            Race_StartFallbackHome(3U,
                                    Logic_Stage2_GetFailureReason());
        } else {
            (void)Race_CheckStageStallWatchdog(3U);
        }
        return;

    case RACE_ORDER_STAGE2_INCOMPLETE:
        Race_StartFallbackHome(2U, "兼容状态进入第二关INCOMPLETE");
        return;

    case RACE_ORDER_STAGE3_INCOMPLETE:
        Race_StartFallbackHome(3U, "兼容状态进入第三关INCOMPLETE");
        return;

    case RACE_ORDER_FINISHED:
    default:
        g_nav_mode_enabled = 0U;
        return;
    }
}
