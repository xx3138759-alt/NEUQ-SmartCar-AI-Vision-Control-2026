#include "zf_common_headfile.h"
#include "Fine_Move_Control.h"
#include "App_Control.h"
#include "App_Odometry.h"
#include "App_IMU660RA.h"
#include "mecanum_config.h"

#include <math.h>
#include <string.h>

extern volatile uint32_t g_sys_ms;

static FineMove_State_t s_state = FINE_MOVE_STATE_IDLE;
static FineMove_Owner_t s_owner = FINE_MOVE_OWNER_NONE;
static FineMove_Result_t s_result;

static uint32_t s_start_ms = 0U;
static float s_target_odom_x_cm = 0.0f;
static float s_target_odom_y_cm = 0.0f;

static uint8_t FineMove_IsFinite(float value)
{
    return (!isnan(value) && !isinf(value)) ? 1U : 0U;
}

static uint8_t FineMove_IsValidOwner(FineMove_Owner_t owner)
{
    return (owner > FINE_MOVE_OWNER_NONE &&
            owner <= FINE_MOVE_OWNER_RACE_0205) ? 1U : 0U;
}

static void FineMove_ResetInternal(void)
{
    s_state = FINE_MOVE_STATE_IDLE;
    s_owner = FINE_MOVE_OWNER_NONE;
    s_start_ms = 0U;
    s_target_odom_x_cm = 0.0f;
    s_target_odom_y_cm = 0.0f;
    memset(&s_result, 0, sizeof(s_result));
}

static void FineMove_ReadOdom(float *x_cm, float *y_cm)
{
    float x = 0.0f;
    float y = 0.0f;

    __disable_irq();
    x = g_odom.x_cm;
    y = g_odom.y_cm;
    __enable_irq();

    if (x_cm != NULL) *x_cm = x;
    if (y_cm != NULL) *y_cm = y;
}

static float FineMove_DistanceToTarget(float odom_x_cm, float odom_y_cm)
{
    float err_x = s_target_odom_x_cm - odom_x_cm;
    float err_y = s_target_odom_y_cm - odom_y_cm;

    return sqrtf(err_x * err_x + err_y * err_y);
}

static void FineMove_Finish(uint8_t success,
                            FineMove_FailReason_t fail_reason)
{
    float final_x_cm = 0.0f;
    float final_y_cm = 0.0f;

    /*
     * Stop only the position task owned by this FineMove transaction.
     * No odometry write is performed here.
     */
    Move_Stop();
    FineMove_ReadOdom(&final_x_cm, &final_y_cm);

    s_result.success = success ? 1U : 0U;
    s_result.fail_reason = fail_reason;
    s_result.final_odom_x_cm = final_x_cm;
    s_result.final_odom_y_cm = final_y_cm;
    s_result.actual_dx_cm =
        final_x_cm - s_result.start_odom_x_cm;
    s_result.actual_dy_cm =
        final_y_cm - s_result.start_odom_y_cm;
    s_result.remaining_odom_error_cm =
        FineMove_DistanceToTarget(final_x_cm, final_y_cm);
    s_result.elapsed_ms =
        (uint32_t)(g_sys_ms - s_start_ms);

    s_state = success ?
        FINE_MOVE_STATE_DONE :
        FINE_MOVE_STATE_FAILED;
}

void FineMove_Init(void)
{
    FineMove_ResetInternal();
}

FineMove_StartResult_t FineMove_Start(
    FineMove_Owner_t owner,
    const FineMove_Command_t *command)
{
    float start_x_cm;
    float start_y_cm;
    float distance_cm;
    float lock_yaw_deg;
    uint32_t now_ms;

    if (!FineMove_IsValidOwner(owner)) {
        return FINE_MOVE_START_BAD_OWNER;
    }

    if (s_state != FINE_MOVE_STATE_IDLE) {
        return FINE_MOVE_START_BUSY;
    }

    if (command == NULL) {
        return FINE_MOVE_START_BAD_COMMAND;
    }

    if (command->target_row >= MAP_ROWS ||
        command->target_col >= MAP_COLS) {
        return FINE_MOVE_START_BAD_TARGET;
    }

    if (!FineMove_IsFinite(command->delta_x_cm) ||
        !FineMove_IsFinite(command->delta_y_cm)) {
        return FINE_MOVE_START_BAD_OFFSET;
    }

    distance_cm = sqrtf(
        command->delta_x_cm * command->delta_x_cm +
        command->delta_y_cm * command->delta_y_cm);

    if (!FineMove_IsFinite(distance_cm) ||
        distance_cm < FINE_MOVE_MIN_DISTANCE_CM) {
        return FINE_MOVE_START_BAD_OFFSET;
    }

    /*
     * The judge module has already confirmed that the vehicle belongs to
     * the requested target cell. A displacement above this limit normally
     * means a bad coordinate, wrong sign, wrong cell or stale result.
     */
    if (distance_cm > FINE_MOVE_MAX_DISTANCE_CM) {
        return FINE_MOVE_START_OFFSET_TOO_LARGE;
    }

    if (!App_IMU660RA_IsCalibrated()) {
        return FINE_MOVE_START_IMU_NOT_READY;
    }

    FineMove_ReadOdom(&start_x_cm, &start_y_cm);

    if (!FineMove_IsFinite(start_x_cm) ||
        !FineMove_IsFinite(start_y_cm)) {
        return FINE_MOVE_START_BAD_COMMAND;
    }

    if (Chassis_GetYawMode() == CHASSIS_YAW_LOCK) {
        lock_yaw_deg = Chassis_GetYawTarget();
    } else {
        lock_yaw_deg = App_IMU660RA_GetYawDeg();
    }

    if (!FineMove_IsFinite(lock_yaw_deg)) {
        return FINE_MOVE_START_IMU_NOT_READY;
    }

    now_ms = g_sys_ms;

    memset(&s_result, 0, sizeof(s_result));
    s_owner = owner;
    s_start_ms = now_ms;

    s_result.target_row = command->target_row;
    s_result.target_col = command->target_col;
    s_result.requested_dx_cm = command->delta_x_cm;
    s_result.requested_dy_cm = command->delta_y_cm;
    s_result.start_odom_x_cm = start_x_cm;
    s_result.start_odom_y_cm = start_y_cm;
    s_result.target_odom_x_cm =
        start_x_cm + command->delta_x_cm;
    s_result.target_odom_y_cm =
        start_y_cm + command->delta_y_cm;
    s_result.locked_yaw_deg = lock_yaw_deg;
    s_result.fail_reason = FINE_MOVE_FAIL_NONE;

    s_target_odom_x_cm = s_result.target_odom_x_cm;
    s_target_odom_y_cm = s_result.target_odom_y_cm;

    /*
     * Clear the preceding waypoint position task first, then restore the
     * locked heading and start the new relative correction.
     */
    Move_Stop();
    Chassis_SetYawLock(lock_yaw_deg);

    s_state = FINE_MOVE_STATE_MOVING;

    /*
     * Fine adjustment also uses the verified minimum-speed + short-move
     * planner. Without it, the position loop can command a speed below the
     * chassis' usable low-speed region and the vehicle may not move.
     */
    Move_To_WithMinSpeed(
        s_target_odom_x_cm,
        s_target_odom_y_cm);

    return FINE_MOVE_START_ACCEPTED;
}

void FineMove_Update(void)
{
    float control_target_x_cm;
    float control_target_y_cm;
    float odom_x_cm;
    float odom_y_cm;
    float control_err_x_cm;
    float control_err_y_cm;
    float control_dist_cm;
    float own_remaining_cm;
    uint8_t position_active;
    uint32_t elapsed_ms;

    if (s_state != FINE_MOVE_STATE_MOVING) {
        return;
    }

    Control_GetPositionDebug(
        &control_target_x_cm,
        &control_target_y_cm,
        &odom_x_cm,
        &odom_y_cm,
        &control_err_x_cm,
        &control_err_y_cm,
        &control_dist_cm,
        &position_active);

    (void)control_err_x_cm;
    (void)control_err_y_cm;
    (void)control_dist_cm;

    if (!FineMove_IsFinite(control_target_x_cm) ||
        !FineMove_IsFinite(control_target_y_cm) ||
        !FineMove_IsFinite(odom_x_cm) ||
        !FineMove_IsFinite(odom_y_cm)) {
        FineMove_Finish(
            0U,
            FINE_MOVE_FAIL_RUNTIME_INVALID);
        return;
    }

    /*
     * Another module called Move_To() while FineMove owned the motion.
     * Do not report success using somebody else's target.
     */
    if (fabsf(control_target_x_cm - s_target_odom_x_cm) >
            FINE_MOVE_TARGET_MATCH_TOL_CM ||
        fabsf(control_target_y_cm - s_target_odom_y_cm) >
            FINE_MOVE_TARGET_MATCH_TOL_CM) {
        FineMove_Finish(
            0U,
            FINE_MOVE_FAIL_TARGET_OVERRIDDEN);
        return;
    }

    own_remaining_cm =
        FineMove_DistanceToTarget(odom_x_cm, odom_y_cm);

    if (!FineMove_IsFinite(own_remaining_cm)) {
        FineMove_Finish(
            0U,
            FINE_MOVE_FAIL_RUNTIME_INVALID);
        return;
    }

    /*
     * Use the same arrival tolerance as the position controller.
     * This only means the odometry-relative motion is complete.
     * The caller must run a fresh visual judge afterwards.
     */
    if (own_remaining_cm <= g_pos_param.dist_tolerance) {
        FineMove_Finish(
            1U,
            FINE_MOVE_FAIL_NONE);
        return;
    }

    elapsed_ms =
        (uint32_t)(g_sys_ms - s_start_ms);

    if (elapsed_ms > FINE_MOVE_TIMEOUT_MS) {
        FineMove_Finish(
            0U,
            FINE_MOVE_FAIL_TIMEOUT);
        return;
    }

    if (position_active == 0U) {
        FineMove_Finish(
            0U,
            FINE_MOVE_FAIL_POSITION_INACTIVE);
    }
}

FineMove_State_t FineMove_GetState(void)
{
    return s_state;
}

FineMove_Owner_t FineMove_GetOwner(void)
{
    return s_owner;
}

uint8_t FineMove_IsBusy(void)
{
    return (s_state == FINE_MOVE_STATE_MOVING) ? 1U : 0U;
}

uint8_t FineMove_GetSnapshot(FineMove_Snapshot_t *out)
{
    float current_x_cm;
    float current_y_cm;

    if (out == NULL) {
        return 0U;
    }

    FineMove_ReadOdom(&current_x_cm, &current_y_cm);

    memset(out, 0, sizeof(*out));
    out->state = s_state;
    out->owner = s_owner;
    out->fail_reason = s_result.fail_reason;
    out->target_row = s_result.target_row;
    out->target_col = s_result.target_col;
    out->requested_dx_cm = s_result.requested_dx_cm;
    out->requested_dy_cm = s_result.requested_dy_cm;
    out->start_odom_x_cm = s_result.start_odom_x_cm;
    out->start_odom_y_cm = s_result.start_odom_y_cm;
    out->target_odom_x_cm = s_result.target_odom_x_cm;
    out->target_odom_y_cm = s_result.target_odom_y_cm;
    out->current_odom_x_cm = current_x_cm;
    out->current_odom_y_cm = current_y_cm;
    out->locked_yaw_deg = s_result.locked_yaw_deg;

    if (s_state == FINE_MOVE_STATE_IDLE) {
        out->remaining_odom_error_cm = 0.0f;
        out->elapsed_ms = 0U;
    } else if (s_state == FINE_MOVE_STATE_MOVING) {
        out->remaining_odom_error_cm =
            FineMove_DistanceToTarget(
                current_x_cm,
                current_y_cm);
        out->elapsed_ms =
            (uint32_t)(g_sys_ms - s_start_ms);
    } else {
        out->remaining_odom_error_cm =
            s_result.remaining_odom_error_cm;
        out->elapsed_ms = s_result.elapsed_ms;
    }

    return 1U;
}

uint8_t FineMove_TakeResult(
    FineMove_Owner_t owner,
    FineMove_Result_t *out)
{
    if (out == NULL ||
        owner != s_owner ||
        (s_state != FINE_MOVE_STATE_DONE &&
         s_state != FINE_MOVE_STATE_FAILED)) {
        return 0U;
    }

    *out = s_result;
    FineMove_ResetInternal();
    return 1U;
}

uint8_t FineMove_Cancel(FineMove_Owner_t owner)
{
    if (s_state != FINE_MOVE_STATE_MOVING ||
        owner != s_owner) {
        return 0U;
    }

    FineMove_Finish(
        0U,
        FINE_MOVE_FAIL_CANCELLED);
    return 1U;
}

uint8_t FineMove_Release(FineMove_Owner_t owner)
{
    if (owner != s_owner ||
        (s_state != FINE_MOVE_STATE_DONE &&
         s_state != FINE_MOVE_STATE_FAILED)) {
        return 0U;
    }

    FineMove_ResetInternal();
    return 1U;
}
