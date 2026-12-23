#include "Nav_AlignModel.h"

#include "App_Debug.h"
#include "Driver_Uart.h"
#include "mecanum_config.h"

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/*
 * First vehicle-calibration seed values.  They are intentionally small but
 * non-zero and conservative.  They must be calibrated from ALIGN_VERIFY logs;
 * this version never changes them online.
 */
static const Nav_AlignModelParam_t s_param = {
    {0.0060f, 0.0060f, 0.0070f, 0.0070f},
    0.18f,             /* start_penalty_cm */
    0.15f,             /* stop_penalty_cm */
    0.25f,             /* axis_switch_penalty_cm */
    0.35f,             /* pass_waypoint_penalty_cm */
    0.0030f,           /* high_speed_k */
    0.0120f,           /* push_k */
    0.0200f,           /* wheel_error_k */
    0.1500f,           /* yaw_error_k */
    0.5000f,           /* time_abnormal_k */
    1.50f,             /* pass_threshold_cm */
    3.00f,             /* hard_threshold_cm */
    MAX_CONSECUTIVE_SKIP,
    4U,                /* long_segment_cells */
    20.0f,             /* wheel_error_abnormal_limit (cm integral) */
    0.50f,             /* yaw_error_abnormal_limit (rad integral) */
    180.0f,            /* four-wheel arrival speed sum (cm/s) */
    1.60f,             /* actual/expected time ratio */
    10000.0f           /* absolute segment timeout (ms) */
};

static PathResult_t s_path;
static Nav_AlignSegment_t s_segments[MAX_PATH_LEN];
static Nav_AlignWaypointClass_t s_waypoint_class[MAX_PATH_LEN];
static int s_next_alignable[MAX_PATH_LEN];
static uint8_t s_segment_accounted[MAX_PATH_LEN];

static Nav_AlignPathPointQuery_t s_vision_forbidden_query;
static Nav_AlignPathPointQuery_t s_task_keypoint_query;
static Nav_AlignPathSegmentQuery_t s_push_segment_query;
static Nav_AlignPathSegmentQuery_t s_task_segment_query;

static Nav_AlignErrorState_t s_error_state;
static Nav_AlignRuntimeFeature_t s_current_runtime;
static Nav_AlignDecisionResult_t s_last_decision;

static float s_base_error_cm;
static float s_committed_wheel_error;
static float s_committed_yaw_error;
static float s_committed_time_penalty;
static float s_last_arrival_speed_sum;
static float s_verify_predicted_cm;

static int s_current_segment_target = -1;
static int s_first_visual_target = -1;
static int s_failed_accounted_index = -1;
static int s_verify_target_index = -1;
static uint8_t s_path_valid;
static uint8_t s_continue_after_pass;
static uint8_t s_runtime_abnormal_sticky;
static uint8_t s_push_or_contact_sticky;
static uint8_t s_verify_armed;

static uint8_t Nav_AlignFloatInvalid(float value)
{
    return (isnan(value) || isinf(value)) ? 1U : 0U;
}

static uint8_t Nav_AlignPointValid(Point_t point)
{
    return (point.row >= 0 && point.row < GRID_ROWS &&
            point.col >= 0 && point.col < GRID_COLS) ? 1U : 0U;
}

static uint8_t Nav_AlignDirectionIsX(Nav_AlignDirection_t direction)
{
    return (direction == NAV_ALIGN_DIR_X_POS ||
            direction == NAV_ALIGN_DIR_X_NEG) ? 1U : 0U;
}

static const char *Nav_AlignDirectionText(Nav_AlignDirection_t direction)
{
    switch (direction) {
        case NAV_ALIGN_DIR_X_POS: return "X+";
        case NAV_ALIGN_DIR_X_NEG: return "X-";
        case NAV_ALIGN_DIR_Y_POS: return "Y+";
        case NAV_ALIGN_DIR_Y_NEG: return "Y-";
        case NAV_ALIGN_DIR_UNKNOWN:
        default: return "UNKNOWN";
    }
}

static Nav_AlignDirection_t Nav_AlignGetDirection(Point_t start, Point_t end)
{
    if (start.col == end.col && start.row < end.row) {
        return NAV_ALIGN_DIR_X_POS;
    }
    if (start.col == end.col && start.row > end.row) {
        return NAV_ALIGN_DIR_X_NEG;
    }
    if (start.row == end.row && start.col < end.col) {
        return NAV_ALIGN_DIR_Y_POS;
    }
    if (start.row == end.row && start.col > end.col) {
        return NAV_ALIGN_DIR_Y_NEG;
    }
    return NAV_ALIGN_DIR_UNKNOWN;
}

static void Nav_AlignClearState(void)
{
    memset(&s_path, 0, sizeof(s_path));
    memset(s_segments, 0, sizeof(s_segments));
    memset(s_waypoint_class, 0, sizeof(s_waypoint_class));
    memset(s_segment_accounted, 0, sizeof(s_segment_accounted));
    memset(&s_error_state, 0, sizeof(s_error_state));
    memset(&s_current_runtime, 0, sizeof(s_current_runtime));
    memset(&s_last_decision, 0, sizeof(s_last_decision));

    for (int i = 0; i < MAX_PATH_LEN; i++) {
        s_next_alignable[i] = -1;
    }

    s_error_state.last_align_index = -1;
    s_error_state.skipped_waypoint_index = -1;
    s_last_decision.current_index = -1;
    s_last_decision.forced_align_index = -1;
    s_last_decision.decision = NAV_ALIGN_DECISION_FULL;

    s_base_error_cm = 0.0f;
    s_committed_wheel_error = 0.0f;
    s_committed_yaw_error = 0.0f;
    s_committed_time_penalty = 0.0f;
    s_last_arrival_speed_sum = 0.0f;
    s_verify_predicted_cm = 0.0f;
    s_current_segment_target = -1;
    s_first_visual_target = -1;
    s_failed_accounted_index = -1;
    s_verify_target_index = -1;
    s_path_valid = 0U;
    s_continue_after_pass = 0U;
    s_runtime_abnormal_sticky = 0U;
    s_push_or_contact_sticky = 0U;
    s_verify_armed = 0U;
}

static void Nav_AlignRefreshRuntimeTotals(void)
{
    s_error_state.wheel_error_integral =
        s_committed_wheel_error + s_current_runtime.wheel_error_integral;
    s_error_state.yaw_correction_integral =
        s_committed_yaw_error + s_current_runtime.yaw_correction_integral;
    s_error_state.time_abnormal_penalty =
        s_committed_time_penalty;

    if (s_current_runtime.time_abnormal_ratio > 1.0f) {
        s_error_state.time_abnormal_penalty +=
            s_current_runtime.time_abnormal_ratio - 1.0f;
    }

    s_error_state.predicted_error_cm =
        s_base_error_cm +
        s_param.wheel_error_k * s_error_state.wheel_error_integral +
        s_param.yaw_error_k * s_error_state.yaw_correction_integral +
        s_param.time_abnormal_k * s_error_state.time_abnormal_penalty;
}

static void Nav_AlignCommitCurrentRuntime(void)
{
    s_committed_wheel_error += s_current_runtime.wheel_error_integral;
    s_committed_yaw_error += s_current_runtime.yaw_correction_integral;
    if (s_current_runtime.time_abnormal_ratio > 1.0f) {
        s_committed_time_penalty +=
            s_current_runtime.time_abnormal_ratio - 1.0f;
    }
    memset(&s_current_runtime, 0, sizeof(s_current_runtime));
    s_last_arrival_speed_sum = 0.0f;
    Nav_AlignRefreshRuntimeTotals();
}

static float Nav_AlignSegmentContribution(
    const Nav_AlignSegment_t *segment,
    uint8_t include_start)
{
    float contribution;

    if (segment == NULL ||
        segment->direction > NAV_ALIGN_DIR_Y_NEG ||
        Nav_AlignFloatInvalid(segment->length_cm)) {
        return NAN;
    }

    contribution =
        s_param.dir_k[(int)segment->direction] * segment->length_cm;
    if (include_start) contribution += s_param.start_penalty_cm;
    if (segment->is_long_segment) {
        contribution += s_param.high_speed_k * segment->length_cm;
    }
    if (segment->is_push_segment) {
        contribution += s_param.push_k * segment->length_cm;
    }
    return contribution;
}

static void Nav_AlignAppendReason(char *text, size_t text_size,
                                  const char *reason)
{
    size_t used;

    if (text == NULL || text_size == 0U || reason == NULL) return;
    used = strlen(text);
    if (used >= text_size - 1U) return;
    if (used != 0U) {
        snprintf(text + used, text_size - used, "|");
        used = strlen(text);
    }
    if (used < text_size - 1U) {
        snprintf(text + used, text_size - used, "%s", reason);
    }
}

static void Nav_AlignReasonText(uint32_t reason_mask,
                                char *text, size_t text_size)
{
    if (text == NULL || text_size == 0U) return;
    text[0] = '\0';
    if (reason_mask == NAV_ALIGN_REASON_NONE) {
        snprintf(text, text_size, "NONE");
        return;
    }
    if (reason_mask & NAV_ALIGN_REASON_ARRIVE) Nav_AlignAppendReason(text, text_size, "ARRIVE");
    if (reason_mask & NAV_ALIGN_REASON_LONG_SEGMENT) Nav_AlignAppendReason(text, text_size, "LONG_SEGMENT");
    if (reason_mask & NAV_ALIGN_REASON_FUTURE_LONG) Nav_AlignAppendReason(text, text_size, "FUTURE_LONG");
    if (reason_mask & NAV_ALIGN_REASON_TASK_KEYPOINT) Nav_AlignAppendReason(text, text_size, "TASK_KEYPOINT");
    if (reason_mask & NAV_ALIGN_REASON_PUSH) Nav_AlignAppendReason(text, text_size, "PUSH");
    if (reason_mask & NAV_ALIGN_REASON_FUTURE_PUSH) Nav_AlignAppendReason(text, text_size, "FUTURE_PUSH");
    if (reason_mask & NAV_ALIGN_REASON_RUNTIME_ABNORMAL) Nav_AlignAppendReason(text, text_size, "RUNTIME_ABNORMAL");
    if (reason_mask & NAV_ALIGN_REASON_MODEL_LIMIT) Nav_AlignAppendReason(text, text_size, "MODEL_LIMIT");
    if (reason_mask & NAV_ALIGN_REASON_FORCE_NEXT) Nav_AlignAppendReason(text, text_size, "FORCE_NEXT");
    if (reason_mask & NAV_ALIGN_REASON_VISION_FORBIDDEN) Nav_AlignAppendReason(text, text_size, "VISION_FORBIDDEN");
    if (reason_mask & NAV_ALIGN_REASON_NEXT_UNAVAILABLE) Nav_AlignAppendReason(text, text_size, "NEXT_UNAVAILABLE");
    if (reason_mask & NAV_ALIGN_REASON_INVALID_DATA) Nav_AlignAppendReason(text, text_size, "INVALID_DATA");
    if (reason_mask & NAV_ALIGN_REASON_NO_PREV_ALIGN) Nav_AlignAppendReason(text, text_size, "NO_PREV_ALIGN");
    if (reason_mask & NAV_ALIGN_REASON_CURRENT_THRESHOLD) Nav_AlignAppendReason(text, text_size, "CURRENT_THRESHOLD");
    if (reason_mask & NAV_ALIGN_REASON_NEXT_THRESHOLD) Nav_AlignAppendReason(text, text_size, "NEXT_THRESHOLD");
    if (reason_mask & NAV_ALIGN_REASON_LOW_RISK_PASS) Nav_AlignAppendReason(text, text_size, "LOW_RISK_PASS");
}

static void Nav_AlignLogPath(int index)
{
    char line[256];
    const Nav_AlignSegment_t *segment;

    if (!Debug_Is_Channel_Open(DBG_CH_FSM) ||
        index < 0 || index >= s_path.length) return;

    segment = &s_segments[index];
    snprintf(line, sizeof(line),
             "[ALIGN_PATH] idx=%d cell=(%02d,%02d) dir=%s "
             "len_cells=%u len_cm=%.1f turn=%u final=%u task=%u "
             "vision_forbidden=%u next_alignable=%d\r\n",
             index, segment->end.row, segment->end.col,
             Nav_AlignDirectionText(segment->direction),
             (unsigned int)segment->length_cells,
             segment->length_cm,
             (unsigned int)segment->axis_switch_at_end,
             (unsigned int)segment->target_is_final,
             (unsigned int)(s_waypoint_class[index] == NAV_ALIGN_WP_TASK_KEYPOINT),
             (unsigned int)segment->target_is_vision_forbidden,
             s_next_alignable[index]);
    Debug_Nav_Message(line);
}

static void Nav_AlignLogDecision(const Nav_AlignDecisionResult_t *result)
{
    char line[384];
    char reasons[224];
    Point_t point = {-1, -1};

    if (result == NULL) return;
    Nav_AlignReasonText(result->reason_mask, reasons, sizeof(reasons));
    if (result->current_index >= 0 &&
        result->current_index < s_path.length) {
        point = s_path.points[result->current_index];
    }

    snprintf(line, sizeof(line),
             "[ALIGN_DECISION] idx=%d/%d cell=(%02d,%02d) "
             "pred_current=%.2f pred_next=%.2f skip_count=%u "
             "force_next=%u decision=%s reason=%s forced_align_idx=%d\r\n",
             result->current_index, s_path.length,
             point.row, point.col,
             result->predicted_current_cm,
             result->predicted_next_cm,
             (unsigned int)s_error_state.consecutive_skip,
             (unsigned int)s_error_state.force_next_align,
             result->decision == NAV_ALIGN_DECISION_PASS_FORCE_NEXT ?
                 "PASS_FORCE_NEXT" : "FULL_ALIGN",
             reasons, result->forced_align_index);

    if (Debug_Is_Channel_Open(DBG_CH_FSM)) {
        Debug_Nav_Message(line);
    } else if (result->reason_mask & NAV_ALIGN_REASON_INVALID_DATA) {
        WirelessUart_WriteString(line);
    }
}

void Nav_AlignModel_Init(void)
{
    s_vision_forbidden_query = NULL;
    s_task_keypoint_query = NULL;
    s_push_segment_query = NULL;
    s_task_segment_query = NULL;
    Nav_AlignClearState();
}

void Nav_AlignModel_SetPathQueryCallbacks(
    Nav_AlignPathPointQuery_t vision_forbidden_query,
    Nav_AlignPathPointQuery_t task_keypoint_query,
    Nav_AlignPathSegmentQuery_t push_segment_query,
    Nav_AlignPathSegmentQuery_t task_segment_query)
{
    s_vision_forbidden_query = vision_forbidden_query;
    s_task_keypoint_query = task_keypoint_query;
    s_push_segment_query = push_segment_query;
    s_task_segment_query = task_segment_query;
}

void Nav_AlignModel_ResetForNewPath(const PathResult_t *path)
{
    Nav_AlignPathPointQuery_t vision_query = s_vision_forbidden_query;
    Nav_AlignPathPointQuery_t task_query = s_task_keypoint_query;
    Nav_AlignPathSegmentQuery_t push_query = s_push_segment_query;
    Nav_AlignPathSegmentQuery_t task_segment_query = s_task_segment_query;

    Nav_AlignClearState();
    s_vision_forbidden_query = vision_query;
    s_task_keypoint_query = task_query;
    s_push_segment_query = push_query;
    s_task_segment_query = task_segment_query;

    if (path == NULL || !path->success ||
        path->length <= 0 || path->length > MAX_PATH_LEN ||
        s_vision_forbidden_query == NULL) {
        WirelessUart_WriteString(
            "[ALIGN_MODEL_ERROR] invalid path or missing vision query; force full align\r\n");
        return;
    }

    s_path = *path;
    for (int i = 0; i < s_path.length; i++) {
        Nav_AlignSegment_t *segment = &s_segments[i];
        Point_t end = s_path.points[i];

        if (!Nav_AlignPointValid(end)) {
            WirelessUart_WriteString(
                "[ALIGN_MODEL_ERROR] path point out of map; force full align\r\n");
            Nav_AlignClearState();
            return;
        }

        memset(segment, 0, sizeof(*segment));
        segment->start = (i == 0) ? end : s_path.points[i - 1];
        segment->end = end;
        segment->direction = (i == 0) ? NAV_ALIGN_DIR_UNKNOWN :
            Nav_AlignGetDirection(segment->start, segment->end);
        segment->target_is_final = (i == s_path.length - 1) ? 1U : 0U;
        segment->target_is_vision_forbidden =
            s_vision_forbidden_query(&s_path, i) ? 1U : 0U;

        if (i > 0) {
            int cells;
            if (!Nav_AlignPointValid(segment->start) ||
                segment->direction == NAV_ALIGN_DIR_UNKNOWN) {
                WirelessUart_WriteString(
                    "[ALIGN_MODEL_ERROR] non-orthogonal/zero path segment; force full align\r\n");
                Nav_AlignClearState();
                return;
            }
            cells = abs((int)segment->end.row - (int)segment->start.row) +
                    abs((int)segment->end.col - (int)segment->start.col);
            if (cells <= 0 || cells > 255) {
                Nav_AlignClearState();
                return;
            }
            segment->length_cells = (uint8_t)cells;
            segment->length_cm = (float)cells * GRID_SIZE_CM;
            segment->is_long_segment =
                (segment->length_cells >= s_param.long_segment_cells) ? 1U : 0U;
            segment->is_push_segment =
                (s_push_segment_query != NULL &&
                 s_push_segment_query(&s_path, i)) ? 1U : 0U;
            segment->is_task_segment =
                (s_task_segment_query != NULL &&
                 s_task_segment_query(&s_path, i)) ? 1U : 0U;
        }
    }

    for (int i = 1; i + 1 < s_path.length; i++) {
        Nav_AlignDirection_t incoming = s_segments[i].direction;
        Nav_AlignDirection_t outgoing = s_segments[i + 1].direction;
        s_segments[i].axis_switch_at_end =
            (Nav_AlignDirectionIsX(incoming) !=
             Nav_AlignDirectionIsX(outgoing)) ? 1U : 0U;
    }

    for (int i = 0; i < s_path.length; i++) {
        uint8_t task_keypoint =
            (s_task_keypoint_query != NULL &&
             s_task_keypoint_query(&s_path, i)) ? 1U : 0U;
        uint8_t adjacent_task = s_segments[i].is_push_segment ||
                                s_segments[i].is_task_segment;
        if (i + 1 < s_path.length) {
            adjacent_task = adjacent_task ||
                            s_segments[i + 1].is_push_segment ||
                            s_segments[i + 1].is_task_segment;
        }

        if (s_segments[i].target_is_vision_forbidden) {
            s_waypoint_class[i] = NAV_ALIGN_WP_FORBIDDEN;
        } else if (task_keypoint || adjacent_task) {
            s_waypoint_class[i] = NAV_ALIGN_WP_TASK_KEYPOINT;
        } else if (s_segments[i].target_is_final ||
                   s_segments[i].is_long_segment) {
            s_waypoint_class[i] = NAV_ALIGN_WP_MANDATORY;
        } else {
            s_waypoint_class[i] = NAV_ALIGN_WP_NORMAL;
        }

        for (int j = i + 1; j < s_path.length; j++) {
            if (!s_segments[j].target_is_vision_forbidden) {
                s_next_alignable[i] = j;
                break;
            }
        }
    }

    s_path_valid = 1U;
    for (int i = 0; i < s_path.length; i++) {
        Nav_AlignLogPath(i);
    }
}

void Nav_AlignModel_OnSegmentStart(int target_index)
{
    Nav_AlignSegment_t *segment;
    float contribution;
    uint8_t include_start;

    if (!s_path_valid || target_index <= 0 ||
        target_index >= s_path.length) return;

    if (s_current_segment_target >= 0 &&
        s_current_segment_target != target_index) {
        Nav_AlignCommitCurrentRuntime();
    }
    s_current_segment_target = target_index;
    s_first_visual_target = -1;
    s_failed_accounted_index = -1;

    if (s_segment_accounted[target_index]) {
        s_continue_after_pass = 0U;
        return;
    }

    segment = &s_segments[target_index];
    include_start = s_continue_after_pass ? 0U : 1U;
    s_continue_after_pass = 0U;
    contribution = Nav_AlignSegmentContribution(segment, include_start);
    if (Nav_AlignFloatInvalid(contribution)) {
        s_runtime_abnormal_sticky = 1U;
        return;
    }

    s_base_error_cm += contribution;
    if (include_start && s_error_state.start_count < 255U) {
        s_error_state.start_count++;
    }
    if (segment->is_long_segment) {
        s_error_state.high_speed_distance_cm += segment->length_cm;
    }
    if (segment->is_push_segment) {
        s_error_state.push_distance_cm += segment->length_cm;
    }

    switch (segment->direction) {
        case NAV_ALIGN_DIR_X_POS:
            s_error_state.distance_x_pos_cm += segment->length_cm;
            break;
        case NAV_ALIGN_DIR_X_NEG:
            s_error_state.distance_x_neg_cm += segment->length_cm;
            break;
        case NAV_ALIGN_DIR_Y_POS:
            s_error_state.distance_y_pos_cm += segment->length_cm;
            break;
        case NAV_ALIGN_DIR_Y_NEG:
            s_error_state.distance_y_neg_cm += segment->length_cm;
            break;
        case NAV_ALIGN_DIR_UNKNOWN:
        default:
            s_runtime_abnormal_sticky = 1U;
            break;
    }

    s_segment_accounted[target_index] = 1U;
    Nav_AlignRefreshRuntimeTotals();
}

void Nav_AlignModel_UpdateRuntime(
    const Nav_AlignRuntimeFeature_t *runtime)
{
    float ratio;

    if (!s_path_valid || runtime == NULL) return;
    if (Nav_AlignFloatInvalid(runtime->wheel_error_integral) ||
        Nav_AlignFloatInvalid(runtime->yaw_correction_integral) ||
        Nav_AlignFloatInvalid(runtime->arrival_speed_sum) ||
        Nav_AlignFloatInvalid(runtime->actual_move_time_ms) ||
        Nav_AlignFloatInvalid(runtime->expected_move_time_ms) ||
        Nav_AlignFloatInvalid(runtime->time_abnormal_ratio) ||
        runtime->wheel_error_integral < 0.0f ||
        runtime->yaw_correction_integral < 0.0f ||
        runtime->actual_move_time_ms < 0.0f) {
        s_runtime_abnormal_sticky = 1U;
        return;
    }

    s_current_runtime = *runtime;
    ratio = runtime->time_abnormal_ratio;
    if (ratio <= 0.0f && runtime->expected_move_time_ms > 0.0f) {
        ratio = runtime->actual_move_time_ms / runtime->expected_move_time_ms;
        s_current_runtime.time_abnormal_ratio = ratio;
    }
    s_last_arrival_speed_sum = fabsf(runtime->arrival_speed_sum);

    if (runtime->runtime_abnormal || runtime->push_or_contact_detected ||
        runtime->wheel_error_integral >= s_param.wheel_error_abnormal_limit ||
        runtime->yaw_correction_integral >= s_param.yaw_error_abnormal_limit ||
        (ratio > 0.0f && ratio >= s_param.time_abnormal_ratio_limit) ||
        runtime->actual_move_time_ms >= s_param.segment_timeout_ms) {
        s_runtime_abnormal_sticky = 1U;
    }
    if (runtime->push_or_contact_detected) {
        s_push_or_contact_sticky = 1U;
    }
    Nav_AlignRefreshRuntimeTotals();
}

Nav_AlignDecisionResult_t
Nav_AlignModel_EvaluateWaypoint(int target_index)
{
    Nav_AlignDecisionResult_t result;
    Nav_AlignSegment_t *current = NULL;
    Nav_AlignSegment_t *next = NULL;
    float future_contribution = 0.0f;
    uint32_t mandatory_reasons;

    memset(&result, 0, sizeof(result));
    result.decision = NAV_ALIGN_DECISION_FULL;
    result.current_index = target_index;
    result.forced_align_index = -1;

    if (!s_path_valid || target_index < 0 ||
        target_index >= s_path.length) {
        result.reason_mask = NAV_ALIGN_REASON_INVALID_DATA;
        result.predicted_current_cm = NAN;
        result.predicted_next_cm = NAN;
        s_last_decision = result;
        Nav_AlignLogDecision(&result);
        return result;
    }

    current = &s_segments[target_index];
    Nav_AlignRefreshRuntimeTotals();
    result.predicted_current_cm =
        s_error_state.predicted_error_cm + s_param.stop_penalty_cm;
    result.forced_align_index = s_next_alignable[target_index];

    if (target_index + 1 < s_path.length) {
        next = &s_segments[target_index + 1];
        future_contribution = Nav_AlignSegmentContribution(next, 0U);
        result.predicted_next_cm =
            s_error_state.predicted_error_cm +
            s_param.pass_waypoint_penalty_cm +
            (current->axis_switch_at_end ?
                s_param.axis_switch_penalty_cm : 0.0f) +
            future_contribution;
    } else {
        result.predicted_next_cm = result.predicted_current_cm;
    }

    if (current->target_is_final) {
        result.reason_mask |= NAV_ALIGN_REASON_ARRIVE;
    }
    if (current->is_long_segment) {
        result.reason_mask |= NAV_ALIGN_REASON_LONG_SEGMENT;
    }
    if (s_waypoint_class[target_index] == NAV_ALIGN_WP_TASK_KEYPOINT) {
        result.reason_mask |= NAV_ALIGN_REASON_TASK_KEYPOINT;
    }
    if (current->is_push_segment) {
        result.reason_mask |= NAV_ALIGN_REASON_PUSH;
    }
    if (current->target_is_vision_forbidden) {
        result.reason_mask |= NAV_ALIGN_REASON_VISION_FORBIDDEN;
    }
    /* Straight pass-through speed is intentional.  Only a turn that somehow
     * bypassed the existing corner slow-down guard treats arrival speed as
     * abnormal. */
    if (s_runtime_abnormal_sticky ||
        (current->axis_switch_at_end &&
         s_last_arrival_speed_sum >= s_param.arrival_speed_abnormal_limit)) {
        result.reason_mask |= NAV_ALIGN_REASON_RUNTIME_ABNORMAL;
    }
    if (s_push_or_contact_sticky) {
        result.reason_mask |= NAV_ALIGN_REASON_PUSH;
    }
    if (s_error_state.force_next_align) {
        result.reason_mask |= NAV_ALIGN_REASON_FORCE_NEXT;
    }
    if (s_error_state.consecutive_skip >= s_param.max_consecutive_skip) {
        result.reason_mask |= NAV_ALIGN_REASON_MODEL_LIMIT;
    }
    if (s_error_state.last_align_index < 0 ||
        s_error_state.last_align_index >= target_index) {
        result.reason_mask |= NAV_ALIGN_REASON_NO_PREV_ALIGN;
    }

    if (next == NULL || result.forced_align_index < 0 ||
        result.forced_align_index != target_index + 1) {
        result.reason_mask |= NAV_ALIGN_REASON_NEXT_UNAVAILABLE;
    }
    if (next != NULL) {
        if (next->target_is_vision_forbidden) {
            result.reason_mask |= NAV_ALIGN_REASON_VISION_FORBIDDEN |
                                  NAV_ALIGN_REASON_NEXT_UNAVAILABLE;
        }
        if (next->is_long_segment ||
            next->length_cells >= s_param.long_segment_cells) {
            result.reason_mask |= NAV_ALIGN_REASON_FUTURE_LONG;
        }
        if (next->is_push_segment || next->is_task_segment) {
            result.reason_mask |= NAV_ALIGN_REASON_FUTURE_PUSH |
                                  NAV_ALIGN_REASON_TASK_KEYPOINT;
        }
    }

    if (Nav_AlignFloatInvalid(s_error_state.predicted_error_cm) ||
        Nav_AlignFloatInvalid(result.predicted_current_cm) ||
        Nav_AlignFloatInvalid(result.predicted_next_cm) ||
        Nav_AlignFloatInvalid(future_contribution) ||
        (target_index > 0 && current->direction == NAV_ALIGN_DIR_UNKNOWN)) {
        result.reason_mask |= NAV_ALIGN_REASON_INVALID_DATA;
    }
    if (result.predicted_current_cm >= s_param.pass_threshold_cm) {
        result.reason_mask |= NAV_ALIGN_REASON_CURRENT_THRESHOLD;
    }
    if (result.predicted_next_cm >= s_param.hard_threshold_cm) {
        result.reason_mask |= NAV_ALIGN_REASON_NEXT_THRESHOLD;
    }

    mandatory_reasons = result.reason_mask;
    if (mandatory_reasons == NAV_ALIGN_REASON_NONE &&
        s_waypoint_class[target_index] == NAV_ALIGN_WP_NORMAL) {
        result.decision = NAV_ALIGN_DECISION_PASS_FORCE_NEXT;
        result.reason_mask = NAV_ALIGN_REASON_LOW_RISK_PASS;
    }

    s_last_decision = result;
    Nav_AlignLogDecision(&result);
    return result;
}

void Nav_AlignModel_OnWaypointPassed(int target_index)
{
    Nav_AlignSegment_t *current;

    if (!s_path_valid || target_index < 0 ||
        target_index >= s_path.length - 1) return;

    current = &s_segments[target_index];
    s_base_error_cm += s_param.pass_waypoint_penalty_cm;
    if (current->axis_switch_at_end) {
        s_base_error_cm += s_param.axis_switch_penalty_cm;
        if (s_error_state.axis_switch_count < 255U) {
            s_error_state.axis_switch_count++;
        }
    }
    if (s_error_state.consecutive_skip < 255U) {
        s_error_state.consecutive_skip++;
    }
    s_error_state.force_next_align = 1U;
    s_error_state.skipped_waypoint_index = target_index;
    s_continue_after_pass = 1U;
    s_verify_predicted_cm =
        (s_last_decision.current_index == target_index &&
         !Nav_AlignFloatInvalid(s_last_decision.predicted_next_cm)) ?
        s_last_decision.predicted_next_cm : s_error_state.predicted_error_cm;
    s_verify_target_index = s_next_alignable[target_index];
    s_verify_armed = 1U;
    Nav_AlignRefreshRuntimeTotals();
}

void Nav_AlignModel_OnFirstVisual(
    int target_index,
    float odom_before_x_cm,
    float odom_before_y_cm,
    float visual_x_cm,
    float visual_y_cm)
{
    float actual_dx;
    float actual_dy;
    float actual_dist;
    float prediction_delta;
    char line[384];

    if (!s_path_valid || !s_verify_armed ||
        target_index < 0 || target_index >= s_path.length ||
        target_index != s_verify_target_index ||
        s_first_visual_target == target_index ||
        Nav_AlignFloatInvalid(odom_before_x_cm) ||
        Nav_AlignFloatInvalid(odom_before_y_cm) ||
        Nav_AlignFloatInvalid(visual_x_cm) ||
        Nav_AlignFloatInvalid(visual_y_cm)) {
        return;
    }

    actual_dx = visual_x_cm - odom_before_x_cm;
    actual_dy = visual_y_cm - odom_before_y_cm;
    actual_dist = sqrtf(actual_dx * actual_dx + actual_dy * actual_dy);
    prediction_delta = actual_dist - s_verify_predicted_cm;
    s_first_visual_target = target_index;

    snprintf(line, sizeof(line),
             "[ALIGN_VERIFY] last_align_idx=%d skipped_idx=%d verify_idx=%d "
             "predicted=%.2f odom_before=(%.2f,%.2f) visual=(%.2f,%.2f) "
             "actual_dx=%+.2f actual_dy=%+.2f actual_dist=%.2f "
             "prediction_delta=%+.2f\r\n",
             s_error_state.last_align_index,
             s_error_state.skipped_waypoint_index,
             target_index, s_verify_predicted_cm,
             odom_before_x_cm, odom_before_y_cm,
             visual_x_cm, visual_y_cm,
             actual_dx, actual_dy, actual_dist, prediction_delta);
    if (Debug_Is_Channel_Open(DBG_CH_FSM)) {
        Debug_Nav_Message(line);
    }
}

void Nav_AlignModel_OnAlignSuccess(
    int target_index,
    float odom_before_x_cm,
    float odom_before_y_cm,
    float visual_x_cm,
    float visual_y_cm)
{
    if (!s_path_valid || target_index < 0 ||
        target_index >= s_path.length ||
        Nav_AlignFloatInvalid(odom_before_x_cm) ||
        Nav_AlignFloatInvalid(odom_before_y_cm) ||
        Nav_AlignFloatInvalid(visual_x_cm) ||
        Nav_AlignFloatInvalid(visual_y_cm)) {
        Nav_AlignModel_OnAlignFailed(target_index);
        return;
    }

    s_base_error_cm = 0.0f;
    s_committed_wheel_error = 0.0f;
    s_committed_yaw_error = 0.0f;
    s_committed_time_penalty = 0.0f;
    memset(&s_current_runtime, 0, sizeof(s_current_runtime));

    s_error_state.predicted_error_cm = 0.0f;
    s_error_state.distance_x_pos_cm = 0.0f;
    s_error_state.distance_x_neg_cm = 0.0f;
    s_error_state.distance_y_pos_cm = 0.0f;
    s_error_state.distance_y_neg_cm = 0.0f;
    s_error_state.start_count = 0U;
    s_error_state.full_stop_count = 0U;
    s_error_state.axis_switch_count = 0U;
    s_error_state.high_speed_distance_cm = 0.0f;
    s_error_state.push_distance_cm = 0.0f;
    s_error_state.wheel_error_integral = 0.0f;
    s_error_state.yaw_correction_integral = 0.0f;
    s_error_state.time_abnormal_penalty = 0.0f;
    s_error_state.consecutive_skip = 0U;
    s_error_state.force_next_align = 0U;
    s_error_state.last_align_index = target_index;
    s_error_state.skipped_waypoint_index = -1;

    s_current_segment_target = -1;
    s_failed_accounted_index = -1;
    s_continue_after_pass = 0U;
    s_runtime_abnormal_sticky = 0U;
    s_push_or_contact_sticky = 0U;
    s_verify_armed = 0U;
    s_verify_target_index = -1;
    s_verify_predicted_cm = 0.0f;
    s_last_arrival_speed_sum = 0.0f;
}

void Nav_AlignModel_OnAlignFailed(int target_index)
{
    if (!s_path_valid) return;

    s_error_state.force_next_align = 1U;
    s_runtime_abnormal_sticky = 1U;
    if (s_failed_accounted_index != target_index) {
        s_base_error_cm += s_param.stop_penalty_cm;
        if (s_error_state.full_stop_count < 255U) {
            s_error_state.full_stop_count++;
        }
        s_failed_accounted_index = target_index;
    }
    Nav_AlignRefreshRuntimeTotals();
}

void Nav_AlignModel_OnPathCancelled(void)
{
    Nav_AlignPathPointQuery_t vision_query = s_vision_forbidden_query;
    Nav_AlignPathPointQuery_t task_query = s_task_keypoint_query;
    Nav_AlignPathSegmentQuery_t push_query = s_push_segment_query;
    Nav_AlignPathSegmentQuery_t task_segment_query = s_task_segment_query;

    Nav_AlignClearState();
    s_vision_forbidden_query = vision_query;
    s_task_keypoint_query = task_query;
    s_push_segment_query = push_query;
    s_task_segment_query = task_segment_query;
}
