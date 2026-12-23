#ifndef _NAV_ALIGN_MODEL_H_
#define _NAV_ALIGN_MODEL_H_

#include "img_handle.h"

#include <stdint.h>

#define MAX_CONSECUTIVE_SKIP 1U

typedef enum
{
    NAV_ALIGN_DIR_X_POS = 0,
    NAV_ALIGN_DIR_X_NEG,
    NAV_ALIGN_DIR_Y_POS,
    NAV_ALIGN_DIR_Y_NEG,
    NAV_ALIGN_DIR_UNKNOWN
} Nav_AlignDirection_t;

typedef enum
{
    NAV_ALIGN_WP_NORMAL = 0,
    NAV_ALIGN_WP_MANDATORY,
    NAV_ALIGN_WP_FORBIDDEN,
    NAV_ALIGN_WP_TASK_KEYPOINT
} Nav_AlignWaypointClass_t;

typedef enum
{
    NAV_ALIGN_DECISION_FULL = 0,
    NAV_ALIGN_DECISION_PASS_FORCE_NEXT
} Nav_AlignDecision_t;

#define NAV_ALIGN_REASON_NONE               0UL
#define NAV_ALIGN_REASON_ARRIVE             (1UL << 0)
#define NAV_ALIGN_REASON_LONG_SEGMENT       (1UL << 1)
#define NAV_ALIGN_REASON_FUTURE_LONG        (1UL << 2)
#define NAV_ALIGN_REASON_TASK_KEYPOINT      (1UL << 3)
#define NAV_ALIGN_REASON_PUSH               (1UL << 4)
#define NAV_ALIGN_REASON_RUNTIME_ABNORMAL   (1UL << 5)
#define NAV_ALIGN_REASON_MODEL_LIMIT        (1UL << 6)
#define NAV_ALIGN_REASON_FORCE_NEXT         (1UL << 7)
#define NAV_ALIGN_REASON_VISION_FORBIDDEN   (1UL << 8)
#define NAV_ALIGN_REASON_LOW_RISK_PASS      (1UL << 9)
#define NAV_ALIGN_REASON_NEXT_UNAVAILABLE   (1UL << 10)
#define NAV_ALIGN_REASON_INVALID_DATA       (1UL << 11)
#define NAV_ALIGN_REASON_NO_PREV_ALIGN      (1UL << 12)
#define NAV_ALIGN_REASON_CURRENT_THRESHOLD  (1UL << 13)
#define NAV_ALIGN_REASON_NEXT_THRESHOLD     (1UL << 14)
#define NAV_ALIGN_REASON_FUTURE_PUSH        (1UL << 15)

typedef struct
{
    Point_t start;
    Point_t end;

    Nav_AlignDirection_t direction;

    uint8_t length_cells;
    float length_cm;

    uint8_t is_long_segment;
    uint8_t axis_switch_at_end;
    uint8_t is_push_segment;
    uint8_t is_task_segment;

    uint8_t target_is_final;
    uint8_t target_is_vision_forbidden;
} Nav_AlignSegment_t;

typedef struct
{
    float wheel_error_integral;
    float yaw_correction_integral;
    float arrival_speed_sum;
    float actual_move_time_ms;
    float expected_move_time_ms;
    float time_abnormal_ratio;

    uint8_t runtime_abnormal;
    uint8_t push_or_contact_detected;
} Nav_AlignRuntimeFeature_t;

typedef struct
{
    float predicted_error_cm;

    float distance_x_pos_cm;
    float distance_x_neg_cm;
    float distance_y_pos_cm;
    float distance_y_neg_cm;

    uint8_t start_count;
    uint8_t full_stop_count;
    uint8_t axis_switch_count;

    float high_speed_distance_cm;
    float push_distance_cm;

    float wheel_error_integral;
    float yaw_correction_integral;
    float time_abnormal_penalty;

    uint8_t consecutive_skip;
    uint8_t force_next_align;

    int last_align_index;
    int skipped_waypoint_index;
} Nav_AlignErrorState_t;

typedef struct
{
    float dir_k[4];

    float start_penalty_cm;
    float stop_penalty_cm;
    float axis_switch_penalty_cm;
    float pass_waypoint_penalty_cm;

    float high_speed_k;
    float push_k;
    float wheel_error_k;
    float yaw_error_k;
    float time_abnormal_k;

    float pass_threshold_cm;
    float hard_threshold_cm;

    uint8_t max_consecutive_skip;
    uint8_t long_segment_cells;

    /* Runtime guard thresholds; kept with all other model parameters. */
    float wheel_error_abnormal_limit;
    float yaw_error_abnormal_limit;
    float arrival_speed_abnormal_limit;
    float time_abnormal_ratio_limit;
    float segment_timeout_ms;
} Nav_AlignModelParam_t;

typedef struct
{
    Nav_AlignDecision_t decision;

    float predicted_current_cm;
    float predicted_next_cm;

    uint32_t reason_mask;

    int current_index;
    int forced_align_index;
} Nav_AlignDecisionResult_t;

/*
 * The navigation layer owns task and vision semantics.  These callbacks let
 * preprocessing reuse that single source of truth instead of duplicating it.
 */
typedef uint8_t (*Nav_AlignPathPointQuery_t)(
    const PathResult_t *path,
    int waypoint_index);

typedef uint8_t (*Nav_AlignPathSegmentQuery_t)(
    const PathResult_t *path,
    int target_index);

void Nav_AlignModel_Init(void);

void Nav_AlignModel_SetPathQueryCallbacks(
    Nav_AlignPathPointQuery_t vision_forbidden_query,
    Nav_AlignPathPointQuery_t task_keypoint_query,
    Nav_AlignPathSegmentQuery_t push_segment_query,
    Nav_AlignPathSegmentQuery_t task_segment_query);

void Nav_AlignModel_ResetForNewPath(
    const PathResult_t *path);

void Nav_AlignModel_OnSegmentStart(
    int target_index);

void Nav_AlignModel_UpdateRuntime(
    const Nav_AlignRuntimeFeature_t *runtime);

Nav_AlignDecisionResult_t
Nav_AlignModel_EvaluateWaypoint(
    int target_index);

void Nav_AlignModel_OnWaypointPassed(
    int target_index);

/* Called only for the first valid fused coordinate before any fine move. */
void Nav_AlignModel_OnFirstVisual(
    int target_index,
    float odom_before_x_cm,
    float odom_before_y_cm,
    float visual_x_cm,
    float visual_y_cm);

void Nav_AlignModel_OnAlignSuccess(
    int target_index,
    float odom_before_x_cm,
    float odom_before_y_cm,
    float visual_x_cm,
    float visual_y_cm);

void Nav_AlignModel_OnAlignFailed(
    int target_index);

void Nav_AlignModel_OnPathCancelled(void);

#endif
