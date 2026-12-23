#include "Logic_Stage2.h"
#include "Nav_Control.h"
#include "App_Action.h"
#include "App_Posture.h"
#include "App_Orbit.h"
#include "App_Control.h"
#include "Map_Perception.h"
#include "Vision2_Perception.h"
#include "img_handle.h"
#include "Vision_Request.h"
#include "Driver_Uart.h"
#include "Return_Home.h"
#include <stdio.h>
#include <math.h>
#include <stdlib.h>

// ============================================================================
// Stage2 数字箱子-目的地匹配逻辑（联合识别版）
//
// 新流程：
//   AUTO 首箱识别 10~19 -> Logic_Stage2_Set_Preload_Box()
//   -> Stage2 启动
//   -> 将箱子 '$' 和目的地 '.' 放入同一条观察路线，按短路线交错识别
//   -> 20/21 是合法空值，但不参与常规数字配对
//   -> box.number == dest.number + 10 后调用 Nav_Set_Explicit_Mission() 推箱
//   -> 每锁定一个编号都重算临时配对；当且仅当剩余关系唯一时，
//      用排除法建立最后一对并从观察路线移除剩余对象
//
// 设计原则：
//   Stage2 只做高层扫描、识别、配对、发任务；底层跑路/推箱仍复用 Nav_Control。
//
// 2026-06-07 调试决策：
//   删除“识别超时后硬补偿移动”逻辑。
//   旧逻辑在数字视觉 3s 未识别时，会直接 Move_To 一个硬编码偏移点，
//   再转头重试视觉，现象类似“识别不出来后向后退半格”。
//   这会掩盖真正的识别失败原因，也容易造成位置越来越乱。
//   现在识别超时只记录失败并跳过当前目标，不再启用任何硬微调/硬后退动作。
// ============================================================================

#define STAGE2_MAX_ITEMS            10
#define STAGE2_MAX_SCAN_ITEMS       (STAGE2_MAX_ITEMS * 2)
#define STAGE2_VISION_SAMPLE_MAX    3U
#define STAGE2_VISION_TIMEOUT_MS    10000U
#define STAGE2_APPROACH_RETRY_MAX   4
// 推箱任务失败通常来自瞬时地图/姿态误差或节点预算，不应立刻判整场完成。
// 每个配对最多重试 N 次；全部成功才上报完成，存在失败则交由比赛顺序层保底返航。
#define STAGE2_PUSH_RETRY_MAX       2
#define STAGE2_PUSH_REFRESH_TIMEOUT_MS 8000U
#define STAGE2_MAP_REVIEW_RETRY_MAX 8U
#define STAGE2_MAP_RETRY_WAIT_MS    300U /* 请求失败/不确定后的重试间隔，不是停车稳定时间 */
#define STAGE2_MAP_SLOW_RETRY_WAIT_MS 1200U
#define STAGE2_MAP_FAST_RETRY_MAX    5U
#define STAGE2_RECOVERY_CANDIDATE_MAX STAGE2_MAX_ITEMS
#define STAGE2_INIT_MAP_RETRY_MAX    8U
#define STAGE2_INIT_MAP_TIMEOUT_MS   5000U
#define STAGE2_SINGLE_RESCUE_MAP_RETRY_MAX 8U
#define STAGE2_SINGLE_RESCUE_TIMEOUT_MS STAGE2_PUSH_REFRESH_TIMEOUT_MS
#define STAGE2_HIDDEN_MAP_TIMEOUT_MS    8000U
#define STAGE2_HIDDEN_MOVE_TIMEOUT_MS   5000U
#define STAGE2_LOCAL_REID_TIMEOUT_MS    STAGE2_VISION_TIMEOUT_MS

/* Nav_Control keeps these Stage2-only hooks out of the legacy public header. */
extern void Nav_Set_Explicit_SceneBlocks(const int *rows, const int *cols,
                                         int count);
extern int Nav_LastPlanWasNoPath(void);

typedef struct {
    int row;
    int col;
    int number;
    uint8_t visited;
    uint8_t inferred;
    uint8_t kind;
} Stage2_Item_t;

typedef enum {
    PHASE_BOX = 0,
    PHASE_DEST
} Scan_Phase_t;

static Game_Mode_t s_game_mode = GAME_MODE_IDLE;
static uint8_t s_stage1_boot_pending = 0;
static Logic_Stage2_State_t s_stage2_state = STAGE2_IDLE;
static Scan_Phase_t s_scan_phase = PHASE_BOX;
static uint8_t s_joint_recognition_scan = 0U;

static Stage2_Item_t s_scan_items[STAGE2_MAX_SCAN_ITEMS];
static int s_scan_count = 0;
static int s_cur_target_idx = -1;

static Stage2_Item_t s_box_results[STAGE2_MAX_ITEMS];
static int s_box_result_count = 0;
static Stage2_Item_t s_dest_results[STAGE2_MAX_ITEMS];
static int s_dest_result_count = 0;

static int s_vision_samples[STAGE2_VISION_SAMPLE_MAX];
static uint8_t s_vision_sample_count = 0U;
static uint32_t s_vision_wait_ms = 0;
static int s_approach_retry_cnt = 0;
static uint32_t s_approach_retry_wait_ms = 0;
static int s_last_select_idx = -1;
static uint8_t s_observation_adjust_logged = 0;

static uint8_t s_pending_preload_valid = 0;
static Stage2_Item_t s_pending_preload_box;

// AUTO 首箱预载需要跨 Stage2_Start()/Stage2_ResetRuntime() 保留下来。
// pending 表示“还没有写入本轮 box_results”；active 表示“本轮已经确认
// 有一个来自 AUTO 的首箱结果”，后续建表/配对前会再次兜底确认，
// 防止首箱只用于判科目但没有参与一一匹配。
static uint8_t s_active_preload_valid = 0;
static Stage2_Item_t s_active_preload_box;

static uint8_t s_stage2_use_preload = 1u;
static uint8_t s_stage2_bomb_enable = 0u;
static uint8_t s_stage2_auto_return_home = 1u;
static uint8_t s_stage2_next_use_preload = 1u;
static uint8_t s_stage2_next_bomb_enable = 0u;
static uint8_t s_stage2_next_auto_return_home = 1u;
static uint8_t s_stage2_next_config_valid = 0u;

extern volatile uint32_t g_sys_ms;
extern uint8_t g_nav_mode_enabled;
extern void Nav_Start_Stage3_PreBomb_From_Latest_Map(void);

Box_Dest_Pair_t g_pairs[MAX_PAIRS];
int g_pair_count = 0;
static uint8_t s_pair_push_retry[MAX_PAIRS];
static uint8_t s_pair_map_retry[MAX_PAIRS];
static uint8_t s_pair_inferred[MAX_PAIRS];
static uint32_t s_pair_deferred_signature[MAX_PAIRS];
static uint8_t s_pair_uncertain[MAX_PAIRS];
static uint32_t s_stall_confirm_signature;
static uint32_t s_stall_confirm_frame;
static uint32_t s_push_refresh_old_frame = 0U;
static uint32_t s_push_refresh_start_ms = 0U;
static uint32_t s_push_refresh_retry_wait_ms = 0U;
static Stage2_PushFailReason_t s_push_fail_reason = STAGE2_PUSH_FAIL_NONE;
static uint8_t s_init_map_retry_count = 0U;
static uint32_t s_init_map_start_ms = 0U;
static uint32_t s_init_map_retry_wait_ms = 0U;
static uint32_t s_init_map_old_frame = 0U;
static uint8_t s_init_map_use_cached = 0U;
static uint8_t s_single_rescue_check_done = 0U;
static uint8_t s_single_rescue_map_retry = 0U;
static uint32_t s_single_rescue_start_ms = 0U;
static uint32_t s_single_rescue_retry_wait_ms = 0U;
static uint32_t s_single_rescue_old_frame = 0U;
static Logic_Stage2_State_t s_single_rescue_resume_state =
    STAGE2_PUSH_SELECT;
static uint8_t s_single_rescue_lock_valid = 0U;
static uint8_t s_single_rescue_exhausted = 0U;
static int s_single_rescue_pair_idx = -1;
static int s_single_rescue_box_row = -1;
static int s_single_rescue_box_col = -1;
static int s_single_rescue_dest_row = -1;
static int s_single_rescue_dest_col = -1;
static const char *s_incomplete_after_rescue_reason = NULL;
static const char *s_stage2_failure_reason = NULL;
static uint32_t s_stage2_progress_counter = 0U;
static uint8_t s_progress_snapshot_valid = 0U;
static Logic_Stage2_State_t s_progress_last_state = STAGE2_IDLE;
static uint32_t s_progress_last_map_frame = 0U;
static int s_progress_last_target_idx = -1;
static int s_progress_last_pair_count = 0;
static uint16_t s_progress_last_retry_sum = 0U;

static uint32_t Stage2_MapRetryDelay(uint8_t retry_count)
{
    return (retry_count < STAGE2_MAP_FAST_RETRY_MAX) ?
        STAGE2_MAP_RETRY_WAIT_MS : STAGE2_MAP_SLOW_RETRY_WAIT_MS;
}

typedef enum {
    STAGE2_VISION_VOTE_PENDING = 0,
    STAGE2_VISION_VOTE_LOCKED,
    STAGE2_VISION_VOTE_CONFLICT
} Stage2_VisionVoteResult_t;

static void Stage2_ResetVisionVote(void)
{
    for (uint8_t i = 0U; i < STAGE2_VISION_SAMPLE_MAX; i++) {
        s_vision_samples[i] = -1;
    }
    s_vision_sample_count = 0U;
}

/* 前两帧相同即提前确认；不同时只采第三帧，并以至少两票的多数结果确认。 */
static Stage2_VisionVoteResult_t Stage2_AddVisionVote(int value, int *winner)
{
    if (winner != NULL) *winner = -1;
    if (s_vision_sample_count >= STAGE2_VISION_SAMPLE_MAX) {
        return STAGE2_VISION_VOTE_CONFLICT;
    }

    s_vision_samples[s_vision_sample_count++] = value;
    if (s_vision_sample_count == 1U) return STAGE2_VISION_VOTE_PENDING;

    if (s_vision_samples[0] == s_vision_samples[1]) {
        if (winner != NULL) *winner = s_vision_samples[0];
        return STAGE2_VISION_VOTE_LOCKED;
    }
    if (s_vision_sample_count < STAGE2_VISION_SAMPLE_MAX) {
        return STAGE2_VISION_VOTE_PENDING;
    }

    if (s_vision_samples[2] == s_vision_samples[0] ||
        s_vision_samples[2] == s_vision_samples[1]) {
        if (winner != NULL) *winner = s_vision_samples[2];
        return STAGE2_VISION_VOTE_LOCKED;
    }
    return STAGE2_VISION_VOTE_CONFLICT;
}

typedef enum {
    STAGE2_EXEC_NORMAL = 0,
    STAGE2_EXEC_RETRY_ORIGINAL,
    STAGE2_EXEC_RECOVERED_BOX
} Stage2_ExecutionKind_t;

typedef enum {
    STAGE2_REVIEW_SUCCESS = 0,
    STAGE2_REVIEW_NOT_MOVED,
    STAGE2_REVIEW_SUSPECT_LOST,
    STAGE2_REVIEW_UNCERTAIN
} Stage2_ReviewClass_t;

typedef enum {
    STAGE2_SINGLE_RESCUE_NOT_TRIGGERED = 0,
    STAGE2_SINGLE_RESCUE_MAP_UNSTABLE,
    STAGE2_SINGLE_RESCUE_REBUILT,
    STAGE2_SINGLE_RESCUE_ALREADY_ACTIVE,
    STAGE2_SINGLE_RESCUE_EXHAUSTED,
    STAGE2_SINGLE_RESCUE_BLOCKED
} Stage2_SingleRescueResult_t;

typedef enum {
    STAGE2_REFRESH_RESULT_REVIEW = 0,
    STAGE2_REFRESH_PAIR_BASELINE
} Stage2_RefreshPurpose_t;

typedef struct {
    int source_row;
    int source_col;
    int original_row;
    int original_col;
    int target_row;
    int target_col;
    int box_number;
    int target_number;
    Stage2_PairSource_t pair_source;
    int start_box_count;
    int start_target_count;
    int start_box_row[STAGE2_MAX_ITEMS];
    int start_box_col[STAGE2_MAX_ITEMS];
    uint8_t start_box_coord_count;
    int other_box_row[MAX_PAIRS];
    int other_box_col[MAX_PAIRS];
    uint8_t other_box_count;
    uint32_t start_map_frame;
    uint32_t execution_sequence;
    Stage2_ExecutionKind_t kind;
} Stage2_AttemptContext_t;

typedef struct {
    int row;
    int col;
} Stage2_RecoveryCandidate_t;

static Stage2_AttemptContext_t s_push_attempt;
static Stage2_RecoveryCandidate_t
    s_recovery_candidates[STAGE2_RECOVERY_CANDIDATE_MAX];
static uint8_t s_recovery_candidate_count;
static char s_review_map[MAP_ROWS][MAP_COLS];
static Stage2_RefreshPurpose_t s_refresh_purpose =
    STAGE2_REFRESH_RESULT_REVIEW;
static uint32_t s_execution_sequence;
static Logic_Stage2_Result_t s_stage2_result = STAGE2_RESULT_RUNNING;

typedef enum {
    STAGE2_RECOVERY_IDLE = 0,
    STAGE2_RECOVERY_LOCAL_REID_APPROACH,
    STAGE2_RECOVERY_PROBE_APPROACH,
    STAGE2_RECOVERY_PROBE_PUSH,
    STAGE2_RECOVERY_PROBE_MAP_START,
    STAGE2_RECOVERY_PROBE_MAP_WAIT,
    STAGE2_RECOVERY_PROBE_REID_APPROACH,
    STAGE2_RECOVERY_REID_READ,
    STAGE2_RECOVERY_PROBE_LEAVE
} Stage2_RecoveryStep_t;

typedef struct {
    Stage2_RecoveryStep_t step;
    uint8_t active;
    uint8_t from_probe;
    int missing_pair_idx;
    int target_row;
    int target_col;
    int approach_row;
    int approach_col;
    int eject_row;
    int eject_col;
    int pre_box_count;
    int pre_target_count;
    uint32_t pre_frame;
    uint32_t step_start_ms;
    uint32_t request_old_frame;
    uint8_t map_retry_count;
    uint16_t invalid_vision_count;
    int last_invalid_vision_value;
    char pre_map[MAP_ROWS][MAP_COLS];
} Stage2_HiddenRecovery_t;

static Stage2_HiddenRecovery_t s_hidden_recovery;
static uint8_t s_hidden_target_clear[MAP_ROWS][MAP_COLS];
static uint8_t s_reid_rejected[MAP_ROWS][MAP_COLS];
static int s_hidden_event_pair_idx = -1;
static uint8_t s_hidden_trigger_active = 0U;

static void Stage2_SetIncomplete(const char *reason);
static void Stage2_RequestIncompleteAfterRescue(const char *reason);
static void Stage2_ReleaseRefreshTransaction(void);
static void Stage2_EnterPushSelect(uint8_t request_rescue_check);
static void Stage2_BeginSingleRescueCheck(
    Logic_Stage2_State_t resume_state);

static void Stage2_MarkProgress(void)
{
    s_stage2_progress_counter++;
    if (s_stage2_progress_counter == 0U) s_stage2_progress_counter = 1U;
}

static void Stage2_ObserveProgress(void)
{
    uint32_t map_frame = Map_GetValidFrameCount();
    uint16_t retry_sum = (uint16_t)s_init_map_retry_count;

    for (int i = 0; i < MAX_PAIRS; i++) {
        retry_sum = (uint16_t)(retry_sum + s_pair_push_retry[i] +
                               s_pair_map_retry[i]);
    }
    if (!s_progress_snapshot_valid ||
        s_progress_last_state != s_stage2_state ||
        s_progress_last_map_frame != map_frame ||
        s_progress_last_target_idx != s_cur_target_idx ||
        s_progress_last_pair_count != g_pair_count ||
        s_progress_last_retry_sum != retry_sum) {
        s_progress_snapshot_valid = 1U;
        s_progress_last_state = s_stage2_state;
        s_progress_last_map_frame = map_frame;
        s_progress_last_target_idx = s_cur_target_idx;
        s_progress_last_pair_count = g_pair_count;
        s_progress_last_retry_sum = retry_sum;
        Stage2_MarkProgress();
    }
}

static const char *Stage2_PhaseName(void)
{
    return (s_scan_phase == PHASE_BOX) ? "BOX" : "DEST";
}

static const char *Stage2_LogPrefix(void)
{
    return (s_game_mode == GAME_MODE_STAGE3) ? "[三]" : "[二]";
}

static const char *Stage2_StageName(void)
{
    return (s_game_mode == GAME_MODE_STAGE3) ? "第三关" : "第二关";
}

static const char *Stage2_ObjectName(void)
{
    return (s_scan_phase == PHASE_BOX) ? "箱子" : "目标";
}

static const char *Stage2_ObjectGridName(void)
{
    return (s_scan_phase == PHASE_BOX) ? "箱格" : "目标格";
}

static const char *Stage2_PairSourceText(Stage2_PairSource_t source)
{
    switch (source) {
    case STAGE2_PAIR_BY_ELIMINATION: return "排除法";
    case STAGE2_PAIR_BY_SINGLE_REMAINING: return "唯一剩余关系";
    case STAGE2_PAIR_BY_NUMBER:
    default: return "数字匹配";
    }
}

static uint8_t Stage2_IsEffectiveBoxNumber(int v);
static uint8_t Stage2_IsEffectiveDestNumber(int v);

static void Stage2_FormatPairIdentity(const Box_Dest_Pair_t *pair,
                                      char *buf, size_t size)
{
    if (buf == NULL || size == 0U) return;
    if (pair == NULL) {
        snprintf(buf, size, "来源=未知");
    } else if (pair->source == STAGE2_PAIR_BY_SINGLE_REMAINING) {
        snprintf(buf, size, "来源=唯一剩余关系");
    } else if (pair->source == STAGE2_PAIR_BY_ELIMINATION &&
               (!Stage2_IsEffectiveBoxNumber(pair->number) ||
                !Stage2_IsEffectiveDestNumber(pair->dest_number))) {
        snprintf(buf, size, "来源=联合排除法（唯一坐标关系，编号免识别）");
    } else {
        snprintf(buf, size, "来源=%s 箱号%02d 目标号%02d",
                 Stage2_PairSourceText(pair->source),
                 pair->number, pair->dest_number);
    }
}

static uint8_t Stage2_IsValidBoxNumber(int v)
{
    return ((v >= 10 && v <= 19) || v == 21) ? 1 : 0;
}

static uint8_t Stage2_IsValidDestNumber(int v)
{
    return ((v >= 0 && v <= 9) || v == 20) ? 1 : 0;
}

static uint8_t Stage2_IsEffectiveBoxNumber(int v)
{
    return (v >= 10 && v <= 19) ? 1 : 0;
}

static uint8_t Stage2_IsEffectiveDestNumber(int v)
{
    return (v >= 0 && v <= 9) ? 1 : 0;
}

static void Stage2_GetCarGrid(int *r, int *c)
{
    int gr = (int)roundf((g_odom.x_cm - GRID_OFFSET_CM) / GRID_SIZE_CM);
    int gc = (int)roundf((g_odom.y_cm - GRID_OFFSET_CM) / GRID_SIZE_CM);
    if (gr < 0) gr = 0;
    if (gr >= MAP_ROWS) gr = MAP_ROWS - 1;
    if (gc < 0) gc = 0;
    if (gc >= MAP_COLS) gc = MAP_COLS - 1;
    if (r != NULL) *r = gr;
    if (c != NULL) *c = gc;
}

static uint8_t Stage2_IsSameCell(int r1, int c1, int r2, int c2)
{
    return (r1 == r2 && c1 == c2) ? 1 : 0;
}

static void Stage2_ClearMapFlag(void)
{
    Map_DiscardFreshSnapshot();
}

static void Stage2_StopBottomNav(void)
{
    g_nav_mode_enabled = 0;
    Nav_ForceReset();
}

static void Stage2_ResetRuntime(void)
{
    VisionRequest_Status_t request_status;

    App_Action_EndObservationSession();
    if (VisionRequest_GetOwner() == VISION_REQUEST_OWNER_STAGE2) {
        request_status = VisionRequest_GetStatus();
        if (request_status == VISION_REQUEST_COLLECTING) {
            (void)VisionRequest_Cancel(VISION_REQUEST_OWNER_STAGE2);
        } else if (request_status == VISION_REQUEST_DONE ||
                   request_status == VISION_REQUEST_FAILED) {
            (void)VisionRequest_Release(VISION_REQUEST_OWNER_STAGE2);
        }
    }
    s_scan_count = 0;
    s_cur_target_idx = -1;
    s_box_result_count = 0;
    s_dest_result_count = 0;
    g_pair_count = 0;
    memset(g_pairs, 0, sizeof(g_pairs));
    for (int i = 0; i < MAX_PAIRS; i++) {
        s_pair_push_retry[i] = 0;
        s_pair_map_retry[i] = 0;
        s_pair_inferred[i] = 0;
        s_pair_deferred_signature[i] = 0U;
        s_pair_uncertain[i] = 0U;
    }
    s_stall_confirm_signature = 0U;
    s_stall_confirm_frame = 0U;

    Stage2_ResetVisionVote();
    s_vision_wait_ms = 0;
    s_approach_retry_cnt = 0;
    s_approach_retry_wait_ms = 0;
    s_last_select_idx = -1;
    s_observation_adjust_logged = 0;
    s_active_preload_valid = 0;
    s_push_refresh_old_frame = 0U;
    s_push_refresh_start_ms = 0U;
    s_push_refresh_retry_wait_ms = 0U;
    s_push_fail_reason = STAGE2_PUSH_FAIL_NONE;
    s_init_map_retry_count = 0U;
    s_init_map_start_ms = 0U;
    s_init_map_retry_wait_ms = 0U;
    s_init_map_old_frame = 0U;
    s_init_map_use_cached = 0U;
    s_single_rescue_check_done = 0U;
    s_single_rescue_map_retry = 0U;
    s_single_rescue_start_ms = 0U;
    s_single_rescue_retry_wait_ms = 0U;
    s_single_rescue_old_frame = 0U;
    s_single_rescue_resume_state = STAGE2_PUSH_SELECT;
    s_single_rescue_lock_valid = 0U;
    s_single_rescue_exhausted = 0U;
    s_single_rescue_pair_idx = -1;
    s_single_rescue_box_row = -1;
    s_single_rescue_box_col = -1;
    s_single_rescue_dest_row = -1;
    s_single_rescue_dest_col = -1;
    s_incomplete_after_rescue_reason = NULL;
    s_stage2_failure_reason = NULL;
    memset(&s_push_attempt, 0, sizeof(s_push_attempt));
    memset(s_recovery_candidates, 0, sizeof(s_recovery_candidates));
    memset(s_review_map, 0, sizeof(s_review_map));
    s_recovery_candidate_count = 0U;
    s_refresh_purpose = STAGE2_REFRESH_RESULT_REVIEW;
    s_execution_sequence = 0U;
    s_stage2_result = STAGE2_RESULT_RUNNING;
    s_progress_snapshot_valid = 0U;
    s_progress_last_state = STAGE2_IDLE;
    s_progress_last_map_frame = 0U;
    s_progress_last_target_idx = -1;
    s_progress_last_pair_count = 0;
    s_progress_last_retry_sum = 0U;
    memset(&s_hidden_recovery, 0, sizeof(s_hidden_recovery));
    memset(s_hidden_target_clear, 0, sizeof(s_hidden_target_clear));
    memset(s_reid_rejected, 0, sizeof(s_reid_rejected));
    s_hidden_event_pair_idx = -1;
    s_hidden_trigger_active = 0U;

    for (int i = 0; i < STAGE2_MAX_SCAN_ITEMS; i++) {
        s_scan_items[i].row = -1;
        s_scan_items[i].col = -1;
        s_scan_items[i].number = -1;
        s_scan_items[i].visited = 0;
        s_scan_items[i].inferred = 0;
        s_scan_items[i].kind = PHASE_BOX;
    }
    for (int i = 0; i < STAGE2_MAX_ITEMS; i++) {
        s_box_results[i] = s_scan_items[i];
        s_dest_results[i] = s_scan_items[i];
    }
}

static uint8_t Stage2_BoxResultSameCell(const Stage2_Item_t *item, int row, int col)
{
    return (item->row == row && item->col == col) ? 1 : 0;
}

static void Stage2_AddOrUpdateBoxResult(Stage2_Item_t item)
{
    /* 联合排除法可能在最后一箱和最后一目标都未观察时，仅凭唯一
     * 剩余坐标关系建立任务。此时箱号保持未知，但该箱仍必须进入
     * 最终结果表，供 Stage2_BuildPairs() 建立固定坐标配对。 */
    if (!Stage2_IsEffectiveBoxNumber(item.number) && !item.inferred) return;

    for (int i = 0; i < s_box_result_count; i++) {
        if (Stage2_BoxResultSameCell(&s_box_results[i], item.row, item.col)) {
            // 同一格箱子重复识别时，以最新有效数字为准，但不新增数量。
            if (Stage2_IsEffectiveBoxNumber(item.number) ||
                !Stage2_IsEffectiveBoxNumber(s_box_results[i].number)) {
                s_box_results[i].number = item.number;
            }
            s_box_results[i].visited = 1;
            s_box_results[i].inferred = item.inferred;
            return;
        }
    }

    if (s_box_result_count >= STAGE2_MAX_ITEMS) return;
    item.visited = 1;
    s_box_results[s_box_result_count++] = item;
}

static void Stage2_AddBoxResult(Stage2_Item_t item)
{
    Stage2_AddOrUpdateBoxResult(item);
}

static void Stage2_AddDestResult(Stage2_Item_t item)
{
    for (int i = 0; i < s_dest_result_count; i++) {
        if (Stage2_IsSameCell(s_dest_results[i].row,
                              s_dest_results[i].col,
                              item.row, item.col)) {
            if (Stage2_IsEffectiveDestNumber(item.number)) {
                s_dest_results[i].number = item.number;
                s_dest_results[i].visited = 1U;
            }
            s_dest_results[i].inferred =
                (s_dest_results[i].inferred || item.inferred) ? 1U : 0U;
            return;
        }
    }
    if (s_dest_result_count >= STAGE2_MAX_ITEMS) return;
    s_dest_results[s_dest_result_count++] = item;
}

static void Stage2_EnsureActivePreloadPresent(void)
{
    if (!s_active_preload_valid) return;
    Stage2_AddOrUpdateBoxResult(s_active_preload_box);
}

static void Stage2_ApplyPendingPreload(void)
{
    if (!s_stage2_use_preload) {
        s_pending_preload_valid = 0;
        s_active_preload_valid = 0;
        return;
    }

    if (!s_pending_preload_valid) return;

    if (!Stage2_IsEffectiveBoxNumber(s_pending_preload_box.number)) {
        s_pending_preload_valid = 0;
        return;
    }

    s_active_preload_box = s_pending_preload_box;
    s_active_preload_box.visited = 1;
    s_active_preload_box.inferred = 0;
    s_active_preload_valid = 1;

    Stage2_EnsureActivePreloadPresent();

    char buf[128];
    snprintf(buf, sizeof(buf),
            "%s首箱预载 | 格(%02d,%02d) 编号%02d\r\n",
            Stage2_LogPrefix(),
            s_active_preload_box.row, s_active_preload_box.col,
            s_active_preload_box.number);
    WirelessUart_WriteString(buf);

    s_pending_preload_valid = 0;
}


void Logic_Stage2_Set_Preload_Box(int row, int col, int number)
{
    if (!Stage2_IsEffectiveBoxNumber(number)) {
        char buf[128];
        snprintf(buf, sizeof(buf), "[二]首箱预载无效 | 格(%02d,%02d) 收到编号%02d\r\n",
                 row, col, number);
        WirelessUart_WriteString(buf);
        return;
    }

    s_pending_preload_valid = 1;
    s_pending_preload_box.row = row;
    s_pending_preload_box.col = col;
    s_pending_preload_box.number = number;
    s_pending_preload_box.visited = 1;
    s_pending_preload_box.inferred = 0;

}

void Logic_Stage2_ConfigNextStart(uint8_t use_preload,
                                  uint8_t bomb_enable,
                                  uint8_t auto_return_home)
{
    s_stage2_next_use_preload = use_preload ? 1u : 0u;
    s_stage2_next_bomb_enable = bomb_enable ? 1u : 0u;
    s_stage2_next_auto_return_home = auto_return_home ? 1u : 0u;
    s_stage2_next_config_valid = 1u;
}

uint8_t Logic_Stage2_IsFinished(void)
{
    return (s_stage2_state == STAGE2_DONE &&
            s_stage2_result == STAGE2_RESULT_SUCCESS) ? 1u : 0u;
}

uint8_t Logic_Stage2_IsBusy(void)
{
    return (s_stage2_state != STAGE2_IDLE &&
            s_stage2_state != STAGE2_DONE &&
            s_stage2_state != STAGE2_INCOMPLETE) ? 1u : 0u;
}

uint8_t Logic_Stage2_IsTerminal(void)
{
    return (s_stage2_state == STAGE2_DONE ||
            s_stage2_state == STAGE2_INCOMPLETE) ? 1u : 0u;
}

Logic_Stage2_Result_t Logic_Stage2_GetResult(void)
{
    return s_stage2_result;
}

Logic_Stage2_State_t Logic_Stage2_GetState(void)
{
    return s_stage2_state;
}

uint32_t Logic_Stage2_GetProgressCounter(void)
{
    Stage2_ObserveProgress();
    return s_stage2_progress_counter;
}

uint8_t Logic_Stage2_IsWatchdogWaitAllowed(void)
{
    if (s_stage2_state == STAGE2_PRE_BOMB_EXEC ||
        s_stage2_state == STAGE2_INIT_MAP ||
        s_stage2_state == STAGE2_READ_VISION ||
        s_stage2_state == STAGE2_PUSH_REFRESH_START ||
        s_stage2_state == STAGE2_PUSH_REFRESH_WAIT ||
        s_stage2_state == STAGE2_SINGLE_RESCUE_START ||
        s_stage2_state == STAGE2_SINGLE_RESCUE_WAIT ||
        s_stage2_state == STAGE2_HIDDEN_RECOVERY) {
        return 1U;
    }
    if (s_stage2_state == STAGE2_WAIT_APPROACH &&
        (s_approach_retry_wait_ms != 0U ||
         App_Action_GetStatus() == ACT_OBSERVING)) {
        return 1U;
    }
    return 0U;
}

const char *Logic_Stage2_GetFailureReason(void)
{
    return (s_stage2_failure_reason != NULL) ?
        s_stage2_failure_reason : "未提供故障原因";
}

uint8_t Logic_Apply_Auto_BoxMode_Decision(int value, int box_row, int box_col)
{
    // 20 与 21 在首箱科目判定阶段都代表“没有有效分类图案”。
    // 不再把 20 当成目的地值忽略，否则 AUTO 会停在 NO_MODE_SWITCH。
    if (value == 20 || value == 21) {
        Logic_Set_GameMode(GAME_MODE_STAGE1);
        return 1;
    }

    if (value >= 10 && value <= 19) {
        Logic_Stage2_Set_Preload_Box(box_row, box_col, value);
        Logic_Set_GameMode(GAME_MODE_STAGE2);
        return 1;
    }

    return 0;
}

static void Stage2_PublishMapSnapshot(
    const char map[MAP_ROWS][MAP_COLS])
{
    __disable_irq();
    memcpy(g_map_state.grid, map, sizeof(g_map_state.grid));
    g_map_state.is_valid = 1U;
    g_map_state.need_print = 0U;
    __enable_irq();
}

static void Stage2_ScheduleInitMapRetry(const char *reason)
{
    char buf[256];

    Stage2_ReleaseRefreshTransaction();
    if (s_init_map_retry_count < 255U) s_init_map_retry_count++;
    if (s_init_map_retry_count >= STAGE2_INIT_MAP_RETRY_MAX) {
        char cached[MAP_ROWS][MAP_COLS];
        Map_SnapshotInfo_t info;
        Map_FrameSummary_t summary;

        if (Map_GetCachedSnapshot(cached, &info) &&
            Map_SummarizeGrid(cached, &summary)) {
            s_init_map_use_cached = 1U;
            s_init_map_start_ms = 0U;
            s_init_map_retry_wait_ms = 0U;
            snprintf(buf, sizeof(buf),
                     "%s初始地图融合重试耗尽，采用最后结构合法帧 | "
                     "frame=%lu age=%lums 车%u 箱%u 目标%u 原因=%s\r\n",
                     Stage2_LogPrefix(),
                     (unsigned long)info.frame_count,
                     (unsigned long)info.age_ms,
                     (unsigned int)summary.car_count,
                     (unsigned int)summary.box_count,
                     (unsigned int)summary.target_count,
                     reason != NULL ? reason : "-");
            WirelessUart_WriteString(buf);
            Stage2_MarkProgress();
            return;
        }
        snprintf(buf, sizeof(buf),
                 "%s初始地图重试耗尽且没有结构合法帧 | %u/%u 原因=%s\r\n",
                 Stage2_LogPrefix(),
                 (unsigned int)s_init_map_retry_count,
                 (unsigned int)STAGE2_INIT_MAP_RETRY_MAX,
                 reason != NULL ? reason : "-");
        WirelessUart_WriteString(buf);
        Stage2_RequestIncompleteAfterRescue(
            "初始地图完全不可用");
        return;
    }
    s_init_map_start_ms = 0U;
    s_init_map_retry_wait_ms = g_sys_ms;
    snprintf(buf, sizeof(buf),
             "%s初始地图有限重试 | %u/%u，等待%ums，原因=%s\r\n",
             Stage2_LogPrefix(),
             (unsigned int)s_init_map_retry_count,
             (unsigned int)STAGE2_INIT_MAP_RETRY_MAX,
             (unsigned int)Stage2_MapRetryDelay(s_init_map_retry_count),
             reason != NULL ? reason : "-");
    WirelessUart_WriteString(buf);
    Stage2_MarkProgress();
}

static uint8_t Stage2_IsLatestStableMapResult(
    const Map_ThreeFrameResult_t *result, uint32_t old_frame)
{
    uint32_t previous_frame = 0U;

    if (result == NULL || result->success == 0U ||
        result->frame_count < MAP_ADAPTIVE_MIN_FRAME_COUNT ||
        result->frame_count > MAP_THREE_FRAME_COUNT) {
        return 0U;
    }
    for (uint8_t i = 0U; i < result->frame_count; i++) {
        if (result->frames[i].is_valid == 0U ||
            (i == 0U && result->frames[i].valid_frame_count <= old_frame) ||
            (i > 0U && result->frames[i].valid_frame_count <= previous_frame)) {
            return 0U;
        }
        previous_frame = result->frames[i].valid_frame_count;
    }

    /* Reject an older completed transaction if a newer physical map frame has
     * already arrived.  Rescue decisions must use the latest fused result. */
    return (previous_frame == Map_GetValidFrameCount()) ? 1U : 0U;
}

static uint8_t Stage2_TryAcquireInitMap(
    char local_map[MAP_ROWS][MAP_COLS],
    Map_ThreeFrameResult_t *stable_result)
{
    VisionRequest_Status_t status;
    VisionRequest_StartResult_t start_result;
    Map_ThreeFrameResult_t result;
    int car_row;
    int car_col;

    if (stable_result == NULL) return 0U;

    if (s_init_map_use_cached) {
        Map_SnapshotInfo_t info;
        Map_FrameSummary_t summary;
        if (Map_GetCachedSnapshot(local_map, &info) &&
            Map_SummarizeGrid(local_map, &summary)) {
            memset(stable_result, 0, sizeof(*stable_result));
            memcpy(stable_result->final_grid, local_map,
                   sizeof(stable_result->final_grid));
            stable_result->frames[0] = summary;
            stable_result->frames[0].valid_frame_count = info.frame_count;
            stable_result->frame_count = 1U;
            stable_result->success = 1U;
            s_init_map_use_cached = 0U;
            s_init_map_retry_count = 0U;
            Stage2_PublishMapSnapshot(local_map);
            return 1U;
        }
        s_init_map_use_cached = 0U;
    }

    if (s_init_map_retry_wait_ms != 0U &&
        (uint32_t)(g_sys_ms - s_init_map_retry_wait_ms) <
            Stage2_MapRetryDelay(s_init_map_retry_count)) {
        return 0U;
    }
    s_init_map_retry_wait_ms = 0U;

    if (VisionRequest_GetOwner() == VISION_REQUEST_OWNER_STAGE2) {
        status = VisionRequest_GetStatus();
        if (status == VISION_REQUEST_COLLECTING) {
            if (s_init_map_start_ms != 0U &&
                (uint32_t)(g_sys_ms - s_init_map_start_ms) >
                    STAGE2_INIT_MAP_TIMEOUT_MS) {
                (void)VisionRequest_Cancel(VISION_REQUEST_OWNER_STAGE2);
                Stage2_ScheduleInitMapRetry("初始地图事务总等待超时");
            }
            return 0U;
        }
        if (status == VISION_REQUEST_DONE) {
            if (VisionRequest_TakeMapResult(VISION_REQUEST_OWNER_STAGE2,
                                            &result) &&
                Stage2_IsLatestStableMapResult(&result,
                                               s_init_map_old_frame)) {
                memcpy(local_map, result.final_grid, sizeof(result.final_grid));
                *stable_result = result;
                Stage2_PublishMapSnapshot(result.final_grid);
                s_init_map_retry_count = 0U;
                s_init_map_start_ms = 0U;
                Stage2_MarkProgress();
                WirelessUart_WriteString(
                    "[二/三]初始地图有限重试成功，继续任务状态机\r\n");
                return 1U;
            }
            Stage2_ReleaseRefreshTransaction();
            Stage2_ScheduleInitMapRetry("初始地图三帧结果无效");
            return 0U;
        }
        if (status == VISION_REQUEST_FAILED) {
            (void)VisionRequest_Release(VISION_REQUEST_OWNER_STAGE2);
            Stage2_ScheduleInitMapRetry("初始地图三帧请求失败");
            return 0U;
        }
        Stage2_ReleaseRefreshTransaction();
        Stage2_ScheduleInitMapRetry("初始地图事务状态异常");
        return 0U;
    }

    Stage2_GetCarGrid(&car_row, &car_col);
    if (s_init_map_retry_count >= STAGE2_MAP_FAST_RETRY_MAX) {
        car_row = 2;
        car_col = 5;
    }
    s_init_map_old_frame = Map_GetValidFrameCount();
    Stage2_ClearMapFlag();
    start_result = VisionRequest_StartMapAt(
        VISION_REQUEST_OWNER_STAGE2,
        (uint8_t)car_row, (uint8_t)car_col);
    if (start_result == VISION_REQUEST_START_ACCEPTED) {
        char buf[192];
        s_init_map_start_ms = g_sys_ms;
        snprintf(buf, sizeof(buf),
                 "%s开始请求初始三帧地图 | 重试=%u/%u request_grid=(%02d,%02d)\r\n",
                 Stage2_LogPrefix(),
                 (unsigned int)s_init_map_retry_count,
                 (unsigned int)STAGE2_INIT_MAP_RETRY_MAX,
                 car_row, car_col);
        WirelessUart_WriteString(buf);
        Stage2_MarkProgress();
    } else if (start_result == VISION_REQUEST_START_BUSY) {
        s_init_map_retry_wait_ms = g_sys_ms;
        WirelessUart_WriteString(
            "[二/三]初始地图视觉模块忙，等待后重试且不消耗地图重试次数\r\n");
    } else {
        Stage2_ScheduleInitMapRetry(
            "视觉请求模块拒绝初始地图");
    }
    return 0U;
}

static void Stage2_CountMapEntities(
    const char map[MAP_ROWS][MAP_COLS],
    int *car_count, int *box_count, int *dest_count,
    int *box_row, int *box_col, int *dest_row, int *dest_col)
{
    *car_count = 0;
    *box_count = 0;
    *dest_count = 0;
    *box_row = -1;
    *box_col = -1;
    *dest_row = -1;
    *dest_col = -1;

    for (int r = 0; r < MAP_ROWS; r++) {
        for (int c = 0; c < MAP_COLS; c++) {
            if (map[r][c] == 'C') (*car_count)++;
            else if (map[r][c] == '$') {
                (*box_count)++;
                *box_row = r;
                *box_col = c;
            } else if (map[r][c] == '.') {
                (*dest_count)++;
                *dest_row = r;
                *dest_col = c;
            }
        }
    }
}

static uint8_t Stage2_IsPairRelatedToSingleRemaining(
    int pair_idx, int box_row, int box_col, int dest_row, int dest_col)
{
    const Box_Dest_Pair_t *pair;

    if (pair_idx < 0 || pair_idx >= g_pair_count) return 0U;
    pair = &g_pairs[pair_idx];
    if (pair->is_completed == 1U) return 0U;
    if (pair->source == STAGE2_PAIR_BY_SINGLE_REMAINING ||
        Stage2_IsSameCell(pair->box_row, pair->box_col, box_row, box_col) ||
        Stage2_IsSameCell(pair->original_box_row, pair->original_box_col,
                          box_row, box_col) ||
        Stage2_IsSameCell(pair->dest_row, pair->dest_col,
                          dest_row, dest_col) ||
        pair_idx == s_cur_target_idx) {
        return 1U;
    }
    return 0U;
}

static void Stage2_RemovePairAt(int pair_idx)
{
    if (pair_idx < 0 || pair_idx >= g_pair_count) return;

    for (int i = pair_idx; i < g_pair_count - 1; i++) {
        g_pairs[i] = g_pairs[i + 1];
        s_pair_push_retry[i] = s_pair_push_retry[i + 1];
        s_pair_map_retry[i] = s_pair_map_retry[i + 1];
        s_pair_inferred[i] = s_pair_inferred[i + 1];
        s_pair_deferred_signature[i] = s_pair_deferred_signature[i + 1];
        s_pair_uncertain[i] = s_pair_uncertain[i + 1];
    }
    if (g_pair_count > 0) {
        int last = g_pair_count - 1;
        memset(&g_pairs[last], 0, sizeof(g_pairs[last]));
        s_pair_push_retry[last] = 0U;
        s_pair_map_retry[last] = 0U;
        s_pair_inferred[last] = 0U;
        s_pair_deferred_signature[last] = 0U;
        s_pair_uncertain[last] = 0U;
        g_pair_count--;
    }
    if (s_cur_target_idx == pair_idx) s_cur_target_idx = -1;
    else if (s_cur_target_idx > pair_idx) s_cur_target_idx--;
}

static Stage2_SingleRescueResult_t Stage2_TryRescueSingleRemainingPair(
    const Map_ThreeFrameResult_t *result, uint32_t old_frame)
{
    int car_count;
    int box_count;
    int dest_count;
    int box_row;
    int box_col;
    int dest_row;
    int dest_col;
    int replace_idx = -1;
    int removed_count = 0;
    uint8_t replaced_status = 0U;
    uint8_t appended = 0U;
    char buf[384];

    if (s_game_mode != GAME_MODE_STAGE2 &&
        s_game_mode != GAME_MODE_STAGE3) {
        return STAGE2_SINGLE_RESCUE_NOT_TRIGGERED;
    }
    if (!Stage2_IsLatestStableMapResult(result, old_frame)) {
        snprintf(buf, sizeof(buf),
                 "%s末箱救援未触发 | 原因=不是最新稳定两/三帧融合地图\r\n",
                 Stage2_LogPrefix());
        WirelessUart_WriteString(buf);
        return STAGE2_SINGLE_RESCUE_MAP_UNSTABLE;
    }

    Stage2_CountMapEntities(result->final_grid,
                            &car_count, &box_count, &dest_count,
                            &box_row, &box_col, &dest_row, &dest_col);
    snprintf(buf, sizeof(buf),
             "%s末箱救援检查 | 箱=%d 目标=%d 车=%d 融合帧=%u 最新帧=%lu\r\n",
             Stage2_LogPrefix(), box_count, dest_count, car_count,
             (unsigned int)result->frame_count,
             (unsigned long)result->frames[result->frame_count - 1U]
                                      .valid_frame_count);
    WirelessUart_WriteString(buf);

    if (car_count != 1 || box_count != 1 || dest_count != 1) {
        snprintf(buf, sizeof(buf),
                 "%s末箱救援未触发 | 原因=地图未满足严格1箱1目标1车辆\r\n",
                 Stage2_LogPrefix());
        WirelessUart_WriteString(buf);
        return STAGE2_SINGLE_RESCUE_NOT_TRIGGERED;
    }

    if (s_single_rescue_lock_valid && s_single_rescue_exhausted) {
        snprintf(buf, sizeof(buf),
                 "%s末箱救援未触发 | 原因=本轮唯一剩余任务已耗尽有限重试，禁止重复复活 | "
                 "锁定配对表第%d项 箱(%02d,%02d)->目标(%02d,%02d) 地图关系%s\r\n",
                 Stage2_LogPrefix(), s_single_rescue_pair_idx + 1,
                 s_single_rescue_box_row, s_single_rescue_box_col,
                 s_single_rescue_dest_row, s_single_rescue_dest_col,
                 (Stage2_IsSameCell(s_single_rescue_box_row,
                                    s_single_rescue_box_col,
                                    box_row, box_col) &&
                  Stage2_IsSameCell(s_single_rescue_dest_row,
                                    s_single_rescue_dest_col,
                                    dest_row, dest_col)) ?
                     "未变化" : "已变化并重新判断");
        WirelessUart_WriteString(buf);
        return STAGE2_SINGLE_RESCUE_EXHAUSTED;
    }

    for (int i = 0; i < g_pair_count; i++) {
        if (g_pairs[i].source == STAGE2_PAIR_BY_SINGLE_REMAINING &&
            g_pairs[i].is_completed == 0U &&
            Stage2_IsSameCell(g_pairs[i].box_row, g_pairs[i].box_col,
                              box_row, box_col) &&
            Stage2_IsSameCell(g_pairs[i].dest_row, g_pairs[i].dest_col,
                              dest_row, dest_col)) {
            s_single_rescue_lock_valid = 1U;
            s_single_rescue_pair_idx = i;
            s_single_rescue_box_row = box_row;
            s_single_rescue_box_col = box_col;
            s_single_rescue_dest_row = dest_row;
            s_single_rescue_dest_col = dest_col;
            snprintf(buf, sizeof(buf),
                     "%s末箱救援去重 | 相同唯一剩余关系已存在，配对表第%d项继续有限重试\r\n",
                     Stage2_LogPrefix(), i + 1);
            WirelessUart_WriteString(buf);
            return STAGE2_SINGLE_RESCUE_ALREADY_ACTIVE;
        }
    }

    if (s_cur_target_idx >= 0 && s_cur_target_idx < g_pair_count &&
        Stage2_IsPairRelatedToSingleRemaining(s_cur_target_idx,
                                               box_row, box_col,
                                               dest_row, dest_col)) {
        replace_idx = s_cur_target_idx;
    }
    for (int i = 0; i < g_pair_count && replace_idx < 0; i++) {
        if (Stage2_IsPairRelatedToSingleRemaining(i,
                                                   box_row, box_col,
                                                   dest_row, dest_col)) {
            replace_idx = i;
        }
    }

    /* Remove only duplicate non-success records related to the physical box or
     * destination.  Completed pairs and their historical order stay intact. */
    for (int i = g_pair_count - 1; i >= 0; i--) {
        if (i == replace_idx ||
            !Stage2_IsPairRelatedToSingleRemaining(i,
                                                    box_row, box_col,
                                                    dest_row, dest_col)) {
            continue;
        }
        Stage2_RemovePairAt(i);
        removed_count++;
        if (i < replace_idx) replace_idx--;
    }

    if (replace_idx < 0) {
        if (g_pair_count >= MAX_PAIRS) {
            snprintf(buf, sizeof(buf),
                     "%s末箱救援未触发 | 原因=配对表已满且无可替换的失败/跳过任务\r\n",
                     Stage2_LogPrefix());
            WirelessUart_WriteString(buf);
            return STAGE2_SINGLE_RESCUE_BLOCKED;
        }
        replace_idx = g_pair_count++;
        appended = 1U;
        memset(&g_pairs[replace_idx], 0, sizeof(g_pairs[replace_idx]));
    } else {
        replaced_status = g_pairs[replace_idx].is_completed;
    }

    g_pairs[replace_idx].box_row = box_row;
    g_pairs[replace_idx].box_col = box_col;
    g_pairs[replace_idx].original_box_row = box_row;
    g_pairs[replace_idx].original_box_col = box_col;
    g_pairs[replace_idx].dest_row = dest_row;
    g_pairs[replace_idx].dest_col = dest_col;
    g_pairs[replace_idx].number = -1;
    g_pairs[replace_idx].dest_number = -1;
    g_pairs[replace_idx].source = STAGE2_PAIR_BY_SINGLE_REMAINING;
    g_pairs[replace_idx].is_completed = 0U;
    s_pair_push_retry[replace_idx] = 0U;
    s_pair_map_retry[replace_idx] = 0U;
    s_pair_inferred[replace_idx] = 0U;
    s_pair_deferred_signature[replace_idx] = 0U;
    s_pair_uncertain[replace_idx] = 0U;

    memset(&s_push_attempt, 0, sizeof(s_push_attempt));
    memset(s_recovery_candidates, 0, sizeof(s_recovery_candidates));
    s_recovery_candidate_count = 0U;
    s_cur_target_idx = -1;
    s_push_refresh_start_ms = 0U;
    s_push_refresh_retry_wait_ms = 0U;
    s_push_fail_reason = STAGE2_PUSH_FAIL_NONE;
    s_refresh_purpose = STAGE2_REFRESH_RESULT_REVIEW;
    s_single_rescue_lock_valid = 1U;
    s_single_rescue_exhausted = 0U;
    s_single_rescue_pair_idx = replace_idx;
    s_single_rescue_box_row = box_row;
    s_single_rescue_box_col = box_col;
    s_single_rescue_dest_row = dest_row;
    s_single_rescue_dest_col = dest_col;
    s_incomplete_after_rescue_reason = NULL;
    s_stage2_failure_reason = NULL;
    s_stage2_result = STAGE2_RESULT_RUNNING;
    Stage2_EnterPushSelect(0U);
    Stage2_MarkProgress();

    snprintf(buf, sizeof(buf),
             "%s末箱救援触发 | %s%s 箱(%02d,%02d) -> 目标(%02d,%02d)\r\n",
             Stage2_LogPrefix(),
             appended ? "新建唯一剩余任务" :
             (replaced_status == 3U ? "清除旧跳过状态" :
              (replaced_status == 2U ? "清除旧失败状态" :
                                       "替换旧未完成状态")),
             removed_count > 0 ? "并移除重复旧任务" : "",
             box_row, box_col, dest_row, dest_col);
    WirelessUart_WriteString(buf);
    snprintf(buf, sizeof(buf),
             "%s唯一剩余关系已建立 | 配对表第%d项 source=STAGE2_PAIR_BY_SINGLE_REMAINING is_completed=0 下一状态=固定推箱\r\n",
             Stage2_LogPrefix(), replace_idx + 1);
    WirelessUart_WriteString(buf);
    return STAGE2_SINGLE_RESCUE_REBUILT;
}

static uint8_t Stage2_TryBuildSingleRemainingPair(
    const Map_ThreeFrameResult_t *result, uint32_t old_frame)
{
    Stage2_SingleRescueResult_t rescue_result =
        Stage2_TryRescueSingleRemainingPair(result, old_frame);
    if (rescue_result == STAGE2_SINGLE_RESCUE_MAP_UNSTABLE) {
        Stage2_ScheduleInitMapRetry(
            "末箱检查时融合结果已不是最新稳定地图");
        return 1U;
    }
    if (rescue_result == STAGE2_SINGLE_RESCUE_BLOCKED) {
        Stage2_SetIncomplete("严格末箱关系成立但配对表无安全重建空间");
        return 1U;
    }
    return (rescue_result == STAGE2_SINGLE_RESCUE_REBUILT ||
            rescue_result == STAGE2_SINGLE_RESCUE_ALREADY_ACTIVE) ? 1U : 0U;
}

static int Stage2_ScanTargetsFromMap(const char map[MAP_ROWS][MAP_COLS])
{
    char marker = (s_scan_phase == PHASE_BOX) ? '$' : '.';
    int scan_limit = s_joint_recognition_scan ?
        STAGE2_MAX_SCAN_ITEMS : STAGE2_MAX_ITEMS;
    s_scan_count = 0;

    for (int r = 0; r < MAP_ROWS; r++) {
        for (int c = 0; c < MAP_COLS; c++) {
            uint8_t kind;
            if (s_joint_recognition_scan) {
                if (map[r][c] != '$' && map[r][c] != '.') continue;
                kind = (map[r][c] == '$') ? PHASE_BOX : PHASE_DEST;
            } else {
                if (map[r][c] != marker) continue;
                kind = s_scan_phase;
            }

            /* The AUTO preload box is already identified. */
            if (kind == PHASE_BOX) {
                uint8_t already_known = 0;
                for (int i = 0; i < s_box_result_count; i++) {
                    if (Stage2_IsSameCell(r, c,
                                          s_box_results[i].row,
                                          s_box_results[i].col)) {
                        already_known = 1;
                        break;
                    }
                }
                if (already_known) continue;
            }

            if (s_scan_count < scan_limit) {
                s_scan_items[s_scan_count].row = r;
                s_scan_items[s_scan_count].col = c;
                s_scan_items[s_scan_count].number = -1;
                s_scan_items[s_scan_count].visited = 0;
                s_scan_items[s_scan_count].inferred = 0;
                s_scan_items[s_scan_count].kind = kind;
                s_scan_count++;
            }
        }
    }

    return s_scan_count;
}
static Action_App_Mode_t Stage2_DetermineApproachMode(char map[MAP_ROWS][MAP_COLS], int r, int c)
{
    if ((r > 0 && map[r - 1][c] == '.') ||
        (r < MAP_ROWS - 1 && map[r + 1][c] == '.')) {
        return APP_MODE_X_AXIS;
    }
    if ((c > 0 && map[r][c - 1] == '.') ||
        (c < MAP_COLS - 1 && map[r][c + 1] == '.')) {
        return APP_MODE_Y_AXIS;
    }
    return APP_MODE_AUTO;
}

static int Stage2_SelectJointRecognitionTarget(
    const char map[MAP_ROWS][MAP_COLS],
    int car_r, int car_c,
    int *estimated_steps)
{
    uint8_t maze[GRID_ROWS][GRID_COLS];
    Point_t targets[STAGE2_MAX_SCAN_ITEMS];
    int item_indices[STAGE2_MAX_SCAN_ITEMS];
    int remaining = 0;

    for (int r = 0; r < GRID_ROWS; r++) {
        for (int c = 0; c < GRID_COLS; c++) {
            char cell = map[r][c];
            maze[r][c] = (cell == '#' || cell == '$' ||
                          cell == '*' || cell == 't') ? 1U : 0U;
        }
    }
    if (car_r >= 0 && car_r < GRID_ROWS &&
        car_c >= 0 && car_c < GRID_COLS) {
        maze[car_r][car_c] = 0U;
    }

    for (int i = 0; i < s_scan_count; i++) {
        if (s_scan_items[i].visited) continue;
        targets[remaining] = (Point_t){
            (int8_t)s_scan_items[i].row,
            (int8_t)s_scan_items[i].col
        };
        item_indices[remaining] = i;
        remaining++;
    }
    if (remaining <= 0) return -1;

    RecognitionRoutePlan_t route = plan_recognition_route(
        maze, (Point_t){(int8_t)car_r, (int8_t)car_c},
        targets, remaining);
    if (route.count <= 0 || route.target_indices[0] < 0 ||
        route.target_indices[0] >= remaining) {
        return item_indices[0];
    }
    if (estimated_steps != NULL) {
        *estimated_steps = route.estimated_steps;
    }
    return item_indices[route.target_indices[0]];
}
static uint8_t Stage2_HasDuplicateBoxNumber(void)
{
    for (int i = 0; i < s_box_result_count; i++) {
        if (!Stage2_IsEffectiveBoxNumber(s_box_results[i].number)) continue;
        for (int j = i + 1; j < s_box_result_count; j++) {
            if (s_box_results[i].number == s_box_results[j].number) return 1U;
        }
    }
    return 0U;
}

static uint8_t Stage2_HasDuplicateDestNumber(const Stage2_Item_t *items,
                                              int count,
                                              uint8_t visited_only)
{
    for (int i = 0; i < count; i++) {
        if (visited_only && !items[i].visited) continue;
        if (!Stage2_IsEffectiveDestNumber(items[i].number)) continue;

        for (int j = i + 1; j < count; j++) {
            if (visited_only && !items[j].visited) continue;
            if (!Stage2_IsEffectiveDestNumber(items[j].number)) continue;
            if (items[i].number == items[j].number) return 1U;
        }
    }
    return 0U;
}

/*
 * 目的地扫描中的提前排除：
 * 已识别 n 个箱子，当前已有 n-1 个目的地形成唯一配对，且只剩一个
 * 尚未观察的目的地坐标时，直接由剩余箱子推导最后一个目的地编号。
 * 任意重复编号、数量不等或多余未匹配项都会让该优化自动失效。
 */
static uint8_t Stage2_TryEarlyDestElimination(void)
{
    uint8_t box_used[STAGE2_MAX_ITEMS] = {0};
    int matched_count = 0;
    int unvisited_count = 0;
    int unvisited_idx = -1;
    int unmatched_box_count = 0;
    int unmatched_box_idx = -1;

    if (s_joint_recognition_scan ||
        s_scan_phase != PHASE_DEST ||
        s_box_result_count <= 0 ||
        s_box_result_count != s_scan_count ||
        Stage2_HasDuplicateBoxNumber() ||
        Stage2_HasDuplicateDestNumber(s_scan_items, s_scan_count, 1U)) {
        return 0U;
    }

    for (int d = 0; d < s_scan_count; d++) {
        int match_idx = -1;
        int candidate_count = 0;

        if (!s_scan_items[d].visited) {
            unvisited_count++;
            unvisited_idx = d;
            continue;
        }
        if (!Stage2_IsEffectiveDestNumber(s_scan_items[d].number)) continue;

        for (int b = 0; b < s_box_result_count; b++) {
            if (box_used[b]) continue;
            if (s_box_results[b].number == s_scan_items[d].number + 10) {
                match_idx = b;
                candidate_count++;
            }
        }

        if (candidate_count == 1) {
            box_used[match_idx] = 1U;
            matched_count++;
        }
    }

    for (int b = 0; b < s_box_result_count; b++) {
        if (!box_used[b]) {
            unmatched_box_count++;
            unmatched_box_idx = b;
        }
    }

    if (unvisited_count != 1 ||
        unmatched_box_count != 1 ||
        matched_count != s_box_result_count - 1) {
        return 0U;
    }

    int inferred_dest = s_box_results[unmatched_box_idx].number - 10;
    if (!Stage2_IsEffectiveDestNumber(inferred_dest)) return 0U;

    s_scan_items[unvisited_idx].number = inferred_dest;
    s_scan_items[unvisited_idx].visited = 1U;
    s_scan_items[unvisited_idx].inferred = 1U;

    char buf[384];
    snprintf(buf, sizeof(buf),
             "%s排除法 | 箱(%02d,%02d)[%02d] → 目标(%02d,%02d)[%02d]\r\n",
             Stage2_LogPrefix(),
             s_box_results[unmatched_box_idx].row,
             s_box_results[unmatched_box_idx].col,
             s_box_results[unmatched_box_idx].number,
             s_scan_items[unvisited_idx].row,
             s_scan_items[unvisited_idx].col,
             inferred_dest);
    WirelessUart_WriteString(buf);
    return 1U;
}

/*
 * 联合识别中的增量排除法：
 * 每锁定一个箱号或目标号，就按当前已知编号重新形成临时一一配对。
 * 只有已知编号各自无重复、已知关系无冲突，并且配对后严格只剩
 * 一个箱子坐标和一个目标坐标时，才把最后关系标记为排除法。
 *
 * 该函数只缩减识别路线，不提前启动推箱；正式 g_pairs 仍在联合
 * 识别结束后由 Stage2_BuildPairs() 一次性建立。
 */
static uint8_t Stage2_TryJointRecognitionElimination(void)
{
    uint8_t box_seen[10] = {0};
    uint8_t dest_seen[10] = {0};
    int box_row[10];
    int box_col[10];
    int dest_row[10];
    int dest_col[10];
    int total_boxes = 0;
    int total_dests = 0;
    int unresolved_box_count = 0;
    int unresolved_dest_count = 0;
    int unresolved_box_idx = -1;
    int unresolved_dest_idx = -1;
    int unmatched_box_number_count = 0;
    int unmatched_dest_number_count = 0;
    int unmatched_box_number = -1;
    int unmatched_dest_number = -1;
    int matched_count = 0;
    int final_box_number = -1;
    int final_dest_number = -1;
    int final_box_row = -1;
    int final_box_col = -1;
    int final_dest_row = -1;
    int final_dest_col = -1;
    int removed_observations = 0;
    char buf[448];

    if (!s_joint_recognition_scan) return 0U;

    for (int number = 0; number < 10; number++) {
        box_row[number] = -1;
        box_col[number] = -1;
        dest_row[number] = -1;
        dest_col[number] = -1;
    }

    /* AUTO 预载箱已经不在 s_scan_items 中，也要参加本轮临时配对。 */
    for (int i = 0; i < s_box_result_count; i++) {
        int number;
        total_boxes++;
        if (!Stage2_IsEffectiveBoxNumber(s_box_results[i].number)) return 0U;
        number = s_box_results[i].number - 10;
        if (box_seen[number]) return 0U;
        box_seen[number] = 1U;
        box_row[number] = s_box_results[i].row;
        box_col[number] = s_box_results[i].col;
    }

    for (int i = 0; i < s_scan_count; i++) {
        Stage2_Item_t *item = &s_scan_items[i];
        if (item->kind == PHASE_BOX) {
            total_boxes++;
            if (Stage2_IsEffectiveBoxNumber(item->number)) {
                int number = item->number - 10;
                if (box_seen[number]) return 0U;
                box_seen[number] = 1U;
                box_row[number] = item->row;
                box_col[number] = item->col;
            } else {
                unresolved_box_count++;
                unresolved_box_idx = i;
            }
        } else {
            total_dests++;
            if (Stage2_IsEffectiveDestNumber(item->number)) {
                int number = item->number;
                if (dest_seen[number]) return 0U;
                dest_seen[number] = 1U;
                dest_row[number] = item->row;
                dest_col[number] = item->col;
            } else {
                unresolved_dest_count++;
                unresolved_dest_idx = i;
            }
        }
    }

    if (total_boxes <= 0 || total_boxes != total_dests) return 0U;

    for (int number = 0; number < 10; number++) {
        if (box_seen[number] && dest_seen[number]) {
            matched_count++;
        } else if (box_seen[number]) {
            unmatched_box_number_count++;
            unmatched_box_number = number;
        } else if (dest_seen[number]) {
            unmatched_dest_number_count++;
            unmatched_dest_number = number;
        }
    }

    /* 未识别坐标和只有单边出现的已知编号都属于“尚未配对对象”。 */
    if (unresolved_box_count + unmatched_box_number_count != 1 ||
        unresolved_dest_count + unmatched_dest_number_count != 1) {
        return 0U;
    }

    /* 两边都已经有有效编号却没有匹配，说明是识别冲突，不得强行排除。 */
    if (unresolved_box_count == 0 && unresolved_dest_count == 0) return 0U;

    if (unresolved_box_count == 1) {
        final_box_row = s_scan_items[unresolved_box_idx].row;
        final_box_col = s_scan_items[unresolved_box_idx].col;
    } else {
        final_box_number = unmatched_box_number + 10;
        final_box_row = box_row[unmatched_box_number];
        final_box_col = box_col[unmatched_box_number];
    }

    if (unresolved_dest_count == 1) {
        final_dest_row = s_scan_items[unresolved_dest_idx].row;
        final_dest_col = s_scan_items[unresolved_dest_idx].col;
    } else {
        final_dest_number = unmatched_dest_number;
        final_dest_row = dest_row[unmatched_dest_number];
        final_dest_col = dest_col[unmatched_dest_number];
    }

    if (Stage2_IsEffectiveBoxNumber(final_box_number)) {
        final_dest_number = final_box_number - 10;
    } else if (Stage2_IsEffectiveDestNumber(final_dest_number)) {
        final_box_number = final_dest_number + 10;
    }

    if (unresolved_box_count == 1) {
        Stage2_Item_t *box = &s_scan_items[unresolved_box_idx];
        if (!box->visited) removed_observations++;
        box->number = final_box_number;
        box->visited = 1U;
        box->inferred = 1U;
    }
    if (unresolved_dest_count == 1) {
        Stage2_Item_t *dest = &s_scan_items[unresolved_dest_idx];
        if (!dest->visited) removed_observations++;
        dest->number = final_dest_number;
        dest->visited = 1U;
        dest->inferred = 1U;
    }

    if (Stage2_IsEffectiveBoxNumber(final_box_number) &&
        Stage2_IsEffectiveDestNumber(final_dest_number)) {
        snprintf(buf, sizeof(buf),
                 "%s联合排除法 | 已即时匹配%d对，只剩箱(%02d,%02d)[%02d] "
                 "->目标(%02d,%02d)[%02d]；从联合路线移除%d个观察点\r\n",
                 Stage2_LogPrefix(), matched_count,
                 final_box_row, final_box_col, final_box_number,
                 final_dest_row, final_dest_col, final_dest_number,
                 removed_observations);
    } else {
        snprintf(buf, sizeof(buf),
                 "%s联合排除法 | 已即时匹配%d对，只剩箱(%02d,%02d) "
                 "->目标(%02d,%02d)唯一关系（双方编号免识别）；"
                 "从联合路线移除%d个观察点\r\n",
                 Stage2_LogPrefix(), matched_count,
                 final_box_row, final_box_col,
                 final_dest_row, final_dest_col,
                 removed_observations);
    }
    WirelessUart_WriteString(buf);
    return 1U;
}

static uint8_t Stage2_AppendPair(int box_idx, int dest_idx)
{
    if (box_idx < 0 || box_idx >= s_box_result_count ||
        dest_idx < 0 || dest_idx >= s_dest_result_count ||
        g_pair_count >= MAX_PAIRS) {
        return 0U;
    }

    g_pairs[g_pair_count].box_row = s_box_results[box_idx].row;
    g_pairs[g_pair_count].box_col = s_box_results[box_idx].col;
    g_pairs[g_pair_count].original_box_row = s_box_results[box_idx].row;
    g_pairs[g_pair_count].original_box_col = s_box_results[box_idx].col;
    g_pairs[g_pair_count].dest_row = s_dest_results[dest_idx].row;
    g_pairs[g_pair_count].dest_col = s_dest_results[dest_idx].col;
    g_pairs[g_pair_count].number = s_box_results[box_idx].number;
    g_pairs[g_pair_count].dest_number = s_dest_results[dest_idx].number;
    g_pairs[g_pair_count].source =
        (s_box_results[box_idx].inferred || s_dest_results[dest_idx].inferred) ?
        STAGE2_PAIR_BY_ELIMINATION : STAGE2_PAIR_BY_NUMBER;
    g_pairs[g_pair_count].is_completed = 0;
    s_pair_push_retry[g_pair_count] = 0;
    s_pair_map_retry[g_pair_count] = 0;
    s_pair_inferred[g_pair_count] =
        (s_box_results[box_idx].inferred || s_dest_results[dest_idx].inferred) ?
        1U : 0U;
    s_pair_deferred_signature[g_pair_count] = 0U;
    s_pair_uncertain[g_pair_count] = 0U;
    g_pair_count++;
    Stage2_MarkProgress();
    return 1U;
}

static void Stage2_BuildPairs(void)
{
    // 兜底：配对前再次确认 AUTO 首箱预载已经在箱子结果表中。
    Stage2_EnsureActivePreloadPresent();

    g_pair_count = 0;
    for (int i = 0; i < MAX_PAIRS; i++) {
        s_pair_push_retry[i] = 0;
        s_pair_map_retry[i] = 0;
        s_pair_inferred[i] = 0;
        s_pair_deferred_signature[i] = 0U;
        s_pair_uncertain[i] = 0U;
    }
    s_stall_confirm_signature = 0U;
    s_stall_confirm_frame = 0U;
    s_hidden_event_pair_idx = -1;
    s_hidden_trigger_active = 0U;
    memset(s_hidden_target_clear, 0, sizeof(s_hidden_target_clear));
    memset(s_reid_rejected, 0, sizeof(s_reid_rejected));

    uint8_t box_used[STAGE2_MAX_ITEMS] = {0};
    uint8_t dest_used[STAGE2_MAX_ITEMS] = {0};
    uint8_t duplicate_box = Stage2_HasDuplicateBoxNumber();
    uint8_t duplicate_dest =
        Stage2_HasDuplicateDestNumber(s_dest_results, s_dest_result_count, 0U);

    /* 第一遍按最近网格距离完成所有编号明确的常规配对，包括重复编号。 */
    uint8_t dest_number_processed[10] = {0};
    for (int seed_d = 0;
         seed_d < s_dest_result_count && g_pair_count < MAX_PAIRS;
         seed_d++) {
        int dest_number = s_dest_results[seed_d].number;
        if (!Stage2_IsEffectiveDestNumber(dest_number)) continue;
        if (dest_number_processed[dest_number]) continue;
        dest_number_processed[dest_number] = 1U;

        while (g_pair_count < MAX_PAIRS) {
            int best_box_idx = -1;
            int best_dest_idx = -1;
            int best_distance = 0;

            for (int b = 0; b < s_box_result_count; b++) {
                if (box_used[b]) continue;
                if (!Stage2_IsEffectiveBoxNumber(s_box_results[b].number)) continue;
                if (s_box_results[b].number != dest_number + 10) continue;

                for (int d = 0; d < s_dest_result_count; d++) {
                    if (dest_used[d]) continue;
                    if (s_dest_results[d].number != dest_number) continue;

                    int distance = abs(s_box_results[b].row - s_dest_results[d].row) +
                                   abs(s_box_results[b].col - s_dest_results[d].col);

                    /*
                     * The loops run in ascending index order.  Updating only
                     * for a shorter distance makes ties stable: box index
                     * first, then destination index.
                     */
                    if (best_box_idx < 0 || distance < best_distance) {
                        best_box_idx = b;
                        best_dest_idx = d;
                        best_distance = distance;
                    }
                }
            }

            if (best_box_idx < 0 || best_dest_idx < 0) break;
            if (!Stage2_AppendPair(best_box_idx, best_dest_idx)) break;

            box_used[best_box_idx] = 1U;
            dest_used[best_dest_idx] = 1U;

        }
    }

    int normal_pair_count = g_pair_count;
    int unmatched_box_count = 0;
    int unmatched_dest_count = 0;
    int unmatched_box_idx = -1;
    int unmatched_dest_idx = -1;

    for (int b = 0; b < s_box_result_count; b++) {
        if (!box_used[b]) {
            unmatched_box_count++;
            unmatched_box_idx = b;
        }
    }
    for (int d = 0; d < s_dest_result_count; d++) {
        if (!dest_used[d]) {
            unmatched_dest_count++;
            unmatched_dest_idx = d;
        }
    }

    /*
     * 最终排除法：全部数据收集后，若只有唯一一箱和唯一一目标未配对，
     * 且其余 n-1 对明确、数量相等、最后一个目标编号未知，则补全最后一对。
     * 已识别但编号不匹配的剩余项必须继续保持 unmatched。
     */
    if (s_box_result_count > 0 &&
        s_box_result_count == s_dest_result_count &&
        normal_pair_count == s_box_result_count - 1 &&
        unmatched_box_count == 1 &&
        unmatched_dest_count == 1 &&
        !Stage2_IsEffectiveDestNumber(s_dest_results[unmatched_dest_idx].number)) {

        int inferred_dest = s_box_results[unmatched_box_idx].number - 10;
        if (Stage2_IsEffectiveDestNumber(inferred_dest)) {
            s_dest_results[unmatched_dest_idx].number = inferred_dest;
            s_dest_results[unmatched_dest_idx].visited = 1U;
            s_dest_results[unmatched_dest_idx].inferred = 1U;

            if (Stage2_AppendPair(unmatched_box_idx, unmatched_dest_idx)) {
                box_used[unmatched_box_idx] = 1U;
                dest_used[unmatched_dest_idx] = 1U;
                char elim_buf[384];
                snprintf(elim_buf, sizeof(elim_buf),
                         "%s排除法 | 箱(%02d,%02d)[%02d] → 目标(%02d,%02d)[%02d]\r\n",
                         Stage2_LogPrefix(),
                         s_box_results[unmatched_box_idx].row,
                         s_box_results[unmatched_box_idx].col,
                         s_box_results[unmatched_box_idx].number,
                         s_dest_results[unmatched_dest_idx].row,
                         s_dest_results[unmatched_dest_idx].col,
                         inferred_dest);
                WirelessUart_WriteString(elim_buf);
                unmatched_box_count = 0;
                unmatched_dest_count = 0;
            }
        } else if (s_box_results[unmatched_box_idx].inferred &&
                   s_dest_results[unmatched_dest_idx].inferred &&
                   !Stage2_IsEffectiveBoxNumber(
                       s_box_results[unmatched_box_idx].number)) {
            /* 联合路线已证明其余 n-1 对明确时，最后一箱和最后一目标
             * 可以都不读取编号。保留两个未知编号，以唯一坐标关系建
             * 固定任务；禁止伪造一个并不存在的数字。 */
            if (Stage2_AppendPair(unmatched_box_idx, unmatched_dest_idx)) {
                box_used[unmatched_box_idx] = 1U;
                dest_used[unmatched_dest_idx] = 1U;
                char elim_buf[384];
                snprintf(elim_buf, sizeof(elim_buf),
                         "%s联合排除法 | 箱(%02d,%02d) ->目标(%02d,%02d) "
                         "（唯一坐标关系，双方编号免识别）\r\n",
                         Stage2_LogPrefix(),
                         s_box_results[unmatched_box_idx].row,
                         s_box_results[unmatched_box_idx].col,
                         s_dest_results[unmatched_dest_idx].row,
                         s_dest_results[unmatched_dest_idx].col);
                WirelessUart_WriteString(elim_buf);
                unmatched_box_count = 0;
                unmatched_dest_count = 0;
            }
        }
    }

    char buf[384];
    snprintf(buf, sizeof(buf), "========== %s配对简报 ==========\r\n",
             Stage2_StageName());
    WirelessUart_WriteString(buf);
    WirelessUart_WriteString("识别：\r\n");
    snprintf(buf, sizeof(buf), "箱子%d个，目标%d个\r\n\r\n",
             s_box_result_count, s_dest_result_count);
    WirelessUart_WriteString(buf);
    if (duplicate_box || duplicate_dest) {
        WirelessUart_WriteString("说明：检测到重复编号，按网格距离最近原则配对\r\n\r\n");
    }
    WirelessUart_WriteString("配对：\r\n");

    for (int i = 0; i < g_pair_count; i++) {
        if (g_pairs[i].source == STAGE2_PAIR_BY_SINGLE_REMAINING) {
            snprintf(buf, sizeof(buf),
                     "%d. 箱(%02d,%02d) -> 目标(%02d,%02d)（唯一剩余关系）\r\n",
                     i + 1,
                     g_pairs[i].box_row, g_pairs[i].box_col,
                     g_pairs[i].dest_row, g_pairs[i].dest_col);
            WirelessUart_WriteString(buf);
            continue;
        }
        if (!Stage2_IsEffectiveBoxNumber(g_pairs[i].number) ||
            !Stage2_IsEffectiveDestNumber(g_pairs[i].dest_number)) {
            snprintf(buf, sizeof(buf),
                     "%d. 箱(%02d,%02d) ->目标(%02d,%02d)"
                     "（联合排除法，双方编号免识别）\r\n",
                     i + 1,
                     g_pairs[i].box_row, g_pairs[i].box_col,
                     g_pairs[i].dest_row, g_pairs[i].dest_col);
            WirelessUart_WriteString(buf);
            continue;
        }
        snprintf(buf, sizeof(buf),
                 "%d. 箱(%02d,%02d)[%02d] → 目标(%02d,%02d)[%02d]%s\r\n",
                 i + 1,
                 g_pairs[i].box_row, g_pairs[i].box_col,
                 g_pairs[i].number,
                 g_pairs[i].dest_row, g_pairs[i].dest_col,
                 g_pairs[i].dest_number,
                 s_pair_inferred[i] ? "（排除法）" : "");
        WirelessUart_WriteString(buf);
    }
    WirelessUart_WriteString("\r\n结果：\r\n");
    snprintf(buf, sizeof(buf), "有效配对%d，未配箱子%d，未配目标%d\r\n",
             g_pair_count, unmatched_box_count, unmatched_dest_count);
    WirelessUart_WriteString(buf);
    WirelessUart_WriteString("====================================\r\n");
    if (unmatched_box_count > 0 || unmatched_dest_count > 0) {
        snprintf(buf, sizeof(buf),
                 "%s配对不完整 | 有效配对%d，未配箱子%d，未配目标%d\r\n",
                 Stage2_LogPrefix(), g_pair_count,
                 unmatched_box_count, unmatched_dest_count);
        WirelessUart_WriteString(buf);
    }
}


static Stage2_PushFailReason_t Stage2_MapNavFailure(void)
{
    switch (Nav_Get_Mission_FailReason()) {
    case NAV_MISSION_FAIL_FINE_ADJUST_EXHAUSTED:
        return STAGE2_PUSH_FAIL_FINE_ADJUST_EXHAUSTED;
    case NAV_MISSION_FAIL_VISUAL_ODOM_DIVERGENCE:
        return STAGE2_PUSH_FAIL_VISUAL_ODOM_DIVERGENCE;
    case NAV_MISSION_FAIL_MAP_SNAPSHOT:
    case NAV_MISSION_FAIL_NAV:
    case NAV_MISSION_FAIL_NONE:
    default:
        return STAGE2_PUSH_FAIL_NAV;
    }
}

static const char *Stage2_NavFailureText(Stage2_PushFailReason_t reason)
{
    switch (reason) {
    case STAGE2_PUSH_FAIL_FINE_ADJUST_EXHAUSTED: return "微调次数耗尽";
    case STAGE2_PUSH_FAIL_VISUAL_ODOM_DIVERGENCE: return "视觉里程计偏离";
    case STAGE2_PUSH_FAIL_NAV: return "规划或导航运动失败";
    case STAGE2_PUSH_FAIL_NONE:
    default: return "无";
    }
}

static void Stage2_ReleaseRefreshTransaction(void)
{
    if (VisionRequest_GetOwner() != VISION_REQUEST_OWNER_STAGE2) return;

    if (VisionRequest_GetStatus() == VISION_REQUEST_COLLECTING) {
        (void)VisionRequest_Cancel(VISION_REQUEST_OWNER_STAGE2);
    } else if (VisionRequest_GetStatus() == VISION_REQUEST_DONE ||
               VisionRequest_GetStatus() == VISION_REQUEST_FAILED) {
        (void)VisionRequest_Release(VISION_REQUEST_OWNER_STAGE2);
    }
}

typedef struct {
    char source_cell[MAP_THREE_FRAME_COUNT];
    char target_cell[MAP_THREE_FRAME_COUNT];
    uint8_t box_count[MAP_THREE_FRAME_COUNT];
    uint8_t target_count[MAP_THREE_FRAME_COUNT];
    uint32_t frame_id[MAP_THREE_FRAME_COUNT];
    char fused_source_cell;
    char fused_target_cell;
    uint8_t fused_box_count;
    uint8_t frame_count;
    uint8_t frames_valid;
    uint8_t frames_increasing;
    uint8_t source_consistent;
    uint8_t box_count_consistent;
    uint8_t consistent;
} Stage2_ReviewEvidence_t;

static const char *Stage2_ExecutionKindText(Stage2_ExecutionKind_t kind)
{
    switch (kind) {
    case STAGE2_EXEC_RETRY_ORIGINAL: return "原位重试";
    case STAGE2_EXEC_RECOVERED_BOX: return "推丢恢复";
    case STAGE2_EXEC_NORMAL:
    default: return "正常执行";
    }
}

static const char *Stage2_PairStatusText(uint8_t status)
{
    switch (status) {
    case 1U: return "成功";
    case 2U: return "失败";
    case 3U: return "本轮跳过";
    case 0U:
    default: return "未完成";
    }
}

static const char *Stage2_ReviewClassText(Stage2_ReviewClass_t result)
{
    switch (result) {
    case STAGE2_REVIEW_SUCCESS: return "成功";
    case STAGE2_REVIEW_NOT_MOVED: return "未推动";
    case STAGE2_REVIEW_SUSPECT_LOST: return "疑似推丢";
    case STAGE2_REVIEW_UNCERTAIN:
    default: return "不确定";
    }
}

static uint8_t Stage2_PointInList(int row, int col,
                                  const int *rows, const int *cols,
                                  uint8_t count)
{
    for (uint8_t i = 0U; i < count; i++) {
        if (rows[i] == row && cols[i] == col) return 1U;
    }
    return 0U;
}

static uint32_t Stage2_SceneSignature(const char map[MAP_ROWS][MAP_COLS])
{
    uint32_t hash = 2166136261UL;
    for (int r = 0; r < MAP_ROWS; r++) {
        for (int c = 0; c < MAP_COLS; c++) {
            uint8_t value = (uint8_t)map[r][c];
            if (value == (uint8_t)'C') value = (uint8_t)'-';
            hash ^= value;
            hash *= 16777619UL;
        }
    }
    return hash == 0U ? 1U : hash;
}

static void Stage2_LogFullMap(const char *tag, uint32_t frame,
                              const char map[MAP_ROWS][MAP_COLS])
{
    char line[96];
    char row[MAP_COLS + 3];
    snprintf(line, sizeof(line), "%s frame=%lu\r\n",
             tag != NULL ? tag : "[STAGE2_MAP]",
             (unsigned long)frame);
    WirelessUart_WriteString(line);
    for (int r = 0; r < MAP_ROWS; r++) {
        for (int c = 0; c < MAP_COLS; c++) row[c] = map[r][c];
        row[MAP_COLS] = '\r';
        row[MAP_COLS + 1] = '\n';
        row[MAP_COLS + 2] = '\0';
        WirelessUart_WriteString(row);
    }
}

static uint8_t Stage2_CarOnPermanentTarget(void)
{
    int car_row;
    int car_col;
    Stage2_GetCarGrid(&car_row, &car_col);
    for (int i = 0; i < g_pair_count; i++) {
        if (g_pairs[i].dest_row == car_row &&
            g_pairs[i].dest_col == car_col) return 1U;
    }
    for (int i = 0; i < s_dest_result_count; i++) {
        if (s_dest_results[i].row == car_row &&
            s_dest_results[i].col == car_col) return 1U;
    }
    return 0U;
}

static int Stage2_FindMissingPair(const char map[MAP_ROWS][MAP_COLS],
                                  int *missing_count)
{
    int selected = -1;
    int count = 0;
    for (int i = 0; i < g_pair_count; i++) {
        int row;
        int col;
        if (g_pairs[i].is_completed != 0U) continue;
        row = g_pairs[i].box_row;
        col = g_pairs[i].box_col;
        if (row < 0 || row >= MAP_ROWS || col < 0 || col >= MAP_COLS ||
            map[row][col] != '$') {
            selected = i;
            count++;
        }
    }
    if (missing_count != NULL) *missing_count = count;
    return selected;
}

static int Stage2_SelectReadyPair(
    const char map[MAP_ROWS][MAP_COLS], int car_r, int car_c,
    uint32_t scene_signature, int *unfinished_count,
    int *confidence_rank)
{
    int selected = -1;
    int selected_distance = 999999;
    int selected_confidence = 999999;
    int unfinished = 0;

    for (int i = 0; i < g_pair_count; i++) {
        int tr;
        int tc;
        int confidence;
        int dr;
        int dc;
        int distance;
        if (g_pairs[i].is_completed != 0U) continue;
        unfinished++;
        if (s_pair_uncertain[i] ||
            s_pair_deferred_signature[i] == scene_signature) continue;
        tr = g_pairs[i].dest_row;
        tc = g_pairs[i].dest_col;
        if (tr < 0 || tr >= MAP_ROWS || tc < 0 || tc >= MAP_COLS ||
            g_pairs[i].box_row < 0 || g_pairs[i].box_row >= MAP_ROWS ||
            g_pairs[i].box_col < 0 || g_pairs[i].box_col >= MAP_COLS ||
            map[g_pairs[i].box_row][g_pairs[i].box_col] != '$') continue;

        confidence = (g_pairs[i].source == STAGE2_PAIR_BY_NUMBER) ? 0 :
                     (g_pairs[i].source == STAGE2_PAIR_BY_ELIMINATION ?
                        1 : 2);
        dr = g_pairs[i].box_row - car_r;
        dc = g_pairs[i].box_col - car_c;
        distance = dr * dr + dc * dc;
        if (confidence < selected_confidence ||
            (confidence == selected_confidence &&
             distance < selected_distance)) {
            selected_confidence = confidence;
            selected_distance = distance;
            selected = i;
        }
    }
    if (unfinished_count != NULL) *unfinished_count = unfinished;
    if (confidence_rank != NULL) *confidence_rank = selected_confidence;
    return selected;
}

static uint8_t Stage2_BoxBelongsToVisiblePair(int row, int col)
{
    for (int i = 0; i < g_pair_count; i++) {
        if (g_pairs[i].is_completed == 0U &&
            g_pairs[i].box_row == row && g_pairs[i].box_col == col) {
            return 1U;
        }
    }
    return 0U;
}

static uint8_t Stage2_AppendPairForSupplementalBox(int row, int col,
                                                   int number)
{
    Stage2_Item_t item;
    int box_idx = -1;
    int dest_idx = -1;
    int best_distance = 0x7fffffff;

    if (!Stage2_IsEffectiveBoxNumber(number)) return 0U;
    memset(&item, 0, sizeof(item));
    item.row = row;
    item.col = col;
    item.number = number;
    item.visited = 1U;
    item.kind = PHASE_BOX;
    Stage2_AddOrUpdateBoxResult(item);

    for (int i = 0; i < s_box_result_count; i++) {
        if (s_box_results[i].row == row &&
            s_box_results[i].col == col &&
            s_box_results[i].number == number) {
            box_idx = i;
            break;
        }
    }
    if (box_idx < 0) return 0U;

    for (int d = 0; d < s_dest_result_count; d++) {
        int used = 0;
        int distance;
        if (s_dest_results[d].number != number - 10) continue;
        for (int p = 0; p < g_pair_count; p++) {
            if (g_pairs[p].dest_row == s_dest_results[d].row &&
                g_pairs[p].dest_col == s_dest_results[d].col) {
                used = 1;
                break;
            }
        }
        if (used) continue;
        distance = abs(row - s_dest_results[d].row) +
                   abs(col - s_dest_results[d].col);
        if (distance < best_distance) {
            best_distance = distance;
            dest_idx = d;
        }
    }
    if (dest_idx < 0 || !Stage2_AppendPair(box_idx, dest_idx)) return 0U;

    {
        char line[320];
        snprintf(line, sizeof(line),
                 "%s补充复认形成新配对 | pair=%d 箱(%02d,%02d)[%02d] "
                 "->目标(%02d,%02d)[%02d]；保留既有完成记录\r\n",
                 Stage2_LogPrefix(), g_pair_count,
                 row, col, number,
                 s_dest_results[dest_idx].row,
                 s_dest_results[dest_idx].col,
                 s_dest_results[dest_idx].number);
        WirelessUart_WriteString(line);
    }
    return 1U;
}

static int Stage2_FindUnknownVisibleBox(
    const char map[MAP_ROWS][MAP_COLS], int *unknown_count)
{
    int car_row;
    int car_col;
    int selected = -1;
    int best_dist = 0x7fffffff;
    int count = 0;
    Stage2_GetCarGrid(&car_row, &car_col);

    for (int r = 0; r < MAP_ROWS; r++) {
        for (int c = 0; c < MAP_COLS; c++) {
            int distance;
            if (map[r][c] != '$' ||
                Stage2_BoxBelongsToVisiblePair(r, c)) continue;
            count++;
            if (s_reid_rejected[r][c]) continue;
            distance = abs(r - car_row) + abs(c - car_col);
            if (distance < best_dist) {
                best_dist = distance;
                selected = r * MAP_COLS + c;
            }
        }
    }
    if (unknown_count != NULL) *unknown_count = count;
    return selected;
}

static void Stage2_UpdateHiddenEvent(int missing_pair_idx)
{
    if (missing_pair_idx == s_hidden_event_pair_idx) return;
    s_hidden_event_pair_idx = missing_pair_idx;
    memset(s_hidden_target_clear, 0, sizeof(s_hidden_target_clear));
    memset(s_reid_rejected, 0, sizeof(s_reid_rejected));
}

static uint8_t Stage2_HiddenTriggerIsStable(
    const char map[MAP_ROWS][MAP_COLS], int missing_pair_idx)
{
    Map_ThreeFrameResult_t result;
    Map_SnapshotInfo_t info;
    Map_FrameSummary_t final_summary;
    char frame_map[MAP_ROWS][MAP_COLS];
    uint8_t supporting_frames = 0U;
    uint32_t previous_frame = 0U;

    if (missing_pair_idx < 0 || missing_pair_idx >= g_pair_count ||
        g_pairs[missing_pair_idx].box_row < 0 ||
        g_pairs[missing_pair_idx].box_row >= MAP_ROWS ||
        g_pairs[missing_pair_idx].box_col < 0 ||
        g_pairs[missing_pair_idx].box_col >= MAP_COLS ||
        Stage2_CarOnPermanentTarget() ||
        !Map_GetCachedSnapshot(frame_map, &info) ||
        !Map_GetThreeFrameResult(&result) || result.success == 0U ||
        result.frame_count < MAP_ADAPTIVE_MIN_FRAME_COUNT ||
        result.frame_count > MAP_THREE_FRAME_COUNT ||
        memcmp(frame_map, map, sizeof(frame_map)) != 0) return 0U;

    for (uint8_t i = 0U; i < result.frame_count; i++) {
        if (result.frames[i].is_valid == 0U ||
            !Map_GetThreeFrameSnapshot(i, frame_map) ||
            (i > 0U &&
             result.frames[i].valid_frame_count <= previous_frame)) return 0U;
        if (frame_map[g_pairs[missing_pair_idx].box_row]
                     [g_pairs[missing_pair_idx].box_col] != '$' &&
            result.frames[i].target_count ==
                (uint8_t)(result.frames[i].box_count + 1U)) {
            supporting_frames++;
        }
        previous_frame = result.frames[i].valid_frame_count;
    }
    if (!Map_SummarizeGrid(map, &final_summary)) return 0U;
    return (previous_frame == info.frame_count &&
            supporting_frames >= MAP_ADAPTIVE_MIN_FRAME_COUNT &&
            map[g_pairs[missing_pair_idx].box_row]
               [g_pairs[missing_pair_idx].box_col] != '$' &&
            final_summary.target_count ==
                (uint8_t)(final_summary.box_count + 1U)) ? 1U : 0U;
}

static uint8_t Stage2_IsKnownLedgerBoxCell(int row, int col)
{
    for (int i = 0; i < g_pair_count; i++) {
        if (g_pairs[i].is_completed == 0U &&
            g_pairs[i].box_row == row && g_pairs[i].box_col == col) {
            return 1U;
        }
    }
    return 0U;
}

static uint8_t Stage2_EjectCellHasExit(
    const char map[MAP_ROWS][MAP_COLS], int row, int col)
{
    static const int dr[4] = {-1, 1, 0, 0};
    static const int dc[4] = {0, 0, -1, 1};
    int free_neighbors = 0;
    for (int i = 0; i < 4; i++) {
        int nr = row + dr[i];
        int nc = col + dc[i];
        char value;
        if (nr < 0 || nr >= MAP_ROWS || nc < 0 || nc >= MAP_COLS) continue;
        value = map[nr][nc];
        if (value == '-' || value == '.' || value == 'C') free_neighbors++;
    }
    return free_neighbors >= 2 ? 1U : 0U;
}

static uint8_t Stage2_FindProbeDirection(
    const char map[MAP_ROWS][MAP_COLS], int target_row, int target_col,
    int *approach_row, int *approach_col, int *eject_row, int *eject_col)
{
    static const int dr[4] = {-1, 1, 0, 0};
    static const int dc[4] = {0, 0, -1, 1};
    uint8_t maze[GRID_ROWS][GRID_COLS];
    int car_row;
    int car_col;

    Stage2_GetCarGrid(&car_row, &car_col);
    for (int r = 0; r < MAP_ROWS; r++) {
        for (int c = 0; c < MAP_COLS; c++) {
            char value = map[r][c];
            maze[r][c] = (value == '#' || value == '$' || value == 't' ||
                          value == '*') ? 1U : 0U;
        }
    }
    maze[target_row][target_col] = 1U;

    for (int i = 0; i < 4; i++) {
        int ar = target_row - dr[i];
        int ac = target_col - dc[i];
        int er = target_row + dr[i];
        int ec = target_col + dc[i];
        PathResult_t route;
        if (ar < 0 || ar >= MAP_ROWS || ac < 0 || ac >= MAP_COLS ||
            er < 0 || er >= MAP_ROWS || ec < 0 || ec >= MAP_COLS ||
            !((map[ar][ac] == '-') ||
              (ar == car_row && ac == car_col && map[ar][ac] == 'C')) ||
            map[er][ec] != '-' ||
            Stage2_IsKnownLedgerBoxCell(er, ec) ||
            !Stage2_EjectCellHasExit(map, er, ec)) continue;
        route = astar_search(maze, (Point_t){(int8_t)car_row, (int8_t)car_col},
                             (Point_t){(int8_t)ar, (int8_t)ac},
                             (Point_t){-1, -1});
        if (!route.success) continue;
        *approach_row = ar;
        *approach_col = ac;
        *eject_row = er;
        *eject_col = ec;
        return 1U;
    }
    return 0U;
}

static uint8_t Stage2_StartLocalReidentify(
    int missing_pair_idx, int box_row, int box_col,
    const char map[MAP_ROWS][MAP_COLS])
{
    char line[256];
    App_Action_Stop();
    App_Action_BeginObservationSession(box_row, box_col);
    App_Action_Start_Approach(box_row, box_col, APP_MODE_AUTO, 1U, map);
    if (App_Action_GetStatus() == ACT_FAILED) {
        App_Action_EndObservationSession();
        s_reid_rejected[box_row][box_col] = 1U;
        return 0U;
    }
    memset(&s_hidden_recovery, 0, sizeof(s_hidden_recovery));
    s_hidden_recovery.active = 1U;
    s_hidden_recovery.from_probe = 0U;
    s_hidden_recovery.missing_pair_idx = missing_pair_idx;
    s_hidden_recovery.eject_row = box_row;
    s_hidden_recovery.eject_col = box_col;
    s_hidden_recovery.step = STAGE2_RECOVERY_LOCAL_REID_APPROACH;
    s_hidden_recovery.step_start_ms = g_sys_ms;
    s_stage2_state = STAGE2_HIDDEN_RECOVERY;
    snprintf(line, sizeof(line),
             "%s局部复认启动 | mode=%s 配对=%d 箱格=(%02d,%02d)\r\n",
             Stage2_LogPrefix(),
             missing_pair_idx >= 0 ? "MOVED_PAIR" : "SUPPLEMENTAL_UNPAIRED",
             missing_pair_idx + 1, box_row, box_col);
    WirelessUart_WriteString(line);
    Stage2_MarkProgress();
    return 1U;
}

static uint8_t Stage2_StartHiddenProbe(
    int missing_pair_idx, int target_row, int target_col,
    const char map[MAP_ROWS][MAP_COLS], uint32_t frame)
{
    char forced_map[MAP_ROWS][MAP_COLS];
    Map_FrameSummary_t summary;
    char line[320];
    int ar;
    int ac;
    int er;
    int ec;
    static const int dr[4] = {-1, 1, 0, 0};
    static const int dc[4] = {0, 0, -1, 1};

    if (map[target_row][target_col] != '.' ||
        s_hidden_target_clear[target_row][target_col] ||
        !Stage2_FindProbeDirection(map, target_row, target_col,
                                   &ar, &ac, &er, &ec) ||
        !Map_SummarizeGrid(map, &summary)) return 0U;

    memcpy(forced_map, map, sizeof(forced_map));
    forced_map[target_row][target_col] = '#';
    for (int i = 0; i < 4; i++) {
        int nr = target_row + dr[i];
        int nc = target_col + dc[i];
        if (nr >= 0 && nr < MAP_ROWS && nc >= 0 && nc < MAP_COLS &&
            !(nr == ar && nc == ac)) forced_map[nr][nc] = '#';
    }
    forced_map[ar][ac] = '-';

    App_Action_Stop();
    App_Action_EndObservationSession();
    App_Action_Start_Approach(target_row, target_col, APP_MODE_AUTO, 0U,
                              forced_map);
    if (App_Action_GetStatus() == ACT_FAILED) return 0U;

    memset(&s_hidden_recovery, 0, sizeof(s_hidden_recovery));
    s_hidden_recovery.active = 1U;
    s_hidden_recovery.from_probe = 1U;
    s_hidden_recovery.missing_pair_idx = missing_pair_idx;
    s_hidden_recovery.target_row = target_row;
    s_hidden_recovery.target_col = target_col;
    s_hidden_recovery.approach_row = ar;
    s_hidden_recovery.approach_col = ac;
    s_hidden_recovery.eject_row = er;
    s_hidden_recovery.eject_col = ec;
    s_hidden_recovery.pre_box_count = summary.box_count;
    s_hidden_recovery.pre_target_count = summary.target_count;
    s_hidden_recovery.pre_frame = frame;
    s_hidden_recovery.step_start_ms = g_sys_ms;
    s_hidden_recovery.step = STAGE2_RECOVERY_PROBE_APPROACH;
    memcpy(s_hidden_recovery.pre_map, map, sizeof(s_hidden_recovery.pre_map));
    s_stage2_state = STAGE2_HIDDEN_RECOVERY;

    snprintf(line, sizeof(line),
             "%s隐藏箱物理探测启动 | missing_pair=%d T=(%02d,%02d) "
             "A=(%02d,%02d) E=(%02d,%02d) pre(B=%d,T=%d) frame=%lu\r\n",
             Stage2_LogPrefix(), missing_pair_idx + 1,
             target_row, target_col, ar, ac, er, ec,
             s_hidden_recovery.pre_box_count,
             s_hidden_recovery.pre_target_count,
             (unsigned long)frame);
    WirelessUart_WriteString(line);
    Stage2_LogFullMap("[HIDDEN_PROBE_PRE_MAP]", frame, map);
    Stage2_MarkProgress();
    return 1U;
}

static void Stage2_ApplyExplicitSceneBlocks(int active_pair_idx)
{
    int rows[24];
    int cols[24];
    int count = 0;

    for (int i = 0; i < g_pair_count && count < 24; i++) {
        if (i == active_pair_idx || g_pairs[i].is_completed != 0U) continue;
        if (g_pairs[i].box_row >= 0 && g_pairs[i].box_row < MAP_ROWS &&
            g_pairs[i].box_col >= 0 && g_pairs[i].box_col < MAP_COLS) {
            rows[count] = g_pairs[i].box_row;
            cols[count] = g_pairs[i].box_col;
            count++;
        }
    }
    /* 数量不匹配只记录疑点，不再把未排查目的地注入普通推箱障碍；
     * 目的地物理探测若最终触发，会使用自己的 forced_map 隔离场景。 */
    Nav_Set_Explicit_SceneBlocks(rows, cols, count);
}

static void Stage2_StartProbeLeave(const char *reason)
{
    char line[256];
    App_Action_Stop();
    App_Action_EndObservationSession();
    Stage2_StopBottomNav();
    Move_Stop();
    g_pos_locked_axis =
        (s_hidden_recovery.approach_row !=
         s_hidden_recovery.target_row) ? 1U : 2U;
    Move_To_WithMinSpeed(
        GRID_ROW_TO_X_CM(s_hidden_recovery.approach_row),
        GRID_COL_TO_Y_CM(s_hidden_recovery.approach_col));
    s_hidden_recovery.step = STAGE2_RECOVERY_PROBE_LEAVE;
    s_hidden_recovery.step_start_ms = g_sys_ms;
    snprintf(line, sizeof(line),
             "%s隐藏箱探测撤离 | T=(%02d,%02d)->A=(%02d,%02d) 原因=%s\r\n",
             Stage2_LogPrefix(),
             s_hidden_recovery.target_row,
             s_hidden_recovery.target_col,
             s_hidden_recovery.approach_row,
             s_hidden_recovery.approach_col,
             reason != NULL ? reason : "-");
    WirelessUart_WriteString(line);
}

static void Stage2_FinishRecoveryToFreshSelection(void)
{
    App_Action_Stop();
    App_Action_EndObservationSession();
    Stage2_StopBottomNav();
    Move_Stop();
    g_pos_locked_axis = 0U;
    memset(&s_hidden_recovery, 0, sizeof(s_hidden_recovery));
    Stage2_BeginSingleRescueCheck(STAGE2_PUSH_SELECT);
}

static void Stage2_RetryProbeMap(const char *reason)
{
    char line[256];
    if (VisionRequest_GetOwner() == VISION_REQUEST_OWNER_STAGE2) {
        VisionRequest_Status_t status = VisionRequest_GetStatus();
        if (status == VISION_REQUEST_COLLECTING) {
            (void)VisionRequest_Cancel(VISION_REQUEST_OWNER_STAGE2);
        } else {
            (void)VisionRequest_Release(VISION_REQUEST_OWNER_STAGE2);
        }
    }
    if (s_hidden_recovery.map_retry_count < 255U) {
        s_hidden_recovery.map_retry_count++;
    }
    s_hidden_recovery.step = STAGE2_RECOVERY_PROBE_MAP_START;
    s_hidden_recovery.step_start_ms = g_sys_ms;
    snprintf(line, sizeof(line),
             "[HIDDEN_PROBE_MAP_RETRY] retry=%u request=%s reason=%s\r\n",
             (unsigned int)s_hidden_recovery.map_retry_count,
             s_hidden_recovery.map_retry_count < STAGE2_MAP_FAST_RETRY_MAX ?
                "CURRENT_CELL" : "DEFAULT_0205",
             reason != NULL ? reason : "-");
    WirelessUart_WriteString(line);
}

static uint8_t Stage2_PrepareAttemptContext(int pair_idx,
                                             Stage2_ExecutionKind_t kind)
{
    char map[MAP_ROWS][MAP_COLS];
    char frame_map[MAP_ROWS][MAP_COLS];
    Map_SnapshotInfo_t info;
    Map_ThreeFrameResult_t baseline;
    Box_Dest_Pair_t *pair;
    uint32_t previous_frame = 0U;
    uint8_t baseline_box_count = 0U;

    if (pair_idx < 0 || pair_idx >= g_pair_count ||
        !Map_GetCachedSnapshot(map, &info) ||
        !Map_GetThreeFrameResult(&baseline) ||
        baseline.success == 0U ||
        baseline.frame_count < MAP_ADAPTIVE_MIN_FRAME_COUNT ||
        baseline.frame_count > MAP_THREE_FRAME_COUNT) {
        return 0U;
    }
    pair = &g_pairs[pair_idx];
    if (pair->box_row < 0 || pair->box_row >= MAP_ROWS ||
        pair->box_col < 0 || pair->box_col >= MAP_COLS ||
        pair->dest_row < 0 || pair->dest_row >= MAP_ROWS ||
        pair->dest_col < 0 || pair->dest_col >= MAP_COLS) {
        return 0U;
    }

    /*
     * start_box_count 必须来自本次任务前最新的一轮有效自适应地图，而不是
     * 初始识别阶段永久保存的数量，也不能由目标数量反推。目标格可能被 C
     * 覆盖，因此这里只要求实际采集帧中的当前箱格和全场箱数稳定。
     */
    for (uint8_t i = 0U; i < baseline.frame_count; i++) {
        if (!Map_GetThreeFrameSnapshot(i, frame_map) ||
            baseline.frames[i].is_valid == 0U ||
            (i == 0U && baseline.frames[i].valid_frame_count <=
                            s_push_refresh_old_frame) ||
            (i > 0U && baseline.frames[i].valid_frame_count <= previous_frame) ||
            frame_map[pair->box_row][pair->box_col] != '$') {
            return 0U;
        }
        if (i == 0U) baseline_box_count = baseline.frames[i].box_count;
        else if (baseline.frames[i].box_count != baseline_box_count) return 0U;
        previous_frame = baseline.frames[i].valid_frame_count;
    }
    if (baseline_box_count == 0U || previous_frame != info.frame_count ||
        map[pair->box_row][pair->box_col] != '$') {
        return 0U;
    }

    memset(&s_push_attempt, 0, sizeof(s_push_attempt));
    s_push_attempt.source_row = pair->box_row;
    s_push_attempt.source_col = pair->box_col;
    s_push_attempt.original_row = pair->original_box_row;
    s_push_attempt.original_col = pair->original_box_col;
    s_push_attempt.target_row = pair->dest_row;
    s_push_attempt.target_col = pair->dest_col;
    s_push_attempt.box_number = pair->number;
    s_push_attempt.target_number = pair->dest_number;
    s_push_attempt.pair_source = pair->source;
    s_push_attempt.start_map_frame = previous_frame;
    s_push_attempt.kind = kind;
    s_push_attempt.start_box_count = (int)baseline_box_count;
    s_push_attempt.start_target_count = 0;

    for (int r = 0; r < MAP_ROWS; r++) {
        for (int c = 0; c < MAP_COLS; c++) {
            if (map[r][c] == '$' &&
                s_push_attempt.start_box_coord_count < STAGE2_MAX_ITEMS) {
                uint8_t n = s_push_attempt.start_box_coord_count++;
                s_push_attempt.start_box_row[n] = r;
                s_push_attempt.start_box_col[n] = c;
            }
            if (map[r][c] == '.') {
                s_push_attempt.start_target_count++;
            }
        }
    }
    for (int i = 0; i < g_pair_count; i++) {
        if (i == pair_idx || g_pairs[i].is_completed != 0U ||
            s_push_attempt.other_box_count >= MAX_PAIRS ||
            g_pairs[i].box_row < 0 || g_pairs[i].box_row >= MAP_ROWS ||
            g_pairs[i].box_col < 0 || g_pairs[i].box_col >= MAP_COLS ||
            map[g_pairs[i].box_row][g_pairs[i].box_col] != '$') continue;
        s_push_attempt.other_box_row[s_push_attempt.other_box_count] =
            g_pairs[i].box_row;
        s_push_attempt.other_box_col[s_push_attempt.other_box_count] =
            g_pairs[i].box_col;
        s_push_attempt.other_box_count++;
    }

    s_execution_sequence++;
    s_push_attempt.execution_sequence = s_execution_sequence;
    s_pair_map_retry[pair_idx] = 0U;
    s_refresh_purpose = STAGE2_REFRESH_RESULT_REVIEW;
    {
        char line[384];
        snprintf(line, sizeof(line),
                 "%s规划输入锁定 | pair=%d/%d fused_frames=%u "
                 "revisions=%lu/%lu/%lu chosen=%lu age=%lums "
                 "at_ms=%lu box=(%02d,%02d) target=(%02d,%02d)\r\n",
                 Stage2_LogPrefix(), pair_idx + 1, g_pair_count,
                 (unsigned int)baseline.frame_count,
                 (unsigned long)baseline.frames[0].valid_frame_count,
                 (unsigned long)(baseline.frame_count > 1U ?
                     baseline.frames[1].valid_frame_count : 0U),
                 (unsigned long)(baseline.frame_count > 2U ?
                     baseline.frames[2].valid_frame_count : 0U),
                 (unsigned long)info.frame_count,
                 (unsigned long)info.age_ms,
                 (unsigned long)g_sys_ms,
                 pair->box_row, pair->box_col,
                 pair->dest_row, pair->dest_col);
        WirelessUart_WriteString(line);
    }
    return 1U;
}

static void Stage2_LaunchPreparedPairMission(int pair_idx)
{
    char buf[448];
    char identity[96];
    Box_Dest_Pair_t *pair = &g_pairs[pair_idx];

    Stage2_FormatPairIdentity(pair, identity, sizeof(identity));

    snprintf(buf, sizeof(buf),
             "%s执行序号%lu | 配对表第%d/%d项 状态=%s 模式=%s "
             "%s 当前箱(%02d,%02d) 原始箱(%02d,%02d) "
             "目标(%02d,%02d) 坐标来源=%s "
             "start_box_count=%d 调试可见目标=%d（不参与成功硬判定）\r\n",
             Stage2_LogPrefix(),
             (unsigned long)s_push_attempt.execution_sequence,
             pair_idx + 1, g_pair_count,
             Stage2_PairStatusText(pair->is_completed),
             Stage2_ExecutionKindText(s_push_attempt.kind), identity,
             pair->box_row, pair->box_col,
             pair->original_box_row, pair->original_box_col,
             pair->dest_row, pair->dest_col,
             (pair->box_row == pair->original_box_row &&
              pair->box_col == pair->original_box_col) ?
                 "原始坐标" : "推丢后更新坐标",
             s_push_attempt.start_box_count,
             s_push_attempt.start_target_count);
    WirelessUart_WriteString(buf);

    Nav_Set_Explicit_Mission(pair->box_row, pair->box_col,
                             pair->dest_row, pair->dest_col);
    Stage2_ApplyExplicitSceneBlocks(pair_idx);
    s_stage2_state = STAGE2_PUSH_MONITOR;
    Stage2_MarkProgress();
}

static void Stage2_StartPairMission(int pair_idx,
                                    Stage2_ExecutionKind_t kind)
{
    char buf[448];
    char identity[96];
    Box_Dest_Pair_t *pair = &g_pairs[pair_idx];

    Stage2_FormatPairIdentity(pair, identity, sizeof(identity));

    if (Stage2_PrepareAttemptContext(pair_idx, kind)) {
        Stage2_LaunchPreparedPairMission(pair_idx);
        return;
    }

    snprintf(buf, sizeof(buf),
             "%s配对表第%d项缺少任务前最新有效三帧基准 | 状态=%s "
             "%s 当前箱(%02d,%02d) 初识箱(%02d,%02d) 目标(%02d,%02d)，"
             "下一状态=获取任务基准三帧\r\n",
             Stage2_LogPrefix(), pair_idx + 1,
             Stage2_PairStatusText(pair->is_completed),
             identity,
             pair->box_row, pair->box_col,
             pair->original_box_row, pair->original_box_col,
             pair->dest_row, pair->dest_col);
    WirelessUart_WriteString(buf);
    memset(&s_push_attempt, 0, sizeof(s_push_attempt));
    s_push_attempt.source_row = pair->box_row;
    s_push_attempt.source_col = pair->box_col;
    s_push_attempt.original_row = pair->original_box_row;
    s_push_attempt.original_col = pair->original_box_col;
    s_push_attempt.target_row = pair->dest_row;
    s_push_attempt.target_col = pair->dest_col;
    s_push_attempt.box_number = pair->number;
    s_push_attempt.target_number = pair->dest_number;
    s_push_attempt.pair_source = pair->source;
    s_push_attempt.start_box_count = -1;
    s_push_attempt.start_target_count = -1;
    s_push_attempt.kind = kind;
    s_pair_map_retry[pair_idx] = 0U;
    s_refresh_purpose = STAGE2_REFRESH_PAIR_BASELINE;
    s_stage2_state = STAGE2_PUSH_REFRESH_START;
}

static uint8_t Stage2_LoadReviewEvidence(
    const Map_ThreeFrameResult_t *result, Stage2_ReviewEvidence_t *evidence)
{
    char map[MAP_ROWS][MAP_COLS];
    int row;
    int col;

    if (result == NULL || evidence == NULL ||
        result->success == 0U ||
        result->frame_count < MAP_ADAPTIVE_MIN_FRAME_COUNT ||
        result->frame_count > MAP_THREE_FRAME_COUNT ||
        s_push_attempt.source_row < 0 ||
        s_push_attempt.source_row >= MAP_ROWS ||
        s_push_attempt.source_col < 0 ||
        s_push_attempt.source_col >= MAP_COLS ||
        s_push_attempt.target_row < 0 ||
        s_push_attempt.target_row >= MAP_ROWS ||
        s_push_attempt.target_col < 0 ||
        s_push_attempt.target_col >= MAP_COLS) return 0U;

    memset(evidence, 0, sizeof(*evidence));
    evidence->frame_count = result->frame_count;
    evidence->frames_valid = 1U;
    evidence->frames_increasing = 1U;
    evidence->source_consistent = 1U;
    evidence->box_count_consistent = 1U;
    memcpy(s_review_map, result->final_grid, sizeof(s_review_map));
    for (uint8_t i = 0U; i < result->frame_count; i++) {
        if (!Map_GetThreeFrameSnapshot(i, map)) return 0U;
        evidence->source_cell[i] =
            map[s_push_attempt.source_row][s_push_attempt.source_col];
        evidence->target_cell[i] =
            map[s_push_attempt.target_row][s_push_attempt.target_col];
        evidence->box_count[i] = result->frames[i].box_count;
        evidence->target_count[i] = result->frames[i].target_count;
        evidence->frame_id[i] = result->frames[i].valid_frame_count;
        if (result->frames[i].is_valid == 0U) {
            evidence->frames_valid = 0U;
        }
        if (i > 0U) {
            if (evidence->source_cell[i] != evidence->source_cell[0]) {
                evidence->source_consistent = 0U;
            }
            if (evidence->box_count[i] != evidence->box_count[0]) {
                evidence->box_count_consistent = 0U;
            }
            if (evidence->frame_id[i] <= evidence->frame_id[i - 1U]) {
                evidence->frames_increasing = 0U;
            }
        }
    }
    if (evidence->frame_id[0] <= s_push_refresh_old_frame) {
        evidence->frames_increasing = 0U;
    }
    evidence->fused_source_cell =
        result->final_grid[s_push_attempt.source_row]
                          [s_push_attempt.source_col];
    evidence->fused_target_cell =
        result->final_grid[s_push_attempt.target_row]
                          [s_push_attempt.target_col];
    for (row = 0; row < MAP_ROWS; row++) {
        for (col = 0; col < MAP_COLS; col++) {
            if (result->final_grid[row][col] == '$' &&
                evidence->fused_box_count < 255U) {
                evidence->fused_box_count++;
            }
        }
    }
    evidence->consistent =
        (evidence->frames_valid && evidence->frames_increasing &&
         evidence->source_consistent && evidence->box_count_consistent) ? 1U : 0U;
    return 1U;
}

static uint8_t Stage2_CandidatePresentInAllFrames(int row, int col,
                                                  uint8_t frame_count)
{
    char map[MAP_ROWS][MAP_COLS];
    for (uint8_t i = 0U; i < frame_count; i++) {
        if (!Map_GetThreeFrameSnapshot(i, map) || map[row][col] != '$') {
            return 0U;
        }
    }
    return 1U;
}

static uint8_t Stage2_BuildRecoveryCandidates(uint8_t frame_count)
{
    s_recovery_candidate_count = 0U;
    for (int r = 0; r < MAP_ROWS; r++) {
        for (int c = 0; c < MAP_COLS; c++) {
            if (s_review_map[r][c] != '$' ||
                !Stage2_CandidatePresentInAllFrames(
                    r, c, frame_count) ||
                (r == s_push_attempt.source_row &&
                 c == s_push_attempt.source_col) ||
                Stage2_PointInList(r, c,
                    s_push_attempt.start_box_row,
                    s_push_attempt.start_box_col,
                    s_push_attempt.start_box_coord_count) ||
                Stage2_PointInList(r, c,
                    s_push_attempt.other_box_row,
                    s_push_attempt.other_box_col,
                    s_push_attempt.other_box_count)) {
                continue;
            }

            if (s_recovery_candidate_count < STAGE2_RECOVERY_CANDIDATE_MAX) {
                uint8_t pos = s_recovery_candidate_count++;
                s_recovery_candidates[pos].row = r;
                s_recovery_candidates[pos].col = c;
            }
        }
    }
    return s_recovery_candidate_count;
}

static Stage2_ReviewClass_t Stage2_ClassifyReview(
    const Stage2_ReviewEvidence_t *evidence)
{
    if (evidence == NULL || !evidence->consistent ||
        s_push_attempt.start_box_count <= 0) {
        return STAGE2_REVIEW_UNCERTAIN;
    }
    if (evidence->fused_source_cell != '$' &&
        evidence->fused_box_count == s_push_attempt.start_box_count - 1) {
        return STAGE2_REVIEW_SUCCESS;
    }
    if (evidence->fused_source_cell == '$' &&
        evidence->fused_box_count == s_push_attempt.start_box_count) {
        return STAGE2_REVIEW_NOT_MOVED;
    }
    if (evidence->fused_source_cell != '$' &&
        evidence->fused_box_count == s_push_attempt.start_box_count) {
        /* 推丢恢复必须保留三张独立地图作为定位证据。 */
        return (evidence->frame_count == MAP_THREE_FRAME_COUNT &&
                Stage2_BuildRecoveryCandidates(evidence->frame_count) == 1U) ?
            STAGE2_REVIEW_SUSPECT_LOST : STAGE2_REVIEW_UNCERTAIN;
    }
    return STAGE2_REVIEW_UNCERTAIN;
}

static void Stage2_LogReview(const Stage2_ReviewEvidence_t *evidence,
                             Stage2_ReviewClass_t classification,
                             const char *next_state, const char *reason)
{
    char buf[512];
    char identity[96];
    int pair_idx = s_cur_target_idx;
    int current_row = s_push_attempt.source_row;
    int current_col = s_push_attempt.source_col;

    if (pair_idx >= 0 && pair_idx < g_pair_count) {
        current_row = g_pairs[pair_idx].box_row;
        current_col = g_pairs[pair_idx].box_col;
        Stage2_FormatPairIdentity(&g_pairs[pair_idx], identity,
                                  sizeof(identity));
    } else {
        snprintf(identity, sizeof(identity), "来源=%s",
                 Stage2_PairSourceText(s_push_attempt.pair_source));
    }
    snprintf(buf, sizeof(buf),
             "%s复核上下文 | 配对表第%d/%d项 %s "
             "本次原箱格(%02d,%02d) 初识箱格(%02d,%02d) "
             "当前更新箱格(%02d,%02d) 目标(%02d,%02d) "
             "start_box_count=%d\r\n",
             Stage2_LogPrefix(), pair_idx + 1, g_pair_count,
             identity,
             s_push_attempt.source_row, s_push_attempt.source_col,
             s_push_attempt.original_row, s_push_attempt.original_col,
             current_row, current_col,
             s_push_attempt.target_row, s_push_attempt.target_col,
             s_push_attempt.start_box_count);
    WirelessUart_WriteString(buf);

    if (evidence != NULL) {
        for (uint8_t i = 0U; i < evidence->frame_count; i++) {
            snprintf(buf, sizeof(buf),
                      "%s复核帧%u #%lu | 原箱格(%02d,%02d)='%c' "
                      "全场箱=%u | 调试：目标格(%02d,%02d)='%c' 可见目标=%u "
                      "（目标信息不参与成功硬判定）\r\n",
                      Stage2_LogPrefix(), (unsigned int)(i + 1U),
                      (unsigned long)evidence->frame_id[i],
                      s_push_attempt.source_row, s_push_attempt.source_col,
                      evidence->source_cell[i],
                      (unsigned int)evidence->box_count[i],
                      s_push_attempt.target_row, s_push_attempt.target_col,
                      evidence->target_cell[i],
                      (unsigned int)evidence->target_count[i]);
            WirelessUart_WriteString(buf);
        }
        snprintf(buf, sizeof(buf),
                  "%s复核融合 | 实际帧数=%u 原箱格='%c' 全场箱=%u "
                  "start_box_count=%d "
                  "有效帧=%s 帧号递增=%s 原箱格一致=%s 箱数一致=%s "
                  "采集证据一致=%s | 调试：目标格='%c' 起始可见目标=%d "
                  "（不参与成功硬判定） | 最终分类=%s 条件=%s 下一状态=%s\r\n",
                  Stage2_LogPrefix(),
                  (unsigned int)evidence->frame_count,
                  evidence->fused_source_cell,
                  (unsigned int)evidence->fused_box_count,
                  s_push_attempt.start_box_count,
                  evidence->frames_valid ? "是" : "否",
                  evidence->frames_increasing ? "是" : "否",
                  evidence->source_consistent ? "是" : "否",
                  evidence->box_count_consistent ? "是" : "否",
                  evidence->consistent ? "是" : "否",
                  evidence->fused_target_cell,
                  s_push_attempt.start_target_count,
                  Stage2_ReviewClassText(classification),
                  reason != NULL ? reason : "-", next_state);
    } else {
        snprintf(buf, sizeof(buf),
                   "%s复核无有效自适应地图 | 本次原箱格(%02d,%02d) "
                   "%s 目标(%02d,%02d) start_box_count=%d "
                   "最终分类=不确定 条件=%s 下一状态=%s\r\n",
                   Stage2_LogPrefix(),
                   s_push_attempt.source_row, s_push_attempt.source_col,
                   identity,
                   s_push_attempt.target_row, s_push_attempt.target_col,
                  s_push_attempt.start_box_count,
                  reason != NULL ? reason : "-", next_state);
    }
    WirelessUart_WriteString(buf);
}

static void Stage2_ClearPairTransactions(void)
{
    Stage2_ReleaseRefreshTransaction();
    Stage2_StopBottomNav();
    App_Action_Stop();
    App_Posture_Stop();
    Move_Stop();
    s_recovery_candidate_count = 0U;
}

static void Stage2_SetIncomplete(const char *reason)
{
    char buf[320];

    if (s_stage2_state == STAGE2_INCOMPLETE &&
        s_stage2_result == STAGE2_RESULT_INCOMPLETE) return;
    s_stage2_failure_reason = (reason != NULL) ?
        reason : "第二/三关任务状态机无法继续";
    Stage2_ClearPairTransactions();
    s_stage2_result = STAGE2_RESULT_INCOMPLETE;
    s_stage2_state = STAGE2_INCOMPLETE;
    Stage2_MarkProgress();
    snprintf(buf, sizeof(buf),
             "%s任务无法继续 | state=%d 原因=%s，等待比赛顺序层保底返航接管\r\n",
             Stage2_LogPrefix(), (int)s_stage2_state,
             s_stage2_failure_reason);
    WirelessUart_WriteString(buf);
}

static void Stage2_EnterPushSelect(uint8_t request_rescue_check)
{
    s_stage2_state = STAGE2_PUSH_SELECT;
    s_single_rescue_resume_state = STAGE2_PUSH_SELECT;
    s_single_rescue_check_done = request_rescue_check ? 0U : 1U;
    s_single_rescue_map_retry = 0U;
    s_single_rescue_start_ms = 0U;
    s_single_rescue_retry_wait_ms = 0U;
    Stage2_MarkProgress();
}

static void Stage2_BeginSingleRescueCheck(
    Logic_Stage2_State_t resume_state)
{
    s_single_rescue_resume_state = resume_state;
    s_single_rescue_check_done = 0U;
    s_single_rescue_map_retry = 0U;
    s_single_rescue_start_ms = 0U;
    s_single_rescue_retry_wait_ms = 0U;
    s_stage2_state = STAGE2_SINGLE_RESCUE_START;
    Stage2_MarkProgress();
}

static void Stage2_RequestIncompleteAfterRescue(const char *reason)
{
    if (s_stage2_state == STAGE2_INCOMPLETE &&
        s_stage2_result == STAGE2_RESULT_INCOMPLETE) return;

    /* All callers reach here only after the current action has ended or after
     * an invalid transaction was stopped.  Do not inspect a cached map: route
     * through a new 2+1 map transaction before committing INCOMPLETE. */
    Stage2_ClearPairTransactions();
    s_incomplete_after_rescue_reason = (reason != NULL) ?
        reason : "第二/三关任务状态机无法继续";
    Stage2_EnterPushSelect(1U);
}

static void Stage2_CompleteSingleRescueCheckWithoutTrigger(void)
{
    const char *pending_reason = s_incomplete_after_rescue_reason;

    s_single_rescue_check_done = 1U;
    s_single_rescue_start_ms = 0U;
    s_single_rescue_retry_wait_ms = 0U;
    if (pending_reason != NULL) {
        s_incomplete_after_rescue_reason = NULL;
        Stage2_SetIncomplete(pending_reason);
    } else if (s_single_rescue_resume_state == STAGE2_PUSH_SELECT) {
        Stage2_EnterPushSelect(0U);
    } else {
        if (s_single_rescue_resume_state == STAGE2_READ_VISION) {
            char buf[192];
            __disable_irq();
            g_vision2_state.is_valid = 0;
            __enable_irq();
            s_vision_wait_ms = g_sys_ms;
            Stage2_ResetVisionVote();
            snprintf(buf, sizeof(buf),
                     "%s末箱条件未满足，开始识别%s\r\n",
                     Stage2_LogPrefix(), Stage2_ObjectName());
            WirelessUart_WriteString(buf);
        }
        s_stage2_state = s_single_rescue_resume_state;
        Stage2_MarkProgress();
    }
}

static void Stage2_ScheduleSingleRescueMapRetry(const char *reason)
{
    char buf[320];

    Stage2_ReleaseRefreshTransaction();
    if (s_single_rescue_map_retry < 255U) s_single_rescue_map_retry++;
    if (s_single_rescue_map_retry >= STAGE2_SINGLE_RESCUE_MAP_RETRY_MAX) {
        snprintf(buf, sizeof(buf),
                 "%s末箱救援未触发 | 原因=最新稳定地图获取失败，有限重试耗尽 %u/%u（%s）\r\n",
                 Stage2_LogPrefix(),
                 (unsigned int)s_single_rescue_map_retry,
                 (unsigned int)STAGE2_SINGLE_RESCUE_MAP_RETRY_MAX,
                 reason != NULL ? reason : "-");
        WirelessUart_WriteString(buf);
        Stage2_CompleteSingleRescueCheckWithoutTrigger();
        return;
    }

    s_single_rescue_start_ms = 0U;
    s_single_rescue_retry_wait_ms = g_sys_ms;
    s_stage2_state = STAGE2_SINGLE_RESCUE_START;
    snprintf(buf, sizeof(buf),
             "%s末箱救援地图有限重试 | %u/%u 等待%ums 原因=%s\r\n",
             Stage2_LogPrefix(),
             (unsigned int)s_single_rescue_map_retry,
             (unsigned int)STAGE2_SINGLE_RESCUE_MAP_RETRY_MAX,
             (unsigned int)Stage2_MapRetryDelay(s_single_rescue_map_retry),
             reason != NULL ? reason : "-");
    WirelessUart_WriteString(buf);
    Stage2_MarkProgress();
}

static void Stage2_FinishCurrentPair(uint8_t status, const char *reason)
{
    char buf[384];
    char identity[96];
    if (s_cur_target_idx < 0 || s_cur_target_idx >= g_pair_count) {
        Stage2_RequestIncompleteAfterRescue(
            "完成推箱复核时配对索引越界");
        return;
    }
    g_pairs[s_cur_target_idx].is_completed = status;
    if (g_pairs[s_cur_target_idx].source ==
            STAGE2_PAIR_BY_SINGLE_REMAINING) {
        s_single_rescue_lock_valid = 1U;
        s_single_rescue_pair_idx = s_cur_target_idx;
        s_single_rescue_box_row = g_pairs[s_cur_target_idx].box_row;
        s_single_rescue_box_col = g_pairs[s_cur_target_idx].box_col;
        s_single_rescue_dest_row = g_pairs[s_cur_target_idx].dest_row;
        s_single_rescue_dest_col = g_pairs[s_cur_target_idx].dest_col;
        if (status == 2U || status == 3U) {
            s_single_rescue_exhausted = 1U;
        }
    }
    if (status == 1U) {
        s_pair_push_retry[s_cur_target_idx] = 0U;
        s_pair_map_retry[s_cur_target_idx] = 0U;
        s_pair_uncertain[s_cur_target_idx] = 0U;
        memset(s_pair_deferred_signature, 0,
               sizeof(s_pair_deferred_signature));
        s_stall_confirm_signature = 0U;
        s_stall_confirm_frame = 0U;
        s_hidden_event_pair_idx = -1;
        s_hidden_trigger_active = 0U;
        memset(s_hidden_target_clear, 0, sizeof(s_hidden_target_clear));
        memset(s_reid_rejected, 0, sizeof(s_reid_rejected));
    }
    Stage2_FormatPairIdentity(&g_pairs[s_cur_target_idx], identity,
                              sizeof(identity));
    snprintf(buf, sizeof(buf),
             "%s配对表第%d/%d项处理结束 | 状态=%s %s 当前(%02d,%02d) "
             "原始(%02d,%02d) 目标(%02d,%02d) 下一状态=配对选择 原因=%s\r\n",
             Stage2_LogPrefix(), s_cur_target_idx + 1, g_pair_count,
             Stage2_PairStatusText(status),
             identity,
             g_pairs[s_cur_target_idx].box_row,
             g_pairs[s_cur_target_idx].box_col,
             g_pairs[s_cur_target_idx].original_box_row,
             g_pairs[s_cur_target_idx].original_box_col,
             g_pairs[s_cur_target_idx].dest_row,
             g_pairs[s_cur_target_idx].dest_col,
             reason != NULL ? reason : "-");
    WirelessUart_WriteString(buf);
    Stage2_ClearPairTransactions();
    memset(&s_push_attempt, 0, sizeof(s_push_attempt));
    s_push_refresh_start_ms = 0U;
    s_push_refresh_retry_wait_ms = 0U;
    s_push_fail_reason = STAGE2_PUSH_FAIL_NONE;
    s_refresh_purpose = STAGE2_REFRESH_RESULT_REVIEW;
    /* The adaptive result map above already ran terminal rescue. */
    Stage2_EnterPushSelect(0U);
}

static void Stage2_HandleUncertain(const char *reason)
{
    char buf[384];
    Stage2_RefreshPurpose_t retry_purpose = s_refresh_purpose;
    if (s_cur_target_idx < 0 || s_cur_target_idx >= g_pair_count) {
        Stage2_RequestIncompleteAfterRescue("地图复核时配对索引越界");
        return;
    }
    Stage2_ClearPairTransactions();
    if (s_pair_map_retry[s_cur_target_idx] < STAGE2_MAP_REVIEW_RETRY_MAX) {
        s_pair_map_retry[s_cur_target_idx]++;
        snprintf(buf, sizeof(buf),
                  "%s地图信息不确定 | 配对表第%d项 重新获取三帧 %u/%u "
                  "下一状态=%s 原因=%s\r\n",
                  Stage2_LogPrefix(), s_cur_target_idx + 1,
                  (unsigned int)s_pair_map_retry[s_cur_target_idx],
                  (unsigned int)STAGE2_MAP_REVIEW_RETRY_MAX,
                  retry_purpose == STAGE2_REFRESH_PAIR_BASELINE ?
                      "任务基准复核" : "推箱结果复核",
                  reason != NULL ? reason : "-");
        WirelessUart_WriteString(buf);
        s_push_refresh_retry_wait_ms = g_sys_ms;
        s_refresh_purpose = retry_purpose;
        s_stage2_state = STAGE2_PUSH_REFRESH_START;
    } else {
        char map[MAP_ROWS][MAP_COLS];
        Map_SnapshotInfo_t info;
        uint32_t signature = 0U;
        if (Map_GetCachedSnapshot(map, &info)) {
            signature = Stage2_SceneSignature(map);
            s_pair_deferred_signature[s_cur_target_idx] = signature;
        }
        snprintf(buf, sizeof(buf),
                 "%s地图复核达到有界上限，保留配对并延后 | pair=%d "
                 "scene=%08lX 原因=%s\r\n",
                 Stage2_LogPrefix(), s_cur_target_idx + 1,
                 (unsigned long)signature,
                 reason != NULL ? reason : "地图复核达到有界上限");
        WirelessUart_WriteString(buf);
        Stage2_EnterPushSelect(signature == 0U ? 1U : 0U);
    }
}

static void Stage2_HandlePairBaselineMap(void)
{
    Stage2_ExecutionKind_t kind = s_push_attempt.kind;
    char buf[320];
    char identity[96];

    if (!Stage2_PrepareAttemptContext(s_cur_target_idx, kind)) {
        char map[MAP_ROWS][MAP_COLS];
        Map_SnapshotInfo_t info;
        if (Map_GetCachedSnapshot(map, &info) &&
            s_cur_target_idx >= 0 && s_cur_target_idx < g_pair_count &&
            (g_pairs[s_cur_target_idx].box_row < 0 ||
             g_pairs[s_cur_target_idx].box_row >= MAP_ROWS ||
             g_pairs[s_cur_target_idx].box_col < 0 ||
             g_pairs[s_cur_target_idx].box_col >= MAP_COLS ||
             map[g_pairs[s_cur_target_idx].box_row]
                [g_pairs[s_cur_target_idx].box_col] != '$')) {
            s_pair_uncertain[s_cur_target_idx] = 1U;
            WirelessUart_WriteString(
                "[STAGE2_BASELINE] source_missing_in_one_stable_map, local_recovery_instead_of_8_map_loops\r\n");
            Stage2_EnterPushSelect(0U);
        } else {
            Stage2_HandleUncertain(
                "最新三帧未形成稳定箱格/箱数任务基准");
        }
        return;
    }
    Stage2_FormatPairIdentity(&g_pairs[s_cur_target_idx], identity,
                              sizeof(identity));
    snprintf(buf, sizeof(buf),
             "%s任务基准三帧确认 | 配对表第%d项 %s 箱(%02d,%02d) "
             "目标(%02d,%02d) start_box_count=%d frame=%lu "
             "调试可见目标=%d（不参与成功硬判定） 下一状态=执行固定配对\r\n",
             Stage2_LogPrefix(), s_cur_target_idx + 1,
             identity,
             s_push_attempt.source_row, s_push_attempt.source_col,
             s_push_attempt.target_row, s_push_attempt.target_col,
             s_push_attempt.start_box_count,
             (unsigned long)s_push_attempt.start_map_frame,
             s_push_attempt.start_target_count);
    WirelessUart_WriteString(buf);
    Stage2_LaunchPreparedPairMission(s_cur_target_idx);
}

static void Stage2_HandleReviewResult(
    const Map_ThreeFrameResult_t *map_result,
    const Stage2_ReviewEvidence_t *evidence,
    Stage2_ReviewClass_t classification)
{
    char reason[512];
    Stage2_SingleRescueResult_t rescue_result;
    if (s_cur_target_idx < 0 || s_cur_target_idx >= g_pair_count) {
        Stage2_HandleUncertain("invalid_pair_index_after_review");
        return;
    }

    /* The navigation action has stopped and map_result is the just-completed
     * fused transaction.  This is the earliest safe runtime rescue point. */
    rescue_result = Stage2_TryRescueSingleRemainingPair(
        map_result, s_push_refresh_old_frame);
    if (rescue_result == STAGE2_SINGLE_RESCUE_REBUILT) return;
    if (rescue_result == STAGE2_SINGLE_RESCUE_BLOCKED) {
        Stage2_SetIncomplete("严格末箱关系成立但配对表无安全重建空间");
        return;
    }

    switch (classification) {
    case STAGE2_REVIEW_SUCCESS:
        Stage2_LogReview(evidence, classification, "配对选择",
                          "当前原箱格无箱子且全场箱子数恰好减少1，确认当前配对箱子已永久消失。");
        Stage2_FinishCurrentPair(1U,
            "当前配对箱子已从全场永久消失，三帧明确成功");
        return;

    case STAGE2_REVIEW_NOT_MOVED:
        if (s_pair_push_retry[s_cur_target_idx] < STAGE2_PUSH_RETRY_MAX) {
            s_pair_push_retry[s_cur_target_idx]++;
            snprintf(reason, sizeof(reason),
                      "当前原箱格仍有箱子且全场箱子数等于start_box_count，"
                      "确认未推动；重试%u/%u",
                      (unsigned int)s_pair_push_retry[s_cur_target_idx],
                      (unsigned int)STAGE2_PUSH_RETRY_MAX);
            Stage2_LogReview(evidence, classification, "重新规划当前配对",
                             reason);
            Stage2_ClearPairTransactions();
            Stage2_StartPairMission(
                s_cur_target_idx,
                (g_pairs[s_cur_target_idx].box_row ==
                     g_pairs[s_cur_target_idx].original_box_row &&
                 g_pairs[s_cur_target_idx].box_col ==
                     g_pairs[s_cur_target_idx].original_box_col) ?
                    STAGE2_EXEC_RETRY_ORIGINAL : STAGE2_EXEC_RECOVERED_BOX);
        } else {
            uint32_t signature = Stage2_SceneSignature(s_review_map);
            s_pair_deferred_signature[s_cur_target_idx] = signature;
            Stage2_LogReview(evidence, classification, "尝试其他确定配对",
                              "明确未推动且本配对重试耗尽；仅对当前布局延后，不永久跳过");
            Stage2_ClearPairTransactions();
            Stage2_EnterPushSelect(0U);
        }
        return;

    case STAGE2_REVIEW_SUSPECT_LOST: {
        int recovered_row = s_recovery_candidates[0].row;
        int recovered_col = s_recovery_candidates[0].col;

        snprintf(reason, sizeof(reason),
                  "当前原箱格无箱子但全场箱子数未减少，判定箱子仍在场上；"
                  "候选移位箱=(%02d,%02d)，只复认该不确定箱编号，"
                  "确认前不改配对坐标。",
                  recovered_row, recovered_col);
        Stage2_LogReview(evidence, classification, "局部复认不确定箱", reason);
        s_pair_uncertain[s_cur_target_idx] = 1U;
        Stage2_ClearPairTransactions();
        Stage2_EnterPushSelect(0U);
        return;
    }

    case STAGE2_REVIEW_UNCERTAIN:
    default:
        if (evidence != NULL && evidence->consistent &&
            evidence->fused_source_cell != '$' &&
            evidence->fused_box_count == s_push_attempt.start_box_count) {
            snprintf(reason, sizeof(reason),
                     "原箱格无箱子且总箱数未减，但移位箱候选数=%u，无法唯一确定推丢箱子",
                     (unsigned int)s_recovery_candidate_count);
        } else if (evidence != NULL && evidence->consistent &&
                   evidence->fused_box_count <
                       s_push_attempt.start_box_count - 1) {
            snprintf(reason, sizeof(reason), "全场箱子数量一次减少超过1");
        } else if (evidence != NULL && evidence->consistent &&
                   evidence->fused_box_count > s_push_attempt.start_box_count) {
            snprintf(reason, sizeof(reason), "全场箱子数量异常增加");
        } else {
            snprintf(reason, sizeof(reason),
                     "有效帧、帧序、原箱格或全场箱数无法形成明确结论");
        }
        Stage2_LogReview(evidence, STAGE2_REVIEW_UNCERTAIN,
                          "重新获取三帧/按布局延后",
                          reason);
        Stage2_HandleUncertain("review_evidence_inconclusive");
        return;
    }
}

static void Stage2_KillAllActions(void)
{
    Stage2_ReleaseRefreshTransaction();
    Stage2_StopBottomNav();
    Move_Stop();
    App_Action_Stop();
    App_Action_EndObservationSession();
    App_Posture_Stop();
    App_Orbit_Stop();
    s_push_refresh_old_frame = 0U;
    s_push_refresh_start_ms = 0U;
    s_push_refresh_retry_wait_ms = 0U;
    s_push_fail_reason = STAGE2_PUSH_FAIL_NONE;
    s_stage2_state = STAGE2_IDLE;
}

void Logic_Set_GameMode(Game_Mode_t mode)
{
    Stage2_KillAllActions();
    s_game_mode = mode;
    s_stage1_boot_pending = 0;

    if (mode == GAME_MODE_STAGE1) {
        // AUTO 识别期间地图通常没有变化；单纯等待 is_valid 可能导致切到科目一后永久停车。
        // 下一次 Logic_Global_Update 会强制用最后一张完整地图快照启动一次导航。
        s_stage1_boot_pending = 1;
        g_nav_mode_enabled = 1;
    } else if (mode == GAME_MODE_STAGE2 || mode == GAME_MODE_STAGE3) {
        if (s_stage2_next_config_valid) {
            s_stage2_use_preload = s_stage2_next_use_preload;
            s_stage2_bomb_enable = s_stage2_next_bomb_enable;
            s_stage2_auto_return_home = s_stage2_next_auto_return_home;
        } else if (mode == GAME_MODE_STAGE3) {
            s_stage2_use_preload = 0u;
            s_stage2_bomb_enable = 1u;
            s_stage2_auto_return_home = 1u;
        } else {
            s_stage2_use_preload = 1u;
            s_stage2_bomb_enable = 0u;
            s_stage2_auto_return_home = 1u;
        }
        s_stage2_next_config_valid = 0u;
        s_stage2_next_use_preload = 1u;
        s_stage2_next_bomb_enable = 0u;
        s_stage2_next_auto_return_home = 1u;

        Stage2_StopBottomNav();
        if (mode == GAME_MODE_STAGE3) {
            WirelessUart_WriteString("[赛]进入第三关 | 地图就绪，启动爆破任务\r\n");
        } else {
            WirelessUart_WriteString("[赛]进入第二关 | 地图就绪，启动任务识别\r\n");
        }
        Logic_Stage2_Start();
    } else {
        g_nav_mode_enabled = 0;
    }
}

Game_Mode_t Logic_Get_GameMode(void)
{
    return s_game_mode;
}

void Logic_Global_Update(void)
{
    ReturnHome_State_t rh_state = Return_Home_GetState();
    if (rh_state == RH_PLANNING || rh_state == RH_FOLLOWING) {
        Return_Home_Update();
        return;
    }

    if (s_game_mode == GAME_MODE_STAGE1) {
        if (s_stage1_boot_pending) {
            s_stage1_boot_pending = 0;
            Nav_Start_Stage1_From_Latest_Map();
            WirelessUart_WriteString("[赛]进入第一关 | 地图就绪，启动导航\r\n");
        }
        Map_Nav_Link();
    } else if (s_game_mode == GAME_MODE_STAGE2 ||
               s_game_mode == GAME_MODE_STAGE3) {
        Logic_Stage2_Update();
        if (s_stage2_state == STAGE2_WAIT_APPROACH ||
            s_stage2_state == STAGE2_HIDDEN_RECOVERY ||
            s_stage2_state == STAGE2_PUSH_MONITOR ||
            s_stage2_state == STAGE2_PRE_BOMB_EXEC) {
            if (g_nav_mode_enabled) {
                Map_Nav_Link();
            }
        } else {
            g_nav_mode_enabled = 0;
        }
    }
}

void Logic_Stage2_Init(void)
{
    Stage2_ResetRuntime();
    s_stage2_state = STAGE2_IDLE;
}

void Logic_Stage2_Start(void)
{
    char buf[256];

    Stage2_StopBottomNav();
    Stage2_ResetRuntime();
    Nav_Set_BombPriorityEnable(s_stage2_bomb_enable);
    s_scan_phase = PHASE_BOX;
    s_joint_recognition_scan =
        (s_game_mode == GAME_MODE_STAGE2) ? 1U : 0U;
    Stage2_ApplyPendingPreload();

    if (s_game_mode == GAME_MODE_STAGE3) {
        /*
         * 科目三严格先执行一次专用前置爆破。该 Nav 入口只比较安全的
         * 炸弹方案，不会先选择普通推箱路线；完成后再复用科目二联合识别。
         */
        Nav_Start_Stage3_PreBomb_From_Latest_Map();
        s_stage2_state = STAGE2_PRE_BOMB_EXEC;
        Stage2_MarkProgress();
        WirelessUart_WriteString(
            "[三]前置爆破启动 | 炸弹最高优先级，完成后切换联合识别\r\n");
        return;
    }

    // Stage2_ClearMapFlag();
    s_stage2_state = STAGE2_INIT_MAP;
    Stage2_MarkProgress();
    if (s_joint_recognition_scan) {
        snprintf(buf, sizeof(buf),
                 "%s开始联合识别 | 箱子和目标按全局短路线交错访问，首箱%s预载\r\n",
                 Stage2_LogPrefix(), s_active_preload_valid ? "已" : "未");
    } else {
        snprintf(buf, sizeof(buf), "%s开始识别 | 先箱子后目标，首箱%s预载\r\n",
                 Stage2_LogPrefix(), s_active_preload_valid ? "已" : "未");
    }
    WirelessUart_WriteString(buf);
}

void Logic_Stage2_Stop(void)
{
    Stage2_KillAllActions();
    Stage2_ResetRuntime();
    s_stage2_state = STAGE2_IDLE;
    Stage2_MarkProgress();
}

static void Stage2_OnPhaseFinished(void)
{
    char buf[256];

    if (s_joint_recognition_scan) {
        int box_scan_count = 0;
        int dest_scan_count = 0;
        Stage2_EnsureActivePreloadPresent();
        for (int i = 0; i < s_scan_count; i++) {
            if (s_scan_items[i].kind == PHASE_BOX) {
                Stage2_AddBoxResult(s_scan_items[i]);
                box_scan_count++;
            } else {
                Stage2_AddDestResult(s_scan_items[i]);
                dest_scan_count++;
            }
        }
        Stage2_EnsureActivePreloadPresent();
        snprintf(buf, sizeof(buf),
                 "%s联合识别完成 | 箱子地图数%d，目标地图数%d，开始编号匹配\r\n",
                 Stage2_LogPrefix(),
                 box_scan_count + (s_active_preload_valid ? 1 : 0),
                 dest_scan_count);
        WirelessUart_WriteString(buf);
        Stage2_BuildPairs();
        Stage2_EnterPushSelect(1U);
        return;
    }

    if (s_scan_phase == PHASE_BOX) {
        // 先确保 AUTO 首箱已进入结果表，再追加本阶段实际扫描的其他箱子。
        Stage2_EnsureActivePreloadPresent();
        for (int i = 0; i < s_scan_count; i++) {
            Stage2_AddBoxResult(s_scan_items[i]);
        }
        Stage2_EnsureActivePreloadPresent();

        WirelessUart_WriteString("========== 箱子识别结果 ==========\r\n");
        snprintf(buf, sizeof(buf), "共%d个\r\n",
                 s_scan_count + (s_active_preload_valid ? 1 : 0));
        WirelessUart_WriteString(buf);
        int line = 1;
        if (s_active_preload_valid) {
            snprintf(buf, sizeof(buf), "%d. 格(%02d,%02d) 编号%02d（首箱预载）\r\n",
                     line++, s_active_preload_box.row, s_active_preload_box.col,
                     s_active_preload_box.number);
            WirelessUart_WriteString(buf);
        }
        for (int i = 0; i < s_scan_count; i++) {
            if (s_scan_items[i].number == 21) {
                snprintf(buf, sizeof(buf), "%d. 格(%02d,%02d) 无有效编号\r\n",
                         line++, s_scan_items[i].row, s_scan_items[i].col);
            } else if (!Stage2_IsEffectiveBoxNumber(s_scan_items[i].number)) {
                snprintf(buf, sizeof(buf), "%d. 格(%02d,%02d) 识别失败\r\n",
                         line++, s_scan_items[i].row, s_scan_items[i].col);
            } else {
                snprintf(buf, sizeof(buf), "%d. 格(%02d,%02d) 编号%02d\r\n",
                         line++, s_scan_items[i].row, s_scan_items[i].col,
                         s_scan_items[i].number);
            }
            WirelessUart_WriteString(buf);
        }
        WirelessUart_WriteString("==================================\r\n");
        snprintf(buf, sizeof(buf), "%s箱子识别完成，开始识别目标\r\n",
                 Stage2_LogPrefix());
        WirelessUart_WriteString(buf);

        s_scan_phase = PHASE_DEST;
        // Stage2_ClearMapFlag();
        s_stage2_state = STAGE2_INIT_MAP;
    } else {
        for (int i = 0; i < s_scan_count; i++) {
            Stage2_AddDestResult(s_scan_items[i]);
        }
        WirelessUart_WriteString("========== 目标识别结果 ==========\r\n");
        snprintf(buf, sizeof(buf), "共%d个\r\n", s_scan_count);
        WirelessUart_WriteString(buf);
        for (int i = 0; i < s_scan_count; i++) {
            if (s_scan_items[i].number == 20) {
                snprintf(buf, sizeof(buf), "%d. 格(%02d,%02d) 无有效编号\r\n",
                         i + 1, s_scan_items[i].row, s_scan_items[i].col);
            } else if (!Stage2_IsEffectiveDestNumber(s_scan_items[i].number)) {
                snprintf(buf, sizeof(buf), "%d. 格(%02d,%02d) 识别失败\r\n",
                         i + 1, s_scan_items[i].row, s_scan_items[i].col);
            } else {
                snprintf(buf, sizeof(buf), "%d. 格(%02d,%02d) 编号%02d\r\n",
                         i + 1, s_scan_items[i].row, s_scan_items[i].col,
                         s_scan_items[i].number);
            }
            WirelessUart_WriteString(buf);
        }
        WirelessUart_WriteString("==================================\r\n");
        Stage2_BuildPairs();
        Stage2_EnterPushSelect(1U);
    }
}

static void Stage2_RecordVisionLock(int value)
{
    s_scan_items[s_cur_target_idx].number = value;
    s_scan_items[s_cur_target_idx].visited = 1;
    s_scan_items[s_cur_target_idx].inferred = 0;
    App_Action_EndObservationSession();

    char buf[160];
    if ((s_scan_phase == PHASE_BOX && value == 21) ||
        (s_scan_phase == PHASE_DEST && value == 20)) {
        snprintf(buf, sizeof(buf), "%s%s(%02d,%02d)无有效编号\r\n",
                 Stage2_LogPrefix(), Stage2_ObjectGridName(),
                 s_scan_items[s_cur_target_idx].row,
                 s_scan_items[s_cur_target_idx].col);
    } else {
        snprintf(buf, sizeof(buf), "[坐标绑定] [%02d]->(%d,%d)\r\n",
                 value,
                 s_scan_items[s_cur_target_idx].row,
                 s_scan_items[s_cur_target_idx].col);
    }
    WirelessUart_WriteString(buf);

    /* 联合模式不再等待全部观察结束才判断关系。每锁定一个编号就用
     * 当前混合识别结果重算一次，满足唯一剩余关系时立即裁掉路线尾部。 */
    (void)Stage2_TryJointRecognitionElimination();

    /* If arrive itself is the observation point, observation happens first.
     * Acquire/reconcile the map only after the number has been bound. */
    Stage2_BeginSingleRescueCheck(STAGE2_SELECT_TARGET);
}

static uint8_t Stage2_StartAlternateScanObservation(
    uint8_t reject_current, const char *reason)
{
    char local_map[MAP_ROWS][MAP_COLS];
    Map_SnapshotInfo_t map_info;
    int old_obs_row = -1;
    int old_obs_col = -1;
    int new_obs_row = -1;
    int new_obs_col = -1;
    int target_row;
    int target_col;
    char buf[320];

    if (s_cur_target_idx < 0 || s_cur_target_idx >= s_scan_count) return 0U;
    (void)App_Action_GetObservationGrid(&old_obs_row, &old_obs_col);
    if (reject_current && !App_Action_RejectCurrentObservation()) return 0U;
    if (!Map_GetCachedSnapshot(local_map, &map_info)) return 0U;

    for (int i = 0; i < s_scan_count; i++) {
        local_map[s_scan_items[i].row][s_scan_items[i].col] =
            (s_scan_items[i].kind == PHASE_BOX) ? '$' : '.';
    }
    target_row = s_scan_items[s_cur_target_idx].row;
    target_col = s_scan_items[s_cur_target_idx].col;
    App_Action_Start_Approach(
        target_row, target_col,
        Stage2_DetermineApproachMode(local_map, target_row, target_col),
        1U, local_map);
    if (App_Action_GetStatus() == ACT_FAILED) return 0U;

    (void)App_Action_GetObservationGrid(&new_obs_row, &new_obs_col);
    snprintf(buf, sizeof(buf),
             "%s同一%s换观测位 | 对象(%02d,%02d) (%02d,%02d)->(%02d,%02d) "
             "map_frame=%lu 原因=%s\r\n",
             Stage2_LogPrefix(), Stage2_ObjectName(),
             target_row, target_col,
             old_obs_row, old_obs_col, new_obs_row, new_obs_col,
             (unsigned long)map_info.frame_count,
             reason != NULL ? reason : "-");
    WirelessUart_WriteString(buf);
    s_approach_retry_wait_ms = 0U;
    s_observation_adjust_logged = 0U;
    Stage2_ResetVisionVote();
    s_stage2_state = STAGE2_WAIT_APPROACH;
    Stage2_MarkProgress();
    return 1U;
}

static void Stage2_DeferCurrentRecognition(const char *reason)
{
    char buf[320];

    App_Action_EndObservationSession();
    if (s_cur_target_idx < 0 || s_cur_target_idx >= s_scan_count) {
        Stage2_SetIncomplete("识别暂缓时目标索引越界");
        return;
    }
    s_scan_items[s_cur_target_idx].visited = 1U;
    s_scan_items[s_cur_target_idx].number = -2;
    s_scan_items[s_cur_target_idx].inferred = 0U;
    snprintf(buf, sizeof(buf),
             "%s暂缓%s | 格(%02d,%02d) 已无可用观测位，先识别其他对象；"
             "末项仍可由唯一关系排除 原因=%s\r\n",
             Stage2_LogPrefix(), Stage2_ObjectName(),
             s_scan_items[s_cur_target_idx].row,
             s_scan_items[s_cur_target_idx].col,
             reason != NULL ? reason : "-");
    WirelessUart_WriteString(buf);

    /* 若它恰好已经成为最后一个未决对象，立即让既有联合排除法收口；
     * 否则 visited 会把它留到结果回收阶段，而不会阻塞其余识别。 */
    (void)Stage2_TryJointRecognitionElimination();
    s_approach_retry_cnt = 0;
    s_approach_retry_wait_ms = 0U;
    s_last_select_idx = -1;
    Stage2_ResetVisionVote();
    s_stage2_state = STAGE2_SELECT_TARGET;
    Stage2_MarkProgress();
}

static void Stage2_HandleScanObservationFailure(const char *reason,
                                                uint8_t reject_current)
{
    if (Stage2_StartAlternateScanObservation(reject_current, reason)) return;
    Stage2_DeferCurrentRecognition(reason);
}

static uint8_t Stage2_StartAlternateRecoveryObservation(
    Stage2_HiddenRecovery_t *recovery, uint8_t reject_current,
    const char *reason)
{
    char map[MAP_ROWS][MAP_COLS];
    Map_SnapshotInfo_t map_info;
    int old_obs_row = -1;
    int old_obs_col = -1;
    int new_obs_row = -1;
    int new_obs_col = -1;
    char line[320];

    if (recovery == NULL || !recovery->active) return 0U;
    (void)App_Action_GetObservationGrid(&old_obs_row, &old_obs_col);
    if (reject_current && !App_Action_RejectCurrentObservation()) return 0U;
    if (!Map_GetCachedSnapshot(map, &map_info)) return 0U;

    App_Action_Start_Approach(recovery->eject_row, recovery->eject_col,
                              APP_MODE_AUTO, 1U, map);
    if (App_Action_GetStatus() == ACT_FAILED) return 0U;
    (void)App_Action_GetObservationGrid(&new_obs_row, &new_obs_col);
    recovery->step = recovery->from_probe ?
        STAGE2_RECOVERY_PROBE_REID_APPROACH :
        STAGE2_RECOVERY_LOCAL_REID_APPROACH;
    recovery->step_start_ms = g_sys_ms;
    Stage2_ResetVisionVote();
    snprintf(line, sizeof(line),
             "%s局部复认换观测位 | 箱(%02d,%02d) (%02d,%02d)->(%02d,%02d) "
             "map_frame=%lu 原因=%s\r\n",
             Stage2_LogPrefix(), recovery->eject_row, recovery->eject_col,
             old_obs_row, old_obs_col, new_obs_row, new_obs_col,
             (unsigned long)map_info.frame_count,
             reason != NULL ? reason : "-");
    WirelessUart_WriteString(line);
    Stage2_MarkProgress();
    return 1U;
}

/* 目的地物理排查是最后兜底：调用者必须先确认当前没有可执行配对、
 * 没有待局部复认的可见箱，并且末箱排除检查也没有建立任务。 */
static uint8_t Stage2_TryHiddenProbeFallback(
    const char map[MAP_ROWS][MAP_COLS], uint32_t frame,
    int missing_pair_idx, int car_r, int car_c)
{
    int preferred = -1;
    int preferred_dist = 999999;

    if (!s_hidden_trigger_active) return 0U;
    for (int i = 0; i < g_pair_count; i++) {
        int distance;
        if (g_pairs[i].is_completed != 0U ||
            g_pairs[i].box_row < 0 || g_pairs[i].box_row >= MAP_ROWS ||
            g_pairs[i].box_col < 0 || g_pairs[i].box_col >= MAP_COLS ||
            g_pairs[i].dest_row < 0 || g_pairs[i].dest_row >= MAP_ROWS ||
            g_pairs[i].dest_col < 0 || g_pairs[i].dest_col >= MAP_COLS ||
            map[g_pairs[i].box_row][g_pairs[i].box_col] != '$') continue;
        distance = abs(g_pairs[i].box_row - car_r) +
                   abs(g_pairs[i].box_col - car_c);
        if (distance < preferred_dist) {
            preferred_dist = distance;
            preferred = i;
        }
    }

    if (preferred >= 0 &&
        !s_hidden_target_clear[g_pairs[preferred].dest_row]
                              [g_pairs[preferred].dest_col] &&
        Stage2_StartHiddenProbe(missing_pair_idx,
                                g_pairs[preferred].dest_row,
                                g_pairs[preferred].dest_col,
                                map, frame)) return 1U;

    for (int i = 0; i < g_pair_count; i++) {
        int tr = g_pairs[i].dest_row;
        int tc = g_pairs[i].dest_col;
        if (g_pairs[i].is_completed != 0U || i == preferred ||
            tr < 0 || tr >= MAP_ROWS || tc < 0 || tc >= MAP_COLS ||
            s_hidden_target_clear[tr][tc]) continue;
        if (Stage2_StartHiddenProbe(missing_pair_idx, tr, tc,
                                    map, frame)) return 1U;
    }
    for (int r = 0; r < MAP_ROWS; r++) {
        for (int c = 0; c < MAP_COLS; c++) {
            if (map[r][c] != '.' || s_hidden_target_clear[r][c]) continue;
            if (Stage2_StartHiddenProbe(missing_pair_idx, r, c,
                                        map, frame)) return 1U;
        }
    }
    return 0U;
}

void Logic_Stage2_Update(void)
{
    switch (s_stage2_state) {
    case STAGE2_IDLE:
    case STAGE2_DONE:
    case STAGE2_INCOMPLETE:
        return;

    case STAGE2_PRE_BOMB_SCAN:
    case STAGE2_REFRESH_BOX_MAP:
        // 当前阶段先聚焦“箱子优先 + 首箱预载”。预炸墙和箱子刷新后续再接回。
        s_stage2_state = STAGE2_INIT_MAP;
        return;

    case STAGE2_PRE_BOMB_EXEC: {
        int status = Nav_Get_Mission_Status();
        if (status == 0) return;

        if (status < 0) {
            Nav_Set_BombPriorityEnable(0U);
            Stage2_SetIncomplete("科目三前置爆破执行失败");
            return;
        }

        /*
         * status==1 同时覆盖“爆破并经新地图确认成功”和“没有安全爆破
         * 方案的有界 no-op”。从这里开始严格复用科目二识别/配对流程，
         * 并关闭固定推箱任务里的二次炸弹插入。
         */
        Stage2_StopBottomNav();
        Move_Stop();
        Nav_Set_BombPriorityEnable(0U);
        s_joint_recognition_scan = 1U;
        s_scan_phase = PHASE_BOX;
        s_init_map_retry_count = 0U;
        s_init_map_start_ms = 0U;
        s_init_map_retry_wait_ms = 0U;
        s_init_map_old_frame = 0U;
        s_stage2_state = STAGE2_INIT_MAP;
        Stage2_MarkProgress();
        WirelessUart_WriteString(
            "[三]前置爆破阶段完成 | 获取爆破后新地图，按科目二联合短路线识别\r\n");
        return;
    }

    case STAGE2_INIT_MAP: {
        char local_map[MAP_ROWS][MAP_COLS];
        Map_ThreeFrameResult_t stable_result;

        if (!Stage2_TryAcquireInitMap(local_map, &stable_result)) return;

        /* This check deliberately precedes Stage2_ScanTargetsFromMap(): the
         * last box and destination never enter either recognition path. */
        if (stable_result.frame_count >= MAP_ADAPTIVE_MIN_FRAME_COUNT &&
            Stage2_TryBuildSingleRemainingPair(&stable_result,
                                               s_init_map_old_frame)) return;

    /*
     * 暂时不要在这里清图。
     * 后面的 STAGE2_SELECT_TARGET 仍然需要读取同一张地图。
     */
        int cnt = Stage2_ScanTargetsFromMap(local_map);
        char buf[192];
        if (s_joint_recognition_scan) {
            int pending_boxes = 0;
            int pending_dests = 0;
            for (int i = 0; i < s_scan_count; i++) {
                if (s_scan_items[i].kind == PHASE_BOX) pending_boxes++;
                else pending_dests++;
            }
            snprintf(buf, sizeof(buf),
                     "%s联合扫描 | 待识别箱子%d个，目标%d个，总计%d个\r\n",
                     Stage2_LogPrefix(), pending_boxes, pending_dests, cnt);
        } else if (s_scan_phase == PHASE_BOX) {
            snprintf(buf, sizeof(buf),
                     "%s箱子扫描 | 地图%d个，已知%d个，待识别%d个\r\n",
                     Stage2_LogPrefix(), cnt + s_box_result_count,
                     s_box_result_count, cnt);
        } else {
            snprintf(buf, sizeof(buf),
                     "%s目标扫描 | 地图%d个，待识别%d个\r\n",
                     Stage2_LogPrefix(), cnt, cnt);
        }
        WirelessUart_WriteString(buf);

        if (cnt == 0) {
            Stage2_OnPhaseFinished();
        } else {
            s_stage2_state = STAGE2_SELECT_TARGET;
        }
        return;
    }

    case STAGE2_SELECT_TARGET: {
        /*
         * 在真正选择下一个目的地之前做一次关系判断。满足唯一性时，
         * 直接推导最后一个目的地，不再为节省不了信息的最后一次识别绕路。
         */
        if (!s_joint_recognition_scan && Stage2_TryEarlyDestElimination()) {
            Stage2_OnPhaseFinished();
            return;
        }

        char local_map[MAP_ROWS][MAP_COLS];
        if (Map_Get_Snapshot(local_map) != 1) return;

        int car_r, car_c;
        Stage2_GetCarGrid(&car_r, &car_c);

        int best_idx = -1;
        int route_steps = -1;
        if (s_joint_recognition_scan) {
            best_idx = Stage2_SelectJointRecognitionTarget(
                local_map, car_r, car_c, &route_steps);
        } else {
            int best_dist = 999999;
            for (int i = 0; i < s_scan_count; i++) {
                if (s_scan_items[i].visited) continue;
                int dr = s_scan_items[i].row - car_r;
                int dc = s_scan_items[i].col - car_c;
                int dist = dr * dr + dc * dc;
                if (dist < best_dist) {
                    best_dist = dist;
                    best_idx = i;
                }
            }
        }

        if (best_idx < 0) {
            Stage2_OnPhaseFinished();
            return;
        }

        s_cur_target_idx = best_idx;
        if (s_joint_recognition_scan) {
            s_scan_phase = (s_scan_items[best_idx].kind == PHASE_DEST) ?
                PHASE_DEST : PHASE_BOX;
        }
        if (best_idx != s_last_select_idx) {
            s_approach_retry_cnt = 0;
            s_last_select_idx = best_idx;
        }

        int tx = s_scan_items[best_idx].row;
        int ty = s_scan_items[best_idx].col;
        int observed_count = 0;
        for (int i = 0; i < s_scan_count; i++) {
            if (s_scan_items[i].visited) observed_count++;
        }
        char buf[192];
        if (s_joint_recognition_scan) {
            snprintf(buf, sizeof(buf),
                     "%s联合路线观察%s%d/%d | %s(%02d,%02d)，剩余估算%d步\r\n",
                     Stage2_LogPrefix(), Stage2_ObjectName(), observed_count + 1,
                     s_scan_count, Stage2_ObjectGridName(), tx, ty, route_steps);
        } else {
            snprintf(buf, sizeof(buf), "%s观察%s%d/%d | %s(%02d,%02d)\r\n",
                     Stage2_LogPrefix(), Stage2_ObjectName(), observed_count + 1,
                     s_scan_count, Stage2_ObjectGridName(), tx, ty);
        }
        WirelessUart_WriteString(buf);

        for (int i = 0; i < s_scan_count; i++) {
            local_map[s_scan_items[i].row][s_scan_items[i].col] =
                (s_scan_items[i].kind == PHASE_BOX) ? '$' : '.';
        }

        Action_App_Mode_t mode = Stage2_DetermineApproachMode(local_map, tx, ty);
        /* 保留地图有效标志，供 Nav_Set_Explicit_Path() 做观测避障重规划。 */
        App_Action_BeginObservationSession(tx, ty);
        App_Action_Start_Approach(tx, ty, mode, 1, local_map);
        int obs_r, obs_c;
        if (App_Action_GetObservationGrid(&obs_r, &obs_c)) {
            snprintf(buf, sizeof(buf),
                     "%s观察点确定 | 对象(%02d,%02d) 观察格(%02d,%02d)\r\n",
                     Stage2_LogPrefix(), tx, ty, obs_r, obs_c);
            WirelessUart_WriteString(buf);
        }
        s_observation_adjust_logged = 0;
        s_stage2_state = STAGE2_WAIT_APPROACH;
        return;
    }

    case STAGE2_WAIT_APPROACH: {
        if (s_approach_retry_wait_ms != 0) {
            if (g_sys_ms - s_approach_retry_wait_ms >= 500U) {
                s_approach_retry_wait_ms = 0;
                s_stage2_state = STAGE2_SELECT_TARGET;
            }
            return;
        }

        Action_Status_t act_status = App_Action_GetStatus();
        if (act_status == ACT_OBSERVING && !s_observation_adjust_logged) {
            int obs_r, obs_c;
            if (App_Action_GetObservationGrid(&obs_r, &obs_c)) {
                char buf[256];
                snprintf(buf, sizeof(buf),
                         "%s调整观察方向 | 观察格(%02d,%02d) 面向%s(%02d,%02d) 目标角%.1f°\r\n",
                         Stage2_LogPrefix(), obs_r, obs_c, Stage2_ObjectGridName(),
                         s_scan_items[s_cur_target_idx].row,
                         s_scan_items[s_cur_target_idx].col,
                         App_Posture_GetTargetYawDeg());
                WirelessUart_WriteString(buf);
                s_observation_adjust_logged = 1U;
            }
        }
        if (act_status == ACT_ARRIVED) {
            char buf[256];
            if (!s_observation_adjust_logged) {
                int obs_r, obs_c;
                if (App_Action_GetObservationGrid(&obs_r, &obs_c)) {
                    snprintf(buf, sizeof(buf),
                             "%s调整观察方向 | 观察格(%02d,%02d) 面向%s(%02d,%02d) 目标角%.1f°\r\n",
                             Stage2_LogPrefix(), obs_r, obs_c, Stage2_ObjectGridName(),
                             s_scan_items[s_cur_target_idx].row,
                             s_scan_items[s_cur_target_idx].col,
                             App_Posture_GetTargetYawDeg());
                    WirelessUart_WriteString(buf);
                }
            }
            __disable_irq();
            g_vision2_state.is_valid = 0;
            __enable_irq();
            s_vision_wait_ms = g_sys_ms;
            Stage2_ResetVisionVote();
            snprintf(buf, sizeof(buf),
                      "%s观察位置就绪，跳过观察前取图，直接识别；识别结束后再取新地图\r\n",
                      Stage2_LogPrefix());
            WirelessUart_WriteString(buf);
            s_stage2_state = STAGE2_READ_VISION;
        } else if (act_status == ACT_FAILED) {
            s_approach_retry_cnt++;
            if (s_approach_retry_cnt <= STAGE2_APPROACH_RETRY_MAX &&
                Stage2_StartAlternateScanObservation(
                    0U, "观测位导航失败，尝试下一相邻格")) {
                char buf[192];
                snprintf(buf, sizeof(buf), "%s观察%s失败 | 格(%02d,%02d) "
                         "已拉黑失败观测位，换位%d/%d\r\n",
                         Stage2_LogPrefix(), Stage2_ObjectName(),
                         s_scan_items[s_cur_target_idx].row,
                         s_scan_items[s_cur_target_idx].col,
                         s_approach_retry_cnt, STAGE2_APPROACH_RETRY_MAX);
                WirelessUart_WriteString(buf);
            } else {
                Stage2_DeferCurrentRecognition("所有可达观测位均已尝试");
            }
        }
        return;
    }

    case STAGE2_READ_VISION: {
        if (g_vision2_state.is_valid) {
            int cur_val;
            int winner = -1;
            Stage2_VisionVoteResult_t vote_result;
            __disable_irq();
            cur_val = g_vision2_state.value;
            g_vision2_state.is_valid = 0;
            __enable_irq();

            uint8_t valid = (s_scan_phase == PHASE_BOX) ?
                Stage2_IsValidBoxNumber(cur_val) : Stage2_IsValidDestNumber(cur_val);

            if (!valid) {
                char buf[192];
                snprintf(buf, sizeof(buf), "%s丢弃无效识别 | %s(%02d,%02d) 收到%02d\r\n",
                         Stage2_LogPrefix(), Stage2_ObjectGridName(),
                         s_scan_items[s_cur_target_idx].row,
                         s_scan_items[s_cur_target_idx].col, cur_val);
                WirelessUart_WriteString(buf);
                return;
            }

            vote_result = Stage2_AddVisionVote(cur_val, &winner);
            char buf[224];
            snprintf(buf, sizeof(buf),
                    "[VIS] %s(%d,%d) sample=%u/3 values=[%02d,%02d,%02d] "
                    "result=%s\r\n",
                    Stage2_PhaseName(),
                    s_scan_items[s_cur_target_idx].row,
                    s_scan_items[s_cur_target_idx].col,
                    (unsigned int)s_vision_sample_count,
                    s_vision_samples[0], s_vision_samples[1],
                    s_vision_samples[2],
                    vote_result == STAGE2_VISION_VOTE_LOCKED ? "LOCK" :
                    (vote_result == STAGE2_VISION_VOTE_CONFLICT ?
                        "CONFLICT" : "WAIT"));
            WirelessUart_WriteString(buf);

            if (vote_result == STAGE2_VISION_VOTE_LOCKED) {
                Stage2_RecordVisionLock(winner);
            } else if (vote_result == STAGE2_VISION_VOTE_CONFLICT) {
                Stage2_HandleScanObservationFailure(
                    "三帧编号均不同，当前观测位无多数结果", 1U);
            }
            return;
        }

        if (g_sys_ms - s_vision_wait_ms > STAGE2_VISION_TIMEOUT_MS) {
            char buf[320];
            snprintf(buf, sizeof(buf),
                    "%s当前观测位识别超时 | %s(%02d,%02d) "
                    "仅取得%u/3帧有效编号，拉黑该观测位并尝试换位\r\n",
                    Stage2_LogPrefix(), Stage2_ObjectName(),
                    s_scan_items[s_cur_target_idx].row,
                    s_scan_items[s_cur_target_idx].col,
                    (unsigned int)s_vision_sample_count);
            WirelessUart_WriteString(buf);
            Stage2_HandleScanObservationFailure(
                "有效帧不足，当前观测位超时", 1U);
        }
        return;
    }

    case STAGE2_SINGLE_RESCUE_START: {
        VisionRequest_StartResult_t start_result;
        int car_row;
        int car_col;
        char buf[320];

        if (s_single_rescue_retry_wait_ms != 0U &&
            (uint32_t)(g_sys_ms - s_single_rescue_retry_wait_ms) <
                Stage2_MapRetryDelay(s_single_rescue_map_retry)) {
            Move_Stop();
            return;
        }
        s_single_rescue_retry_wait_ms = 0U;
        Stage2_StopBottomNav();
        Move_Stop();
        Stage2_ReleaseRefreshTransaction();
        s_single_rescue_old_frame = Map_GetValidFrameCount();
        s_single_rescue_start_ms = g_sys_ms;
        Stage2_ClearMapFlag();
        Stage2_GetCarGrid(&car_row, &car_col);
        if (s_single_rescue_map_retry >= STAGE2_MAP_FAST_RETRY_MAX) {
            car_row = 2;
            car_col = 5;
        }

        start_result = VisionRequest_StartMapAt(
            VISION_REQUEST_OWNER_STAGE2,
            (uint8_t)car_row, (uint8_t)car_col);
        if (start_result == VISION_REQUEST_START_BUSY) {
            s_single_rescue_retry_wait_ms = g_sys_ms;
            WirelessUart_WriteString(
                "[二/三]末箱地图视觉模块忙，等待后重试且不消耗次数\r\n");
            return;
        }
        if (start_result != VISION_REQUEST_START_ACCEPTED) {
            Stage2_ScheduleSingleRescueMapRetry(
                "视觉请求模块拒绝末箱地图");
            return;
        }

        snprintf(buf, sizeof(buf),
                 "%s末箱救援请求最新2+1融合地图 | old_frame=%lu 地图重试=%u/%u request_grid=(%02d,%02d)\r\n",
                 Stage2_LogPrefix(),
                 (unsigned long)s_single_rescue_old_frame,
                 (unsigned int)s_single_rescue_map_retry,
                 (unsigned int)STAGE2_SINGLE_RESCUE_MAP_RETRY_MAX,
                 car_row, car_col);
        WirelessUart_WriteString(buf);
        s_stage2_state = STAGE2_SINGLE_RESCUE_WAIT;
        Stage2_MarkProgress();
        return;
    }

    case STAGE2_SINGLE_RESCUE_WAIT: {
        VisionRequest_Status_t request_status;
        Map_ThreeFrameResult_t result;
        Stage2_SingleRescueResult_t rescue_result;

        if ((uint32_t)(g_sys_ms - s_single_rescue_start_ms) >
            STAGE2_SINGLE_RESCUE_TIMEOUT_MS) {
            Stage2_ScheduleSingleRescueMapRetry("末箱地图事务等待超时");
            return;
        }
        if (VisionRequest_GetOwner() != VISION_REQUEST_OWNER_STAGE2) {
            Stage2_ScheduleSingleRescueMapRetry("末箱地图事务所有者丢失");
            return;
        }

        request_status = VisionRequest_GetStatus();
        if (request_status == VISION_REQUEST_COLLECTING) return;
        if (request_status == VISION_REQUEST_FAILED) {
            (void)VisionRequest_Release(VISION_REQUEST_OWNER_STAGE2);
            Stage2_ScheduleSingleRescueMapRetry("末箱2+1地图请求失败");
            return;
        }
        if (request_status != VISION_REQUEST_DONE ||
            !VisionRequest_TakeMapResult(VISION_REQUEST_OWNER_STAGE2,
                                         &result)) {
            Stage2_ScheduleSingleRescueMapRetry("末箱融合结果不可用");
            return;
        }
        s_single_rescue_check_done = 1U;
        rescue_result = Stage2_TryRescueSingleRemainingPair(
            &result, s_single_rescue_old_frame);
        if (rescue_result == STAGE2_SINGLE_RESCUE_MAP_UNSTABLE) {
            Stage2_ScheduleSingleRescueMapRetry(
                "末箱结果不是最新稳定两/三帧融合地图");
            return;
        }
        if (rescue_result == STAGE2_SINGLE_RESCUE_REBUILT) return;
        if (rescue_result == STAGE2_SINGLE_RESCUE_BLOCKED) {
            s_incomplete_after_rescue_reason = NULL;
            Stage2_SetIncomplete(
                "严格末箱关系成立但配对表无安全重建空间");
            return;
        }
        if (rescue_result == STAGE2_SINGLE_RESCUE_ALREADY_ACTIVE) {
            s_incomplete_after_rescue_reason = NULL;
            Stage2_EnterPushSelect(0U);
            return;
        }
        Stage2_CompleteSingleRescueCheckWithoutTrigger();
        return;
    }

    case STAGE2_HIDDEN_RECOVERY: {
        Stage2_HiddenRecovery_t *recovery = &s_hidden_recovery;

        if (!recovery->active || recovery->missing_pair_idx < -1 ||
            recovery->missing_pair_idx >= g_pair_count ||
            (recovery->missing_pair_idx < 0 && recovery->from_probe)) {
            Stage2_FinishRecoveryToFreshSelection();
            return;
        }

        if (recovery->step == STAGE2_RECOVERY_LOCAL_REID_APPROACH ||
            recovery->step == STAGE2_RECOVERY_PROBE_REID_APPROACH) {
            Action_Status_t action_status = App_Action_GetStatus();
            if (action_status == ACT_FAILED) {
                if (Stage2_StartAlternateRecoveryObservation(
                        recovery, 0U,
                        "局部复认观测位导航失败，尝试下一相邻格")) return;
                s_reid_rejected[recovery->eject_row]
                               [recovery->eject_col] = 1U;
                if (recovery->from_probe) {
                    Stage2_StartProbeLeave("箱号复认观察位不可达");
                } else {
                    Stage2_FinishRecoveryToFreshSelection();
                }
                return;
            }
            if (action_status != ACT_ARRIVED) return;

            __disable_irq();
            g_vision2_state.is_valid = 0;
            __enable_irq();
            Stage2_ResetVisionVote();
            s_vision_wait_ms = g_sys_ms;
            recovery->invalid_vision_count = 0U;
            recovery->last_invalid_vision_value = -1;
            recovery->step = STAGE2_RECOVERY_REID_READ;
            recovery->step_start_ms = g_sys_ms;
            WirelessUart_WriteString(
                "[STAGE2_LOCAL_REID] observation_ready, reading_box_number\r\n");
            return;
        }

        if (recovery->step == STAGE2_RECOVERY_REID_READ) {
            if (g_vision2_state.is_valid) {
                int value;
                int winner = -1;
                Stage2_VisionVoteResult_t vote_result;
                char line[320];
                __disable_irq();
                value = g_vision2_state.value;
                g_vision2_state.is_valid = 0;
                __enable_irq();

                if (!Stage2_IsEffectiveBoxNumber(value)) {
                    int obs_row = -1;
                    int obs_col = -1;
                    if (recovery->invalid_vision_count < 65535U) {
                        recovery->invalid_vision_count++;
                    }
                    (void)App_Action_GetObservationGrid(&obs_row, &obs_col);
                    if (recovery->invalid_vision_count <= 3U ||
                        value != recovery->last_invalid_vision_value ||
                        (recovery->invalid_vision_count % 10U) == 0U) {
                        snprintf(line, sizeof(line),
                                 "[STAGE2_LOCAL_REID_INVALID] pair=%d "
                                 "cell=(%02d,%02d) obs=(%02d,%02d) "
                                 "value=%d invalid_count=%u "
                                 "valid_samples=%u\r\n",
                                 recovery->missing_pair_idx + 1,
                                 recovery->eject_row, recovery->eject_col,
                                 obs_row, obs_col,
                                 value,
                                 (unsigned int)recovery->invalid_vision_count,
                                 (unsigned int)s_vision_sample_count);
                        WirelessUart_WriteString(line);
                    }
                    recovery->last_invalid_vision_value = value;
                    return;
                }
                vote_result = Stage2_AddVisionVote(value, &winner);
                snprintf(line, sizeof(line),
                         "[STAGE2_LOCAL_REID] pair=%d cell=(%02d,%02d) "
                         "sample=%u/3 values=[%02d,%02d,%02d] result=%s "
                         "expected=%02d\r\n",
                         recovery->missing_pair_idx + 1,
                         recovery->eject_row, recovery->eject_col,
                         (unsigned int)s_vision_sample_count,
                         s_vision_samples[0], s_vision_samples[1],
                         s_vision_samples[2],
                         vote_result == STAGE2_VISION_VOTE_LOCKED ? "LOCK" :
                         (vote_result == STAGE2_VISION_VOTE_CONFLICT ?
                            "CONFLICT" : "WAIT"),
                         recovery->missing_pair_idx >= 0 ?
                            g_pairs[recovery->missing_pair_idx].number : -1);
                WirelessUart_WriteString(line);
                if (vote_result == STAGE2_VISION_VOTE_PENDING) return;
                if (vote_result == STAGE2_VISION_VOTE_CONFLICT) {
                    if (Stage2_StartAlternateRecoveryObservation(
                            recovery, 1U,
                            "局部复认三帧编号均不同")) return;
                    s_reid_rejected[recovery->eject_row]
                                   [recovery->eject_col] = 1U;
                    if (recovery->from_probe) {
                        Stage2_StartProbeLeave("隐藏箱复认无可用观测位");
                    } else {
                        Stage2_FinishRecoveryToFreshSelection();
                    }
                    return;
                }
                value = winner;

                if (recovery->missing_pair_idx < 0) {
                    if (!Stage2_AppendPairForSupplementalBox(
                            recovery->eject_row, recovery->eject_col,
                            value)) {
                        s_reid_rejected[recovery->eject_row]
                                       [recovery->eject_col] = 1U;
                        WirelessUart_WriteString(
                            "[STAGE2_LOCAL_REID] supplemental_box_has_no_confirmed_destination_pair\r\n");
                    }
                } else if (value ==
                               g_pairs[recovery->missing_pair_idx].number ||
                           (g_pairs[recovery->missing_pair_idx].source ==
                                STAGE2_PAIR_BY_ELIMINATION &&
                            !Stage2_IsEffectiveBoxNumber(
                                g_pairs[recovery->missing_pair_idx].number))) {
                    Box_Dest_Pair_t *pair =
                        &g_pairs[recovery->missing_pair_idx];
                    uint8_t filled_unknown_identity =
                        Stage2_IsEffectiveBoxNumber(pair->number) ? 0U : 1U;
                    if (filled_unknown_identity) {
                        /* 双方编号免识别的联合排除配对在局部复认时首次
                         * 取得真实箱号，补全身份，便于后续再次复认。 */
                        pair->number = value;
                        pair->dest_number = value - 10;
                    }
                    pair->box_row = recovery->eject_row;
                    pair->box_col = recovery->eject_col;
                    s_pair_uncertain[recovery->missing_pair_idx] = 0U;
                    s_pair_deferred_signature[recovery->missing_pair_idx] = 0U;
                    s_hidden_trigger_active = 0U;
                    memset(s_hidden_target_clear, 0,
                           sizeof(s_hidden_target_clear));
                    memset(s_reid_rejected, 0, sizeof(s_reid_rejected));
                    snprintf(line, sizeof(line),
                             "%s局部复认成功 | 配对=%d 编号=%02d 新箱格=(%02d,%02d)%s\r\n",
                             Stage2_LogPrefix(),
                             recovery->missing_pair_idx + 1, value,
                             recovery->eject_row, recovery->eject_col,
                             filled_unknown_identity ?
                                 "（已补全联合排除配对身份）" : "");
                    WirelessUart_WriteString(line);
                } else {
                    s_reid_rejected[recovery->eject_row]
                                   [recovery->eject_col] = 1U;
                    snprintf(line, sizeof(line),
                             "%s局部复认不匹配 | 配对=%d 期望=%02d 实测=%02d，"
                             "保留原配对并尝试其他不确定箱\r\n",
                             Stage2_LogPrefix(),
                             recovery->missing_pair_idx + 1,
                             g_pairs[recovery->missing_pair_idx].number,
                             value);
                    WirelessUart_WriteString(line);
                }

                if (recovery->from_probe) {
                    Stage2_StartProbeLeave("隐藏箱编号复认结束");
                } else {
                    Stage2_FinishRecoveryToFreshSelection();
                }
                return;
            }

            if ((uint32_t)(g_sys_ms - recovery->step_start_ms) >
                STAGE2_LOCAL_REID_TIMEOUT_MS) {
                char line[320];
                snprintf(line, sizeof(line),
                         "[STAGE2_LOCAL_REID_TIMEOUT] pair=%d "
                         "cell=(%02d,%02d) valid_samples=%u invalid=%u "
                         "last_invalid=%d; reject_observation\r\n",
                         recovery->missing_pair_idx + 1,
                         recovery->eject_row, recovery->eject_col,
                         (unsigned int)s_vision_sample_count,
                         (unsigned int)recovery->invalid_vision_count,
                         recovery->last_invalid_vision_value);
                WirelessUart_WriteString(line);
                if (Stage2_StartAlternateRecoveryObservation(
                        recovery, 1U, "局部复认有效帧不足并超时")) return;
                s_reid_rejected[recovery->eject_row]
                               [recovery->eject_col] = 1U;
                WirelessUart_WriteString(
                    "[STAGE2_LOCAL_REID] all_observation_positions_exhausted, "
                    "keep_pair_uncertain\r\n");
                if (recovery->from_probe) {
                    Stage2_StartProbeLeave("隐藏箱编号复认超时");
                } else {
                    Stage2_FinishRecoveryToFreshSelection();
                }
            }
            return;
        }

        if (recovery->step == STAGE2_RECOVERY_PROBE_APPROACH) {
            Action_Status_t action_status = App_Action_GetStatus();
            if (action_status == ACT_FAILED) {
                WirelessUart_WriteString(
                    "[HIDDEN_PROBE] approach_failed, defer_candidate\r\n");
                s_hidden_target_clear[recovery->target_row]
                                     [recovery->target_col] = 2U;
                Stage2_FinishRecoveryToFreshSelection();
                return;
            }
            if (action_status != ACT_ARRIVED) return;

            App_Action_Stop();
            Stage2_StopBottomNav();
            Move_Stop();
            g_pos_locked_axis =
                (recovery->eject_row != recovery->target_row) ? 1U : 2U;
            Move_To_WithMinSpeed(GRID_ROW_TO_X_CM(recovery->target_row),
                                GRID_COL_TO_Y_CM(recovery->target_col));
            recovery->step = STAGE2_RECOVERY_PROBE_PUSH;
            recovery->step_start_ms = g_sys_ms;
            WirelessUart_WriteString(
                "[HIDDEN_PROBE] approach_ready, controlled_push_one_grid\r\n");
            return;
        }

        if (recovery->step == STAGE2_RECOVERY_PROBE_PUSH ||
            recovery->step == STAGE2_RECOVERY_PROBE_LEAVE) {
            int target_row = (recovery->step == STAGE2_RECOVERY_PROBE_PUSH) ?
                recovery->target_row : recovery->approach_row;
            int target_col = (recovery->step == STAGE2_RECOVERY_PROBE_PUSH) ?
                recovery->target_col : recovery->approach_col;
            float dx = GRID_ROW_TO_X_CM(target_row) - g_odom.x_cm;
            float dy = GRID_COL_TO_Y_CM(target_col) - g_odom.y_cm;
            float distance = sqrtf(dx * dx + dy * dy);
            uint8_t timed_out =
                ((uint32_t)(g_sys_ms - recovery->step_start_ms) >
                 STAGE2_HIDDEN_MOVE_TIMEOUT_MS) ? 1U : 0U;
            if (distance > g_pos_param.dist_tolerance && !timed_out) return;

            Move_Stop();
            g_pos_locked_axis = 0U;
            if (recovery->step == STAGE2_RECOVERY_PROBE_LEAVE) {
                WirelessUart_WriteString(
                    timed_out ?
                    "[HIDDEN_PROBE] leave_timeout, refresh_from_current_cell\r\n" :
                    "[HIDDEN_PROBE] left_target, request_fresh_map\r\n");
                Stage2_FinishRecoveryToFreshSelection();
            } else {
                WirelessUart_WriteString(
                    timed_out ?
                    "[HIDDEN_PROBE] push_timeout, inspect_physical_result\r\n" :
                    "[HIDDEN_PROBE] one_grid_push_done, inspect_physical_result\r\n");
                recovery->step = STAGE2_RECOVERY_PROBE_MAP_START;
                recovery->step_start_ms = g_sys_ms;
            }
            return;
        }

        if (recovery->step == STAGE2_RECOVERY_PROBE_MAP_START) {
            VisionRequest_StartResult_t start_result;
            int car_row;
            int car_col;
            Stage2_GetCarGrid(&car_row, &car_col);
            if (recovery->map_retry_count >= STAGE2_MAP_FAST_RETRY_MAX ||
                car_row < 0 || car_row >= MAP_ROWS ||
                car_col < 0 || car_col >= MAP_COLS) {
                car_row = 2;
                car_col = 5;
            }
            if ((uint32_t)(g_sys_ms - recovery->step_start_ms) >
                STAGE2_HIDDEN_MAP_TIMEOUT_MS) {
                Stage2_RetryProbeMap("探测后地图请求长期不可启动");
                return;
            }
            if (VisionRequest_GetOwner() == VISION_REQUEST_OWNER_STAGE2) {
                VisionRequest_Status_t status = VisionRequest_GetStatus();
                if (status == VISION_REQUEST_COLLECTING) return;
                (void)VisionRequest_Release(VISION_REQUEST_OWNER_STAGE2);
            }
            recovery->request_old_frame = Map_GetValidFrameCount();
            Stage2_ClearMapFlag();
            start_result = VisionRequest_StartMapAt(
                VISION_REQUEST_OWNER_STAGE2,
                (uint8_t)car_row, (uint8_t)car_col);
            if (start_result == VISION_REQUEST_START_BUSY) return;
            if (start_result != VISION_REQUEST_START_ACCEPTED) return;
            {
                char line[192];
                snprintf(line, sizeof(line),
                         "[HIDDEN_PROBE_MAP_REQUEST] old_frame=%lu "
                         "request_grid=(%02d,%02d) at_ms=%lu\r\n",
                         (unsigned long)recovery->request_old_frame,
                         car_row, car_col, (unsigned long)g_sys_ms);
                WirelessUart_WriteString(line);
            }
            recovery->step = STAGE2_RECOVERY_PROBE_MAP_WAIT;
            recovery->step_start_ms = g_sys_ms;
            return;
        }

        if (recovery->step == STAGE2_RECOVERY_PROBE_MAP_WAIT) {
            VisionRequest_Status_t status = VisionRequest_GetStatus();
            Map_ThreeFrameResult_t result;
            Map_FrameSummary_t post;
            char line[320];
            uint8_t hidden_found;
            uint8_t empty_target;

            if ((uint32_t)(g_sys_ms - recovery->step_start_ms) >
                STAGE2_HIDDEN_MAP_TIMEOUT_MS) {
                Stage2_RetryProbeMap("探测后地图事务超时");
                return;
            }
            if (VisionRequest_GetOwner() != VISION_REQUEST_OWNER_STAGE2) {
                Stage2_RetryProbeMap("探测后地图事务所有者丢失");
                return;
            }
            if (status == VISION_REQUEST_COLLECTING) return;
            if (status == VISION_REQUEST_FAILED) {
                Stage2_RetryProbeMap("探测后地图事务失败");
                return;
            }
            if (status != VISION_REQUEST_DONE ||
                !VisionRequest_TakeMapResult(VISION_REQUEST_OWNER_STAGE2,
                                             &result) ||
                result.success == 0U ||
                result.frame_count < MAP_ADAPTIVE_MIN_FRAME_COUNT ||
                result.frame_count > MAP_THREE_FRAME_COUNT ||
                !Map_SummarizeGrid(result.final_grid, &post) ||
                result.frames[result.frame_count - 1U].valid_frame_count <=
                    recovery->request_old_frame) {
                Stage2_RetryProbeMap("探测后地图不是最新稳定2/3帧");
                return;
            }

            Stage2_LogFullMap("[HIDDEN_PROBE_POST_MAP]",
                result.frames[result.frame_count - 1U].valid_frame_count,
                result.final_grid);
            hidden_found =
                (post.box_count == recovery->pre_box_count + 1 &&
                 post.target_count + 1 == recovery->pre_target_count &&
                 result.final_grid[recovery->eject_row]
                                  [recovery->eject_col] == '$') ? 1U : 0U;
            empty_target =
                (post.box_count == recovery->pre_box_count &&
                 post.target_count + 1 == recovery->pre_target_count &&
                 result.final_grid[recovery->eject_row]
                                  [recovery->eject_col] != '$') ? 1U : 0U;
            snprintf(line, sizeof(line),
                     "%s隐藏箱探测结果 | pre(B=%d,T=%d) post(B=%u,T=%u) "
                     "E=(%02d,%02d) cell=%c result=%s\r\n",
                     Stage2_LogPrefix(), recovery->pre_box_count,
                     recovery->pre_target_count,
                     (unsigned int)post.box_count,
                     (unsigned int)post.target_count,
                     recovery->eject_row, recovery->eject_col,
                     result.final_grid[recovery->eject_row]
                                      [recovery->eject_col],
                     hidden_found ? "HIDDEN_BOX_EJECTED" :
                     (empty_target ? "TARGET_EMPTY" : "UNCERTAIN"));
            WirelessUart_WriteString(line);

            if (empty_target) {
                s_hidden_target_clear[recovery->target_row]
                                     [recovery->target_col] = 1U;
                Stage2_StartProbeLeave("目标格已证实为空");
                return;
            }
            if (!hidden_found) {
                s_hidden_target_clear[recovery->target_row]
                                     [recovery->target_col] = 2U;
                Stage2_StartProbeLeave("箱/目标数量变化不满足物理探测判据");
                return;
            }

            s_pair_uncertain[recovery->missing_pair_idx] = 1U;
            {
                char forced_map[MAP_ROWS][MAP_COLS];
                static const int dr[4] = {-1, 1, 0, 0};
                static const int dc[4] = {0, 0, -1, 1};
                memcpy(forced_map, result.final_grid, sizeof(forced_map));
                forced_map[recovery->eject_row][recovery->eject_col] = '#';
                for (int i = 0; i < 4; i++) {
                    int nr = recovery->eject_row + dr[i];
                    int nc = recovery->eject_col + dc[i];
                    if (nr >= 0 && nr < MAP_ROWS &&
                        nc >= 0 && nc < MAP_COLS &&
                        !(nr == recovery->target_row &&
                          nc == recovery->target_col)) {
                        forced_map[nr][nc] = '#';
                    }
                }
                forced_map[recovery->target_row]
                          [recovery->target_col] = '-';
                App_Action_BeginObservationSession(
                    recovery->eject_row, recovery->eject_col);
                App_Action_Start_Approach(
                    recovery->eject_row, recovery->eject_col,
                    APP_MODE_AUTO, 1U, forced_map);
            }
            if (App_Action_GetStatus() == ACT_FAILED) {
                Stage2_StartProbeLeave("隐藏箱已弹出但编号观察位不可用");
                return;
            }
            recovery->step = STAGE2_RECOVERY_PROBE_REID_APPROACH;
            recovery->step_start_ms = g_sys_ms;
            return;
        }

        Stage2_FinishRecoveryToFreshSelection();
        return;
    }

    case STAGE2_PUSH_SELECT: {
        int car_r;
        int car_c;
        char map[MAP_ROWS][MAP_COLS];
        Map_SnapshotInfo_t map_info;
        uint32_t scene_signature;
        int missing_count = 0;
        int missing_pair_idx;
        int unknown_count = 0;
        int unknown_encoded;
        int best_idx = -1;
        int best_confidence = 999999;
        int unfinished_count = 0;

        /* 先读现有融合快照并寻找能直接执行的确定配对。新地图基准会在
         * Stage2_StartPairMission 内按需获取，不再把末箱排查挡在推箱前面。 */
        if (!Map_GetCachedSnapshot(map, &map_info)) {
            Stage2_BeginSingleRescueCheck(STAGE2_PUSH_SELECT);
            return;
        }
        Stage2_GetCarGrid(&car_r, &car_c);
        scene_signature = Stage2_SceneSignature(map);
        missing_pair_idx = Stage2_FindMissingPair(map, &missing_count);
        unknown_encoded = Stage2_FindUnknownVisibleBox(map, &unknown_count);
        Stage2_UpdateHiddenEvent(missing_count == 1 ? missing_pair_idx : -1);
        s_hidden_trigger_active =
            (missing_count == 1 && unknown_count == 0 &&
             g_nav_mode_enabled == 0U &&
             VisionRequest_GetOwner() == VISION_REQUEST_OWNER_NONE &&
             App_Action_GetStatus() != ACT_RUNNING &&
             App_Action_GetStatus() != ACT_OBSERVING &&
             Stage2_HiddenTriggerIsStable(map, missing_pair_idx)) ? 1U : 0U;

        for (int i = 0; i < g_pair_count; i++) {
            s_pair_uncertain[i] =
                (g_pairs[i].is_completed == 0U &&
                 (g_pairs[i].box_row < 0 ||
                  g_pairs[i].box_row >= MAP_ROWS ||
                  g_pairs[i].box_col < 0 ||
                  g_pairs[i].box_col >= MAP_COLS ||
                  map[g_pairs[i].box_row][g_pairs[i].box_col] != '$')) ?
                    1U : 0U;
        }
        best_idx = Stage2_SelectReadyPair(
            map, car_r, car_c, scene_signature,
            &unfinished_count, &best_confidence);

        /* Newly visible boxes that were missed by the initial recognition are
         * supplemental uncertainty, not a reason to discard confirmed pairs.
         * Execute ready confirmed pairs first; when none is ready, identify
         * only one such box and append its confirmed pair without rebuilding
         * or erasing the completed ledger. */
        if (best_idx < 0 && unknown_encoded >= 0 &&
            (missing_count == 0 || missing_count == 1)) {
            int box_row = unknown_encoded / MAP_COLS;
            int box_col = unknown_encoded % MAP_COLS;
            if (Stage2_StartLocalReidentify(
                    missing_count == 1 ? missing_pair_idx : -1,
                    box_row, box_col, map)) return;
        }

        /* 只有没有确定配对可推时，才运行末箱唯一关系检查；它不再抢占
         * 已识别、已配对任务。检查结束仍无解时，目的地物理排查才获准。 */
        if (best_idx < 0 && unfinished_count > 0 &&
            !s_single_rescue_check_done) {
            WirelessUart_WriteString(
                "[STAGE2_FALLBACK] 无确定配对可推，开始末箱唯一关系检查\r\n");
            Stage2_BeginSingleRescueCheck(STAGE2_PUSH_SELECT);
            return;
        }
        if (best_idx < 0 && unfinished_count > 0 &&
            Stage2_TryHiddenProbeFallback(
                map, map_info.frame_count, missing_pair_idx,
                car_r, car_c)) {
            WirelessUart_WriteString(
                "[STAGE2_FALLBACK] 正常配对与末箱排除均无解，最后才排查目的地\r\n");
            return;
        }

        if (best_idx >= 0) {
            s_stall_confirm_signature = 0U;
            s_stall_confirm_frame = 0U;
            s_cur_target_idx = best_idx;
            {
                char line[320];
                snprintf(line, sizeof(line),
                         "%s调度确定配对 | pair=%d/%d scene=%08lX "
                         "map_frame=%lu source=(%02d,%02d) target=(%02d,%02d) "
                         "pair_source=%s confidence_rank=%d hidden_suspect=%u\r\n",
                         Stage2_LogPrefix(), best_idx + 1, g_pair_count,
                         (unsigned long)scene_signature,
                         (unsigned long)map_info.frame_count,
                         g_pairs[best_idx].box_row,
                         g_pairs[best_idx].box_col,
                         g_pairs[best_idx].dest_row,
                         g_pairs[best_idx].dest_col,
                         Stage2_PairSourceText(g_pairs[best_idx].source),
                         best_confidence,
                         (unsigned int)s_hidden_trigger_active);
                WirelessUart_WriteString(line);
            }
            Stage2_StartPairMission(
                best_idx,
                (g_pairs[best_idx].box_row !=
                     g_pairs[best_idx].original_box_row ||
                 g_pairs[best_idx].box_col !=
                     g_pairs[best_idx].original_box_col) ?
                    STAGE2_EXEC_RECOVERED_BOX :
                (s_pair_push_retry[best_idx] > 0U ?
                    STAGE2_EXEC_RETRY_ORIGINAL : STAGE2_EXEC_NORMAL));
        } else if (unfinished_count == 0 && unknown_count == 0) {
            int ok_count = 0;
            int fail_count = 0;
            int skip_count = 0;
            int incomplete_count = 0;
            for (int i = 0; i < g_pair_count; i++) {
                if (g_pairs[i].is_completed == 1) ok_count++;
                else if (g_pairs[i].is_completed == 2) fail_count++;
                else if (g_pairs[i].is_completed == 3) skip_count++;
                else incomplete_count++;
            }

            if (g_pair_count > 0 && fail_count == 0 && skip_count == 0 &&
                incomplete_count == 0 && ok_count == g_pair_count &&
                VisionRequest_GetOwner() == VISION_REQUEST_OWNER_NONE &&
                s_recovery_candidate_count == 0U) {
                char buf[256];
                snprintf(buf, sizeof(buf),
                         "%s%s完成 | 成功%d 失败%d 跳过%d 未完成%d 共%d，%s\r\n",
                         Stage2_LogPrefix(), Stage2_StageName(),
                         ok_count, fail_count, skip_count, incomplete_count,
                         g_pair_count,
                         s_stage2_auto_return_home ? "开始返航" : "等待比赛流程接管");
                WirelessUart_WriteString(buf);
                s_stage2_result = STAGE2_RESULT_SUCCESS;
                s_stage2_state = STAGE2_DONE;
                
                // 【核心修复】：返航前强制掐断一切残余导航锁，并清空脏图，
                // 让 Return Home 模块能拿到一张干净的新快照重新规划，避免车贴箱子造成的膨胀死锁。
                Stage2_StopBottomNav();
                Move_Stop();
                Stage2_ClearMapFlag(); 
                
                if (s_stage2_auto_return_home) {
                    Return_Home_Start(RH_ZONE_AUTO);
                }
            } else {
                char buf[256];
                if (g_pair_count == 0) {
                    snprintf(buf, sizeof(buf),
                             "%s%s失败：未生成有效箱子—目标配对\r\n",
                             Stage2_LogPrefix(), Stage2_StageName());
                } else {
                    snprintf(buf, sizeof(buf),
                             "%s%s存在未完成配对 | 成功%d 失败%d 跳过%d 未完成%d 共%d，"
                             "禁止上报完成和自动返航\r\n",
                             Stage2_LogPrefix(), Stage2_StageName(),
                             ok_count, fail_count, skip_count, incomplete_count,
                             g_pair_count);
                }
                WirelessUart_WriteString(buf);
                Stage2_SetIncomplete(
                    g_pair_count == 0 ? "未生成有效配对" :
                    "存在失败、跳过或未完成配对");
            }
        } else {
            char line[384];
            if (s_stall_confirm_signature != scene_signature ||
                s_stall_confirm_frame == 0U) {
                s_stall_confirm_signature = scene_signature;
                s_stall_confirm_frame = map_info.frame_count;
                snprintf(line, sizeof(line),
                         "%s当前布局无立即可执行配对 | scene=%08lX frame=%lu "
                         "unfinished=%d missing=%d unknown=%d，"
                         "先执行一次最新地图+末箱救援确认\r\n",
                         Stage2_LogPrefix(),
                         (unsigned long)scene_signature,
                         (unsigned long)map_info.frame_count,
                         unfinished_count, missing_count, unknown_count);
                WirelessUart_WriteString(line);
                Stage2_BeginSingleRescueCheck(STAGE2_PUSH_SELECT);
                return;
            }
            if (map_info.frame_count <= s_stall_confirm_frame) {
                Stage2_BeginSingleRescueCheck(STAGE2_PUSH_SELECT);
                return;
            }
            snprintf(line, sizeof(line),
                     "%s稳定同布局复核后仍无可执行配对 | scene=%08lX "
                     "old_frame=%lu new_frame=%lu unfinished=%d missing=%d "
                     "unknown=%d hidden_trigger=%u\r\n",
                     Stage2_LogPrefix(), (unsigned long)scene_signature,
                     (unsigned long)s_stall_confirm_frame,
                     (unsigned long)map_info.frame_count,
                     unfinished_count, missing_count, unknown_count,
                     (unsigned int)s_hidden_trigger_active);
            WirelessUart_WriteString(line);
            Stage2_SetIncomplete(
                "所有确定配对在同一稳定布局下均无路或不确定箱无法恢复，末箱救援复核亦未重建");
        }
        return;
    }

    case STAGE2_PUSH_MONITOR: {
        int status = Nav_Get_Mission_Status();
        if (status == 1 || status == -1) {
            char buf[384];
            char identity[96];
            if (s_cur_target_idx < 0 || s_cur_target_idx >= g_pair_count) {
                Stage2_RequestIncompleteAfterRescue(
                    "推箱监控时配对索引越界");
                return;
            }
            if (status == -1 && Nav_LastPlanWasNoPath()) {
                char map[MAP_ROWS][MAP_COLS];
                Map_SnapshotInfo_t info = {0U, 0U};
                uint32_t signature = 0U;
                if (Map_GetCachedSnapshot(map, &info)) {
                    signature = Stage2_SceneSignature(map);
                    s_pair_deferred_signature[s_cur_target_idx] = signature;
                }
                snprintf(buf, sizeof(buf),
                         "%s配对当前布局无路，延后而非跳过 | pair=%d/%d "
                         "scene=%08lX frame=%lu；不取结果图，立即尝试其他确定配对\r\n",
                         Stage2_LogPrefix(), s_cur_target_idx + 1,
                         g_pair_count, (unsigned long)signature,
                         (unsigned long)(signature != 0U ? info.frame_count : 0U));
                WirelessUart_WriteString(buf);
                Stage2_StopBottomNav();
                Move_Stop();
                memset(&s_push_attempt, 0, sizeof(s_push_attempt));
                s_refresh_purpose = STAGE2_REFRESH_RESULT_REVIEW;
                Stage2_EnterPushSelect(signature == 0U ? 1U : 0U);
                return;
            }
            s_push_fail_reason = (status == -1) ?
                Stage2_MapNavFailure() : STAGE2_PUSH_FAIL_NONE;
            Stage2_FormatPairIdentity(&g_pairs[s_cur_target_idx], identity,
                                      sizeof(identity));
            snprintf(buf, sizeof(buf),
                     "%s固定推箱路径%s | 配对表第%d/%d项 %s "
                     "当前(%02d,%02d) 原始(%02d,%02d) 目标(%02d,%02d) "
                     "导航原因=%s 下一状态=主动三帧结果复核%s\r\n",
                     Stage2_LogPrefix(),
                     status == 1 ? "执行结束" : "执行异常",
                     s_cur_target_idx + 1, g_pair_count,
                     identity,
                     g_pairs[s_cur_target_idx].box_row,
                     g_pairs[s_cur_target_idx].box_col,
                     g_pairs[s_cur_target_idx].original_box_row,
                     g_pairs[s_cur_target_idx].original_box_col,
                     g_pairs[s_cur_target_idx].dest_row,
                     g_pairs[s_cur_target_idx].dest_col,
                     Stage2_NavFailureText(s_push_fail_reason),
                     status == -1 ? "（导航异常不等于配对失败）" : "");
            WirelessUart_WriteString(buf);
            Stage2_StopBottomNav();
            Move_Stop();
            s_refresh_purpose = STAGE2_REFRESH_RESULT_REVIEW;
            s_stage2_state = STAGE2_PUSH_REFRESH_START;
        }
        return;
    }

    case STAGE2_PUSH_REFRESH_START: {
        VisionRequest_StartResult_t start_result;
        int car_row;
        int car_col;
        char buf[448];

        if (s_cur_target_idx < 0 || s_cur_target_idx >= g_pair_count) {
            Stage2_RequestIncompleteAfterRescue(
                "启动推箱地图复核时配对索引越界");
            return;
        }
        if (s_push_refresh_retry_wait_ms != 0U &&
            (uint32_t)(g_sys_ms - s_push_refresh_retry_wait_ms) <
                Stage2_MapRetryDelay(
                    s_pair_map_retry[s_cur_target_idx])) {
            Move_Stop();
            return;
        }
        s_push_refresh_retry_wait_ms = 0U;

        Stage2_StopBottomNav();
        Move_Stop();
        Stage2_ReleaseRefreshTransaction();
        s_push_refresh_old_frame = Map_GetValidFrameCount();
        s_push_refresh_start_ms = g_sys_ms;
        Stage2_ClearMapFlag();
        Stage2_GetCarGrid(&car_row, &car_col);
        if (s_pair_map_retry[s_cur_target_idx] >=
            STAGE2_MAP_FAST_RETRY_MAX) {
            car_row = 2;
            car_col = 5;
        }

        start_result = VisionRequest_StartMapAt(
            VISION_REQUEST_OWNER_STAGE2,
            (uint8_t)car_row,
            (uint8_t)car_col);
        if (start_result == VISION_REQUEST_START_BUSY) {
            s_push_refresh_retry_wait_ms = g_sys_ms;
            Stage2_LogReview(NULL, STAGE2_REVIEW_UNCERTAIN,
                             "等待视觉模块空闲", "vision_owner_busy");
            return;
        }
        if (start_result != VISION_REQUEST_START_ACCEPTED) {
            Stage2_LogReview(NULL, STAGE2_REVIEW_UNCERTAIN,
                             "重新获取三帧/按布局延后",
                             "request_rejected");
            Stage2_HandleUncertain("request_rejected");
            return;
        }

        snprintf(buf, sizeof(buf),
                 "%s三帧地图%s启动 | old_frame=%lu 当前箱=(%02d,%02d) "
                 "原始箱=(%02d,%02d) target=(%02d,%02d) "
                 "地图重试=%u/%u request_grid=(%02d,%02d)\r\n",
                 Stage2_LogPrefix(),
                 s_refresh_purpose == STAGE2_REFRESH_PAIR_BASELINE ?
                    "任务基准" : "结果复核",
                 (unsigned long)s_push_refresh_old_frame,
                 g_pairs[s_cur_target_idx].box_row,
                 g_pairs[s_cur_target_idx].box_col,
                 g_pairs[s_cur_target_idx].original_box_row,
                 g_pairs[s_cur_target_idx].original_box_col,
                 g_pairs[s_cur_target_idx].dest_row,
                 g_pairs[s_cur_target_idx].dest_col,
                 (unsigned int)s_pair_map_retry[s_cur_target_idx],
                 (unsigned int)STAGE2_MAP_REVIEW_RETRY_MAX,
                 car_row, car_col);
        WirelessUart_WriteString(buf);
        s_stage2_state = STAGE2_PUSH_REFRESH_WAIT;
        return;
    }

    case STAGE2_PUSH_REFRESH_WAIT: {
        VisionRequest_Status_t request_status;
        Map_ThreeFrameResult_t result;
        uint32_t new_frame = Map_GetValidFrameCount();
        Stage2_ReviewEvidence_t evidence;
        Stage2_ReviewClass_t classification;

        if (s_cur_target_idx < 0 || s_cur_target_idx >= g_pair_count) {
            /* Do not cancel a map acquisition already in flight.  Let this
             * physical action finish, then the deferred incomplete path will
             * request/check a fresh fused map for rescue. */
            if (VisionRequest_GetOwner() == VISION_REQUEST_OWNER_STAGE2 &&
                VisionRequest_GetStatus() == VISION_REQUEST_COLLECTING) {
                return;
            }
            Stage2_RequestIncompleteAfterRescue(
                "等待推箱地图复核时配对索引越界");
            return;
        }

        if ((uint32_t)(g_sys_ms - s_push_refresh_start_ms) >
            STAGE2_PUSH_REFRESH_TIMEOUT_MS) {
            Stage2_LogReview(NULL, STAGE2_REVIEW_UNCERTAIN,
                             "重新获取三帧/按布局延后",
                             "transaction_timeout");
            Stage2_HandleUncertain("transaction_timeout");
            return;
        }

        if (VisionRequest_GetOwner() != VISION_REQUEST_OWNER_STAGE2) {
            Stage2_LogReview(NULL, STAGE2_REVIEW_UNCERTAIN,
                             "重新获取三帧/按布局延后",
                             "transaction_owner_lost");
            Stage2_HandleUncertain("transaction_owner_lost");
            return;
        }

        request_status = VisionRequest_GetStatus();
        if (request_status == VISION_REQUEST_COLLECTING) return;
        if (request_status == VISION_REQUEST_FAILED) {
            const char *reason = new_frame <= s_push_refresh_old_frame ?
                "no_frame_received_before_request_failed" :
                "three_frame_request_failed";
            Map_ThreeFrameResult_t failed_result;
            uint8_t has_evidence =
                Map_GetThreeFrameResult(&failed_result) &&
                Stage2_LoadReviewEvidence(&failed_result, &evidence);
            (void)VisionRequest_Release(VISION_REQUEST_OWNER_STAGE2);
            if (s_refresh_purpose == STAGE2_REFRESH_PAIR_BASELINE) {
                Stage2_HandlePairBaselineMap();
                return;
            }
            if (has_evidence) {
                classification = Stage2_ClassifyReview(&evidence);
                if (classification != STAGE2_REVIEW_UNCERTAIN) {
                    Stage2_HandleReviewResult(&failed_result, &evidence,
                                              classification);
                    return;
                }
            }
            Stage2_LogReview(has_evidence ? &evidence : NULL,
                             STAGE2_REVIEW_UNCERTAIN,
                             "重新获取三帧/按布局延后", reason);
            Stage2_HandleUncertain(reason);
            return;
        }
        if (request_status != VISION_REQUEST_DONE ||
            !VisionRequest_TakeMapResult(VISION_REQUEST_OWNER_STAGE2, &result)) {
            Stage2_LogReview(NULL, STAGE2_REVIEW_UNCERTAIN,
                             "重新获取三帧/按布局延后",
                             "result_unavailable");
            Stage2_HandleUncertain("result_unavailable");
            return;
        }

        if (s_refresh_purpose == STAGE2_REFRESH_PAIR_BASELINE) {
            Stage2_HandlePairBaselineMap();
            return;
        }

        if (!Stage2_LoadReviewEvidence(&result, &evidence)) {
            Stage2_LogReview(NULL, STAGE2_REVIEW_UNCERTAIN,
                             "重新获取三帧/按布局延后",
                             "invalid_three_frame_result");
            Stage2_HandleUncertain("invalid_three_frame_result");
            return;
        }
        classification = Stage2_ClassifyReview(&evidence);
        Stage2_HandleReviewResult(&result, &evidence, classification);
        return;
    }

    default:
        return;
    }
}
