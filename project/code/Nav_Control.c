#include "Nav_Control.h"
#include "Map_Perception.h"
#include "img_handle.h"
#include "App_Control.h"
#include "App_Debug.h"
#include "App_IMU660RA.h"

#include "App_Odometry.h"
#include "Fine_Adjust.h"
#include "Fine_Move_Control.h"
#include "Logic_Stage2.h"
#include "Nav_AlignModel.h"
#include "Vision_Request.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

extern volatile uint32_t g_sys_ms;

static bool check_need_replan(void);
static void Nav_MarkExplicitFinalArrived(void);
static uint8_t Nav_IsVisionBlacklistPoint(int row, int col);
static uint8_t Nav_IsCurrentTargetVisionBlacklisted(void);
static void Nav_HandleVisionBlacklistWaypoint(void);
static void Nav_PassWaypointWithoutAlign(void);
static void Nav_EnsureAlignModelInit(void);
static uint8_t Nav_ShouldUseAlignModelForCurrentStage(void);
static void Nav_AlignStartSegmentRuntime(int target_index);
static void Nav_AlignUpdateSegmentRuntime(void);
static uint8_t Nav_AlignQueryVisionForbidden(
                                  const PathResult_t *path,
                                  int waypoint_index);
static uint8_t Nav_AlignQueryTaskKeypoint(
                                  const PathResult_t *path,
                                  int waypoint_index);
static uint8_t Nav_AlignQueryPushSegment(
                                  const PathResult_t *path,
                                  int target_index);
static uint8_t Nav_AlignQueryTaskSegment(
                                  const PathResult_t *path,
                                  int target_index);
static bool explicit_path_is_safe(const PathResult_t *path,
                                  const char map[MAP_ROWS][MAP_COLS]);
static bool explicit_path_build_safe_route(
                                  const PathResult_t *requested,
                                  const char map[MAP_ROWS][MAP_COLS],
                                  Point_t start,
                                  PathResult_t *safe_path);
static bool explicit_path_remaining_is_safe(
                                  const PathResult_t *path,
                                  int target_idx,
                                  const char map[MAP_ROWS][MAP_COLS]);
static uint8_t Nav_CollectCarCandidates(
                                  const char map[MAP_ROWS][MAP_COLS],
                                  Point_t out_candidates[2]);
static void Nav_ReportExplicitMotionFinished(const char *reason);

// ==================== AUTO 观测路径安全校验 ====================
// AUTO 的外部路径只用于“靠近箱子观察”，绝不能穿过墙、普通箱子或炸弹。
// 该校验只使用一个 MAP_ROWS*MAP_COLS 快照，不增加大型静态数组。
static bool explicit_path_cell_is_blocked(char cell) {
    return cell == '#' || cell == '$' || cell == '*' || cell == 't';
}

static bool explicit_path_point_in_map(Point_t p) {
    return p.row >= 0 && p.row < MAP_ROWS &&
           p.col >= 0 && p.col < MAP_COLS;
}

/*
 * 统一的车辆候选提取入口。
 *
 * 这里只枚举地图中的 C，绝不在这里求均值或选择候选。返回值保留真实
 * 数量（最多饱和到 255），out_candidates 只保存前两个候选供消歧使用。
 */
static uint8_t Nav_CollectCarCandidates(
                                  const char map[MAP_ROWS][MAP_COLS],
                                  Point_t out_candidates[2]) {
    uint16_t count = 0U;

    if (map == NULL) return 0U;

    for (int r = 0; r < MAP_ROWS; r++) {
        for (int c = 0; c < MAP_COLS; c++) {
            if (map[r][c] == 'C') {
                if (count < 2U && out_candidates != NULL) {
                    out_candidates[count] = (Point_t){r, c};
                }
                count++;
            }
        }
    }

    return (count > 255U) ? 255U : (uint8_t)count;
}

static uint8_t Nav_SelectCarFromOdom(
                                  const char map[MAP_ROWS][MAP_COLS],
                                  Point_t *out_car) {
    float odom_x;
    float odom_y;
    float best_distance = 0.0f;
    uint8_t found = 0U;

    if (map == NULL || out_car == NULL) return 0U;
    __disable_irq();
    odom_x = g_odom.x_cm;
    odom_y = g_odom.y_cm;
    __enable_irq();
    if (isnan(odom_x) || isinf(odom_x) ||
        isnan(odom_y) || isinf(odom_y) ||
        odom_x < 0.0f || odom_y < 0.0f ||
        odom_x >= (float)MAP_ROWS * GRID_SIZE_CM ||
        odom_y >= (float)MAP_COLS * GRID_SIZE_CM) {
        return 0U;
    }

    for (int r = 0; r < MAP_ROWS; r++) {
        for (int c = 0; c < MAP_COLS; c++) {
            float dx;
            float dy;
            float distance;
            if (map[r][c] != 'C') continue;
            dx = GRID_ROW_TO_X_CM(r) - odom_x;
            dy = GRID_COL_TO_Y_CM(c) - odom_y;
            distance = dx * dx + dy * dy;
            if (!found || distance < best_distance) {
                *out_car = (Point_t){r, c};
                best_distance = distance;
                found = 1U;
            }
        }
    }

    if (!found) {
        out_car->row = (int)floorf(odom_x / GRID_SIZE_CM);
        out_car->col = (int)floorf(odom_y / GRID_SIZE_CM);
        found = explicit_path_point_in_map(*out_car) ? 1U : 0U;
    }
    return found;
}

static bool explicit_path_is_safe(const PathResult_t *path,
                                  const char map[MAP_ROWS][MAP_COLS]) {
    if (path == NULL || !path->success ||
        path->length <= 0 || path->length > MAX_PATH_LEN) {
        return false;
    }

    if (!explicit_path_point_in_map(path->points[0])) {
        return false;
    }

    for (int i = 1; i < path->length; i++) {
        Point_t from = path->points[i - 1];
        Point_t to = path->points[i];

        if (!explicit_path_point_in_map(from) ||
            !explicit_path_point_in_map(to)) {
            return false;
        }

        int dr = (to.row > from.row) - (to.row < from.row);
        int dc = (to.col > from.col) - (to.col < from.col);

        // 拐点路径必须是水平或竖直线段，禁止斜线直接下发到底盘。
        if (dr != 0 && dc != 0) {
            return false;
        }

        int r = from.row;
        int col = from.col;
        while (r != to.row || col != to.col) {
            r += dr;
            col += dc;
            if (explicit_path_cell_is_blocked(map[r][col])) {
                return false;
            }
        }
    }

    return true;
}

// 运行中只检查尚未执行的拐点段。这样即使观测路径下发后地图刷新，
// 新出现或之前漏检的箱子/炸弹也不能继续被小车顶走。
static bool explicit_path_remaining_is_safe(
                                  const PathResult_t *path,
                                  int target_idx,
                                  const char map[MAP_ROWS][MAP_COLS]) {
    if (path == NULL || !path->success ||
        target_idx < 1 || target_idx >= path->length) {
        return false;
    }

    for (int i = target_idx; i < path->length; i++) {
        Point_t from = path->points[i - 1];
        Point_t to = path->points[i];
        if (!explicit_path_point_in_map(from) ||
            !explicit_path_point_in_map(to)) {
            return false;
        }

        int dr = (to.row > from.row) - (to.row < from.row);
        int dc = (to.col > from.col) - (to.col < from.col);
        if (dr != 0 && dc != 0) return false;

        int r = from.row;
        int c = from.col;
        while (r != to.row || c != to.col) {
            r += dr;
            c += dc;
            if (explicit_path_cell_is_blocked(map[r][c])) {
                return false;
            }
        }
    }
    return true;
}

static bool observe_relocate_cell_is_allowed(char cell) {
    return cell == '-' || cell == '.' || cell == 'C';
}

/*
 * 观测脱离比 AUTO 普通观察路径更保守：未知字符也不可通行。路径可以经过
 * '-'、'.'、'C'，但规划终点必须由搜索器额外保证为明确的 '-'。
 */
static bool observe_relocate_path_is_safe(
                                  const PathResult_t *path,
                                  int first_segment,
                                  const char map[MAP_ROWS][MAP_COLS]) {
    if (path == NULL || map == NULL || !path->success ||
        path->length <= 0 || path->length > MAX_PATH_LEN ||
        first_segment < 1 || first_segment >= path->length) {
        return false;
    }

    for (int i = first_segment; i < path->length; i++) {
        Point_t from = path->points[i - 1];
        Point_t to = path->points[i];
        int dr;
        int dc;
        int row;
        int col;

        if (!explicit_path_point_in_map(from) ||
            !explicit_path_point_in_map(to)) {
            return false;
        }

        dr = (to.row > from.row) - (to.row < from.row);
        dc = (to.col > from.col) - (to.col < from.col);
        if ((dr == 0 && dc == 0) || (dr != 0 && dc != 0)) return false;

        row = from.row;
        col = from.col;
        while (row != to.row || col != to.col) {
            row += dr;
            col += dc;
            if (!observe_relocate_cell_is_allowed(map[row][col])) {
                return false;
            }
        }
    }
    return true;
}

// 当 AUTO 上层给出的观测路径穿过其他箱子/炸弹时，不直接让整次观测失败，
// 而是在导航层使用最新地图重新规划到相同观测终点。这样即使上层只关注了
// 当前目标箱子，底层也会把场上所有 '$'、'*'、't' 当作实体障碍绕开。
static bool explicit_path_build_safe_route(
                                  const PathResult_t *requested,
                                  const char map[MAP_ROWS][MAP_COLS],
                                  Point_t start,
                                  PathResult_t *safe_path) {
    if (requested == NULL || safe_path == NULL ||
        !requested->success || requested->length <= 0 ||
        requested->length > MAX_PATH_LEN) {
        return false;
    }

    Point_t goal = requested->points[requested->length - 1];

    if (!explicit_path_point_in_map(start) ||
        !explicit_path_point_in_map(goal)) {
        return false;
    }

    uint8_t observation_maze[GRID_ROWS][GRID_COLS];
    for (int r = 0; r < GRID_ROWS; r++) {
        for (int c = 0; c < GRID_COLS; c++) {
            char cell = '#';
            if (r < MAP_ROWS && c < MAP_COLS) {
                cell = map[r][c];
            }
            observation_maze[r][c] = explicit_path_cell_is_blocked(cell) ? 1u : 0u;
        }
    }

    // 起点应为车体所在格；即使视觉将车体覆盖成其他临时字符，也允许从此处出发。
    if (start.row >= 0 && start.row < GRID_ROWS &&
        start.col >= 0 && start.col < GRID_COLS) {
        observation_maze[start.row][start.col] = 0;
    }

    // 观测终点必须是箱子旁的空位，绝不能把箱子格本身当成终点。
    if (goal.row < 0 || goal.row >= GRID_ROWS ||
        goal.col < 0 || goal.col >= GRID_COLS ||
        observation_maze[goal.row][goal.col] != 0) {
        return false;
    }

    PathResult_t repaired = astar_search(
        observation_maze, start, goal, (Point_t){-1, -1});
    if (!repaired.success) {
        return false;
    }

    *safe_path = extract_optimal_corners(repaired);
    return safe_path->success && safe_path->length > 0;
}

// ==================== 1. 定义 7 态 FSM 枚举 ====================
typedef enum {
    FSM_IDLE = 0,       // 等待新地图
    FSM_SYNC,           // 解析地图与坐标
    FSM_PLAN,           // 规划路径
    FSM_SWITCH,         // 下发当前航点
    FSM_TRACK,          // 跟踪当前航点

    /*
     * 新增：所有航点统一执行的视觉确认流程。
     */
    FSM_WP_JUDGE_START,
    FSM_WP_JUDGE_WAIT,

    FSM_WP_MOVE_START,
    FSM_WP_MOVE_WAIT,

    FSM_WP_ODOM_CALIB,

    /*
     * 新增：仅最终 ARRIVE 点执行地图获取。
     */
    FSM_ARRIVE_MAP_START,
    FSM_ARRIVE_MAP_WAIT,

    FSM_ARRIVE,         // 原有 ARRIVE 后续处理
    FSM_ERROR,

    /* 追加到末尾，保持原有状态码数值不变。 */
    FSM_CAR_DISAMBIG_START, // 两个 C：主动请求本轮高精度坐标
    FSM_CAR_DISAMBIG_WAIT,  // 等待本轮新坐标并选择唯一车辆格

    /* 第一关地图波动恢复；继续追加，避免改变已有状态码。 */
    FSM_OBSERVE_RELOCATE_PLAN,
    FSM_OBSERVE_RELOCATE_MAP_START,
    FSM_OBSERVE_RELOCATE_MAP_WAIT,
    FSM_OBSERVE_RELOCATE_HOLD
} Nav_FSM_State_t;

// ==================== 2. 全局持久化数据 ====================
static Nav_FSM_State_t s_nav_state = FSM_IDLE;
static uint32_t s_arrive_wait_ms = 0;

static PathResult_t s_global_path;       // 拐点路径队列
static int s_target_idx = 0;             // 当前前往的拐点索引
static uint8_t s_waiting_slow_logged = 0U;

typedef enum {
    NAV_REPLAN_REASON_NONE = 0,
    NAV_REPLAN_REASON_BOX_MISSING,
    NAV_REPLAN_REASON_TARGET_MOVED,
    NAV_REPLAN_REASON_BOX_COUNT
} Nav_ReplanReason_t;
static Nav_ReplanReason_t s_replan_reason = NAV_REPLAN_REASON_NONE;
static int s_replan_old_count = 0;
static int s_replan_new_count = 0;
static Point_t s_replan_from = {-1, -1};
static Point_t s_replan_to = {-1, -1};

/* ==================== 航点视觉闭环 ==================== */

#define NAV_FINE_MAX_ROUNDS  5U
#define NAV_FINE_VISUAL_REDUCTION_MIN_CM 0.5f
#define NAV_RECOVERY_RETRY_MS           300U
#define NAV_MAP_FAST_RETRY_MAX            5U
#define NAV_MAP_TOTAL_RETRY_MAX           8U
#define NAV_DEFAULT_MAP_ROW                2U
#define NAV_DEFAULT_MAP_COL                5U

/* 当前正在确认的航点 */
static uint8_t s_wp_target_row = 0U;
static uint8_t s_wp_target_col = 0U;

/* 1：当前航点是路径最后一个点，即 ARRIVE 点 */
static uint8_t s_wp_is_final = 0U;

/* 1: the current path target has already entered the odometry-only bypass. */
static uint8_t s_wp_vision_blacklisted = 0U;

/* 当前航点已经执行了多少次 FineMove */
static uint8_t s_wp_fine_rounds = 0U;
static uint8_t s_wp_component_retry_count = 0U;
static uint8_t s_wp_visual_odom_divergence_count = 0U;
static uint8_t s_wp_move_needs_visual_check = 0U;
static float s_wp_visual_before_error_cm = 0.0f;
static FineAdjust_VisionJudgeResult_t s_wp_visual_before_result;

/* 最近一次视觉判断结果 */
static FineAdjust_VisionJudgeResult_t s_wp_judge_result;

/* 最近一次控制微调结果 */
static FineMove_Result_t s_wp_move_result;

/* ARRIVE 点获取的三帧地图结果 */
static Map_ThreeFrameResult_t s_arrive_map_result;
static uint32_t s_wp_retry_due_ms = 0U;
static uint32_t s_arrive_map_retry_due_ms = 0U;
static uint8_t s_arrive_map_retry_count = 0U;
static uint8_t s_arrive_map_replan_after = 0U;
static uint8_t s_path_map_recovery_count = 0U;

static Point_t s_p_car, s_p_box, s_p_tgt, s_p_bomb;
static uint8_t s_algo_maze[GRID_ROWS][GRID_COLS];
static Point_t s_all_bombs[4];
static int s_bomb_count = 0;
static int s_try_bomb_idx = 0;

/* ==================== 地图车辆坐标唯一化 ==================== */
#define NAV_CAR_DISAMBIG_MAX_ATTEMPTS          3U
#define NAV_CAR_CANDIDATE_MAX_AXIS_GAP         1
#define NAV_CAR_VISION_MAX_DISTANCE_CM         (GRID_SIZE_CM * 0.90f)
#define NAV_CAR_VISION_MIN_MARGIN_CM           (GRID_SIZE_CM * 0.15f)

typedef enum {
    NAV_CAR_DISAMBIG_CONTEXT_NONE = 0,
    NAV_CAR_DISAMBIG_CONTEXT_SYNC,
    NAV_CAR_DISAMBIG_CONTEXT_EXPLICIT_PATH
} Nav_CarDisambigContext_t;

typedef struct {
    uint8_t valid;
    uint32_t map_frame;
    Point_t candidates[2];
    Point_t selected;
} Nav_CarResolution_t;

static Nav_CarDisambigContext_t s_car_disambig_context =
    NAV_CAR_DISAMBIG_CONTEXT_NONE;
static Point_t s_car_candidates[2] = {{-1, -1}, {-1, -1}};
static uint32_t s_car_candidate_map_frame = 0U;
static uint8_t s_car_disambig_attempt = 0U;
static uint8_t s_car_disambig_odom_fallback = 0U;
static uint8_t s_car_disambig_average_on_fail = 0U;
static Nav_CarResolution_t s_car_resolution;
static uint8_t s_p_car_confirmed = 0U;

/* AUTO 观测路径在两个 C 时也走同一个异步消歧流程。 */
static uint8_t s_pending_explicit_path = 0U;
static PathResult_t s_pending_explicit_requested;
static char s_pending_explicit_map[MAP_ROWS][MAP_COLS];

/* ==================== 爆破任务统一上下文 ==================== */
#define NAV_BOMB_MAX_REJECTED       32U
#define NAV_BOMB_MAX_PLAN_ATTEMPTS   8U
#define NAV_BOMB_MAX_MAP_CONFIRMS    2U

typedef enum {
    NAV_BOMB_FAIL_NONE = 0,
    NAV_BOMB_FAIL_INVALID_PATH,
    NAV_BOMB_FAIL_WALL_ON_CAR_ROUTE,
    NAV_BOMB_FAIL_RUNTIME_WALL,
    NAV_BOMB_FAIL_SAME_PATH_REPEAT,
    NAV_BOMB_FAIL_BREACH_STILL_WALL,
    NAV_BOMB_FAIL_MAP_UNCERTAIN,
    NAV_BOMB_FAIL_MAP_REQUEST
} Nav_BombFailureReason_t;

typedef struct {
    Point_t bomb;
    Point_t breach;
} Nav_BombRejectedPair_t;

typedef struct {
    uint8_t active;
    uint8_t waiting_result_map;
    uint8_t result_confirm_count;
    uint8_t failure_count;
    uint8_t map_clean_done;
    Nav_BombFailureReason_t failure_reason;

    Point_t bomb;
    Point_t breach;
    uint32_t path_hash;
    int path_length;
    uint32_t plan_map_frame;
    uint32_t start_map_frame;
    uint32_t last_safety_map_frame;

    Nav_BombRejectedPair_t rejected[NAV_BOMB_MAX_REJECTED];
    uint8_t rejected_count;

    Point_t last_bomb;
    Point_t last_breach;
    Point_t last_first;
    Point_t last_last;
    uint32_t last_path_hash;
    int last_path_length;
    uint32_t last_plan_map_frame;
    char last_bomb_cell;
    char last_breach_cell;
    uint8_t same_path_repeat;
} Nav_BombTaskContext_t;

static Nav_BombTaskContext_t s_bomb_ctx;
static uint32_t s_current_map_frame = 0U;
static uint32_t s_current_map_age_ms = 0U;
static uint8_t s_current_map_used_cached = 0U;

/* Existing state branches keep these readable names, but all data now lives
 * in the single lifecycle context above. */
#define s_is_bomb_mission       (s_bomb_ctx.active != 0U)
#define s_bomb_map_clean_done   s_bomb_ctx.map_clean_done


// [新增] 全局标志：当前是否在执行外部强灌的路径
static uint8_t s_is_explicit_path_mode = 0;

// 科目识别完成后切入 STAGE1 时，即使 AUTO 刚清除了 is_valid，
// 也允许导航层读取最后一张完整快照启动一次规划。
static uint8_t s_force_sync_from_latest = 0;
static uint8_t s_sync_use_cached_once = 0U;
static uint8_t s_sync_use_confirmed_car_once = 0U;
static Nav_MissionFailReason_t s_mission_fail_reason = NAV_MISSION_FAIL_NONE;
static uint8_t s_is_explicit_mission = 0U;

// ---------- 科目一自由匹配模式的多箱全局规划 ----------
// 全局搜索先决定所有箱子的完整推箱序列；实车每次只执行同一箱子、同一方向的
// 连续推动段，完成后读取新地图重新校验，而不是每走一格就重规划。
static uint8_t s_use_multi_box_global = 0;
static uint8_t s_global_segment_active = 0;
static int s_global_total_pushes = 0;
static int s_global_segment_pushes = 0;
static int s_global_expanded_nodes = 0;
static int s_global_total_cost = 0;
static uint8_t s_global_wait_map_logged = 0;

// ====== 【新增】保存每次决策时的环境快照与战术动机 ======
static char s_local_map_snapshot[MAP_ROWS][MAP_COLS];
static char s_motivation_msg[128] = "";



 
// 「目标锁定」：一旦选定某个箱子-终点配对，跨重规划保持不变
static Point_t s_committed_box = {-1, -1};   // 锁定的箱子坐标
static Point_t s_committed_tgt = {-1, -1};   // 锁定的终点坐标

// ---------- 第一关候选配对回退 ----------
// 不再只锁死曼哈顿距离最小的一对；若该对真实 4D 规划失败或节点池耗尽，
// 自动尝试下一组候选。已经开始运动后的锁定任务仍不会中途换箱。
typedef struct {
    Point_t box;
    Point_t target;
    int cost;
    int box_to_target;
} AutoPairCandidate_t;

#define MAX_PAIR_CANDIDATES (MAX_BOXES * MAX_TARGETS)
static AutoPairCandidate_t s_pair_candidates[MAX_PAIR_CANDIDATES];
static int s_pair_candidate_count = 0;
static int s_pair_candidate_idx = -1;

static Point_t s_scene_boxes[MAX_BOXES];
static Point_t s_scene_targets[MAX_TARGETS];
static int s_scene_box_count = 0;
static int s_scene_target_count = 0;
static uint8_t s_base_algo_maze[GRID_ROWS][GRID_COLS];


/*
 * 清除旧地图有效标志。
 *
 * 只清理“是否可被导航消费”的状态，不清空整个数组。
 * 下一次三帧地图请求完成后会发布新结果。
 */
static void Nav_ClearMapForFreshRequest(void)
{
    Map_DiscardFreshSnapshot();
}


/*
 * 将三帧地图模块确认后的最终地图重新发布给导航。
 *
 * VisionRequest 获取第三帧时，g_map_state 通常已经是最新帧；
 * 这里仍显式复制 final_grid，保证 FSM_SYNC 使用的是
 * 三帧事务最终确认的地图。
 */
static uint8_t Nav_PublishArriveMap(
    const Map_ThreeFrameResult_t *result)
{
    Map_FrameSummary_t summary;

    if (result == NULL ||
        result->success == 0U ||
        !Map_SummarizeGrid(result->final_grid, &summary)) {

        return 0U;
    }

    __disable_irq();

    memcpy(g_map_state.grid,
           result->final_grid,
           sizeof(g_map_state.grid));

    g_map_state.is_valid = 1U;
    g_map_state.need_print = 1U;
    g_map_state.last_update_ms = g_sys_ms;

    __enable_irq();

    return 1U;
}


/*
 * 当前航点处理失败。
 *
 * 后续统一进入原有 FSM_ERROR。
 */
static void Nav_WaypointProcessFail(const char *reason)
{
    char message[192];
    Move_Stop();
    Nav_AlignModel_OnAlignFailed(s_target_idx);
    snprintf(message, sizeof(message), "导航失败：%s",
             reason != NULL ? reason : "航点视觉闭环失败");
    Debug_FSM_State("WAYPOINT -> ERROR", message);

    if (reason != NULL && strcmp(reason, "VISUAL_ODOM_DIVERGENCE") == 0) {
        s_mission_fail_reason = NAV_MISSION_FAIL_VISUAL_ODOM_DIVERGENCE;
    } else if (reason != NULL && strcmp(reason, "FINE_ADJUST_EXHAUSTED") == 0) {
        s_mission_fail_reason = NAV_MISSION_FAIL_FINE_ADJUST_EXHAUSTED;
    } else {
        s_mission_fail_reason = NAV_MISSION_FAIL_NAV;
    }

    s_nav_state = FSM_ERROR;
}

static uint8_t Nav_CheckFineVisualDivergence(void)
{
    float reduction_cm;
    char before_frames[64];
    char after_frames[64];
    char diagnostic[640];

    if (!s_wp_move_needs_visual_check) return 0U;

    reduction_cm = s_wp_visual_before_error_cm -
                   s_wp_judge_result.distance_cm;
    if (reduction_cm < NAV_FINE_VISUAL_REDUCTION_MIN_CM) {
        if (s_wp_visual_odom_divergence_count < 255U) {
            s_wp_visual_odom_divergence_count++;
        }
    } else {
        s_wp_visual_odom_divergence_count = 0U;
    }

    if (s_wp_visual_before_result.vision_frame_count == 2U) {
        snprintf(before_frames, sizeof(before_frames), "%lu/%lu",
                 (unsigned long)s_wp_visual_before_result.vision_frame_ids[0],
                 (unsigned long)s_wp_visual_before_result.vision_frame_ids[1]);
    } else if (s_wp_visual_before_result.vision_frame_count == 3U) {
        snprintf(before_frames, sizeof(before_frames), "%lu/%lu/%lu",
                 (unsigned long)s_wp_visual_before_result.vision_frame_ids[0],
                 (unsigned long)s_wp_visual_before_result.vision_frame_ids[1],
                 (unsigned long)s_wp_visual_before_result.vision_frame_ids[2]);
    } else {
        snprintf(before_frames, sizeof(before_frames), "invalid");
    }
    if (s_wp_judge_result.vision_frame_count == 2U) {
        snprintf(after_frames, sizeof(after_frames), "%lu/%lu",
                 (unsigned long)s_wp_judge_result.vision_frame_ids[0],
                 (unsigned long)s_wp_judge_result.vision_frame_ids[1]);
    } else if (s_wp_judge_result.vision_frame_count == 3U) {
        snprintf(after_frames, sizeof(after_frames), "%lu/%lu/%lu",
                 (unsigned long)s_wp_judge_result.vision_frame_ids[0],
                 (unsigned long)s_wp_judge_result.vision_frame_ids[1],
                 (unsigned long)s_wp_judge_result.vision_frame_ids[2]);
    } else {
        snprintf(after_frames, sizeof(after_frames), "invalid");
    }

    snprintf(diagnostic, sizeof(diagnostic),
             "[FINE_DIAG] round=%u before_frames=%s "
             "visual_before=(%.2f,%.2f) err_before=(%+.2f,%+.2f) "
             "requested=(%+.2f,%+.2f) odom_start=(%.2f,%.2f) "
             "odom_target=(%.2f,%.2f) odom_final=(%.2f,%.2f) "
             "actual=(%+.2f,%+.2f) remaining_odom=%.2f "
             "after_frames=%s visual_after=(%.2f,%.2f) "
             "err_after=(%+.2f,%+.2f) visual_reduction=%.2f threshold=%.2f "
             "divergence_count=%u\r\n",
             (unsigned int)s_wp_fine_rounds,
             before_frames,
             s_wp_visual_before_result.visual_x_cm,
             s_wp_visual_before_result.visual_y_cm,
             s_wp_visual_before_result.error_x_cm,
             s_wp_visual_before_result.error_y_cm,
             s_wp_move_result.requested_dx_cm,
             s_wp_move_result.requested_dy_cm,
             s_wp_move_result.start_odom_x_cm,
             s_wp_move_result.start_odom_y_cm,
             s_wp_move_result.target_odom_x_cm,
             s_wp_move_result.target_odom_y_cm,
             s_wp_move_result.final_odom_x_cm,
             s_wp_move_result.final_odom_y_cm,
             s_wp_move_result.actual_dx_cm,
             s_wp_move_result.actual_dy_cm,
             s_wp_move_result.remaining_odom_error_cm,
             after_frames,
             s_wp_judge_result.visual_x_cm,
             s_wp_judge_result.visual_y_cm,
             s_wp_judge_result.error_x_cm,
             s_wp_judge_result.error_y_cm,
             reduction_cm, NAV_FINE_VISUAL_REDUCTION_MIN_CM,
             (unsigned int)s_wp_visual_odom_divergence_count);
    // WirelessUart_WriteString(diagnostic);  // 比赛模式：关闭微调前后证据详情。
    s_wp_move_needs_visual_check = 0U;

    return (s_wp_visual_odom_divergence_count >= 2U) ? 1U : 0U;
}


static uint8_t Nav_IsVisionBlacklistPoint(int row, int col)
{
    return ((row == 1 && col == 5) ||
            (row == 1 && col == 6)) ? 1U : 0U;
}


/* Always inspect the real current path target; never infer it from odometry. */
static uint8_t Nav_IsCurrentTargetVisionBlacklisted(void)
{
    Point_t target;

    if (s_target_idx < 0 ||
        s_target_idx >= s_global_path.length) {
        return 0U;
    }

    target = s_global_path.points[s_target_idx];
    return Nav_IsVisionBlacklistPoint(target.row, target.col);
}


static void Nav_ReleaseWaypointVisionTransactions(void)
{
    FineAdjust_Reset();

    if (FineMove_GetOwner() == FINE_MOVE_OWNER_NAV) {
        FineMove_State_t move_state = FineMove_GetState();

        if (move_state == FINE_MOVE_STATE_MOVING) {
            (void)FineMove_Cancel(FINE_MOVE_OWNER_NAV);
            (void)FineMove_Release(FINE_MOVE_OWNER_NAV);
        } else if (move_state == FINE_MOVE_STATE_DONE ||
                   move_state == FINE_MOVE_STATE_FAILED) {
            (void)FineMove_Release(FINE_MOVE_OWNER_NAV);
        }
    }

    if (VisionRequest_GetOwner() == VISION_REQUEST_OWNER_NAV) {
        VisionRequest_Status_t request_status = VisionRequest_GetStatus();

        if (request_status == VISION_REQUEST_COLLECTING) {
            (void)VisionRequest_Cancel(VISION_REQUEST_OWNER_NAV);
        } else if (request_status == VISION_REQUEST_DONE ||
                   request_status == VISION_REQUEST_FAILED) {
            (void)VisionRequest_Release(VISION_REQUEST_OWNER_NAV);
        }
    }
}

static void Nav_ContinueWaypointWithoutVisual(const char *reason)
{
    char line[224];

    Move_Stop();
    g_pos_locked_axis = 0U;
    Nav_AlignModel_OnAlignFailed(s_target_idx);
    Nav_ReleaseWaypointVisionTransactions();
    snprintf(line, sizeof(line),
             "[NAV_DEGRADE] waypoint=(%02u,%02u) final=%u action=%s reason=%s\r\n",
             (unsigned int)s_wp_target_row,
             (unsigned int)s_wp_target_col,
             (unsigned int)s_wp_is_final,
             s_wp_is_final ? "REQUEST_MAP" : "CONTINUE_NEXT_WAYPOINT",
             reason != NULL ? reason : "VISUAL_UNAVAILABLE");
    WirelessUart_WriteString(line);

    if (s_wp_is_final) {
        s_arrive_map_retry_count = 0U;
        s_arrive_map_retry_due_ms = 0U;
        s_nav_state = FSM_ARRIVE_MAP_START;
        return;
    }

    s_target_idx++;
    if (s_target_idx < s_global_path.length) {
        s_nav_state = FSM_SWITCH;
    } else {
        /* A corrupted path index is repaired from a new map, not promoted to
         * an immediate mission failure. */
        s_arrive_map_replan_after = 1U;
        s_arrive_map_retry_count = 0U;
        s_arrive_map_retry_due_ms = 0U;
        s_nav_state = FSM_ARRIVE_MAP_START;
    }
}

static void Nav_RequestFreshMapRecovery(const char *reason)
{
    char line[224];
    int odom_row = (int)floorf(g_odom.x_cm / GRID_SIZE_CM);
    int odom_col = (int)floorf(g_odom.y_cm / GRID_SIZE_CM);

    Move_Stop();
    Chassis_ClearTarget();
    Nav_ReleaseWaypointVisionTransactions();
    s_arrive_map_replan_after = 1U;
    s_arrive_map_retry_count = 0U;
    s_arrive_map_retry_due_ms = 0U;
    if (odom_row >= 0 && odom_row < MAP_ROWS &&
        odom_col >= 0 && odom_col < MAP_COLS) {
        s_wp_target_row = (uint8_t)odom_row;
        s_wp_target_col = (uint8_t)odom_col;
    } else {
        s_wp_target_row = 255U;
        s_wp_target_col = 255U;
    }
    snprintf(line, sizeof(line),
             "[NAV_RECOVER_MAP] action=STOP_REQUEST_REPLAN reason=%s\r\n",
             reason != NULL ? reason : "NAV_STATE_REPAIR");
    WirelessUart_WriteString(line);
    s_nav_state = FSM_ARRIVE_MAP_START;
}

static void Nav_GetRecoveryMapRequestCell(uint8_t *row, uint8_t *col)
{
    int odom_row;
    int odom_col;

    if (s_arrive_map_retry_count < NAV_MAP_FAST_RETRY_MAX) {
        if (s_wp_target_row < MAP_ROWS && s_wp_target_col < MAP_COLS) {
            *row = s_wp_target_row;
            *col = s_wp_target_col;
            return;
        }

        odom_row = (int)floorf(g_odom.x_cm / GRID_SIZE_CM);
        odom_col = (int)floorf(g_odom.y_cm / GRID_SIZE_CM);
        if (odom_row >= 0 && odom_row < MAP_ROWS &&
            odom_col >= 0 && odom_col < MAP_COLS) {
            *row = (uint8_t)odom_row;
            *col = (uint8_t)odom_col;
            return;
        }
    }

    *row = NAV_DEFAULT_MAP_ROW;
    *col = NAV_DEFAULT_MAP_COL;
}

static uint8_t Nav_UseLastMapAfterRetry(void)
{
    char cached[MAP_ROWS][MAP_COLS];
    Map_SnapshotInfo_t info;
    Map_FrameSummary_t summary;
    char line[256];

    if (!Map_GetCachedSnapshot(cached, &info) ||
        !Map_SummarizeGrid(cached, &summary)) {
        return 0U;
    }

    __disable_irq();
    memcpy(g_map_state.grid, cached, sizeof(g_map_state.grid));
    g_map_state.is_valid = 1U;
    g_map_state.need_print = 1U;
    __enable_irq();

    snprintf(line, sizeof(line),
             "[NAV_MAP_FALLBACK] frame=%lu age=%lums car=%u box=%u "
             "target=%u bomb=%u action=USE_LAST_STRUCTURAL_FRAME\r\n",
             (unsigned long)info.frame_count,
             (unsigned long)info.age_ms,
             (unsigned int)summary.car_count,
             (unsigned int)summary.box_count,
             (unsigned int)summary.target_count,
             (unsigned int)summary.bomb_count);
    WirelessUart_WriteString(line);

    s_arrive_map_retry_count = 0U;
    s_arrive_map_retry_due_ms = 0U;
    if (s_is_explicit_mission && !s_is_bomb_mission &&
        !s_arrive_map_replan_after) {
        Nav_ReportExplicitMotionFinished("MOTION_FINISHED_AFTER_LAST_MAP_FRAME");
    } else {
        s_arrive_map_replan_after = 0U;
        s_sync_use_cached_once = 1U;
        s_nav_state = FSM_SYNC;
    }
    return 1U;
}

static void Nav_ScheduleArriveMapRetry(const char *reason)
{
    char line[256];

    if (VisionRequest_GetOwner() == VISION_REQUEST_OWNER_NAV) {
        VisionRequest_Status_t status = VisionRequest_GetStatus();
        if (status == VISION_REQUEST_COLLECTING) {
            (void)VisionRequest_Cancel(VISION_REQUEST_OWNER_NAV);
        } else if (status == VISION_REQUEST_DONE ||
                   status == VISION_REQUEST_FAILED) {
            (void)VisionRequest_Release(VISION_REQUEST_OWNER_NAV);
        }
    }

    if (s_arrive_map_retry_count < 255U) s_arrive_map_retry_count++;
    if (s_arrive_map_retry_count >= NAV_MAP_TOTAL_RETRY_MAX) {
        if (Nav_UseLastMapAfterRetry()) return;
        Nav_WaypointProcessFail(
            "地图快速/低频重试耗尽且没有本轮结构合法地图");
        return;
    }

    s_arrive_map_retry_due_ms = g_sys_ms +
        ((s_arrive_map_retry_count < NAV_MAP_FAST_RETRY_MAX) ?
             NAV_RECOVERY_RETRY_MS : 1200U);
    snprintf(line, sizeof(line),
             "[NAV_MAP_RETRY] retry=%u/%u request=%s wait=%lums reason=%s\r\n",
             (unsigned int)s_arrive_map_retry_count,
             (unsigned int)NAV_MAP_TOTAL_RETRY_MAX,
             s_arrive_map_retry_count < NAV_MAP_FAST_RETRY_MAX ?
                 "CURRENT_CELL" : "DEFAULT_0205",
             (unsigned long)(s_arrive_map_retry_due_ms - g_sys_ms),
             reason != NULL ? reason : "-");
    WirelessUart_WriteString(line);
    s_nav_state = FSM_ARRIVE_MAP_START;
}


static void Nav_HandleVisionBlacklistWaypoint(void)
{
    Point_t target;
    char line[192];

    if (!Nav_IsCurrentTargetVisionBlacklisted()) return;

    target = s_global_path.points[s_target_idx];
    Move_Stop();
    g_pos_locked_axis = 0;

    s_wp_target_row = (uint8_t)target.row;
    s_wp_target_col = (uint8_t)target.col;
    s_wp_is_final =
        (s_target_idx == s_global_path.length - 1) ? 1U : 0U;
    s_wp_vision_blacklisted = 1U;

    if (s_wp_is_final) {
        Nav_MarkExplicitFinalArrived();
        s_arrive_wait_ms = g_sys_ms;
    }

    /* Blacklisted points are odometry-only and cannot clear align state. */
    Nav_AlignModel_OnAlignFailed(s_target_idx);
    Nav_ReleaseWaypointVisionTransactions();

    snprintf(line, sizeof(line),
             "[NAV_VISION_BLACKLIST]\r\n"
             "cell=(%02d,%02d)\r\n"
             "idx=%d/%d\r\n"
             "final=%u\r\n"
             "action=%s\r\n",
             target.row, target.col,
             s_target_idx, s_global_path.length,
             (unsigned int)s_wp_is_final,
             s_wp_is_final ? "SKIP_VISION_ENTER_ARRIVE" :
                             "SKIP_POSITION_MAP_USE_ODOM");
    WirelessUart_WriteString(line);

    if (s_wp_is_final) {
        s_nav_state = FSM_ARRIVE;
    } else {
        s_target_idx++;
        s_wp_vision_blacklisted = 0U;
        s_nav_state = FSM_SWITCH;
    }
}


/*
 * 位置环认为到达一个航点后调用。
 *
 * 注意：
 * 这里只启动流程，不直接增加 s_target_idx。
 * 必须等视觉确认、微调和里程计校准完成后，
 * 才允许切换下一个航点。
 */
static void Nav_BeginWaypointProcess(void)
{
    Point_t waypoint;
    char msg[128];

    if (s_target_idx < 0 ||
        s_target_idx >= s_global_path.length) {
        Nav_RequestFreshMapRecovery("当前航点索引越界");
        return;
    }

    waypoint = s_global_path.points[s_target_idx];

    if (waypoint.row < 0 ||
        waypoint.row >= MAP_ROWS ||
        waypoint.col < 0 ||
        waypoint.col >= MAP_COLS) {

        Nav_RequestFreshMapRecovery("当前航点坐标越界");
        return;
    }

    /*
     * 进入视觉判断前必须停车。
     * FineAdjust_JudgeStart 内部会按 FA_JUDGE_SETTLE_MS 再做稳定等待
     * （当前为100ms）。
     */
    Move_Stop();

    /*
     * FineMove 是二维矢量修正。
     * 取消上一段中间航点使用的锁轴状态。
     */
    g_pos_locked_axis = 0;

    s_wp_target_row = (uint8_t)waypoint.row;
    s_wp_target_col = (uint8_t)waypoint.col;

    s_wp_is_final =
        (s_target_idx == s_global_path.length - 1) ?
        1U : 0U;

    s_wp_vision_blacklisted = 0U;

    if (s_wp_is_final) Nav_MarkExplicitFinalArrived();

    s_wp_fine_rounds = 0U;
    s_wp_component_retry_count = 0U;
    s_wp_retry_due_ms = 0U;
    s_arrive_map_retry_count = 0U;
    s_arrive_map_retry_due_ms = 0U;
    s_arrive_map_replan_after = 0U;
    s_wp_visual_odom_divergence_count = 0U;
    s_wp_move_needs_visual_check = 0U;
    s_wp_visual_before_error_cm = 0.0f;
    memset(&s_wp_visual_before_result, 0, sizeof(s_wp_visual_before_result));

    memset(&s_wp_judge_result,
           0,
           sizeof(s_wp_judge_result));

    memset(&s_wp_move_result,
           0,
           sizeof(s_wp_move_result));

    memset(&s_arrive_map_result,
           0,
           sizeof(s_arrive_map_result));
    s_wp_retry_due_ms = 0U;
    s_arrive_map_retry_due_ms = 0U;
    s_arrive_map_retry_count = 0U;
    s_arrive_map_replan_after = 0U;
    s_path_map_recovery_count = 0U;

    /*
     * 清理旧判断结果。
     * FineAdjust_Reset 同时会释放该模块占用的旧视觉事务。
     */
    FineAdjust_Reset();

    if (Nav_IsCurrentTargetVisionBlacklisted()) {
        Nav_HandleVisionBlacklistWaypoint();
        return;
    }

    /*
     * ARRIVE 的驻留时间从物理到达时开始计算。
     */
    if (s_wp_is_final) {
        s_arrive_wait_ms = g_sys_ms;
    }

    snprintf(msg, sizeof(msg),
             "坐标获取 | %s%d/%d 格(%02u,%02u)",
             s_wp_is_final ? "终点" : "航点",
             s_target_idx + 1, s_global_path.length,
             (unsigned int)s_wp_target_row,
             (unsigned int)s_wp_target_col);

    Debug_FSM_State(
        "TRACK -> WP_JUDGE",
        msg);

    s_nav_state = FSM_WP_JUDGE_START;
}


static void sort_bombs_for_current_box(void) {
    if (s_bomb_count <= 1 || s_p_box.row < 0) return;
    for (int i = 0; i < s_bomb_count - 1; i++) {
        for (int j = 0; j < s_bomb_count - i - 1; j++) {
            int d1 = abs(s_all_bombs[j].row - s_p_box.row) +
                     abs(s_all_bombs[j].col - s_p_box.col);
            int d2 = abs(s_all_bombs[j + 1].row - s_p_box.row) +
                     abs(s_all_bombs[j + 1].col - s_p_box.col);
            if (d1 > d2) {
                Point_t temp = s_all_bombs[j];
                s_all_bombs[j] = s_all_bombs[j + 1];
                s_all_bombs[j + 1] = temp;
            }
        }
    }
}

static void build_auto_pair_candidates(Point_t car_pos) {
    s_pair_candidate_count = 0;
    s_pair_candidate_idx = -1;

    for (int b = 0; b < s_scene_box_count; b++) {
        for (int t = 0; t < s_scene_target_count; t++) {
            AutoPairCandidate_t cand;
            int car_to_box = abs(car_pos.row - s_scene_boxes[b].row) +
                             abs(car_pos.col - s_scene_boxes[b].col);
            cand.box_to_target = abs(s_scene_boxes[b].row - s_scene_targets[t].row) +
                                 abs(s_scene_boxes[b].col - s_scene_targets[t].col);
            cand.cost = car_to_box + cand.box_to_target;
            cand.box = s_scene_boxes[b];
            cand.target = s_scene_targets[t];

            int pos = s_pair_candidate_count;
            while (pos > 0) {
                AutoPairCandidate_t *prev = &s_pair_candidates[pos - 1];
                if (prev->cost < cand.cost) break;
                if (prev->cost == cand.cost && prev->box_to_target <= cand.box_to_target) break;
                s_pair_candidates[pos] = *prev;
                pos--;
            }
            s_pair_candidates[pos] = cand;
            s_pair_candidate_count++;
        }
    }
}

static bool prepare_auto_pair_candidate(int candidate_idx) {
    if (candidate_idx < 0 || candidate_idx >= s_pair_candidate_count) return false;

    memcpy(s_algo_maze, s_base_algo_maze, sizeof(s_algo_maze));
    s_pair_candidate_idx = candidate_idx;
    s_p_box = s_pair_candidates[candidate_idx].box;
    s_p_tgt = s_pair_candidates[candidate_idx].target;

    // 基础地图中所有箱子都已被标为障碍；仅放开当前要推动的箱子。
    s_algo_maze[s_p_box.row][s_p_box.col] = 0;
    s_committed_box = s_p_box;
    s_committed_tgt = s_p_tgt;

    sort_bombs_for_current_box();
    s_try_bomb_idx = 0;
    return true;
}

// ========== [新增] 外部接管专用变量 ==========
// 科目三前置炸弹模式：连续执行经过安全验证且确有收益/解锁作用的炸弹。
// 每颗炸弹都必须由新的三帧地图确认，再按真实地图重新规划下一颗。
#define NAV_STAGE3_PREBOMB_MAX_SUCCESS 4U
static uint8_t s_is_stage3_pre_bomb_mission = 0;
static uint8_t s_stage3_prebomb_success_count = 0U;
static int s_mission_status = 0;          // 0=运行中, 1=成功, -1=失败

/* Stage2/3 may know about physical boxes that are hidden by the destination
 * display layer.  Keep those cells blocked in the navigation occupancy map;
 * the active pair's source cell is reopened after applying this overlay. */
#define NAV_EXPLICIT_SCENE_BLOCK_MAX 24U
static Point_t s_explicit_scene_blocks[NAV_EXPLICIT_SCENE_BLOCK_MAX];
static uint8_t s_explicit_scene_block_count = 0U;
static uint8_t s_last_explicit_no_path = 0U;
static uint32_t s_last_logged_raw_map_frame = 0U;

#define NAV_OBSERVE_RELOCATE_MAX_ATTEMPTS 6U
#define NAV_OBSERVE_RELOCATE_TRIED_MAX    8U
#define NAV_OBSERVE_MAP_RETRY_MS        300U
#define NAV_OBSERVE_MAP_RETRY_MAX          8U

typedef enum {
    NAV_OBSERVE_TRIGGER_COUNT_MISMATCH = 0,
    NAV_OBSERVE_TRIGGER_COUNT_CHANGED,
    NAV_OBSERVE_TRIGGER_PLAN_INVALID_INPUT,
    NAV_OBSERVE_TRIGGER_PLAN_NO_PATH,
    NAV_OBSERVE_TRIGGER_PLAN_NODE_LIMIT
} Nav_ObserveTrigger_t;

typedef struct {
    uint8_t active;
    uint8_t path_active;
    uint8_t arrival_logged;
    uint8_t relocation_count;
    uint8_t replan_failure_count;
    uint8_t tried_count;
    uint8_t map_retry_pending;
    uint8_t map_retry_count;
    uint8_t deadlock_refresh_done;
    uint32_t map_retry_due_ms;
    Point_t origin;
    Point_t last_departure;
    Point_t last_target;
    Point_t tried[NAV_OBSERVE_RELOCATE_TRIED_MAX];
} Nav_ObserveRelocateContext_t;

static Nav_ObserveRelocateContext_t s_observe_relocate;
static uint8_t s_stage1_count_valid = 0U;
static int s_stage1_last_box_count = 0;
static int s_stage1_last_target_count = 0;
static uint8_t s_stage1_post_arrive_map = 0U;

static uint8_t s_nav_auto_return_on_stage_complete = 1u;
static uint8_t s_nav_bomb_priority_enable = STAGE3_BOMB_FIRST_ENABLE;
static uint32_t s_nav_progress_counter = 0U;
static uint8_t s_nav_progress_snapshot_valid = 0U;
static Nav_FSM_State_t s_nav_progress_last_state = FSM_IDLE;
static int s_nav_progress_last_target_idx = -1;
static int s_nav_progress_last_mission_status = 0;
static uint32_t s_nav_progress_last_map_frame = 0U;
static uint8_t s_nav_progress_last_force_sync = 0U;


static uint8_t s_auto_return_on_stage_complete = 1u;
static uint8_t s_stop_after_first_segment = 0u;
static uint8_t s_first_segment_done = 0u;

/* Stage2 explicit-mission handoff state. */
static uint8_t s_explicit_final_arrived = 0U;

/* Same-task/same-path loop guard. */
static Point_t s_explicit_last_plan_box = {-1, -1};
static Point_t s_explicit_last_plan_target = {-1, -1};
static Point_t s_explicit_last_path_first = {-1, -1};
static Point_t s_explicit_last_path_last = {-1, -1};
static int s_explicit_last_path_length = 0;
static uint32_t s_explicit_last_plan_map_frame = 0U;
static uint32_t s_explicit_final_map_frame = 0U;
static uint8_t s_explicit_same_path_repeat = 0U;
static uint8_t s_explicit_replan_after_final_map = 0U;

/* ==================== 前瞻式对标模型桥接 ==================== */
static uint8_t s_align_model_initialized = 0U;
static uint8_t s_align_runtime_active = 0U;
static uint32_t s_align_segment_start_ms = 0U;
static uint32_t s_align_runtime_last_ms = 0U;
static int s_align_runtime_target_index = -1;
static Nav_AlignRuntimeFeature_t s_align_runtime;

static int Nav_AlignSign(int value)
{
    return (value > 0) - (value < 0);
}

/* Reuse the existing navigation blacklist as the only source of truth. */
static uint8_t Nav_AlignQueryVisionForbidden(
                                  const PathResult_t *path,
                                  int waypoint_index)
{
    Point_t point;
    if (path == NULL || waypoint_index < 0 ||
        waypoint_index >= path->length) return 1U;
    point = path->points[waypoint_index];
    return Nav_IsVisionBlacklistPoint(point.row, point.col);
}

/*
 * A push/contact segment is derived from the planner's committed box/bomb
 * motion, not from hard-coded map coordinates.  The car segment must travel
 * through the current box cell in the same direction as box -> target.
 */
static uint8_t Nav_AlignQueryPushSegment(
                                  const PathResult_t *path,
                                  int target_index)
{
    Point_t start;
    Point_t end;
    int segment_sign;
    int push_sign;
    int box_offset;
    int segment_length;

    if (path == NULL || target_index <= 0 ||
        target_index >= path->length ||
        !explicit_path_point_in_map(s_p_box) ||
        !explicit_path_point_in_map(s_p_tgt) ||
        points_equal(s_p_box, s_p_tgt)) {
        return 0U;
    }

    start = path->points[target_index - 1];
    end = path->points[target_index];
    if (s_p_box.col == s_p_tgt.col && start.col == end.col &&
        s_p_box.col == start.col) {
        segment_sign = Nav_AlignSign((int)end.row - (int)start.row);
        push_sign = Nav_AlignSign((int)s_p_tgt.row - (int)s_p_box.row);
        box_offset = ((int)s_p_box.row - (int)start.row) * segment_sign;
        segment_length = abs((int)end.row - (int)start.row);
    } else if (s_p_box.row == s_p_tgt.row && start.row == end.row &&
               s_p_box.row == start.row) {
        segment_sign = Nav_AlignSign((int)end.col - (int)start.col);
        push_sign = Nav_AlignSign((int)s_p_tgt.col - (int)s_p_box.col);
        box_offset = ((int)s_p_box.col - (int)start.col) * segment_sign;
        segment_length = abs((int)end.col - (int)start.col);
    } else {
        return 0U;
    }

    return (segment_sign != 0 && segment_sign == push_sign &&
            box_offset >= 1 && box_offset <= segment_length) ? 1U : 0U;
}

static uint8_t Nav_AlignQueryTaskSegment(
                                  const PathResult_t *path,
                                  int target_index)
{
    return Nav_AlignQueryPushSegment(path, target_index);
}

static uint8_t Nav_AlignQueryTaskKeypoint(
                                  const PathResult_t *path,
                                  int waypoint_index)
{
    Point_t point;
    if (path == NULL || waypoint_index < 0 ||
        waypoint_index >= path->length) return 1U;

    /* Every blast-route waypoint is protected in version one. */
    if (s_is_bomb_mission) return 1U;

    point = path->points[waypoint_index];
    if ((explicit_path_point_in_map(s_p_box) &&
         points_equal(point, s_p_box)) ||
        (explicit_path_point_in_map(s_p_tgt) &&
         points_equal(point, s_p_tgt))) {
        return 1U;
    }
    return 0U;
}

static void Nav_EnsureAlignModelInit(void)
{
    if (s_align_model_initialized) return;

    Nav_AlignModel_Init();
    Nav_AlignModel_SetPathQueryCallbacks(
        Nav_AlignQueryVisionForbidden,
        Nav_AlignQueryTaskKeypoint,
        Nav_AlignQueryPushSegment,
        Nav_AlignQueryTaskSegment);
    s_align_model_initialized = 1U;
}

/*
 * 前瞻对标模型只负责第一关的航点筛选。
 * 第二、三关不允许模型跳过拐点，因此其他模式也按更保守的
 * “不跳过”策略处理。
 */
static uint8_t Nav_ShouldUseAlignModelForCurrentStage(void)
{
    return (Logic_Get_GameMode() == GAME_MODE_STAGE1) ? 1U : 0U;
}

static void Nav_AlignStartSegmentRuntime(int target_index)
{
    Nav_EnsureAlignModelInit();
    memset(&s_align_runtime, 0, sizeof(s_align_runtime));
    s_align_segment_start_ms = g_sys_ms;
    s_align_runtime_last_ms = g_sys_ms;
    s_align_runtime_target_index = target_index;
    s_align_runtime_active = 1U;
    Nav_AlignModel_OnSegmentStart(target_index);
}

static void Nav_AlignUpdateSegmentRuntime(void)
{
    uint32_t now_ms;
    uint32_t delta_ms;
    float dt_s;
    float wheel_error_sum;

    if (!s_align_runtime_active ||
        s_align_runtime_target_index != s_target_idx) return;

    now_ms = g_sys_ms;
    delta_ms = now_ms - s_align_runtime_last_ms;
    s_align_runtime_last_ms = now_ms;
    dt_s = (float)delta_ms * 0.001f;

    wheel_error_sum =
        fabsf(info_lf.target_speed - info_lf.current_speed) +
        fabsf(info_rf.target_speed - info_rf.current_speed) +
        fabsf(info_lb.target_speed - info_lb.current_speed) +
        fabsf(info_rb.target_speed - info_rb.current_speed);
    s_align_runtime.wheel_error_integral +=
        (wheel_error_sum * 0.25f) * dt_s;
    s_align_runtime.yaw_correction_integral +=
        fabsf(g_control_wz_final_rad_s) * dt_s;
    s_align_runtime.arrival_speed_sum =
        fabsf(info_lf.current_speed) + fabsf(info_rf.current_speed) +
        fabsf(info_lb.current_speed) + fabsf(info_rb.current_speed);
    s_align_runtime.actual_move_time_ms =
        (float)(now_ms - s_align_segment_start_ms);

    /*
     * There is no reliable expected-duration estimator in the current
     * position loop, so expected time and ratio remain zero in version one.
     * Collision/slip/load sensors are also unavailable.  Push/contact is the
     * only contact signal, derived from the committed planner segment.
     */
    s_align_runtime.expected_move_time_ms = 0.0f;
    s_align_runtime.time_abnormal_ratio = 0.0f;
    s_align_runtime.runtime_abnormal = 0U;
    s_align_runtime.push_or_contact_detected =
        Nav_AlignQueryPushSegment(&s_global_path, s_target_idx);
    Nav_AlignModel_UpdateRuntime(&s_align_runtime);
}

static void Nav_PassWaypointWithoutAlign(void)
{
    if (s_target_idx < 0 ||
        s_target_idx >= s_global_path.length - 1) {
        Nav_BeginWaypointProcess();
        return;
    }

    Nav_AlignModel_OnWaypointPassed(s_target_idx);
    s_target_idx++;
    s_waiting_slow_logged = 0U;
    s_nav_state = FSM_SWITCH;
}

static void Nav_MarkExplicitFinalArrived(void)
{
    if (s_is_explicit_mission && !s_is_bomb_mission) {
        s_explicit_final_arrived = 1U;
    }
}

static void Nav_FailExplicitMission(const char *reason)
{
    char line[224];
    const char *reason_text = "固定任务执行失败";

    if (reason != NULL) {
        if (strcmp(reason, "INVALID_PATH_SIGNATURE") == 0) reason_text = "固定任务路径无效";
        else if (strcmp(reason, "SAME_PATH_REPEAT_GUARD") == 0) reason_text = "同一路径重复规划，已停止防止循环";
        else if (strcmp(reason, "VISIBLE_BOXES_DO_NOT_MATCH_COMMITTED_BOX") == 0) reason_text = "可见箱子与固定箱子位置不一致";
        else if (strcmp(reason, "COMMITTED_BOX_OUT_OF_RANGE") == 0) reason_text = "固定箱子坐标超出地图范围";
        else if (strcmp(reason, "FINAL_MAP_UNCERTAIN_AFTER_CONFIRM_RETRY") == 0) reason_text = "终点地图复核后仍无法确认固定任务结果";
        else if (strcmp(reason, "MAP_SNAPSHOT_UNAVAILABLE") == 0) reason_text = "地图快照不可用，一次性同步已终止";
        else if (strcmp(reason, "CAR_POSITION_UNRESOLVED") == 0) reason_text = "地图车辆位置无法唯一确定";
        else reason_text = reason;
    }

    if (reason != NULL && strcmp(reason, "CAR_POSITION_UNRESOLVED") == 0) {
        s_mission_fail_reason = NAV_MISSION_FAIL_NAV;
    } else if (reason != NULL && strcmp(reason, "MAP_SNAPSHOT_UNAVAILABLE") == 0) {
        s_mission_fail_reason = NAV_MISSION_FAIL_MAP_SNAPSHOT;
    } else if (reason != NULL && strcmp(reason, "VISUAL_ODOM_DIVERGENCE") == 0) {
        s_mission_fail_reason = NAV_MISSION_FAIL_VISUAL_ODOM_DIVERGENCE;
    } else if (reason != NULL && strcmp(reason, "FINE_ADJUST_EXHAUSTED") == 0) {
        s_mission_fail_reason = NAV_MISSION_FAIL_FINE_ADJUST_EXHAUSTED;
    } else {
        s_mission_fail_reason = NAV_MISSION_FAIL_NAV;
    }

    Move_Stop();
    Chassis_ClearTarget();
    s_mission_status = -1;
    s_explicit_final_arrived = 0U;
    s_explicit_replan_after_final_map = 0U;
    s_is_explicit_mission = 0U;
    s_is_explicit_path_mode = 0U;
    g_nav_mode_enabled = 0U;
    Nav_AlignModel_OnPathCancelled();
    s_align_runtime_active = 0U;
    s_nav_state = FSM_IDLE;

    snprintf(line, sizeof(line),
             "[导]导航失败：%s | 箱子格(%02d,%02d) 目标格(%02d,%02d)\r\n",
             reason_text,
             s_committed_box.row, s_committed_box.col,
             s_committed_tgt.row, s_committed_tgt.col);
    WirelessUart_WriteString(line);
}

static void Nav_LogCarCandidateCount(const char *scope,
                                     uint8_t count,
                                     uint32_t map_frame)
{
    char line[160];

    snprintf(line, sizeof(line),
             "[NAV_CAR_CANDIDATES] scope=%s map_frame=%lu count=%u\r\n",
             scope != NULL ? scope : "UNKNOWN",
             (unsigned long)map_frame,
             (unsigned int)count);
    // WirelessUart_WriteString(line);  // 比赛模式：关闭车辆候选诊断。
}

static uint8_t Nav_CarCandidatePairIsAdjacent(const Point_t candidates[2])
{
    int dr;
    int dc;

    if (candidates == NULL ||
        !explicit_path_point_in_map(candidates[0]) ||
        !explicit_path_point_in_map(candidates[1])) {
        return 0U;
    }

    dr = abs(candidates[0].row - candidates[1].row);
    dc = abs(candidates[0].col - candidates[1].col);
    return ((dr != 0 || dc != 0) &&
            dr <= NAV_CAR_CANDIDATE_MAX_AXIS_GAP &&
            dc <= NAV_CAR_CANDIDATE_MAX_AXIS_GAP) ? 1U : 0U;
}

static uint8_t Nav_CarCandidatePairMatches(const Point_t lhs[2],
                                           const Point_t rhs[2])
{
    return ((points_equal(lhs[0], rhs[0]) &&
             points_equal(lhs[1], rhs[1])) ||
            (points_equal(lhs[0], rhs[1]) &&
             points_equal(lhs[1], rhs[0]))) ? 1U : 0U;
}

static void Nav_RecordCarResolution(uint32_t map_frame,
                                    const Point_t candidates[2],
                                    uint8_t candidate_count,
                                    Point_t selected)
{
    memset(&s_car_resolution, 0, sizeof(s_car_resolution));
    s_car_resolution.valid = 1U;
    s_car_resolution.map_frame = map_frame;
    s_car_resolution.candidates[0] = candidates[0];
    s_car_resolution.candidates[1] =
        (candidate_count == 2U) ? candidates[1] : (Point_t){-1, -1};
    s_car_resolution.selected = selected;
}

static uint8_t Nav_TryGetResolvedCar(uint32_t map_frame,
                                    const Point_t candidates[2],
                                    uint8_t candidate_count,
                                    Point_t *out_car)
{
    if (out_car == NULL || candidates == NULL ||
        s_car_resolution.valid == 0U ||
        s_car_resolution.map_frame != map_frame) {
        return 0U;
    }

    if (candidate_count == 1U) {
        if (!points_equal(candidates[0], s_car_resolution.selected)) {
            return 0U;
        }
    } else if (candidate_count == 2U) {
        if (!Nav_CarCandidatePairMatches(candidates,
                                         s_car_resolution.candidates) ||
            (!points_equal(candidates[0], s_car_resolution.selected) &&
             !points_equal(candidates[1], s_car_resolution.selected))) {
            return 0U;
        }
    } else {
        return 0U;
    }

    *out_car = s_car_resolution.selected;
    return 1U;
}

static void Nav_RejectPendingExplicitPath(const char *state,
                                          const char *reason,
                                          Nav_MissionFailReason_t fail_reason)
{
    Move_Stop();
    Chassis_ClearTarget();
    s_pending_explicit_path = 0U;
    s_is_explicit_path_mode = 0U;
    s_mission_status = -1;
    s_mission_fail_reason = fail_reason;
    g_nav_mode_enabled = 0U;
    s_nav_state = FSM_IDLE;
    Debug_FSM_State(state != NULL ? state : "EXPLICIT PATH FAIL",
                    reason != NULL ? reason : "车辆位置无法确定");
}

static void Nav_StartResolvedExplicitPath(void)
{
    if (s_pending_explicit_path == 0U ||
        s_p_car_confirmed == 0U ||
        !explicit_path_point_in_map(s_p_car)) {
        Nav_RejectPendingExplicitPath(
            "EXPLICIT PATH CAR FAIL",
            "观测路径没有唯一确认的车辆起点",
            NAV_MISSION_FAIL_NAV);
        return;
    }

    if (!explicit_path_build_safe_route(&s_pending_explicit_requested,
                                        s_pending_explicit_map,
                                        s_p_car,
                                        &s_global_path)) {
        Nav_RejectPendingExplicitPath(
            "EXPLICIT PATH BLOCKED",
            "观测终点或安全绕行路线被实体封锁，交回AUTO改选观察位",
            NAV_MISSION_FAIL_NAV);
        return;
    }

    if (!explicit_path_is_safe(&s_global_path, s_pending_explicit_map)) {
        Nav_RejectPendingExplicitPath(
            "EXPLICIT PATH VERIFY FAIL",
            "安全重规划复核失败，拒绝下发观测路径",
            NAV_MISSION_FAIL_NAV);
        return;
    }

    s_pending_explicit_path = 0U;
    Debug_FSM_State("EXPLICIT PATH SAFE",
                    "已用唯一车辆格重建观测路径，墙/箱子/炸弹均作为障碍");

    s_is_explicit_path_mode = 1U;
    s_is_explicit_mission = 0U;
    s_mission_status = 0;
    s_mission_fail_reason = NAV_MISSION_FAIL_NONE;
    g_nav_mode_enabled = 1U;

    Nav_EnsureAlignModelInit();
    Nav_AlignModel_ResetForNewPath(&s_global_path);
    s_align_runtime_active = 0U;

    if (s_global_path.length == 1) {
        s_target_idx = 0;
        Debug_FSM_State("EXPLICIT PATH AT ARRIVE",
                        "车辆已在观察位置，仍执行完整视觉对标");
        Nav_BeginWaypointProcess();
    } else {
        s_target_idx = 1;
        s_nav_state = FSM_SWITCH;
    }
}

static void Nav_CarDisambiguationFail(const char *reason)
{
    Nav_CarDisambigContext_t context = s_car_disambig_context;
    char line[224];

    snprintf(line, sizeof(line),
             "[NAV_CAR_DISAMBIG_FAIL] map_frame=%lu attempts=%u/%u "
             "reason=%s\r\n",
             (unsigned long)s_car_candidate_map_frame,
             (unsigned int)s_car_disambig_attempt,
             (unsigned int)NAV_CAR_DISAMBIG_MAX_ATTEMPTS,
             reason != NULL ? reason : "UNKNOWN");
    WirelessUart_WriteString(line);

    if (s_car_disambig_odom_fallback &&
        !s_car_disambig_average_on_fail &&
        explicit_path_point_in_map(s_car_candidates[0])) {
        Point_t selected = s_car_candidates[0];

        Nav_RecordCarResolution(s_car_candidate_map_frame,
                                s_car_candidates, 1U, selected);
        s_p_car = selected;
        s_p_car_confirmed = 1U;
        s_car_disambig_context = NAV_CAR_DISAMBIG_CONTEXT_NONE;
        s_car_disambig_attempt = 0U;
        s_car_disambig_odom_fallback = 0U;
        s_car_disambig_average_on_fail = 0U;
        snprintf(line, sizeof(line),
                 "[NAV_CAR_SELECTED] source=ODOM_AFTER_POSITION_RETRY "
                 "map_frame=%lu cell=(%02d,%02d) reason=%s\r\n",
                 (unsigned long)s_car_candidate_map_frame,
                 selected.row, selected.col,
                 reason != NULL ? reason : "-");
        // WirelessUart_WriteString(line);  // 比赛模式：关闭车辆选点详情。

        if (context == NAV_CAR_DISAMBIG_CONTEXT_SYNC) {
            s_sync_use_cached_once = 1U;
            s_nav_state = FSM_SYNC;
        } else if (context == NAV_CAR_DISAMBIG_CONTEXT_EXPLICIT_PATH) {
            Nav_StartResolvedExplicitPath();
        }
        return;
    }

    if (explicit_path_point_in_map(s_car_candidates[0]) &&
        explicit_path_point_in_map(s_car_candidates[1])) {
        float old_x;
        float old_y;
        float center0_x = GRID_ROW_TO_X_CM(s_car_candidates[0].row);
        float center0_y = GRID_COL_TO_Y_CM(s_car_candidates[0].col);
        float center1_x = GRID_ROW_TO_X_CM(s_car_candidates[1].row);
        float center1_y = GRID_COL_TO_Y_CM(s_car_candidates[1].col);
        float d0;
        float d1;
        Point_t selected;

        __disable_irq();
        old_x = g_odom.x_cm;
        old_y = g_odom.y_cm;
        __enable_irq();
        d0 = (center0_x - old_x) * (center0_x - old_x) +
             (center0_y - old_y) * (center0_y - old_y);
        d1 = (center1_x - old_x) * (center1_x - old_x) +
             (center1_y - old_y) * (center1_y - old_y);
        selected = (d0 <= d1) ? s_car_candidates[0] : s_car_candidates[1];

        Odometry_Set_CM((center0_x + center1_x) * 0.5f,
                        (center0_y + center1_y) * 0.5f);
        Nav_RecordCarResolution(s_car_candidate_map_frame,
                                s_car_candidates, 2U, selected);
        s_p_car = selected;
        s_p_car_confirmed = 1U;
        s_car_disambig_context = NAV_CAR_DISAMBIG_CONTEXT_NONE;
        s_car_disambig_attempt = 0U;
        s_car_disambig_odom_fallback = 0U;
        s_car_disambig_average_on_fail = 0U;
        snprintf(line, sizeof(line),
                 "[NAV_CAR_SELECTED] source=TWO_C_AVERAGE_FALLBACK "
                 "map_frame=%lu selected=(%02d,%02d) odom=(%.2f,%.2f)\r\n",
                 (unsigned long)s_car_candidate_map_frame,
                 selected.row, selected.col,
                 (center0_x + center1_x) * 0.5f,
                 (center0_y + center1_y) * 0.5f);
        // WirelessUart_WriteString(line);  // 比赛模式：关闭车辆选点详情。

        if (context == NAV_CAR_DISAMBIG_CONTEXT_SYNC) {
            s_sync_use_cached_once = 1U;
            s_nav_state = FSM_SYNC;
        } else if (context == NAV_CAR_DISAMBIG_CONTEXT_EXPLICIT_PATH) {
            Nav_StartResolvedExplicitPath();
        }
        return;
    }

    Move_Stop();
    Chassis_ClearTarget();
    s_p_car = (Point_t){-1, -1};
    s_p_car_confirmed = 0U;
    s_car_resolution.valid = 0U;
    s_car_disambig_context = NAV_CAR_DISAMBIG_CONTEXT_NONE;
    s_car_disambig_attempt = 0U;
    s_car_disambig_odom_fallback = 0U;
    s_car_disambig_average_on_fail = 0U;
    s_sync_use_cached_once = 0U;

    if (context == NAV_CAR_DISAMBIG_CONTEXT_EXPLICIT_PATH) {
        Nav_RejectPendingExplicitPath(
            "EXPLICIT PATH CAR UNRESOLVED",
            reason != NULL ? reason : "地图车辆位置无法确定",
            NAV_MISSION_FAIL_NAV);
    } else if (s_is_explicit_mission) {
        Nav_FailExplicitMission("CAR_POSITION_UNRESOLVED");
    } else if (s_is_stage3_pre_bomb_mission) {
        s_is_stage3_pre_bomb_mission = 0U;
        s_mission_status = -1;
        s_mission_fail_reason = NAV_MISSION_FAIL_NAV;
        g_nav_mode_enabled = 0U;
        s_nav_state = FSM_IDLE;
        Debug_FSM_State("CAR DISAMBIG -> IDLE",
                        "前置爆破地图车辆位置无法确定，禁止规划");
    } else {
        /* 已无可继续的地图/坐标重试，明确失败，避免在 IDLE 无限等待。 */
        s_mission_status = -1;
        s_mission_fail_reason = NAV_MISSION_FAIL_NAV;
        g_nav_mode_enabled = 0U;
        s_nav_state = FSM_IDLE;
        Debug_FSM_State("CAR DISAMBIG -> FAIL",
                        "地图车辆位置无法确定，禁止进入规划");
    }
}

static void Nav_BeginCarDisambiguation(
    Nav_CarDisambigContext_t context,
    const Point_t candidates[2],
    uint32_t map_frame)
{
    char line[192];

    s_car_disambig_context = context;
    s_car_candidates[0] = candidates[0];
    s_car_candidates[1] = candidates[1];
    s_car_candidate_map_frame = map_frame;
    s_car_disambig_attempt = 0U;
    s_car_disambig_odom_fallback = 0U;
    s_car_disambig_average_on_fail = 0U;
    s_car_resolution.valid = 0U;
    s_p_car = (Point_t){-1, -1};
    s_p_car_confirmed = 0U;

    snprintf(line, sizeof(line),
             "[NAV_CAR_DISAMBIG] map_frame=%lu candidates=(%02d,%02d)/(%02d,%02d)\r\n",
             (unsigned long)map_frame,
             candidates[0].row, candidates[0].col,
             candidates[1].row, candidates[1].col);
    WirelessUart_WriteString(line);

    if (!Nav_CarCandidatePairIsAdjacent(candidates)) {
        float odom_x;
        float odom_y;
        float d0;
        float d1;
        __disable_irq();
        odom_x = g_odom.x_cm;
        odom_y = g_odom.y_cm;
        __enable_irq();
        d0 = (GRID_ROW_TO_X_CM(candidates[0].row) - odom_x) *
             (GRID_ROW_TO_X_CM(candidates[0].row) - odom_x) +
             (GRID_COL_TO_Y_CM(candidates[0].col) - odom_y) *
             (GRID_COL_TO_Y_CM(candidates[0].col) - odom_y);
        d1 = (GRID_ROW_TO_X_CM(candidates[1].row) - odom_x) *
             (GRID_ROW_TO_X_CM(candidates[1].row) - odom_x) +
             (GRID_COL_TO_Y_CM(candidates[1].col) - odom_y) *
             (GRID_COL_TO_Y_CM(candidates[1].col) - odom_y);
        s_car_candidates[0] = (d0 <= d1) ? candidates[0] : candidates[1];
        s_car_candidates[1] = (d0 <= d1) ? candidates[1] : candidates[0];
        s_car_disambig_odom_fallback = 1U;
        s_car_disambig_average_on_fail = 1U;
        WirelessUart_WriteString(
            "[NAV_CAR_COORD_RECOVERY] two C are not adjacent; "
            "verify the odometry-nearest candidate before odom fallback\r\n");
        s_nav_state = FSM_CAR_DISAMBIG_START;
        return;
    }

    Move_Stop();
    Chassis_ClearTarget();
    s_nav_state = FSM_CAR_DISAMBIG_START;
}

static uint8_t Nav_BeginCarOdomFallbackPosition(
    Nav_CarDisambigContext_t context,
    const char map[MAP_ROWS][MAP_COLS],
    uint32_t map_frame,
    uint8_t observed_car_count)
{
    Point_t odom_cell;
    char line[224];

    if (!Nav_SelectCarFromOdom(map, &odom_cell)) return 0U;

    s_car_disambig_context = context;
    s_car_candidates[0] = odom_cell;
    s_car_candidates[1] = (Point_t){-1, -1};
    s_car_candidate_map_frame = map_frame;
    s_car_disambig_attempt = 0U;
    s_car_disambig_odom_fallback = 1U;
    s_car_disambig_average_on_fail = 0U;
    s_car_resolution.valid = 0U;
    s_p_car = (Point_t){-1, -1};
    s_p_car_confirmed = 0U;
    s_wp_retry_due_ms = 0U;
    Move_Stop();
    Chassis_ClearTarget();
    snprintf(line, sizeof(line),
             "[NAV_CAR_COORD_RECOVERY] map_frame=%lu C_count=%u "
             "request_cell=(%02d,%02d) attempts=%u then=TRUST_ODOM\r\n",
             (unsigned long)map_frame,
             (unsigned int)observed_car_count,
             odom_cell.row, odom_cell.col,
             (unsigned int)NAV_CAR_DISAMBIG_MAX_ATTEMPTS);
    WirelessUart_WriteString(line);
    s_nav_state = FSM_CAR_DISAMBIG_START;
    return 1U;
}

static void Nav_CarDisambiguationRetryOrFail(const char *reason)
{
    char line[192];

    if (s_car_disambig_attempt >= NAV_CAR_DISAMBIG_MAX_ATTEMPTS) {
        Nav_CarDisambiguationFail(reason);
        return;
    }

    snprintf(line, sizeof(line),
             "[NAV_CAR_DISAMBIG_RETRY] completed=%u/%u next=%u reason=%s\r\n",
             (unsigned int)s_car_disambig_attempt,
             (unsigned int)NAV_CAR_DISAMBIG_MAX_ATTEMPTS,
             (unsigned int)(s_car_disambig_attempt + 1U),
             reason != NULL ? reason : "UNKNOWN");
    WirelessUart_WriteString(line);
    s_nav_state = FSM_CAR_DISAMBIG_START;
}

static void Nav_ReportExplicitMotionFinished(const char *reason)
{
    char line[224];

    Move_Stop();
    Chassis_ClearTarget();
    s_mission_status = 1;
    s_explicit_final_arrived = 0U;
    s_explicit_replan_after_final_map = 0U;
    s_is_explicit_mission = 0U;
    s_is_explicit_path_mode = 0U;
    g_nav_mode_enabled = 0U;
    Nav_AlignModel_OnPathCancelled();
    s_align_runtime_active = 0U;
    s_nav_state = FSM_IDLE;

    snprintf(line, sizeof(line),
             "[导]固定推箱路径执行结束 | 箱子格(%02d,%02d) 目标格(%02d,%02d) "
             "结果待Stage2三帧复核 reason=%s\r\n",
             s_committed_box.row, s_committed_box.col,
             s_committed_tgt.row, s_committed_tgt.col,
             reason != NULL ? reason : "MOTION_FINISHED");
    WirelessUart_WriteString(line);
}

static uint8_t Nav_ExplicitLoopGuardAllowsPath(void)
{
    Point_t first;
    Point_t last;
    uint32_t map_frame;
    uint8_t same_signature;
    char line[256];

    if (!s_is_explicit_mission || s_is_bomb_mission) return 1U;
    if (!s_global_path.success || s_global_path.length <= 0 ||
        s_global_path.length > MAX_PATH_LEN) {
        Nav_FailExplicitMission("INVALID_PATH_SIGNATURE");
        return 0U;
    }

    first = s_global_path.points[0];
    last = s_global_path.points[s_global_path.length - 1];
    map_frame = Map_GetValidFrameCount();
    same_signature =
        points_equal(s_explicit_last_plan_box, s_committed_box) &&
        points_equal(s_explicit_last_plan_target, s_committed_tgt) &&
        s_explicit_last_path_length == s_global_path.length &&
        points_equal(s_explicit_last_path_first, first) &&
        points_equal(s_explicit_last_path_last, last);

    if (same_signature && s_explicit_final_arrived &&
        s_explicit_replan_after_final_map &&
        s_explicit_final_map_frame != 0U &&
        map_frame >= s_explicit_final_map_frame &&
        map_frame != s_explicit_last_plan_map_frame) {
        if (s_explicit_same_path_repeat < 255U) {
            s_explicit_same_path_repeat++;
        }

        snprintf(line, sizeof(line),
                 "[NAV_LOOP_GUARD]\r\n"
                 "box=(%02d,%02d)\r\n"
                 "target=(%02d,%02d)\r\n"
                 "path_len=%d first=(%02d,%02d) last=(%02d,%02d)\r\n"
                 "map_frame=%lu same_path_repeat=%u\r\n"
                 "action=%s\r\n",
                 s_committed_box.row, s_committed_box.col,
                 s_committed_tgt.row, s_committed_tgt.col,
                 s_global_path.length,
                 first.row, first.col, last.row, last.col,
                 (unsigned long)map_frame,
                 (unsigned int)s_explicit_same_path_repeat,
                 (s_explicit_same_path_repeat >= 2U) ?
                    "STOP_OLD_TASK_AND_REPORT" : "ALLOW_ONE_CONFIRM_RETRY");
        WirelessUart_WriteString(line);

        if (s_explicit_same_path_repeat >= 2U) {
            Nav_FailExplicitMission("SAME_PATH_REPEAT_GUARD");
            return 0U;
        }
    } else if (!same_signature) {
        if (s_explicit_final_arrived &&
            s_explicit_replan_after_final_map &&
            s_explicit_final_map_frame != 0U &&
            map_frame >= s_explicit_final_map_frame) {
            /* This newly generated route consumes the one confirmation retry. */
            s_explicit_same_path_repeat = 1U;
        } else {
            s_explicit_same_path_repeat = 0U;
        }
    }

    s_explicit_last_plan_box = s_committed_box;
    s_explicit_last_plan_target = s_committed_tgt;
    s_explicit_last_path_first = first;
    s_explicit_last_path_last = last;
    s_explicit_last_path_length = s_global_path.length;
    s_explicit_last_plan_map_frame = map_frame;
    s_explicit_replan_after_final_map = 0U;
    return 1U;
}


/*
 * A blacklisted final point cannot provide the fresh map normally used to
 * continue a push/bomb sequence.  Advance the already-known deterministic
 * model instead, then re-enter the original planner without a vision request.
 */
static void Nav_ContinueGlobalSegmentFromOdometry(void)
{
    Point_t old_box = s_p_box;
    Point_t new_box = s_p_tgt;
    Point_t car = s_global_path.points[s_target_idx];

    for (int i = 0; i < s_scene_box_count; i++) {
        if (points_equal(s_scene_boxes[i], old_box)) {
            s_scene_boxes[i] = new_box;
            break;
        }
    }

    if (explicit_path_point_in_map(old_box)) {
        s_base_algo_maze[old_box.row][old_box.col] = 0U;
        s_local_map_snapshot[old_box.row][old_box.col] = ' ';
    }
    if (explicit_path_point_in_map(new_box)) {
        s_base_algo_maze[new_box.row][new_box.col] = 2U;
        s_local_map_snapshot[new_box.row][new_box.col] = '$';
    }

    s_p_car = car;
    s_p_car_confirmed = 1U;
    s_global_segment_active = 0U;
    s_global_wait_map_logged = 0U;
    Nav_AlignModel_OnPathCancelled();
    s_align_runtime_active = 0U;
    s_nav_state = FSM_PLAN;
    Debug_FSM_State("ARRIVE BLACKLIST -> PLAN",
                    "全局推箱段按里程计结果更新内部模型并继续联合规划");
}


void Nav_Set_Explicit_Mission(int box_r, int box_c, int tgt_r, int tgt_c) {
    Nav_ForceReset(); // 安全清理上一次状态

    if (box_r < 0 || box_r >= MAP_ROWS ||
        box_c < 0 || box_c >= MAP_COLS ||
        tgt_r < 0 || tgt_r >= MAP_ROWS ||
        tgt_c < 0 || tgt_c >= MAP_COLS) {
        Move_Stop();
        Chassis_ClearTarget();
        s_mission_status = -1;
        s_mission_fail_reason = NAV_MISSION_FAIL_NAV;
        g_nav_mode_enabled = 0U;
        WirelessUart_WriteString(
            "[NAV_EXPLICIT_FAIL] invalid box/target coordinate\r\n");
        return;
    }

    s_committed_box.row = box_r;
    s_committed_box.col = box_c;
    s_committed_tgt.row = tgt_r;
    s_committed_tgt.col = tgt_c;
    
    s_is_explicit_mission = 1; // 激活强制接管
    s_explicit_final_arrived = 0U;
    s_force_sync_from_latest = 1; // Stage2 刚完成扫描时不一定会等到新图，直接用最新快照启动
    s_mission_status = 0;      // 状态复位
    s_mission_fail_reason = NAV_MISSION_FAIL_NONE;
    g_nav_mode_enabled = 1;    // 开启底层引擎
}

void Nav_Set_Explicit_SceneBlocks(const int *rows, const int *cols, int count)
{
    s_explicit_scene_block_count = 0U;
    if (rows == NULL || cols == NULL || count <= 0) return;

    for (int i = 0; i < count &&
                    s_explicit_scene_block_count <
                        NAV_EXPLICIT_SCENE_BLOCK_MAX; i++) {
        Point_t point = {(int8_t)rows[i], (int8_t)cols[i]};
        uint8_t duplicate = 0U;
        if (!explicit_path_point_in_map(point)) continue;
        for (uint8_t j = 0U; j < s_explicit_scene_block_count; j++) {
            if (points_equal(point, s_explicit_scene_blocks[j])) {
                duplicate = 1U;
                break;
            }
        }
        if (!duplicate) {
            s_explicit_scene_blocks[s_explicit_scene_block_count++] = point;
        }
    }
}

int Nav_LastPlanWasNoPath(void)
{
    return s_last_explicit_no_path ? 1 : 0;
}

static void Nav_LogExplicitPlanningMaps(void)
{
    char line[192];
    char row[MAP_COLS + 3];

    if (!s_is_explicit_mission) return;
    if (s_last_logged_raw_map_frame != s_current_map_frame) {
        snprintf(line, sizeof(line),
                 "[PLAN_RAW_MAP] frame=%lu age=%lums source=%s "
                 "request_snapshot=exact\r\n",
                 (unsigned long)s_current_map_frame,
                 (unsigned long)s_current_map_age_ms,
                 s_current_map_used_cached ? "CACHED_LATEST" : "FRESH");
        // WirelessUart_WriteString(line);  // 比赛模式：不输出原始规划地图头。
        for (int r = 0; r < MAP_ROWS; r++) {
            for (int c = 0; c < MAP_COLS; c++) {
                row[c] = s_local_map_snapshot[r][c];
            }
            row[MAP_COLS] = '\r';
            row[MAP_COLS + 1] = '\n';
            row[MAP_COLS + 2] = '\0';
            // WirelessUart_WriteString(row);  // 比赛模式：不逐行输出原始规划地图。
        }
        s_last_logged_raw_map_frame = s_current_map_frame;
    }

    snprintf(line, sizeof(line),
             "[PLAN_EFFECTIVE_MAP] frame=%lu box=(%02d,%02d) "
             "target=(%02d,%02d) extra_blocks=%u\r\n",
             (unsigned long)s_current_map_frame,
             s_p_box.row, s_p_box.col, s_p_tgt.row, s_p_tgt.col,
             (unsigned int)s_explicit_scene_block_count);
    // WirelessUart_WriteString(line);  // 比赛模式：不输出生效规划地图头。
    for (int r = 0; r < MAP_ROWS; r++) {
        for (int c = 0; c < MAP_COLS; c++) {
            char cell = (s_algo_maze[r][c] == 0U) ? '-' : '#';
            if (r == s_p_box.row && c == s_p_box.col) cell = 'B';
            if (r == s_p_tgt.row && c == s_p_tgt.col) cell = 'D';
            if (r == s_p_car.row && c == s_p_car.col) cell = 'C';
            row[c] = cell;
        }
        row[MAP_COLS] = '\r';
        row[MAP_COLS + 1] = '\n';
        row[MAP_COLS + 2] = '\0';
        // WirelessUart_WriteString(row);  // 比赛模式：不逐行输出生效规划地图。
    }
}

int Nav_Get_Mission_Status(void) {
    return s_mission_status;
}

uint32_t Nav_Get_ProgressCounter(void)
{
    if (!s_nav_progress_snapshot_valid ||
        s_nav_progress_last_state != s_nav_state ||
        s_nav_progress_last_target_idx != s_target_idx ||
        s_nav_progress_last_mission_status != s_mission_status ||
        s_nav_progress_last_map_frame != s_current_map_frame ||
        s_nav_progress_last_force_sync != s_force_sync_from_latest) {
        s_nav_progress_snapshot_valid = 1U;
        s_nav_progress_last_state = s_nav_state;
        s_nav_progress_last_target_idx = s_target_idx;
        s_nav_progress_last_mission_status = s_mission_status;
        s_nav_progress_last_map_frame = s_current_map_frame;
        s_nav_progress_last_force_sync = s_force_sync_from_latest;
        s_nav_progress_counter++;
        if (s_nav_progress_counter == 0U) s_nav_progress_counter = 1U;
    }
    return s_nav_progress_counter;
}

int Nav_Get_StateCode(void)
{
    return (int)s_nav_state;
}

void Nav_ReplanAfterStuckRecovery(void)
{
    s_mission_status = 0;
    s_mission_fail_reason = NAV_MISSION_FAIL_NONE;
    g_nav_mode_enabled = 1U;
    Nav_RequestFreshMapRecovery("卡墙脱困成功，按当前视觉位置重新规划");
}

Nav_MissionFailReason_t Nav_Get_Mission_FailReason(void) {
    return s_mission_fail_reason;
}

void Nav_Set_AutoReturnOnStageComplete(uint8_t enable) {
    s_nav_auto_return_on_stage_complete = enable ? 1u : 0u;
}

void Nav_Set_BombPriorityEnable(uint8_t enable) {
    s_nav_bomb_priority_enable = enable ? 1u : 0u;
}

uint8_t Nav_Get_BombPriorityEnable(void) {
    return s_nav_bomb_priority_enable;
}

void Nav_Set_StopAfterFirstSegment(uint8_t enable) {
    s_stop_after_first_segment = enable ? 1u : 0u;
    s_first_segment_done = 0u;
}

uint8_t Nav_Get_FirstSegmentDone(void) {
    return s_first_segment_done;
}

static uint8_t Nav_HoldAfterFirstSegmentIfRequested(void) {
    if (!s_stop_after_first_segment || s_first_segment_done) {
        return 0u;
    }

    Move_Stop();
    Chassis_ClearTarget();
    g_nav_mode_enabled = 0u;
    s_first_segment_done = 1u;
    s_mission_status = 0;
    Nav_AlignModel_OnPathCancelled();
    s_align_runtime_active = 0U;
    s_nav_state = FSM_IDLE;
    return 1u;
}

void Nav_Start_Stage1_From_Latest_Map(void) {
    // AUTO 完成空箱子判定后，普通地图往往没有发生变化，感知层未必再次置 is_valid。
    // 这里设置一次性强制同步标志，让 STAGE1 直接读取当前最新快照，而不是永远等新图。
    Nav_ForceReset();
    s_force_sync_from_latest = 1;
    s_mission_status = 0;
    g_nav_mode_enabled = 1;
}

void Nav_Start_Stage3_PreBomb_From_Latest_Map(void) {
    // 每颗真实爆破确认后在 Nav 内部重新同步最新地图并继续规划；
    // 没有安全候选时才向 Logic 返回 status=1。
    Nav_ForceReset();
    reset_stage3_blast_history();
    s_stage3_prebomb_success_count = 0U;
    s_nav_bomb_priority_enable = 1u;
    s_is_stage3_pre_bomb_mission = 1;
    s_force_sync_from_latest = 1;
    s_mission_status = 0;
    g_nav_mode_enabled = 1;
}
// ===========================================

typedef struct {
    Point_t segment_from;
    Point_t segment_to;
    Point_t blocked_cell;
    Nav_BombFailureReason_t reason;
} Nav_BombPathAudit_t;

static const char *Nav_BombFailureText(Nav_BombFailureReason_t reason)
{
    switch (reason) {
        case NAV_BOMB_FAIL_INVALID_PATH: return "INVALID_PATH";
        case NAV_BOMB_FAIL_WALL_ON_CAR_ROUTE: return "WALL_ON_CAR_ROUTE";
        case NAV_BOMB_FAIL_RUNTIME_WALL: return "RUNTIME_WALL_ON_CAR_ROUTE";
        case NAV_BOMB_FAIL_SAME_PATH_REPEAT: return "SAME_PATH_REPEAT";
        case NAV_BOMB_FAIL_BREACH_STILL_WALL: return "BREACH_STILL_WALL";
        case NAV_BOMB_FAIL_MAP_UNCERTAIN: return "MAP_UNCERTAIN";
        case NAV_BOMB_FAIL_MAP_REQUEST: return "MAP_REQUEST_FAILED";
        case NAV_BOMB_FAIL_NONE:
        default: return "NONE";
    }
}

static uint32_t Nav_BombPathHash(const PathResult_t *path)
{
    uint32_t hash = 2166136261UL;
    if (path == NULL) return 0U;

    hash ^= (uint32_t)path->length;
    hash *= 16777619UL;
    for (int i = 0; i < path->length && i < MAX_PATH_LEN; i++) {
        hash ^= (uint8_t)path->points[i].row;
        hash *= 16777619UL;
        hash ^= (uint8_t)path->points[i].col;
        hash *= 16777619UL;
    }
    return hash;
}

static void Nav_BombClearCurrent(void)
{
    s_bomb_ctx.active = 0U;
    s_bomb_ctx.waiting_result_map = 0U;
    s_bomb_ctx.result_confirm_count = 0U;
    s_bomb_ctx.map_clean_done = 0U;
    s_bomb_ctx.bomb = (Point_t){-1, -1};
    s_bomb_ctx.breach = (Point_t){-1, -1};
    s_bomb_ctx.path_hash = 0U;
    s_bomb_ctx.path_length = 0;
    s_bomb_ctx.plan_map_frame = 0U;
    s_bomb_ctx.start_map_frame = 0U;
    s_bomb_ctx.last_safety_map_frame = 0U;
    s_p_bomb = (Point_t){-1, -1};
}

static void Nav_BombResetAll(void)
{
    memset(&s_bomb_ctx, 0, sizeof(s_bomb_ctx));
    s_bomb_ctx.bomb = (Point_t){-1, -1};
    s_bomb_ctx.breach = (Point_t){-1, -1};
    s_bomb_ctx.last_bomb = (Point_t){-1, -1};
    s_bomb_ctx.last_breach = (Point_t){-1, -1};
    s_bomb_ctx.last_first = (Point_t){-1, -1};
    s_bomb_ctx.last_last = (Point_t){-1, -1};
    s_p_bomb = (Point_t){-1, -1};
}

static uint8_t Nav_ObserveIsStage1Context(void)
{
    return (!s_is_explicit_mission &&
            !s_is_explicit_path_mode &&
            !s_is_stage3_pre_bomb_mission) ? 1U : 0U;
}

static void Nav_ObserveResetRecovery(void)
{
    memset(&s_observe_relocate, 0, sizeof(s_observe_relocate));
    s_observe_relocate.origin = (Point_t){-1, -1};
    s_observe_relocate.last_departure = (Point_t){-1, -1};
    s_observe_relocate.last_target = (Point_t){-1, -1};
    for (uint8_t i = 0U; i < NAV_OBSERVE_RELOCATE_TRIED_MAX; i++) {
        s_observe_relocate.tried[i] = (Point_t){-1, -1};
    }
}

static void Nav_ObserveResetAll(void)
{
    Nav_ObserveResetRecovery();
    s_stage1_count_valid = 0U;
    s_stage1_last_box_count = 0;
    s_stage1_last_target_count = 0;
    s_stage1_post_arrive_map = 0U;
}

static void Nav_ObserveRememberPosition(Point_t point)
{
    if (!explicit_path_point_in_map(point)) return;

    for (uint8_t i = 0U; i < s_observe_relocate.tried_count; i++) {
        if (points_equal(s_observe_relocate.tried[i], point)) return;
    }

    if (s_observe_relocate.tried_count <
        NAV_OBSERVE_RELOCATE_TRIED_MAX) {
        s_observe_relocate.tried[s_observe_relocate.tried_count++] = point;
    } else {
        for (uint8_t i = 1U; i < NAV_OBSERVE_RELOCATE_TRIED_MAX; i++) {
            s_observe_relocate.tried[i - 1U] =
                s_observe_relocate.tried[i];
        }
        s_observe_relocate.tried[NAV_OBSERVE_RELOCATE_TRIED_MAX - 1U] =
            point;
    }
}

static void Nav_ObserveTriggerRecovery(Nav_ObserveTrigger_t trigger,
                                       int box_count,
                                       int target_count,
                                       int old_box_count,
                                       int old_target_count)
{
    char line[224];

    if (!s_observe_relocate.active) {
        Nav_ObserveResetRecovery();
        s_observe_relocate.active = 1U;
        s_observe_relocate.origin = s_p_car;
        Nav_ObserveRememberPosition(s_p_car);
    }

    if (s_observe_relocate.replan_failure_count < 255U) {
        s_observe_relocate.replan_failure_count++;
    }

    switch (trigger) {
        case NAV_OBSERVE_TRIGGER_COUNT_MISMATCH:
            snprintf(line, sizeof(line),
                     "[OBS_RELOCATE] trigger=BOX_TARGET_COUNT_MISMATCH "
                     "box=%d target=%d\r\n",
                     box_count, target_count);
            break;
        case NAV_OBSERVE_TRIGGER_COUNT_CHANGED:
            snprintf(line, sizeof(line),
                     "[OBS_RELOCATE] trigger=ELEMENT_COUNT_CHANGED "
                     "box=%d->%d target=%d->%d\r\n",
                     old_box_count, box_count,
                     old_target_count, target_count);
            break;
        case NAV_OBSERVE_TRIGGER_PLAN_INVALID_INPUT:
            snprintf(line, sizeof(line),
                     "[OBS_RELOCATE] trigger=PLAN_INVALID_INPUT\r\n");
            break;
        case NAV_OBSERVE_TRIGGER_PLAN_NODE_LIMIT:
            snprintf(line, sizeof(line),
                     "[OBS_RELOCATE] trigger=PLAN_NODE_LIMIT\r\n");
            break;
        case NAV_OBSERVE_TRIGGER_PLAN_NO_PATH:
        default:
            snprintf(line, sizeof(line),
                     "[OBS_RELOCATE] trigger=PLAN_NO_PATH\r\n");
            break;
    }
    WirelessUart_WriteString(line);

    snprintf(line, sizeof(line),
             "[OBS_RELOCATE] replan_failed retry=%u\r\n",
             (unsigned int)s_observe_relocate.replan_failure_count);
    WirelessUart_WriteString(line);

    Move_Stop();
    Chassis_ClearTarget();
    Nav_AlignModel_OnPathCancelled();
    s_align_runtime_active = 0U;
    Nav_BombClearCurrent();
    memset(&s_global_path, 0, sizeof(s_global_path));
    s_p_box = (Point_t){-1, -1};
    s_p_tgt = (Point_t){-1, -1};
    s_committed_box = (Point_t){-1, -1};
    s_committed_tgt = (Point_t){-1, -1};
    s_use_multi_box_global = 0U;
    s_global_segment_active = 0U;
    s_global_wait_map_logged = 0U;
    s_stage1_post_arrive_map = 0U;
    s_observe_relocate.path_active = 0U;
    s_observe_relocate.arrival_logged = 0U;
    s_observe_relocate.map_retry_pending = 0U;
    s_observe_relocate.map_retry_count = 0U;
    s_mission_status = 0;
    s_mission_fail_reason = NAV_MISSION_FAIL_NONE;
    g_nav_mode_enabled = 1U;
    s_nav_state = FSM_OBSERVE_RELOCATE_PLAN;
}

static void Nav_ObserveReplanSucceeded(void)
{
    if (!s_observe_relocate.active) return;

    WirelessUart_WriteString("[OBS_RELOCATE] replan_success\r\n");
    Nav_ObserveResetRecovery();
    s_stage1_post_arrive_map = 0U;
    s_mission_status = 0;
    s_mission_fail_reason = NAV_MISSION_FAIL_NONE;
}

static void Nav_ObserveRelocateArrived(void)
{
    char line[128];

    if (!s_observe_relocate.active ||
        !s_observe_relocate.path_active ||
        s_observe_relocate.arrival_logged) {
        return;
    }

    snprintf(line, sizeof(line),
             "[OBS_RELOCATE] arrived target=(%02d,%02d)\r\n",
             s_observe_relocate.last_target.row,
             s_observe_relocate.last_target.col);
    WirelessUart_WriteString(line);
    s_observe_relocate.arrival_logged = 1U;
}

static void Nav_ObserveEnterHold(const char *reason)
{
    char line[192];

    Move_Stop();
    Chassis_ClearTarget();
    s_observe_relocate.path_active = 0U;
    s_observe_relocate.map_retry_pending = 0U;
    s_mission_status = 0;
    s_mission_fail_reason = NAV_MISSION_FAIL_NONE;
    s_nav_state = FSM_OBSERVE_RELOCATE_HOLD;
    snprintf(line, sizeof(line),
             "[OBS_RELOCATE] hold mission_running=1 reason=%s\r\n",
             reason != NULL ? reason : "WAIT_NEW_MAP_OR_WATCHDOG");
    WirelessUart_WriteString(line);
}

static void Nav_ObserveScheduleMapRetry(const char *reason)
{
    char line[192];

    Move_Stop();
    Chassis_ClearTarget();
    s_observe_relocate.path_active = 0U;
    if (s_observe_relocate.map_retry_count < 255U) {
        s_observe_relocate.map_retry_count++;
    }
    if (s_observe_relocate.map_retry_count >=
        NAV_OBSERVE_MAP_RETRY_MAX) {
        snprintf(line, sizeof(line),
                 "[OBS_RELOCATE] map_retry_exhausted=%u reason=%s\r\n",
                 (unsigned int)NAV_OBSERVE_MAP_RETRY_MAX,
                 reason != NULL ? reason : "MAP_TRANSACTION_UNAVAILABLE");
        WirelessUart_WriteString(line);
        /* Fall back to the shared current/default-cell recovery sequence.
         * That sequence can use a newly arrived last frame and only reports
         * failure when no structurally usable map has ever arrived. */
        Nav_RequestFreshMapRecovery("观察换位地图事务重试耗尽");
        return;
    }
    s_observe_relocate.map_retry_pending = 1U;
    s_observe_relocate.map_retry_due_ms =
        g_sys_ms + ((s_observe_relocate.map_retry_count <
                     NAV_MAP_FAST_RETRY_MAX) ?
                        NAV_OBSERVE_MAP_RETRY_MS : 1200U);
    s_mission_status = 0;
    s_mission_fail_reason = NAV_MISSION_FAIL_NONE;
    s_nav_state = FSM_OBSERVE_RELOCATE_HOLD;
    snprintf(line, sizeof(line),
             "[OBS_RELOCATE] map_retry_wait=%lums reason=%s\r\n",
             (unsigned long)NAV_OBSERVE_MAP_RETRY_MS,
             reason != NULL ? reason : "MAP_TRANSACTION_UNAVAILABLE");
    WirelessUart_WriteString(line);
}

static uint8_t Nav_BombPairRejected(Point_t bomb, Point_t breach)
{
    for (uint8_t i = 0U; i < s_bomb_ctx.rejected_count; i++) {
        if (points_equal(s_bomb_ctx.rejected[i].bomb, bomb) &&
            points_equal(s_bomb_ctx.rejected[i].breach, breach)) {
            return 1U;
        }
    }
    return 0U;
}

static void Nav_BombRejectPair(Point_t bomb, Point_t breach,
                               Nav_BombFailureReason_t reason)
{
    char line[224];
    uint8_t inserted = 0U;

    if (!Nav_BombPairRejected(bomb, breach) &&
        s_bomb_ctx.rejected_count < NAV_BOMB_MAX_REJECTED) {
        s_bomb_ctx.rejected[s_bomb_ctx.rejected_count].bomb = bomb;
        s_bomb_ctx.rejected[s_bomb_ctx.rejected_count].breach = breach;
        s_bomb_ctx.rejected_count++;
        inserted = 1U;
    }
    if (s_bomb_ctx.failure_count < 255U) s_bomb_ctx.failure_count++;
    s_bomb_ctx.failure_reason = reason;

    snprintf(line, sizeof(line),
             "[BOMB_REJECT_SET] bomb=(%d,%d) breach=(%d,%d) "
             "reason=%s inserted=%u rejected_count=%u\r\n",
             bomb.row, bomb.col, breach.row, breach.col,
             Nav_BombFailureText(reason), (unsigned int)inserted,
             (unsigned int)s_bomb_ctx.rejected_count);
    WirelessUart_WriteString(line);
}

static void Nav_BombBuildPlanningMaze(
    const uint8_t source[GRID_ROWS][GRID_COLS],
    uint8_t planning[GRID_ROWS][GRID_COLS])
{
    memcpy(planning, source, GRID_ROWS * GRID_COLS * sizeof(uint8_t));
    for (uint8_t i = 0U; i < s_bomb_ctx.rejected_count; i++) {
        Point_t breach = s_bomb_ctx.rejected[i].breach;
        if (explicit_path_point_in_map(breach)) {
            /* Value 2 remains an obstacle but is not an eligible inner wall. */
            planning[breach.row][breach.col] = 2U;
        }
    }
}

static uint8_t Nav_BombScanSegment(
    Point_t from,
    Point_t to,
    const char map[MAP_ROWS][MAP_COLS],
    Nav_BombPathAudit_t *audit)
{
    int dr;
    int dc;
    int r;
    int c;

    if (audit != NULL) {
        audit->segment_from = from;
        audit->segment_to = to;
        audit->blocked_cell = (Point_t){-1, -1};
        audit->reason = NAV_BOMB_FAIL_INVALID_PATH;
    }
    if (map == NULL || !explicit_path_point_in_map(from) ||
        !explicit_path_point_in_map(to)) {
        return 0U;
    }

    dr = (to.row > from.row) - (to.row < from.row);
    dc = (to.col > from.col) - (to.col < from.col);
    if (dr != 0 && dc != 0) return 0U;

    r = from.row;
    c = from.col;
    while (r != to.row || c != to.col) {
        r += dr;
        c += dc;
        if (map[r][c] == '#') {
            if (audit != NULL) {
                audit->blocked_cell =
                    (Point_t){(int8_t)r, (int8_t)c};
                audit->reason = NAV_BOMB_FAIL_WALL_ON_CAR_ROUTE;
            }
            return 0U;
        }
    }
    return 1U;
}

static uint8_t Nav_BombScanPath(
    const PathResult_t *path,
    int first_segment,
    const char map[MAP_ROWS][MAP_COLS],
    Nav_BombPathAudit_t *audit)
{
    if (audit != NULL) {
        audit->segment_from = (Point_t){-1, -1};
        audit->segment_to = (Point_t){-1, -1};
        audit->blocked_cell = (Point_t){-1, -1};
        audit->reason = NAV_BOMB_FAIL_INVALID_PATH;
    }
    if (path == NULL || map == NULL || !path->success ||
        path->length <= 0 || path->length > MAX_PATH_LEN ||
        !explicit_path_point_in_map(path->points[0])) {
        return 0U;
    }
    if (map[path->points[0].row][path->points[0].col] == '#') {
        if (audit != NULL) {
            audit->blocked_cell = path->points[0];
            audit->reason = NAV_BOMB_FAIL_WALL_ON_CAR_ROUTE;
        }
        return 0U;
    }
    if (path->length == 1) return 1U;
    if (first_segment < 1) first_segment = 1;
    if (first_segment >= path->length) return 1U;

    for (int i = first_segment; i < path->length; i++) {
        Point_t from = path->points[i - 1];
        Point_t to = path->points[i];
        if (!Nav_BombScanSegment(from, to, map, audit)) return 0U;
    }
    return 1U;
}

static void Nav_BombLogPlanReject(Point_t bomb, Point_t breach,
                                  const Nav_BombPathAudit_t *audit)
{
    char line[320];
    Nav_BombFailureReason_t reason = audit != NULL ?
        audit->reason : NAV_BOMB_FAIL_INVALID_PATH;
    Point_t from = audit != NULL ? audit->segment_from : (Point_t){-1, -1};
    Point_t to = audit != NULL ? audit->segment_to : (Point_t){-1, -1};
    Point_t blocked = audit != NULL ? audit->blocked_cell : (Point_t){-1, -1};

    snprintf(line, sizeof(line),
             "[BOMB_PLAN_REJECT]\r\n"
             "bomb=(%d,%d)\r\n"
             "breach=(%d,%d)\r\n"
             "reason=%s\r\n"
             "segment=(%d,%d)->(%d,%d)\r\n"
             "blocked_cell=(%d,%d)\r\n"
             "action=DO_NOT_EXECUTE\r\n",
             bomb.row, bomb.col, breach.row, breach.col,
             Nav_BombFailureText(reason),
             from.row, from.col, to.row, to.col,
             blocked.row, blocked.col);
    WirelessUart_WriteString(line);
}

static uint8_t Nav_BombLoopGuardAllows(Point_t bomb, Point_t breach,
                                       const PathResult_t *path)
{
    uint32_t hash;
    Point_t first;
    Point_t last;
    uint8_t same;
    char line[256];

    if (path == NULL || path->length <= 0 || path->length > MAX_PATH_LEN) {
        return 0U;
    }
    hash = Nav_BombPathHash(path);
    first = path->points[0];
    last = path->points[path->length - 1];
    same = points_equal(s_bomb_ctx.last_bomb, bomb) &&
           points_equal(s_bomb_ctx.last_breach, breach) &&
           points_equal(s_bomb_ctx.last_first, first) &&
           points_equal(s_bomb_ctx.last_last, last) &&
           s_bomb_ctx.last_path_length == path->length &&
           s_bomb_ctx.last_path_hash == hash &&
           s_bomb_ctx.last_bomb_cell == s_local_map_snapshot[bomb.row][bomb.col] &&
           s_bomb_ctx.last_breach_cell == s_local_map_snapshot[breach.row][breach.col];

    if (!same) return 1U;
    if (s_bomb_ctx.same_path_repeat < 255U) s_bomb_ctx.same_path_repeat++;
    snprintf(line, sizeof(line),
             "[BOMB_LOOP_GUARD]\r\n"
             "bomb=(%d,%d)\r\n"
             "breach=(%d,%d)\r\n"
             "path_len=%d\r\n"
             "map_frame=%lu\r\n"
             "same_path_repeat=%u\r\n"
             "action=REJECT_AND_REPLAN\r\n",
             bomb.row, bomb.col, breach.row, breach.col, path->length,
             (unsigned long)s_current_map_frame,
             (unsigned int)s_bomb_ctx.same_path_repeat);
    WirelessUart_WriteString(line);
    return 0U;
}

static uint8_t Nav_BombCandidateAllowed(Point_t bomb, Point_t breach,
                                        const PathResult_t *path)
{
    Nav_BombPathAudit_t audit;

    if (!explicit_path_point_in_map(bomb) ||
        !explicit_path_point_in_map(breach) ||
        Nav_BombPairRejected(bomb, breach)) {
        return 0U;
    }
    if (!Nav_BombScanPath(path, 1, s_local_map_snapshot, &audit)) {
        Nav_BombLogPlanReject(bomb, breach, &audit);
        Nav_BombRejectPair(bomb, breach, audit.reason);
        return 0U;
    }
    if (!Nav_BombLoopGuardAllows(bomb, breach, path)) {
        Nav_BombRejectPair(bomb, breach, NAV_BOMB_FAIL_SAME_PATH_REPEAT);
        return 0U;
    }
    return 1U;
}

static void Nav_BombCommitCandidate(Point_t bomb, Point_t breach,
                                    const PathResult_t *path)
{
    uint32_t hash = Nav_BombPathHash(path);
    Point_t first = path->points[0];
    Point_t last = path->points[path->length - 1];

    s_bomb_ctx.active = 1U;
    s_bomb_ctx.waiting_result_map = 0U;
    s_bomb_ctx.result_confirm_count = 0U;
    s_bomb_ctx.map_clean_done = 0U;
    s_bomb_ctx.failure_reason = NAV_BOMB_FAIL_NONE;
    s_bomb_ctx.bomb = bomb;
    s_bomb_ctx.breach = breach;
    s_bomb_ctx.path_hash = hash;
    s_bomb_ctx.path_length = path->length;
    s_bomb_ctx.plan_map_frame = s_current_map_frame;
    s_bomb_ctx.start_map_frame = s_current_map_frame;
    s_bomb_ctx.last_safety_map_frame = s_current_map_frame;

    s_bomb_ctx.last_bomb = bomb;
    s_bomb_ctx.last_breach = breach;
    s_bomb_ctx.last_first = first;
    s_bomb_ctx.last_last = last;
    s_bomb_ctx.last_path_hash = hash;
    s_bomb_ctx.last_path_length = path->length;
    s_bomb_ctx.last_plan_map_frame = s_current_map_frame;
    s_bomb_ctx.last_bomb_cell = s_local_map_snapshot[bomb.row][bomb.col];
    s_bomb_ctx.last_breach_cell = s_local_map_snapshot[breach.row][breach.col];
    s_bomb_ctx.same_path_repeat = 0U;

    s_p_bomb = bomb;
}

static void Nav_BombSafeExitNoPlan(const char *reason)
{
    Move_Stop();
    Chassis_ClearTarget();
    Nav_BombClearCurrent();
    Nav_AlignModel_OnPathCancelled();
    s_align_runtime_active = 0U;

    if (s_is_stage3_pre_bomb_mission) {
        s_is_stage3_pre_bomb_mission = 0U;
        s_mission_status = 1;
        g_nav_mode_enabled = 0U;
        s_nav_state = FSM_IDLE;
        Debug_FSM_State("STAGE3 PREBOMB -> AUTO",
                        reason != NULL ? reason : "无其他安全爆破方案");
    } else {
        s_mission_status = -1;
        s_mission_fail_reason = NAV_MISSION_FAIL_NAV;
        s_nav_state = FSM_ERROR;
    }
}

static void Nav_BombHandleFailure(Nav_BombFailureReason_t reason,
                                  uint8_t fresh_map_available)
{
    Point_t bomb = s_bomb_ctx.bomb;
    Point_t breach = s_bomb_ctx.breach;

    Move_Stop();
    Chassis_ClearTarget();
    Nav_BombRejectPair(bomb, breach, reason);
    Nav_BombClearCurrent();
    Nav_AlignModel_OnPathCancelled();
    s_align_runtime_active = 0U;

    if (fresh_map_available) {
        Debug_FSM_State("BOMB FAIL -> SYNC",
                        "当前方案已拒绝，使用新地图寻找其他安全方案");
        s_nav_state = FSM_SYNC;
    } else {
        s_mission_status = -1;
        s_mission_fail_reason = NAV_MISSION_FAIL_MAP_SNAPSHOT;
        s_is_stage3_pre_bomb_mission = 0U;
        g_nav_mode_enabled = 0U;
        s_nav_state = FSM_IDLE;
        Debug_FSM_State("BOMB FAIL -> IDLE",
                        "地图确认连续失败，停车并结束爆破任务");
    }
}

static void Nav_BombHandleSuccess(void)
{
    uint8_t was_stage3_prebomb = s_is_stage3_pre_bomb_mission;
    Point_t confirmed_breach = s_bomb_ctx.breach;

    Move_Stop();
    Chassis_ClearTarget();
    Nav_BombResetAll();
    Nav_AlignModel_OnPathCancelled();
    s_align_runtime_active = 0U;

    if (was_stage3_prebomb) {
        // 只有三帧地图确认真实爆破成功后，算法历史才正式提交。
        commit_stage3_blast_history(confirmed_breach);
        if (s_stage3_prebomb_success_count < 255U) {
            s_stage3_prebomb_success_count++;
        }

        if (s_stage3_prebomb_success_count >=
            NAV_STAGE3_PREBOMB_MAX_SUCCESS) {
            Nav_BombSafeExitNoPlan(
                "已达到单轮最多4颗确认爆破的安全上限，进入联合识别");
            return;
        }

        // Nav_PublishArriveMap 已发布确认后的新地图。保持 status=0，
        // 重新扫描剩余炸弹并按真实地图计算下一颗炸弹的边际收益。
        s_mission_status = 0;
        s_sync_use_cached_once = 0U;
        g_nav_mode_enabled = 1U;
        s_nav_state = FSM_SYNC;
        Debug_FSM_State("BOMB CONFIRMED -> NEXT BOMB",
                        "三帧地图确认成功，继续寻找下一颗安全收益炸弹");
    } else {
        Debug_FSM_State("BOMB CONFIRMED -> SYNC",
                        "新三帧地图确认墙已消失，继续后续规划");
        s_nav_state = FSM_SYNC;
    }
}

static void Nav_BombMapRetryOrFail(Nav_BombFailureReason_t reason)
{
    Move_Stop();
    Chassis_ClearTarget();
    if (s_bomb_ctx.result_confirm_count + 1U < NAV_BOMB_MAX_MAP_CONFIRMS) {
        s_bomb_ctx.result_confirm_count++;
        s_bomb_ctx.waiting_result_map = 1U;
        Debug_FSM_State("BOMB MAP CONFIRM RETRY",
                        "爆破结果不确定，仅追加一次三帧地图确认");
        s_nav_state = FSM_ARRIVE_MAP_START;
    } else {
        char cached[MAP_ROWS][MAP_COLS];
        Map_SnapshotInfo_t info;
        Map_FrameSummary_t summary;
        if (Map_GetCachedSnapshot(cached, &info) &&
            Map_SummarizeGrid(cached, &summary)) {
            __disable_irq();
            memcpy(g_map_state.grid, cached, sizeof(g_map_state.grid));
            g_map_state.is_valid = 1U;
            g_map_state.need_print = 1U;
            __enable_irq();
            s_sync_use_cached_once = 1U;
            Debug_FSM_State(
                "BOMB MAP LAST FRAME",
                "融合确认重试耗尽，使用最后结构合法帧拒绝当前方案并继续规划");
            Nav_BombHandleFailure(reason, 1U);
        } else {
            Nav_BombHandleFailure(reason, 0U);
        }
    }
}

static uint8_t Nav_BombHandleMapResult(
    const Map_ThreeFrameResult_t *result)
{
    uint8_t frames_are_new = 1U;
    uint32_t previous_frame = s_bomb_ctx.start_map_frame;
    Point_t breach = s_bomb_ctx.breach;
    char breach_cell;
    char bomb_cell = '?';
    uint8_t observed_bomb_count = 0U;
    char line[256];

    if (s_bomb_ctx.waiting_result_map == 0U ||
        result == NULL || result->success == 0U ||
        result->frame_count < MAP_ADAPTIVE_MIN_FRAME_COUNT ||
        result->frame_count > MAP_THREE_FRAME_COUNT ||
        !explicit_path_point_in_map(breach)) {
        Nav_BombMapRetryOrFail(NAV_BOMB_FAIL_MAP_UNCERTAIN);
        return 1U;
    }
    s_bomb_ctx.waiting_result_map = 0U;
    for (uint8_t i = 0U; i < result->frame_count; i++) {
        uint32_t frame = result->frames[i].valid_frame_count;
        if (result->frames[i].is_valid == 0U || frame <= previous_frame) {
            frames_are_new = 0U;
            break;
        }
        previous_frame = frame;
    }

    for (int r = 0; r < MAP_ROWS; r++) {
        for (int c = 0; c < MAP_COLS; c++) {
            char cell = result->final_grid[r][c];
            if ((cell == '*' || cell == 't') &&
                observed_bomb_count < 255U) {
                observed_bomb_count++;
            }
        }
    }

    breach_cell = result->final_grid[breach.row][breach.col];
    if (explicit_path_point_in_map(s_bomb_ctx.bomb)) {
        bomb_cell = result->final_grid[s_bomb_ctx.bomb.row][s_bomb_ctx.bomb.col];
    }
    snprintf(line, sizeof(line),
             "[BOMB_MAP_CONFIRM] bomb=(%d,%d) breach=(%d,%d) "
             "start_frame=%lu final_frame=%lu frames_new=%u "
             "bomb_cell=%c breach_cell=%c bombs=%d->%u confirm=%u/%u\r\n",
             s_bomb_ctx.bomb.row, s_bomb_ctx.bomb.col,
             breach.row, breach.col,
             (unsigned long)s_bomb_ctx.start_map_frame,
             (unsigned long)result->frames[result->frame_count - 1U].valid_frame_count,
             (unsigned int)frames_are_new, bomb_cell, breach_cell,
             s_bomb_count, (unsigned int)observed_bomb_count,
             (unsigned int)(s_bomb_ctx.result_confirm_count + 1U),
             (unsigned int)NAV_BOMB_MAX_MAP_CONFIRMS);
    WirelessUart_WriteString(line);

    if (!frames_are_new || breach_cell == 'C') {
        Nav_BombMapRetryOrFail(NAV_BOMB_FAIL_MAP_UNCERTAIN);
        return 1U;
    }
    // 不再仅凭“不是墙”宣告成功：墙格不能识别成任何已知实体，且整图炸弹数
    // 必须确实减少；未知空地编码也必须同时具备这条独立的库存下降证据。
    if (breach_cell != '#' && breach_cell != '*' && breach_cell != 't' &&
        breach_cell != '$' && observed_bomb_count < (uint8_t)s_bomb_count) {
        Nav_BombHandleSuccess();
        return 1U;
    }
    if (breach_cell != '#') {
        Nav_BombMapRetryOrFail(NAV_BOMB_FAIL_MAP_UNCERTAIN);
        return 1U;
    }

    if (s_bomb_ctx.result_confirm_count + 1U < NAV_BOMB_MAX_MAP_CONFIRMS) {
        s_bomb_ctx.result_confirm_count++;
        s_bomb_ctx.waiting_result_map = 1U;
        Debug_FSM_State("BOMB WALL PRESENT -> MAP_RETRY",
                        "墙仍存在，追加一次三帧地图确认");
        s_nav_state = FSM_ARRIVE_MAP_START;
    } else {
        Nav_BombHandleFailure(NAV_BOMB_FAIL_BREACH_STILL_WALL, 1U);
    }
    return 1U;
}

static uint8_t Nav_BombRuntimeSafetyCheck(void)
{
    char live_map[MAP_ROWS][MAP_COLS];
    Map_SnapshotInfo_t info;
    Nav_BombPathAudit_t audit;
    Point_t live_car;
    Point_t live_car_candidates[2] = {{-1, -1}, {-1, -1}};
    uint8_t live_car_count;
    uint8_t live_car_resolved = 0U;
    uint8_t safe;
    char line[320];

    if (!s_is_bomb_mission || g_map_state.is_valid == 0U) return 0U;
    if (!Map_GetCachedSnapshot(live_map, &info) ||
        info.frame_count <= s_bomb_ctx.last_safety_map_frame) {
        return 0U;
    }
    s_bomb_ctx.last_safety_map_frame = info.frame_count;

    live_car_count = Nav_CollectCarCandidates(live_map,
                                              live_car_candidates);
    Nav_LogCarCandidateCount("BOMB_RUNTIME", live_car_count,
                             info.frame_count);
    if (live_car_count == 1U) {
        live_car = live_car_candidates[0];
        live_car_resolved = 1U;
    } else if (live_car_count == 2U) {
        live_car_resolved = Nav_TryGetResolvedCar(
            info.frame_count, live_car_candidates, 2U, &live_car);
    }

    if (live_car_resolved &&
        s_target_idx >= 0 && s_target_idx < s_global_path.length) {
        Point_t target = s_global_path.points[s_target_idx];
        if (live_car.row == target.row || live_car.col == target.col) {
            safe = Nav_BombScanSegment(
                live_car, target, live_map, &audit);
            if (safe && s_target_idx + 1 < s_global_path.length) {
                safe = Nav_BombScanPath(
                    &s_global_path, s_target_idx + 1, live_map, &audit);
            }
        } else {
            safe = Nav_BombScanPath(
                &s_global_path, s_target_idx, live_map, &audit);
        }
    } else {
        /*
         * 新地图中的车辆格没有完成同帧唯一化时，不取均值也不猜起点。
         * 安全检查改为覆盖当前航点起的全部剩余路径，范围更保守且不需要
         * 最新车辆格，因此这里无需在运动中另开一条坐标消歧旁路。
         */
        safe = Nav_BombScanPath(
            &s_global_path, s_target_idx, live_map, &audit);
    }
    if (safe) {
        return 0U;
    }

    snprintf(line, sizeof(line),
             "[BOMB_RUNTIME_STOP]\r\n"
             "bomb=(%d,%d) breach=(%d,%d)\r\n"
             "reason=RUNTIME_WALL_ON_CAR_ROUTE\r\n"
             "segment=(%d,%d)->(%d,%d) blocked_cell=(%d,%d)\r\n"
             "map_frame=%lu action=STOP_CLEAR_REJECT_REPLAN\r\n",
             s_bomb_ctx.bomb.row, s_bomb_ctx.bomb.col,
             s_bomb_ctx.breach.row, s_bomb_ctx.breach.col,
             audit.segment_from.row, audit.segment_from.col,
             audit.segment_to.row, audit.segment_to.col,
             audit.blocked_cell.row, audit.blocked_cell.col,
             (unsigned long)info.frame_count);
    WirelessUart_WriteString(line);
    Nav_BombHandleFailure(NAV_BOMB_FAIL_RUNTIME_WALL, 1U);
    return 1U;
}

// ==================== 3. 内部规划封装 ====================
static bool execute_global_planning(void) {
    Point_t breach_pt;
    uint8_t planning_maze[GRID_ROWS][GRID_COLS];

    Nav_BombBuildPlanningMaze(s_algo_maze, planning_maze);
    
    // 一键呼叫算法黑盒，拿回物理拐点！
    s_global_path = execute_global_mission(planning_maze, s_p_car, s_p_box, s_p_tgt, s_p_bomb, &breach_pt);
    
    if (s_global_path.success) {
        if (s_p_box.row == -1) {
            strcpy(s_motivation_msg, "无箱子模式，直接去终点！");
            Nav_BombClearCurrent();
        } 
        else if (breach_pt.row != -1) {
            if (!Nav_BombCandidateAllowed(s_p_bomb, breach_pt, &s_global_path)) {
                s_global_path.success = false;
                s_global_path.status = PLAN_STATUS_NO_PATH;
                strcpy(s_motivation_msg, "爆破候选未通过导航层物理安全审核");
                return false;
            }
            sprintf(s_motivation_msg, "[B] 捷径比价成功/死局：锁定爆破墙体: (%d, %d)", breach_pt.row, breach_pt.col);
            Nav_BombCommitCandidate(s_p_bomb, breach_pt, &s_global_path);
        } 
        else {
            strcpy(s_motivation_msg, "[A] 基础路线代价更优，直接推箱子！");
            Nav_BombClearCurrent();
        }
        return true;
    }
    
    switch (s_global_path.status) {
        case PLAN_STATUS_NODE_LIMIT:
            strcpy(s_motivation_msg, "搜索节点达到上限，自动尝试下一组箱子-目标");
            break;
        case PLAN_STATUS_INVALID_INPUT:
            strcpy(s_motivation_msg, "规划输入坐标非法，请检查感知坐标");
            break;
        case PLAN_STATUS_PATH_TOO_LONG:
            strcpy(s_motivation_msg, "规划路径超过缓存长度");
            break;
        case PLAN_STATUS_NO_PATH:
        default:
            strcpy(s_motivation_msg, "当前箱子-目标组合真实无路，尝试下一候选");
            break;
    }
    Nav_BombClearCurrent();
    return false;
}

// 炸弹叠加模式：无论基础模式是科目一还是科目二，只要场上存在炸弹，
// 都优先从可实施方案中选择“实际可达空间增量最大”的爆破点。
// 科目一用自由匹配全局解验证；科目二则严格验证当前固定箱子仍能到固定目标。
static bool try_priority_bomb_opening(void) {
    if (s_bomb_count <= 0) return false;
    if (s_is_explicit_mission &&
        (s_committed_box.row < 0 || s_committed_tgt.row < 0)) {
        return false;
    }

    for (uint8_t attempt = 0U;
         attempt < NAV_BOMB_MAX_PLAN_ATTEMPTS;
         attempt++) {
        Point_t breach = {-1, -1};
        Point_t chosen_bomb = {-1, -1};
        uint8_t planning_maze[GRID_ROWS][GRID_COLS];
        uint8_t bomb_maze[GRID_ROWS][GRID_COLS];
        bool has_opening;
        bool bomb_is_real = false;
        PathResult_t bomb_full;
        PathResult_t candidate_path;

        Nav_BombBuildPlanningMaze(s_base_algo_maze, planning_maze);
        if (s_is_explicit_mission) {
            has_opening = execute_priority_bomb_mission_fixed_pair(
                planning_maze, s_p_car,
                s_all_bombs, s_bomb_count,
                s_scene_boxes, s_scene_box_count,
                s_committed_box, s_committed_tgt,
                &breach, &chosen_bomb);
        } else {
            has_opening = execute_priority_bomb_mission(
                planning_maze, s_p_car,
                s_all_bombs, s_bomb_count,
                s_scene_boxes, s_scene_box_count,
                s_scene_targets, s_scene_target_count,
                &breach, &chosen_bomb);
        }
        if (!has_opening || !explicit_path_point_in_map(breach) ||
            !explicit_path_point_in_map(chosen_bomb)) {
            return false;
        }

        if (s_base_algo_maze[breach.row][breach.col] != 1U) {
            Debug_FSM_State("BOMB TARGET REJECT",
                            "候选爆破点不是原始物理地图中的内墙");
            Nav_BombRejectPair(chosen_bomb, breach,
                               NAV_BOMB_FAIL_INVALID_PATH);
            continue;
        }
        for (int i = 0; i < s_bomb_count; i++) {
            if (points_equal(chosen_bomb, s_all_bombs[i])) {
                bomb_is_real = true;
                break;
            }
        }
        if (!bomb_is_real || Nav_BombPairRejected(chosen_bomb, breach)) {
            if (!bomb_is_real) {
                Debug_FSM_State("BOMB TARGET REJECT",
                                "候选炸弹不在当前物理地图炸弹列表");
            }
            Nav_BombRejectPair(chosen_bomb, breach,
                               NAV_BOMB_FAIL_INVALID_PATH);
            continue;
        }

        memcpy(bomb_maze, planning_maze, sizeof(bomb_maze));
        bomb_maze[chosen_bomb.row][chosen_bomb.col] = 0U;
        bomb_maze[breach.row][breach.col] = 0U;
        bomb_full = plan_sokoban_coupled(
            bomb_maze, s_p_car, chosen_bomb, breach);
        if (!bomb_full.success) {
            s_global_path = bomb_full;
            Nav_BombRejectPair(chosen_bomb, breach,
                               NAV_BOMB_FAIL_INVALID_PATH);
            continue;
        }

        candidate_path = extract_optimal_corners(bomb_full);
        if (!Nav_BombCandidateAllowed(chosen_bomb, breach,
                                      &candidate_path)) {
            s_global_path = candidate_path;
            continue;
        }

        s_global_path = candidate_path;
        s_p_box = chosen_bomb;
        s_p_tgt = breach;
        Nav_BombCommitCandidate(chosen_bomb, breach, &s_global_path);

        if (!s_is_explicit_mission) {
            s_committed_box = chosen_bomb;
            s_committed_tgt = breach;
        }
        s_global_segment_active = 0U;
        s_global_wait_map_logged = 0U;
        snprintf(s_motivation_msg, sizeof(s_motivation_msg),
                s_is_explicit_mission
                    ? "爆破任务：炸弹(%d,%d)→墙(%d,%d)，保留固定对应"
                    : "爆破任务：炸弹(%d,%d)→墙(%d,%d)，优先扩大空间",
                chosen_bomb.row, chosen_bomb.col,
                breach.row, breach.col);
        return true;
    }

    Debug_FSM_State("BOMB PLAN EXHAUSTED",
                    "候选审核达到有界上限，停止爆破尝试");
    return false;
}

// 科目一自由匹配模式：无炸弹时直接多箱全局规划；有炸弹时先开荒爆破，
// 爆破后取新地图，再继续自由匹配的 Push-level 全局规划。
static bool execute_multi_box_global_planning(void) {
    // 科目三爆破已被前移到 AUTO 识别前的 Nav_Start_Stage3_PreBomb_From_Latest_Map()。
    // 这里保持科目一原本的多箱推箱逻辑，不再在 Stage1 内反复插入爆破任务。

    // 没有可实施的有效爆破方案（或场上没有炸弹）时，再进行直接多箱全局规划。
    Point_t box_start = {-1, -1};
    Point_t box_end = {-1, -1};

    s_global_path = plan_all_boxes_global_next_segment(
        s_base_algo_maze,
        s_p_car,
        s_scene_boxes, s_scene_box_count,
        s_scene_targets, s_scene_target_count,
        &box_start, &box_end,
        &s_global_total_pushes,
        &s_global_expanded_nodes,
        &s_global_total_cost,
        &s_global_segment_pushes);

    if (s_global_path.success) {
        s_p_box = box_start;
        s_p_tgt = box_end;       // 本执行段箱子预计终点，不是最终目标归属
        s_committed_box = box_start;
        s_committed_tgt = box_end;
        Nav_BombClearCurrent();
        s_global_segment_active = 1;
        s_global_wait_map_logged = 0;
        snprintf(s_motivation_msg, sizeof(s_motivation_msg),
                s_bomb_count > 0
                    ? "无合适爆破方案，改用多箱联合：总推%d/本段%d/节点%d/代价%d"
                    : "多箱联合：总推%d步/本段%d步/扩展%d节点/代价%d",
                s_global_total_pushes, s_global_segment_pushes,
                s_global_expanded_nodes, s_global_total_cost);
        return true;
    }

    switch (s_global_path.status) {
        case PLAN_STATUS_NODE_LIMIT:
            sprintf(s_motivation_msg,
                    "多箱全局搜索达到%d节点上限，准备退回单箱保底",
                    MAX_GLOBAL_NODES);
            break;
        case PLAN_STATUS_INVALID_INPUT:
            strcpy(s_motivation_msg, "多箱全局规划输入非法");
            break;
        case PLAN_STATUS_PATH_TOO_LONG:
            strcpy(s_motivation_msg, "多箱全局动作/路径超过缓存");
            break;
        case PLAN_STATUS_NO_PATH:
        default:
            strcpy(s_motivation_msg,
                   s_bomb_count > 0
                       ? "有效爆破与直接多箱方案均不存在"
                       : "多箱联合状态无完整可行解");
            break;
    }
    Nav_BombClearCurrent();
    s_global_segment_active = 0;
    return false;
}

static void start_planned_path_execution(void)
{
    Nav_BombPathAudit_t bomb_audit;

    Nav_EnsureAlignModelInit();

    if (s_global_path.success && s_global_path.length <= 0 &&
        explicit_path_point_in_map(s_p_car) &&
        explicit_path_point_in_map(s_p_tgt) &&
        points_equal(s_p_car, s_p_tgt)) {
        s_global_path.points[0] = s_p_car;
        s_global_path.length = 1;
    } else if (!s_global_path.success || s_global_path.length <= 0) {
        if (s_path_map_recovery_count < 2U) {
            s_path_map_recovery_count++;
            Nav_RequestFreshMapRecovery(
                s_global_path.status == PLAN_STATUS_NO_PATH ?
                    "规划器报告无路，刷新地图后复核" :
                    "路径结果为空或内部状态异常，刷新地图重建");
        } else if (s_global_path.status == PLAN_STATUS_NO_PATH) {
            Nav_WaypointProcessFail(
                "稳定地图复核后仍无可执行路径");
        } else {
            /* Internal path data is not physical deadlock.  Keep asking for a
             * new map instead of misreporting it as scene failure. */
            s_path_map_recovery_count = 0U;
            Nav_RequestFreshMapRecovery(
                "非物理路径异常重复，重新建立规划上下文");
        }
        return;
    }

    s_path_map_recovery_count = 0U;

    /* Final navigation-layer veto.  No FSM_SWITCH transition, NAV_SW log, or
     * Move_To call can occur before the physical map has passed this check. */
    if (s_is_bomb_mission &&
        !Nav_BombScanPath(&s_global_path, 1,
                          s_local_map_snapshot, &bomb_audit)) {
        Point_t bomb = s_bomb_ctx.bomb;
        Point_t breach = s_bomb_ctx.breach;
        Nav_BombLogPlanReject(bomb, breach, &bomb_audit);
        Move_Stop();
        Chassis_ClearTarget();
        Nav_BombRejectPair(bomb, breach, bomb_audit.reason);
        Nav_BombClearCurrent();
        s_nav_state = FSM_PLAN;
        return;
    }

    if (!Nav_ExplicitLoopGuardAllowsPath()) {
        return;
    }

    /* The path is now final; discard every feature from the previous path. */
    Nav_AlignModel_ResetForNewPath(&s_global_path);
    s_align_runtime_active = 0U;

    /*
     * length == 1 说明小车已经在本次规划终点。
     * 虽然不需要 Move_To，但仍要执行：
     * 判断、微调、里程计校准和 ARRIVE 地图获取。
     */
    if (s_global_path.length == 1) {
        s_target_idx = 0;
        Nav_BeginWaypointProcess();
    } else {
        s_target_idx = 1;
        s_nav_state = FSM_SWITCH;
    }

    if (Debug_Is_Channel_Open(DBG_CH_FSM)) {
        char buf[256];
        int box_no = 0;
        int target_no = 0;
        int bomb_no = 0;
        Debug_Nav_Message("========== 导航任务简报 ==========\r\n地图：\r\n");
        for (int r = 0; r < MAP_ROWS; r++) {
            for (int c = 0; c < MAP_COLS; c++) buf[c] = s_local_map_snapshot[r][c];
            buf[MAP_COLS] = '\r';
            buf[MAP_COLS + 1] = '\n';
            buf[MAP_COLS + 2] = '\0';
            Debug_Nav_Message(buf);
        }
        Debug_Nav_Message("\r\n元素：\r\n");
        for (int r = 0; r < MAP_ROWS; r++) {
            for (int c = 0; c < MAP_COLS; c++) {
                const char *name = NULL;
                int number = 0;
                if (s_local_map_snapshot[r][c] == 'C') name = "车辆";
                else if (s_local_map_snapshot[r][c] == '$') { name = "箱子"; number = ++box_no; }
                else if (s_local_map_snapshot[r][c] == '.') { name = "目标"; number = ++target_no; }
                else if (s_local_map_snapshot[r][c] == 't' ||
                         s_local_map_snapshot[r][c] == '*') { name = "炸弹"; number = ++bomb_no; }
                if (name != NULL) {
                    if (number != 0) {
                        snprintf(buf, sizeof(buf), "%s%d：格(%02d,%02d) 物理(%.2f,%.2f)\r\n",
                                 name, number, r, c,
                                 GRID_ROW_TO_X_CM(r), GRID_COL_TO_Y_CM(c));
                    } else {
                        snprintf(buf, sizeof(buf), "%s：格(%02d,%02d) 物理(%.2f,%.2f)\r\n",
                                 name, r, c, GRID_ROW_TO_X_CM(r), GRID_COL_TO_Y_CM(c));
                    }
                    Debug_Nav_Message(buf);
                }
            }
        }
        if (bomb_no == 0) Debug_Nav_Message("炸弹：无\r\n");

        Debug_Nav_Message("\r\n任务：\r\n");
        snprintf(buf, sizeof(buf), "模式：%s\r\n",
                 s_is_bomb_mission ? "爆破任务" :
                 s_is_explicit_path_mode ? "观测路径" :
                 s_is_explicit_mission ? "固定推箱任务" :
                 s_use_multi_box_global ? "多箱联合规划" : "单箱保底规划");
        Debug_Nav_Message(buf);
        if (s_p_box.row >= 0) {
            snprintf(buf, sizeof(buf), "当前箱子：格(%02d,%02d)\r\n", s_p_box.row, s_p_box.col);
            Debug_Nav_Message(buf);
        }
        if (s_p_tgt.row >= 0) {
            snprintf(buf, sizeof(buf), "当前目标：格(%02d,%02d)\r\n", s_p_tgt.row, s_p_tgt.col);
            Debug_Nav_Message(buf);
        }
        if (s_p_bomb.row >= 0) {
            snprintf(buf, sizeof(buf), "当前炸弹：格(%02d,%02d)\r\n", s_p_bomb.row, s_p_bomb.col);
            Debug_Nav_Message(buf);
        }
        snprintf(buf, sizeof(buf), "结果：%s\r\n\r\n路径：\r\n共%d个航点\r\n",
                 s_motivation_msg, s_global_path.length);
        Debug_Nav_Message(buf);
        for (int i = 0; i < s_global_path.length; i++) {
            snprintf(buf, sizeof(buf), "%d:(%02d,%02d)\r\n", i,
                     s_global_path.points[i].row, s_global_path.points[i].col);
            Debug_Nav_Message(buf);
        }
        Debug_Nav_Message("==================================\r\n");
    }
}

// ==================== 4. 7 态生命周期调度器 ====================
void Map_Nav_Link(void)
{
    Nav_EnsureAlignModelInit();
    // char local_map[MAP_ROWS][MAP_COLS];
    // static char s_local_map_snapshot[MAP_ROWS][MAP_COLS];

    // ==========================================================
    // 【核心补丁 1：最高优先级拦截】
    // 只要导航开关被切断（比如收到 MOV, STOP 或 NAV OFF 指令），
    // 无条件强制复位状态机，彻底释放指挥权！
    // ==========================================================
    if (g_nav_mode_enabled == 0) {
        if (s_nav_state != FSM_IDLE) {
            Nav_ForceReset();
            Move_Stop();
        }
        return; // 直接退出函数，完全不执行状态机
    }

    switch (s_nav_state) {
        
        // 1. 空闲态：盯紧感知层
        case FSM_IDLE:
            if (g_map_state.is_valid || s_force_sync_from_latest) {
                uint8_t force_cached = s_force_sync_from_latest;

                /* Consume this trigger before SYNC so a failed snapshot cannot
                 * create a permanent IDLE -> SYNC loop. */
                s_force_sync_from_latest = 0U;
                s_sync_use_cached_once = force_cached;
                Debug_FSM_State(
                    "IDLE -> SYNC",
                    force_cached
                        ? "地图解析 | 使用最新缓存地图一次"
                        : "地图解析");
                s_nav_state = FSM_SYNC;
            }
            break;



       case FSM_SYNC: {
            Map_SnapshotInfo_t snapshot_info;
            uint8_t use_cached = s_sync_use_cached_once;
            uint8_t use_confirmed_car = s_sync_use_confirmed_car_once;
            Point_t confirmed_car = s_p_car;
            uint8_t snapshot_ok;

            s_sync_use_cached_once = 0U;
            s_sync_use_confirmed_car_once = 0U;
            snapshot_ok = use_cached ?
                Map_GetCachedSnapshot(s_local_map_snapshot, &snapshot_info) :
                Map_TakeFreshSnapshot(s_local_map_snapshot, &snapshot_info);

    if (snapshot_ok == 1U) {
        s_current_map_frame = snapshot_info.frame_count;
        s_current_map_age_ms = snapshot_info.age_ms;
        s_current_map_used_cached = use_cached;
        if (use_cached && Debug_Is_Channel_Open(DBG_CH_FSM)) {
            char cache_line[160];
            snprintf(cache_line, sizeof(cache_line),
                     "[NAV_SYNC_CACHE] frame=%lu age=%lums policy=ONE_SHOT_ACCEPT\r\n",
                     (unsigned long)snapshot_info.frame_count,
                     (unsigned long)snapshot_info.age_ms);
            Debug_Nav_Message(cache_line);
        }
               // ── 第 1 步：全图收集 ──
                Point_t car_candidates[2] = {{-1, -1}, {-1, -1}};
                uint8_t car_cnt = 0U;
                Point_t all_boxes[MAX_BOXES];
                Point_t all_targets[MAX_TARGETS];
                
                // 删除局部炸弹变量，复位全局武器库！
                int box_count = 0, tgt_count = 0;
                int previous_box_count = s_stage1_last_box_count;
                int previous_target_count = s_stage1_last_target_count;
                uint8_t stage1_count_changed = 0U;
                uint8_t stage1_context = Nav_ObserveIsStage1Context();
                s_bomb_count = 0;    // 清空上一局的炸弹计数
                s_try_bomb_idx = 0;  // 重置尝试顺位
                s_pair_candidate_count = 0;
                s_pair_candidate_idx = -1;
                s_scene_box_count = 0;
                s_scene_target_count = 0;
 
                s_p_car.row  = -1;
                s_p_car_confirmed = 0U;
                s_p_bomb.row = -1;
                s_use_multi_box_global = 0;
                s_global_segment_active = 0;
                s_global_wait_map_logged = 0;
 
                for (int r = 0; r < MAP_ROWS; r++) {
                    for (int c = 0; c < MAP_COLS; c++) {
                        char val = s_local_map_snapshot[r][c];
                        s_algo_maze[r][c] = 0;              // 先全部当通路
 
                        if (val == '#') {
                            if (r == 0 || r == MAP_ROWS - 1 || c == 0 || c == MAP_COLS - 1) {
                                s_algo_maze[r][c] = 2; // 外墙无敌
                            } else {
                                s_algo_maze[r][c] = 1; // 内墙可炸
                            }
                        }
                        else if (val == 'C') {
                            if (car_cnt < 2U) {
                                car_candidates[car_cnt] = (Point_t){r, c};
                            }
                            if (car_cnt < 255U) car_cnt++;
                        }
                        else if (val == '$') {
                            // 普通箱子必须使用 2（不可破坏实体），不能与值 1 的可炸内墙混用。
                            // 旧版把箱子也写成 1，炸弹候选扫描会误把箱子当成墙，
                            // 从而出现“把炸弹往箱子里推”的现象。当前任务箱后续再单独放开为 0。
                            s_algo_maze[r][c] = 2;
                            if (box_count < MAX_BOXES) {
                                all_boxes[box_count++] = (Point_t){r, c};
                            }
                        }
                        else if (val == '.') {
                            if (tgt_count < MAX_TARGETS) {
                                all_targets[tgt_count++] = (Point_t){r, c};
                            }
                        }
                        // 兼容 '*' 和 't'，并且存入全局数组 s_all_bombs
                        else if (val == 't' || val == '*') {
                            s_algo_maze[r][c] = 2; // 依然当作实体障碍物
                            if (s_nav_bomb_priority_enable &&
                                s_bomb_count < 4) {
                                s_all_bombs[s_bomb_count++] = (Point_t){r, c};
                            }
                        }
                    }
                }
 
                Nav_LogCarCandidateCount("FSM_SYNC", car_cnt,
                                         snapshot_info.frame_count);

                if (use_confirmed_car &&
                    explicit_path_point_in_map(confirmed_car)) {
                    char line[176];
                    s_p_car = confirmed_car;
                    s_p_car_confirmed = 1U;
                    snprintf(line, sizeof(line),
                             "[NAV_CAR_SELECTED] source=CONFIRMED_ONCE "
                             "map_frame=%lu cell=(%02d,%02d) detected=%u\r\n",
                             (unsigned long)snapshot_info.frame_count,
                             s_p_car.row, s_p_car.col,
                             (unsigned int)car_cnt);
                    // WirelessUart_WriteString(line);  // 比赛模式：关闭车辆选点详情。
                } else if (car_cnt == 1U) {
                    char line[144];
                    s_p_car = car_candidates[0];
                    s_p_car_confirmed = 1U;
                    Nav_RecordCarResolution(snapshot_info.frame_count,
                                            car_candidates, 1U, s_p_car);
                    snprintf(line, sizeof(line),
                             "[NAV_CAR_SELECTED] source=SINGLE_C map_frame=%lu "
                             "cell=(%02d,%02d)\r\n",
                             (unsigned long)snapshot_info.frame_count,
                             s_p_car.row, s_p_car.col);
                    // WirelessUart_WriteString(line);  // 比赛模式：关闭车辆选点详情。
                } else if (car_cnt == 2U) {
                    if (Nav_TryGetResolvedCar(snapshot_info.frame_count,
                                             car_candidates, 2U,
                                             &s_p_car)) {
                        char line[160];
                        s_p_car_confirmed = 1U;
                        snprintf(line, sizeof(line),
                                 "[NAV_CAR_SELECTED] source=DISAMBIG_CACHE "
                                 "map_frame=%lu cell=(%02d,%02d)\r\n",
                                 (unsigned long)snapshot_info.frame_count,
                                 s_p_car.row, s_p_car.col);
                        // WirelessUart_WriteString(line);  // 比赛模式：关闭车辆选点详情。
                    } else {
                        Nav_BeginCarDisambiguation(
                            NAV_CAR_DISAMBIG_CONTEXT_SYNC,
                            car_candidates,
                            snapshot_info.frame_count);
                        break;
                    }
                } else {
                    if (!Nav_BeginCarOdomFallbackPosition(
                            NAV_CAR_DISAMBIG_CONTEXT_SYNC,
                            s_local_map_snapshot,
                            snapshot_info.frame_count,
                            car_cnt)) {
                        Nav_RequestFreshMapRecovery(
                            "C数量异常且里程计也无法给出合法粗格");
                    }
                    break;
                }

                if (stage1_context) {
                    stage1_count_changed =
                        (s_stage1_count_valid &&
                         (box_count != s_stage1_last_box_count ||
                          tgt_count != s_stage1_last_target_count)) ? 1U : 0U;
                    s_stage1_last_box_count = box_count;
                    s_stage1_last_target_count = tgt_count;
                    s_stage1_count_valid = 1U;
                }

                // 保存未选择任务前的基础地图和完整场景，供同一帧内候选回退。
                memcpy(s_base_algo_maze, s_algo_maze, sizeof(s_base_algo_maze));
                s_scene_box_count = box_count;
                s_scene_target_count = tgt_count;
                for (int i = 0; i < box_count; i++) s_scene_boxes[i] = all_boxes[i];
                for (int i = 0; i < tgt_count; i++) s_scene_targets[i] = all_targets[i];

                // ── 第 2 步：全场结束判定 ──
                if (box_count == 0 && tgt_count == 0 && s_p_bomb.row == -1) {
                Debug_FSM_State("SYNC -> IDLE", "全场任务清理完毕，上报任务完成！");
                Move_Stop();
                g_nav_mode_enabled = 0;

                if (s_observe_relocate.active) {
                    Nav_ObserveReplanSucceeded();
                }

                s_committed_box.row = -1;
                s_committed_box.col = -1;
                s_committed_tgt.row = -1;
                s_committed_tgt.col = -1;

                /*
                * 关键修复：
                * 第一关/普通 Nav 完成后，必须给上层 RaceOrder 一个完成信号。
                * 否则 Logic_RaceOrder 里的 Nav_Get_Mission_Status()==1 永远等不到，
                * 小车就会停在原地。
                */
                s_mission_status = 1;

                /*
                * 顺序完赛模式下，不允许 Nav_Control 内部直接 Return_Home_Start()。
                * 应该交给 Logic_RaceOrder：
                * STAGE1 DONE -> GO_CALIB -> CALIB -> RETURN_HOME。
                *
                * 如果还要保留旧自动识别模式的“Nav 完成后自动返航”，
                * 用 s_auto_return_on_stage_complete 控制。
                */
            #if 1
                if (s_auto_return_on_stage_complete && !s_is_explicit_mission) {
                    Return_Home_Start(RH_ZONE_AUTO);
                }
            #endif

                s_nav_state = FSM_IDLE;
                break;
            }

                /*
                 * 第一关的数量波动属于可恢复观测问题：不补目标、不猜 C 下方
                 * 的地面语义，也不把本帧送进多箱规划器。
                 */
                if (stage1_context && box_count != tgt_count) {
                    Nav_ObserveTriggerRecovery(
                        NAV_OBSERVE_TRIGGER_COUNT_MISMATCH,
                        box_count, tgt_count,
                        previous_box_count, previous_target_count);
                    break;
                }

                /*
                 * 正常推箱段后的第一张图若元素数量改变，先换观察位再确认。
                 * 恢复流程中的后续图不要求与前图数量相同；只要等量且能规划，
                 * FSM_PLAN 会直接采用，避免把 4/2 -> 4/4 的恢复帧再次否决。
                 */
                if (stage1_context && s_stage1_post_arrive_map &&
                    stage1_count_changed && !s_observe_relocate.active) {
                    Nav_ObserveTriggerRecovery(
                        NAV_OBSERVE_TRIGGER_COUNT_CHANGED,
                        box_count, tgt_count,
                        previous_box_count, previous_target_count);
                    break;
                }
                if (stage1_context) s_stage1_post_arrive_map = 0U;
 
                // ── 第 3 步：智能箱子-终点配对 ──
                s_p_box.row = -1;
                s_p_tgt.row = -1;
 
               // 科目三前置炸弹模式：只建立完整场景，不选择科目一/二的箱子任务。
                // 真正的爆破选择在 FSM_PLAN 中由 try_priority_bomb_opening() 完成。
                if (s_is_stage3_pre_bomb_mission && s_p_car.row != -1) {
                    s_use_multi_box_global = 0;
                    s_committed_box = (Point_t){-1, -1};
                    s_committed_tgt = (Point_t){-1, -1};
                    memcpy(s_algo_maze, s_base_algo_maze, sizeof(s_algo_maze));
                    s_p_box = (box_count > 0) ? all_boxes[0] : (Point_t){-1, -1};
                    // 仅用于通过 SYNC -> PLAN 的有效性检查；科目三不使用该目标。
                    s_p_tgt = s_p_car;
                    Debug_FSM_State("SYNC STAGE3",
                                    "前置爆破：逐颗确认安全收益炸弹，无候选后交回 AUTO 联合识别");
                }
               // 【新增拦截】：如果是第二关下发的强制任务，绝对信任，不瞎配对！
                else if (s_is_explicit_mission && s_p_car.row != -1) {
                    s_use_multi_box_global = 0;
                    s_p_tgt = s_committed_tgt; 
                    s_p_box = s_committed_box; 
                    
                    // 固定任务只允许精确匹配已提交坐标。任何坐标变化都必须
                    // 交回 Stage2 刷新核验，禁止在导航层改锁或选择邻近箱子。
                    int best_idx = -1;
                    
                    // Pass 1: 精确匹配（第二关坐标都是视觉确认过的网格点）
                    for (int i = 0; i < box_count; i++) {
                        if (all_boxes[i].row == s_committed_box.row &&
                            all_boxes[i].col == s_committed_box.col) {
                            best_idx = i;
                            break;
                        }
                    }
                    
                    if (best_idx >= 0) {
                        s_p_box = all_boxes[best_idx];
                    } else {
                        int nearest_idx = -1;
                        int nearest_dist = 9999;
                        char line[256];

                        for (int i = 0; i < box_count; i++) {
                            int d = abs(all_boxes[i].row - s_committed_box.row) +
                                    abs(all_boxes[i].col - s_committed_box.col);
                            if (d < nearest_dist) {
                                nearest_dist = d;
                                nearest_idx = i;
                            }
                        }

                        snprintf(line, sizeof(line),
                                 "[NAV_EXPLICIT_STALE]\r\n"
                                 "committed_box=(%02d,%02d)\r\n"
                                 "visible_boxes=%d\r\n"
                                 "nearest_visible_box=(%02d,%02d)\r\n"
                                 "distance=%d\r\n"
                                 "final_arrived=%u\r\n"
                                 "action=REJECT_STALE_COORDINATE\r\n",
                                 s_committed_box.row, s_committed_box.col,
                                 box_count,
                                 nearest_idx >= 0 ? all_boxes[nearest_idx].row : -1,
                                 nearest_idx >= 0 ? all_boxes[nearest_idx].col : -1,
                                 nearest_idx >= 0 ? nearest_dist : -1,
                                 (unsigned int)s_explicit_final_arrived);
                        WirelessUart_WriteString(line);
                        Nav_FailExplicitMission(
                            s_explicit_final_arrived ?
                                "FINAL_MAP_REJECTED_STALE_BOX" :
                                "VISIBLE_BOXES_DO_NOT_MATCH_COMMITTED_BOX");
                        return;
                    }
                    
                    s_committed_box = s_p_box; // 刷新锁定位

                    // 基础地图已把所有箱子视为障碍，仅放开当前强制任务箱子。
                    memcpy(s_algo_maze, s_base_algo_maze, sizeof(s_algo_maze));
                    if (!explicit_path_point_in_map(s_p_box)) {
                        Nav_FailExplicitMission("COMMITTED_BOX_OUT_OF_RANGE");
                        return;
                    }
                    for (uint8_t i = 0U; i < s_explicit_scene_block_count; i++) {
                        Point_t block = s_explicit_scene_blocks[i];
                        if (explicit_path_point_in_map(block)) {
                            s_algo_maze[block.row][block.col] = 2U;
                        }
                    }
                    s_algo_maze[s_p_box.row][s_p_box.col] = 0;
                    Nav_LogExplicitPlanningMaps();
                }
                // 科目一自由匹配：不再先锁死一组箱子-目标，
                // 而是把完整场景交给 Push-level 多箱全局规划器。
                else if (box_count > 0 && tgt_count > 0 && s_p_car.row != -1) {
                    s_use_multi_box_global = 1;
                    s_committed_box = (Point_t){-1, -1};
                    s_committed_tgt = (Point_t){-1, -1};
                    memcpy(s_algo_maze, s_base_algo_maze, sizeof(s_algo_maze));

                    // 仅作为进入 PLAN 状态的有效占位；真正的下一箱/下一推在 FSM_PLAN 中确定。
                    s_p_box = all_boxes[0];
                    s_p_tgt = all_targets[0];
                    Debug_FSM_State("SYNC GLOBAL", "启用多箱联合规划：自由分配目标并允许交错推箱");
                } else if (box_count == 0 && tgt_count > 0) {
                    s_use_multi_box_global = 0;
                    // 无箱子模式：直接导航去最近终点
                    // Debug_FSM_State("SYNC", "无箱子，直接寻路");
                    int best_dist = 9999;
                    for (int t = 0; t < tgt_count; t++) {
                        int d = abs(s_p_car.row - all_targets[t].row)
                              + abs(s_p_car.col - all_targets[t].col);
                        if (d < best_dist) {
                            best_dist = d;
                            s_p_tgt = all_targets[t];
                        }
                    }
                    s_committed_box.row = -1;
                    s_committed_tgt.row = -1;
                }
                // 3d. 兵器库按当前箱子距离排序（优先尝试最近炸弹）
                sort_bombs_for_current_box();
                s_try_bomb_idx = 0;
 
                // ── 第 4 步：状态转移 ──
                if (s_p_car.row != -1 && s_p_tgt.row != -1) {
                    Debug_FSM_State("SYNC -> PLAN", "规划");
 
                    // 里程计对齐（仅大偏差时）
                    float grid_x = GRID_ROW_TO_X_CM(s_p_car.row);
                    float grid_y = GRID_COL_TO_Y_CM(s_p_car.col);
                    float dx = grid_x - g_odom.x_cm;
                    float dy = grid_y - g_odom.y_cm;
                    if (sqrtf(dx*dx + dy*dy) > GRID_SIZE_CM) {
                        Debug_FSM_State("SYNC", "地图车辆位置与里程计冲突，本次不修改里程计");
                    }
 
                    s_nav_state = FSM_PLAN;
                } else {
                    Debug_FSM_State("SYNC -> IDLE", "视野丢失核心目标");
                    s_nav_state = FSM_IDLE;
                }
            } else {
                s_force_sync_from_latest = 0U;
                s_sync_use_cached_once = 0U;
                Nav_RequestFreshMapRecovery(
                    "地图快照不可用，主动请求新地图而不是消费一次性标志后失败");
            }
            break;
       }


        case FSM_CAR_DISAMBIG_START:
        {
            VisionRequest_StartResult_t start_result;
            char line[192];

            if ((int32_t)(g_sys_ms - s_wp_retry_due_ms) < 0) break;

            if (s_car_disambig_context == NAV_CAR_DISAMBIG_CONTEXT_NONE ||
                (s_car_disambig_odom_fallback ?
                    !explicit_path_point_in_map(s_car_candidates[0]) :
                    !Nav_CarCandidatePairIsAdjacent(s_car_candidates))) {
                Nav_CarDisambiguationFail("INVALID_DISAMBIG_CONTEXT");
                break;
            }
            if (s_car_disambig_attempt >= NAV_CAR_DISAMBIG_MAX_ATTEMPTS) {
                Nav_CarDisambiguationFail("POSITION_RETRY_EXHAUSTED");
                break;
            }

            /*
             * 这是一个全新的 VisionRequest 事务。其 response_baseline 在发送
             * 本次 P 请求时建立，因此 WAIT 只会领取本次请求之后产生的结果，
             * 不读取 VisionPosition 的历史缓存坐标。
             */
            start_result = VisionRequest_StartPositionAt(
                VISION_REQUEST_OWNER_NAV,
                (uint8_t)s_car_candidates[0].row,
                (uint8_t)s_car_candidates[0].col);

            if (start_result == VISION_REQUEST_START_ACCEPTED) {
                if (!s_car_disambig_odom_fallback &&
                    !VisionPosition_ThreeFrameAllowAlternateGrid(
                        (uint8_t)s_car_candidates[1].row,
                        (uint8_t)s_car_candidates[1].col)) {
                    (void)VisionRequest_Cancel(VISION_REQUEST_OWNER_NAV);
                    Nav_CarDisambiguationFail(
                        "POSITION_ALTERNATE_GRID_REJECTED");
                    break;
                }
                s_car_disambig_attempt++;
                snprintf(line, sizeof(line),
                         "[NAV_CAR_COORD_REQUEST] attempt=%u/%u "
                         "map_frame=%lu request_cell=(%02d,%02d)\r\n",
                         (unsigned int)s_car_disambig_attempt,
                         (unsigned int)NAV_CAR_DISAMBIG_MAX_ATTEMPTS,
                         (unsigned long)s_car_candidate_map_frame,
                         s_car_candidates[0].row,
                         s_car_candidates[0].col);
                WirelessUart_WriteString(line);
                s_nav_state = FSM_CAR_DISAMBIG_WAIT;
            } else {
                if (start_result == VISION_REQUEST_START_BUSY) {
                    s_wp_retry_due_ms = g_sys_ms + NAV_RECOVERY_RETRY_MS;
                    Debug_FSM_State("CAR DISAMBIG WAIT",
                                    "高精度坐标模块忙，等待后重试");
                } else {
                    Nav_CarDisambiguationRetryOrFail(
                        "POSITION_REQUEST_REJECTED");
                }
            }
            break;
        }


        case FSM_CAR_DISAMBIG_WAIT:
        {
            VisionRequest_Status_t status = VisionRequest_GetStatus();

            if (status == VISION_REQUEST_DONE) {
                VisionPosition_ThreeFrameResult_t result;
                float center0_x;
                float center0_y;
                float center1_x;
                float center1_y;
                float distance0;
                float distance1;
                float margin;
                Point_t selected;
                Nav_CarDisambigContext_t context;
                char line[256];

                if (!VisionRequest_TakePositionResult(
                        VISION_REQUEST_OWNER_NAV, &result)) {
                    (void)VisionRequest_Release(VISION_REQUEST_OWNER_NAV);
                    Nav_CarDisambiguationRetryOrFail(
                        "POSITION_RESULT_NOT_AVAILABLE");
                    break;
                }

                snprintf(line, sizeof(line),
                         "[NAV_CAR_VISION] attempt=%u/%u grid=(%.3f,%.3f) "
                         "cm=(%.2f,%.2f) samples=%u success=%u\r\n",
                         (unsigned int)s_car_disambig_attempt,
                         (unsigned int)NAV_CAR_DISAMBIG_MAX_ATTEMPTS,
                         result.final_x_grid, result.final_y_grid,
                         result.final_x_cm, result.final_y_cm,
                         (unsigned int)result.sample_count,
                         (unsigned int)result.success);
                WirelessUart_WriteString(line);

                if (result.success == 0U ||
                    isnan(result.final_x_cm) ||
                    isinf(result.final_x_cm) ||
                    isnan(result.final_y_cm) ||
                    isinf(result.final_y_cm) ||
                    result.final_x_cm < 0.0f ||
                    result.final_y_cm < 0.0f ||
                    result.final_x_cm >= (float)MAP_ROWS * GRID_SIZE_CM ||
                    result.final_y_cm >= (float)MAP_COLS * GRID_SIZE_CM) {
                    Nav_CarDisambiguationRetryOrFail(
                        "POSITION_RESULT_INVALID");
                    break;
                }

                if (s_car_disambig_odom_fallback) {
                    selected.row = (int8_t)result.final_grid_x;
                    selected.col = (int8_t)result.final_grid_y;
                    if (!explicit_path_point_in_map(selected)) {
                        Nav_CarDisambiguationRetryOrFail(
                            "POSITION_COARSE_GRID_INVALID");
                        break;
                    }
                    Odometry_Set_CM(result.final_x_cm, result.final_y_cm);
                    Nav_RecordCarResolution(s_car_candidate_map_frame,
                                            s_car_candidates, 1U, selected);
                    s_p_car = selected;
                    s_p_car_confirmed = 1U;
                    snprintf(line, sizeof(line),
                             "[NAV_CAR_SELECTED] source=FRESH_POSITION "
                             "map_frame=%lu attempt=%u cell=(%02d,%02d)\r\n",
                             (unsigned long)s_car_candidate_map_frame,
                             (unsigned int)s_car_disambig_attempt,
                             selected.row, selected.col);
                    // WirelessUart_WriteString(line);  // 比赛模式：关闭车辆选点详情。

                    context = s_car_disambig_context;
                    s_car_disambig_context =
                        NAV_CAR_DISAMBIG_CONTEXT_NONE;
                    s_car_disambig_attempt = 0U;
                    s_car_disambig_odom_fallback = 0U;
                    s_car_disambig_average_on_fail = 0U;
                    if (context == NAV_CAR_DISAMBIG_CONTEXT_SYNC) {
                        s_sync_use_confirmed_car_once = 1U;
                        s_sync_use_cached_once = 1U;
                        s_nav_state = FSM_SYNC;
                    } else if (context ==
                               NAV_CAR_DISAMBIG_CONTEXT_EXPLICIT_PATH) {
                        Nav_StartResolvedExplicitPath();
                    }
                    break;
                }

                center0_x = GRID_ROW_TO_X_CM(s_car_candidates[0].row);
                center0_y = GRID_COL_TO_Y_CM(s_car_candidates[0].col);
                center1_x = GRID_ROW_TO_X_CM(s_car_candidates[1].row);
                center1_y = GRID_COL_TO_Y_CM(s_car_candidates[1].col);
                distance0 = sqrtf(
                    (result.final_x_cm - center0_x) *
                    (result.final_x_cm - center0_x) +
                    (result.final_y_cm - center0_y) *
                    (result.final_y_cm - center0_y));
                distance1 = sqrtf(
                    (result.final_x_cm - center1_x) *
                    (result.final_x_cm - center1_x) +
                    (result.final_y_cm - center1_y) *
                    (result.final_y_cm - center1_y));
                margin = fabsf(distance0 - distance1);

                snprintf(line, sizeof(line),
                         "[NAV_CAR_DISTANCE] candidate0=(%02d,%02d) "
                         "center=(%.2f,%.2f) d0=%.2fcm candidate1=(%02d,%02d) "
                         "center=(%.2f,%.2f) d1=%.2fcm margin=%.2fcm\r\n",
                         s_car_candidates[0].row,
                         s_car_candidates[0].col,
                         center0_x, center0_y, distance0,
                         s_car_candidates[1].row,
                         s_car_candidates[1].col,
                         center1_x, center1_y, distance1, margin);
                WirelessUart_WriteString(line);

                if (distance0 > NAV_CAR_VISION_MAX_DISTANCE_CM &&
                    distance1 > NAV_CAR_VISION_MAX_DISTANCE_CM) {
                    Nav_CarDisambiguationRetryOrFail(
                        "VISION_TOO_FAR_FROM_BOTH_CANDIDATES");
                    break;
                }
                if (margin < NAV_CAR_VISION_MIN_MARGIN_CM) {
                    Nav_CarDisambiguationRetryOrFail(
                        "DISTANCE_MARGIN_TOO_SMALL");
                    break;
                }

                selected = (distance0 < distance1) ?
                           s_car_candidates[0] : s_car_candidates[1];
                Nav_RecordCarResolution(s_car_candidate_map_frame,
                                        s_car_candidates, 2U, selected);
                s_p_car = selected;
                s_p_car_confirmed = 1U;
                snprintf(line, sizeof(line),
                         "[NAV_CAR_SELECTED] source=FRESH_VISION "
                         "map_frame=%lu attempt=%u cell=(%02d,%02d)\r\n",
                         (unsigned long)s_car_candidate_map_frame,
                         (unsigned int)s_car_disambig_attempt,
                         selected.row, selected.col);
                // WirelessUart_WriteString(line);  // 比赛模式：关闭车辆选点详情。

                context = s_car_disambig_context;
                s_car_disambig_context = NAV_CAR_DISAMBIG_CONTEXT_NONE;
                s_car_disambig_attempt = 0U;
                s_car_disambig_odom_fallback = 0U;
                s_car_disambig_average_on_fail = 0U;

                if (context == NAV_CAR_DISAMBIG_CONTEXT_SYNC) {
                    /* 重读同一缓存地图，沿用原有箱子/目标/爆破解析流程。 */
                    s_sync_use_cached_once = 1U;
                    s_nav_state = FSM_SYNC;
                } else if (context ==
                           NAV_CAR_DISAMBIG_CONTEXT_EXPLICIT_PATH) {
                    Nav_StartResolvedExplicitPath();
                } else {
                    Nav_CarDisambiguationFail("UNKNOWN_RESUME_CONTEXT");
                }
            } else if (status == VISION_REQUEST_FAILED) {
                (void)VisionRequest_Release(VISION_REQUEST_OWNER_NAV);
                Nav_CarDisambiguationRetryOrFail(
                    "POSITION_REQUEST_FAILED");
            } else if (status == VISION_REQUEST_IDLE ||
                       VisionRequest_GetOwner() != VISION_REQUEST_OWNER_NAV ||
                       VisionRequest_GetType() != VISION_REQUEST_TYPE_POSITION) {
                Nav_CarDisambiguationRetryOrFail(
                    "POSITION_TRANSACTION_LOST");
            }
            break;
        }
        case FSM_OBSERVE_RELOCATE_PLAN:
        {
            PathResult_t full_path;
            Point_t goal = {-1, -1};
            int path_steps = 0;
            int turns = 0;
            bool reused_goal = false;
            char line[192];

            Move_Stop();
            Chassis_ClearTarget();

            if (!s_observe_relocate.active ||
                s_p_car_confirmed == 0U ||
                !explicit_path_point_in_map(s_p_car)) {
                Nav_RequestFreshMapRecovery(
                    "观察换位起点不可用，按当前位置重新获取地图");
                break;
            }

            snprintf(line, sizeof(line),
                     "[OBS_RELOCATE] search_start car=(%02d,%02d)\r\n",
                     s_p_car.row, s_p_car.col);
            WirelessUart_WriteString(line);

            if (s_observe_relocate.relocation_count >=
                NAV_OBSERVE_RELOCATE_MAX_ATTEMPTS) {
                snprintf(line, sizeof(line),
                         "[OBS_RELOCATE] attempts_exhausted=%u "
                         "action=REFRESH_MAP_THEN_CONFIRM_DEADLOCK\r\n",
                         (unsigned int)NAV_OBSERVE_RELOCATE_MAX_ATTEMPTS);
                WirelessUart_WriteString(line);
                if (!s_observe_relocate.deadlock_refresh_done) {
                    s_observe_relocate.deadlock_refresh_done = 1U;
                    Nav_RequestFreshMapRecovery(
                        "所有候选观察位已尝试，刷新地图后最终复核");
                } else {
                    Nav_WaypointProcessFail(
                        "稳定地图复核后仍无可达观察位");
                }
                break;
            }

            full_path = plan_nearest_observation_floor(
                s_local_map_snapshot,
                s_p_car,
                s_observe_relocate.tried,
                s_observe_relocate.tried_count,
                s_observe_relocate.last_departure,
                &goal,
                &path_steps,
                &turns,
                &reused_goal);

            if (!full_path.success) {
                if (full_path.status == PLAN_STATUS_NO_PATH) {
                    WirelessUart_WriteString(
                        "[OBS_RELOCATE] no_reachable_floor\r\n");
                    if (!s_observe_relocate.deadlock_refresh_done) {
                        s_observe_relocate.deadlock_refresh_done = 1U;
                        Nav_RequestFreshMapRecovery(
                            "四邻域观察位当前均不可达，刷新地图后复核");
                    } else {
                        Nav_WaypointProcessFail(
                            "稳定地图复核后四邻域观察位仍全部不可达");
                    }
                } else {
                    Nav_RequestFreshMapRecovery(
                        "观察换位规划输入或缓存异常，重建地图与规划上下文");
                }
                break;
            }

            s_global_path = extract_optimal_corners(full_path);
            if (!s_global_path.success || s_global_path.length < 2 ||
                !explicit_path_point_in_map(goal) ||
                s_local_map_snapshot[goal.row][goal.col] != '-' ||
                !observe_relocate_path_is_safe(
                    &s_global_path, 1, s_local_map_snapshot)) {
                Nav_RequestFreshMapRecovery(
                    "候选观察路径校验失败，按当前位置刷新地图并改选");
                break;
            }

            snprintf(line, sizeof(line),
                     "[OBS_RELOCATE] candidate=(%02d,%02d) "
                     "path_len=%d turns=%d reused=%u\r\n",
                     goal.row, goal.col, path_steps, turns,
                     reused_goal ? 1U : 0U);
            WirelessUart_WriteString(line);

            s_p_box = (Point_t){-1, -1};
            s_p_tgt = goal;
            s_committed_box = (Point_t){-1, -1};
            s_committed_tgt = (Point_t){-1, -1};
            s_global_segment_active = 0U;
            s_observe_relocate.path_active = 1U;
            s_observe_relocate.arrival_logged = 0U;
            s_observe_relocate.map_retry_pending = 0U;
            s_observe_relocate.last_departure = s_p_car;
            s_observe_relocate.last_target = goal;
            Nav_ObserveRememberPosition(goal);
            if (s_observe_relocate.relocation_count < 255U) {
                s_observe_relocate.relocation_count++;
            }
            snprintf(s_motivation_msg, sizeof(s_motivation_msg),
                     "观测脱离：普通行驶到(%d,%d)，步数%d/拐点%d",
                     goal.row, goal.col, path_steps, turns);

            snprintf(line, sizeof(line),
                     "[OBS_RELOCATE] moving target=(%02d,%02d)\r\n",
                     goal.row, goal.col);
            WirelessUart_WriteString(line);
            start_planned_path_execution();
            break;
        }


        // 3. 规划态
        case FSM_PLAN:
            /* 所有下层规划入口的最后一道门禁：禁止未唯一化的车辆格。 */
            if (s_p_car_confirmed == 0U ||
                !explicit_path_point_in_map(s_p_car)) {
                Nav_RequestFreshMapRecovery(
                    "规划入口车辆粗格失效，重新取图并执行坐标消歧");
                break;
            }

            // ---------- 科目三前置炸弹：逐颗确认并重规划，不触碰科目一/二推箱逻辑 ----------
            if (s_is_stage3_pre_bomb_mission) {
                if (s_bomb_count > 0 && try_priority_bomb_opening()) {
                    start_planned_path_execution();
                } else {
                    /* No candidate is a normal, bounded exit for Stage 3. */
                    Nav_BombSafeExitNoPlan(
                        "无其他安全或正收益爆破方案，进入联合识别");
                }
                break;
            }

            // ---------- 科目一自由匹配：多箱联合规划 ----------
            if (s_use_multi_box_global) {
                if (execute_multi_box_global_planning()) {
                    Nav_ObserveReplanSucceeded();
                    start_planned_path_execution();
                } else if (s_global_path.status == PLAN_STATUS_NODE_LIMIT) {
                    // 节点预算只代表“当前预算内没搜完”，不是地图无解。
                    // 为了保证比赛不中断，退回原来的单箱候选保底逻辑。
                    build_auto_pair_candidates(s_p_car);
                    if (prepare_auto_pair_candidate(0)) {
                        s_use_multi_box_global = 0;
                        Debug_FSM_State("GLOBAL FALLBACK",
                                        "多箱节点池耗尽，退回单箱候选继续执行");
                        s_nav_state = FSM_PLAN;
                    } else {
                        Nav_ObserveTriggerRecovery(
                            NAV_OBSERVE_TRIGGER_PLAN_NODE_LIMIT,
                            s_scene_box_count, s_scene_target_count,
                            s_stage1_last_box_count,
                            s_stage1_last_target_count);
                    }
                } else if (s_global_path.status ==
                           PLAN_STATUS_INVALID_INPUT) {
                    Nav_ObserveTriggerRecovery(
                        NAV_OBSERVE_TRIGGER_PLAN_INVALID_INPUT,
                        s_scene_box_count, s_scene_target_count,
                        s_stage1_last_box_count,
                        s_stage1_last_target_count);
                } else if (s_global_path.status == PLAN_STATUS_NO_PATH) {
                    Nav_ObserveTriggerRecovery(
                        NAV_OBSERVE_TRIGGER_PLAN_NO_PATH,
                        s_scene_box_count, s_scene_target_count,
                        s_stage1_last_box_count,
                        s_stage1_last_target_count);
                } else {
                    /* Planner buffers/input are software or snapshot
                     * anomalies, not proof of a physical deadlock. */
                    Nav_RequestFreshMapRecovery(
                        "多箱规划状态异常，刷新地图重建规划上下文");
                }
                break;
            }

            // ---------- 科目二显式一一对应 / 单箱保底 ----------
            // 科目三爆破已经在 AUTO 识别前完成；这里不再插入炸弹优先，
            // 避免科目二固定任务执行过程中反复改去推炸弹。
            if (s_nav_bomb_priority_enable &&
                s_bomb_count > 0 &&
                s_try_bomb_idx < s_bomb_count) {
                s_p_bomb = s_all_bombs[s_try_bomb_idx];
            } else {
                s_p_bomb.row = -1;
                s_p_bomb.col = -1;
            }

            if (execute_global_planning()) {
                Nav_ObserveReplanSucceeded();
                start_planned_path_execution();
            } else {
                if (s_try_bomb_idx < s_bomb_count - 1) {
                    s_try_bomb_idx++;
                    char msg[96];
                    sprintf(msg, "当前炸弹方案失败，切换到第 %d 顺位备用炸弹",
                            s_try_bomb_idx + 1);
                    Debug_FSM_State("PLAN INFO", msg);
                } else {
                    bool pair_retryable = !s_is_explicit_mission &&
                        (s_global_path.status == PLAN_STATUS_NO_PATH ||
                         s_global_path.status == PLAN_STATUS_NODE_LIMIT);

                    int failed_candidate_no = s_pair_candidate_idx + 1;
                    PlanStatus_t failed_status = s_global_path.status;
                    if (pair_retryable &&
                        prepare_auto_pair_candidate(s_pair_candidate_idx + 1)) {
                        char msg[128];
                        sprintf(msg,
                                "候选%d/%d失败(%s)，改试箱子(%d,%d)->终点(%d,%d)",
                                failed_candidate_no,
                                s_pair_candidate_count,
                                failed_status == PLAN_STATUS_NODE_LIMIT ? "节点上限" : "无路",
                                s_p_box.row, s_p_box.col,
                                s_p_tgt.row, s_p_tgt.col);
                        Debug_FSM_State("PLAN RETRY", msg);
                        s_nav_state = FSM_PLAN;
                    } else {
                        if (Nav_ObserveIsStage1Context() &&
                            (failed_status == PLAN_STATUS_NO_PATH ||
                             failed_status == PLAN_STATUS_NODE_LIMIT ||
                             failed_status == PLAN_STATUS_INVALID_INPUT)) {
                            Nav_ObserveTrigger_t trigger =
                                (failed_status == PLAN_STATUS_INVALID_INPUT) ?
                                    NAV_OBSERVE_TRIGGER_PLAN_INVALID_INPUT :
                                (failed_status == PLAN_STATUS_NODE_LIMIT) ?
                                    NAV_OBSERVE_TRIGGER_PLAN_NODE_LIMIT :
                                    NAV_OBSERVE_TRIGGER_PLAN_NO_PATH;
                            Nav_ObserveTriggerRecovery(
                                trigger,
                                s_scene_box_count, s_scene_target_count,
                                s_stage1_last_box_count,
                                s_stage1_last_target_count);
                        } else {
                            /* A Stage2/3 NO_PATH is a scheduler result, not a
                             * completed physical action.  Return it at once so
                             * the high layer can try another confirmed pair;
                             * do not multiply it by two navigation map refreshes. */
                            if (s_is_explicit_mission &&
                                failed_status == PLAN_STATUS_NO_PATH) {
                                s_last_explicit_no_path = 1U;
                                WirelessUart_WriteString(
                                    "[NAV_EXPLICIT_NO_PATH] action=DEFER_PAIR_NO_RESULT_MAP\r\n");
                                Nav_WaypointProcessFail("EXPLICIT_NO_PATH");
                            } else {
                                Nav_RequestFreshMapRecovery(
                                    "锁定配对规划出现非物理异常，刷新上下文重试");
                            }
                        }
                    }
                }
            }
            break;

        // 4. 切换态：下发物理坐标
        case FSM_SWITCH:
            if (s_target_idx < s_global_path.length) {
                // 提取网格坐标
                int tgt_r = s_global_path.points[s_target_idx].row;
                int tgt_c = s_global_path.points[s_target_idx].col;

                // ===== 【核心修复 1：中间点锁轴防弧线，终点解销保精度】 =====
                // 结合 A* 提取的纯正交拐点，判断当前段是横走还是竖走
                if (s_target_idx > 0 && s_target_idx < s_global_path.length - 1) {
                    // 中间航点：强行锁轴，走绝对直线（无视漂移，消灭弧线）
                    int prev_r = s_global_path.points[s_target_idx - 1].row;
                    int prev_c = s_global_path.points[s_target_idx - 1].col;
                    if (tgt_r != prev_r && tgt_c == prev_c) {
                        g_pos_locked_axis = 1; // 锁X：只走行
                    }
                    else if (tgt_r == prev_r && tgt_c != prev_c) {
                        g_pos_locked_axis = 2; // 锁Y：只走列
                    }
                    else {
                        g_pos_locked_axis = 0; // 兜底
                    }
                }
                else {
                    // 【关键】：最后一个航点必须恢复全向 2D 闭环！
                    // 保证最终坐标点绝对精准，方便视觉锚定和机械臂抓取
                    g_pos_locked_axis = 0;
                }
                // ==========================================================
                
                // 转换为物理坐标
                float tgt_x = GRID_ROW_TO_X_CM(tgt_r);
                float tgt_y = GRID_COL_TO_Y_CM(tgt_c);

                if (Debug_Is_Channel_Open(DBG_CH_FSM)) {
                    char dbg[192];
                    const char *lock_text = (g_pos_locked_axis == 1) ? " 锁X" :
                                            (g_pos_locked_axis == 2) ? " 锁Y" : "";
                    snprintf(dbg, sizeof(dbg),
                             "[导]前往%s%d/%d | 格(%02d,%02d) 目标(%.2f,%.2f) 实际(%.2f,%.2f)%s\r\n",
                             (s_target_idx == s_global_path.length - 1) ? "终点" : "航点",
                             s_target_idx + 1, s_global_path.length,
                             tgt_r, tgt_c, tgt_x, tgt_y,
                             g_odom.x_cm, g_odom.y_cm, lock_text);
                    Debug_Nav_Message(dbg);
                }
                s_waiting_slow_logged = 0U;

                Nav_AlignStartSegmentRuntime(s_target_idx);
                Move_To_WithMinSpeed(tgt_x, tgt_y); // 触发带最低速度限制的底层物理闭环
                
                s_nav_state = FSM_TRACK;
            } else {
                Debug_FSM_State("SWITCH -> IDLE", "任务完全执行完毕！");
                Move_Stop();
                Nav_AlignModel_OnPathCancelled();
                s_align_runtime_active = 0U;
                s_nav_state = FSM_IDLE;
            }
            break;


    // 5. 追踪态
        case FSM_TRACK:
            {
                // ====== 重规划冷却机制 ======
                static uint32_t s_track_enter_ms = 0;
                static uint8_t  s_track_just_entered = 1;
                
                if (s_track_just_entered) {
                    s_track_enter_ms = g_sys_ms;
                    s_track_just_entered = 0;
                }

                Nav_AlignUpdateSegmentRuntime();

                // AUTO 观测路线运行中也要做实体复核。旧版在 explicit path 模式
                // 完全忽略地图更新，若初始快照漏掉相邻箱子就会一直顶过去。
                if ((s_is_explicit_path_mode ||
                     s_observe_relocate.path_active) &&
                    g_map_state.is_valid) {
                    char live_map[MAP_ROWS][MAP_COLS];
                    uint8_t path_safe = 1U;
                    if (Map_Get_Snapshot(live_map) == 1) {
                        path_safe = s_observe_relocate.path_active ?
                            (observe_relocate_path_is_safe(
                                &s_global_path, s_target_idx, live_map) ?
                                1U : 0U) :
                            (explicit_path_remaining_is_safe(
                                &s_global_path, s_target_idx, live_map) ?
                                1U : 0U);
                    }
                    if (!path_safe) {
                        Move_Stop();
                        if (s_observe_relocate.path_active) {
                            WirelessUart_WriteString(
                                "[OBS_RELOCATE] runtime_path_unsafe\r\n");
                            Nav_RequestFreshMapRecovery(
                                "运行中的观察路径被新障碍阻断，原地刷新地图并改选观察位");
                        } else {
                            Nav_RequestFreshMapRecovery(
                                "运行路径与最新地图冲突，原地刷新地图后重规划");
                        }
                        s_track_just_entered = 1;
                        break;
                    }
                }

                /* Bomb safety is independent from ordinary map-change
                 * replanning and remains enabled throughout TRACK. */
                if (Nav_BombRuntimeSafetyCheck()) {
                    s_track_just_entered = 1U;
                    break;
                }

                // 只有跑满 500ms 且确实有新地图时才检查
                if ((g_sys_ms - s_track_enter_ms >= 500) && check_need_replan()) {
                    char reason[160];
                    if (s_replan_reason == NAV_REPLAN_REASON_BOX_MISSING) {
                        snprintf(reason, sizeof(reason),
                                 "重新规划：原箱子格(%02d,%02d)不再可见",
                                 s_replan_from.row, s_replan_from.col);
                    } else if (s_replan_reason == NAV_REPLAN_REASON_TARGET_MOVED) {
                        snprintf(reason, sizeof(reason),
                                 "重新规划：目标由格(%02d,%02d)变为格(%02d,%02d)",
                                 s_replan_from.row, s_replan_from.col,
                                 s_replan_to.row, s_replan_to.col);
                    } else if (s_replan_reason == NAV_REPLAN_REASON_BOX_COUNT) {
                        snprintf(reason, sizeof(reason),
                                 "重新规划：箱子数量由%d变为%d",
                                 s_replan_old_count, s_replan_new_count);
                    } else {
                        snprintf(reason, sizeof(reason), "重新规划：当前路径与新地图不一致");
                    }
                    Debug_FSM_State("TRACK -> SYNC", reason);
                    Nav_AlignModel_OnPathCancelled();
                    s_align_runtime_active = 0U;
                    s_nav_state = FSM_SYNC;
                    s_track_just_entered = 1;
                    break;
                }

                // 获取当前目标的物理坐标
                float tgt_x = GRID_ROW_TO_X_CM(s_global_path.points[s_target_idx].row);
                float tgt_y = GRID_COL_TO_Y_CM(s_global_path.points[s_target_idx].col);
                float err_x = tgt_x - g_odom.x_cm;
                float err_y = tgt_y - g_odom.y_cm;

                // ===== 【核心修复 2：状态机同步降维，彻底解决卡死和鬼畜】 =====
                float dist;
                if (g_pos_locked_axis == 1) {
                    dist = fabsf(err_x);
                }
                else if (g_pos_locked_axis == 2) {
                    dist = fabsf(err_y);
                }
                else {
                    dist = sqrtf(err_x * err_x + err_y * err_y);
                }
                // ==========================================================
   

                static uint32_t last_print = 0;
                if (g_sys_ms - last_print >= 500) {
                    Debug_FSM_Track(s_target_idx + 1, s_global_path.length,
                                    g_odom.x_cm, g_odom.y_cm, tgt_x, tgt_y);
                    last_print = g_sys_ms;
                }

                if (s_target_idx == s_global_path.length - 1) {

                        /* 最终 ARRIVE 点 */
                        if (dist <= g_pos_param.dist_tolerance) {

                            if (Debug_Is_Channel_Open(DBG_CH_FSM)) {
                                char dbg[192];
                                snprintf(dbg, sizeof(dbg),
                                         "[导]到达终点%d/%d | 格(%02d,%02d) 实际(%.2f,%.2f) 差(%.2f,%.2f)\r\n",
                                         s_target_idx + 1, s_global_path.length,
                                         s_global_path.points[s_target_idx].row,
                                         s_global_path.points[s_target_idx].col,
                                         g_odom.x_cm, g_odom.y_cm, err_x, err_y);
                                Debug_Nav_Message(dbg);
                            }

                            /*
                            * 爆破任务先丢弃当前旧地图。
                            * 新地图将在爆破等待期后主动请求。
                            */
                            if (s_is_bomb_mission &&
                                !Nav_IsCurrentTargetVisionBlacklisted()) {
                                Nav_ClearMapForFreshRequest();

                                s_bomb_map_clean_done = 0U;
                                s_bomb_ctx.waiting_result_map = 1U;
                            }

                            Nav_BeginWaypointProcess();

                            s_track_just_entered = 1U;
                        }
                    }
                else {
                    // ===== 中间拐点：严格精确到达后切换 =====
                    if (dist <= g_pos_param.dist_tolerance) {

                        // 【核心修复：智能识别 90 度拐角】
                        bool is_turn = false;
                        if (s_target_idx > 0 && s_target_idx < s_global_path.length - 1) {
                            int prev_r = s_global_path.points[s_target_idx - 1].row;
                            int prev_c = s_global_path.points[s_target_idx - 1].col;
                            int next_r = s_global_path.points[s_target_idx + 1].row;
                            int next_c = s_global_path.points[s_target_idx + 1].col;

                            // 如果上一个点到下一个点，行和列都不一样，说明当前点是个直角弯
                            if (prev_r != next_r && prev_c != next_c) {
                                is_turn = true;
                            }
                        }

                        // 估算底盘当前的物理总轮速大小
                        float current_v_sum = fabsf(info_lf.current_speed) + fabsf(info_rf.current_speed) +
                            fabsf(info_lb.current_speed) + fabsf(info_rb.current_speed);

                        // 【核心拦截】：直线直接切点保持高速；拐角必须等车速降下来再切，斩断弧线残余！
                        if (!is_turn || current_v_sum < 15.0f) {

                        if (Debug_Is_Channel_Open(DBG_CH_FSM)) {
                            char dbg[192];
                            snprintf(dbg, sizeof(dbg),
                                     "[导]到达航点%d/%d | 格(%02d,%02d) 实际(%.2f,%.2f) 差(%.2f,%.2f)\r\n",
                                     s_target_idx + 1, s_global_path.length,
                                     s_global_path.points[s_target_idx].row,
                                     s_global_path.points[s_target_idx].col,
                                     g_odom.x_cm, g_odom.y_cm, err_x, err_y);
                            Debug_Nav_Message(dbg);
                        }

                        /*
                        * 不能在这里 s_target_idx++。
                        * 等视觉判断、微调和里程计校准完成后再增加。
                        */
                        if (Nav_ShouldUseAlignModelForCurrentStage()) {
                            Nav_AlignDecisionResult_t align_decision =
                                Nav_AlignModel_EvaluateWaypoint(s_target_idx);
                            if (align_decision.decision ==
                                NAV_ALIGN_DECISION_PASS_FORCE_NEXT) {
                                Nav_PassWaypointWithoutAlign();
                            } else {
                                Nav_BeginWaypointProcess();
                            }
                        } else {
                            /*
                             * 第二关及以后：所有中间拐点都是对标点，
                             * 直接进入视觉判断/微调闭环，不再询问模型是否跳过。
                             */
                            Nav_BeginWaypointProcess();
                        }

                        s_track_just_entered = 1U;
                    } else if (!s_waiting_slow_logged &&
                               Debug_Is_Channel_Open(DBG_CH_FSM)) {
                        char dbg[128];
                        snprintf(dbg, sizeof(dbg),
                                 "[导]等待降速 | 航点%d/%d 轮速和%.1f>15.0\r\n",
                                 s_target_idx + 1, s_global_path.length,
                                 current_v_sum);
                        Debug_Nav_Message(dbg);
                        s_waiting_slow_logged = 1U;
                    }
                    }
                }
            }
            break;

            /*
 * ============================================================
 * 每个航点：启动三帧视觉居中判断
 * ============================================================
 */
case FSM_WP_JUDGE_START:
{
    FineAdjust_JudgeStartResult_t start_result;

    if (Nav_IsCurrentTargetVisionBlacklisted()) {
        Nav_HandleVisionBlacklistWaypoint();
        break;
    }

    if ((int32_t)(g_sys_ms - s_wp_retry_due_ms) < 0) break;

    start_result = FineAdjust_JudgeStart(
        FA_JUDGE_CALLER_NAV,
        (int)s_wp_target_row,
        (int)s_wp_target_col);

    if (start_result ==
        FA_JUDGE_START_ACCEPTED) {

        Debug_FSM_State(
            "WP_JUDGE_START -> WAIT",
            "三帧坐标判断已启动");

        s_nav_state = FSM_WP_JUDGE_WAIT;
    } else {
        s_wp_retry_due_ms = g_sys_ms + NAV_RECOVERY_RETRY_MS;
        Debug_FSM_State(
            "WP_JUDGE_START WAIT",
            "视觉判断模块忙或拒绝启动，等待后重试，不判任务失败");
    }

    break;
}


/*
 * ============================================================
 * 等待视觉判断结果
 * ============================================================
 */
case FSM_WP_JUDGE_WAIT:
{
    FineAdjust_JudgeState_t judge_state;

    if (Nav_IsCurrentTargetVisionBlacklisted()) {
        Nav_HandleVisionBlacklistWaypoint();
        break;
    }

    judge_state =
        FineAdjust_JudgeGetState();

    if (judge_state != FA_JUDGE_STATE_DONE &&
        judge_state != FA_JUDGE_STATE_FAILED) {

        break;
    }

    if (!FineAdjust_JudgeTakeResult(
            FA_JUDGE_CALLER_NAV,
            &s_wp_judge_result)) {
        FineAdjust_Reset();
        if (s_wp_component_retry_count++ == 0U) {
            s_wp_retry_due_ms = g_sys_ms + NAV_RECOVERY_RETRY_MS;
            s_nav_state = FSM_WP_JUDGE_START;
        } else {
            s_wp_component_retry_count = 0U;
            Nav_ContinueWaypointWithoutVisual(
                "视觉判断结果连续无法领取，保留里程计");
        }
        break;
    }
    s_wp_component_retry_count = 0U;

    /*
     * Capture model validation at the first valid fused coordinate, before
     * any FineMove changes odometry or position.  The model ignores later
     * re-judge rounds for the same waypoint.
     */
    if (s_wp_judge_result.result != FA_JUDGE_REQUEST_FAILED &&
        !isnan(s_wp_judge_result.visual_x_cm) &&
        !isinf(s_wp_judge_result.visual_x_cm) &&
        !isnan(s_wp_judge_result.visual_y_cm) &&
        !isinf(s_wp_judge_result.visual_y_cm)) {
        float verify_odom_x;
        float verify_odom_y;
        __disable_irq();
        verify_odom_x = g_odom.x_cm;
        verify_odom_y = g_odom.y_cm;
        __enable_irq();
        Nav_AlignModel_OnFirstVisual(
            s_target_idx,
            verify_odom_x,
            verify_odom_y,
            s_wp_judge_result.visual_x_cm,
            s_wp_judge_result.visual_y_cm);
    }

    if (Nav_CheckFineVisualDivergence()) {
        WirelessUart_WriteString(
            "[NAV_DEGRADE] VISUAL_ODOM_DIVERGENCE："
            "停止当前视觉微调，跳过里程计视觉校准并继续导航\r\n");

        /*
        * 当前航点视觉闭环不可信。
        * 只标记本次对标失败，不能将整个导航任务判失败。
        */
        Nav_AlignModel_OnAlignFailed(s_target_idx);

        /*
        * 禁止用当前可疑视觉坐标校准里程计。
        */
        s_wp_visual_odom_divergence_count = 0U;
        s_wp_move_needs_visual_check = 0U;

        if (s_wp_is_final) {
            /*
            * 最终航点：直接请求新地图。
            * 后续由地图和规划器判断任务是否完成或需要重规划。
            */
            Debug_FSM_State(
                "WP_DIVERGENCE -> MAP_START",
                "视觉微调发散，跳过视觉校准并继续获取新地图");

            s_nav_state = FSM_ARRIVE_MAP_START;
        } else {
            /*
            * 中间航点：跳过本次视觉校准，继续下一航点。
            */
            Debug_FSM_State(
                "WP_DIVERGENCE -> SWITCH",
                "视觉微调发散，跳过当前航点对标并继续导航");

            s_target_idx++;

            if (s_target_idx < s_global_path.length) {
                s_nav_state = FSM_SWITCH;
            } else {
                /*
                * 正常情况下不会到这里，仅防止索引异常。
                */
                s_nav_state = FSM_ARRIVE_MAP_START;
            }
        }

        break;
    }

    switch (s_wp_judge_result.result) {

    case FA_JUDGE_NO_ADJUST:

        /*
         * 最新视觉结果确认在目标格中心容差内。
         * 进入里程计校准。
         */
        {
            char message[160];
            snprintf(message, sizeof(message),
                     "视觉已居中 | 坐标(%.2f,%.2f)，校准里程计",
                     s_wp_judge_result.visual_x_cm,
                     s_wp_judge_result.visual_y_cm);
            Debug_FSM_State("WP_JUDGE -> ODOM_CALIB", message);
        }

        s_nav_state = FSM_WP_ODOM_CALIB;
        break;


    case FA_JUDGE_NEED_ADJUST:

        if (s_wp_fine_rounds >=
            NAV_FINE_MAX_ROUNDS) {
            Nav_ContinueWaypointWithoutVisual(
                "FineMove达到5次仍未居中，信任里程计继续");
            break;
        }

        {
            char message[160];
            snprintf(message, sizeof(message),
                     "未居中 | 差(%.2f,%.2f)cm，开始第%u次微调",
                     s_wp_judge_result.error_x_cm,
                     s_wp_judge_result.error_y_cm,
                     (unsigned int)(s_wp_fine_rounds + 1U));
            Debug_FSM_State("WP_JUDGE -> MOVE_START", message);
        }

        s_nav_state = FSM_WP_MOVE_START;
        break;


    case FA_JUDGE_TARGET_MISMATCH:

        /*
         * 视觉判断认为车辆不在计划航点所属格。
         * 禁止按照旧误差盲目移动。
         */
        Nav_RequestFreshMapRecovery(
            "视觉所属格与当前计划航点不匹配，按视觉/新地图重定位");
        break;


    case FA_JUDGE_REQUEST_FAILED:
default:

    /*
     * 已经尝试过本航点的视觉判断，
     * 但OpenART没有返回合法坐标。
     *
     * 不把一次视觉不可用升级为整场导航失败。
     */
    Nav_AlignModel_OnAlignFailed(s_target_idx);
    if (!s_wp_is_final) {

        Debug_FSM_State(
            "WP_JUDGE FAIL -> SWITCH",
            "中间航点视觉不可用，"
            "跳过微调和里程计校准，继续下一航点");

        s_target_idx++;

        if (s_target_idx <
            s_global_path.length) {

            s_nav_state = FSM_SWITCH;
        } else {
            Nav_RequestFreshMapRecovery(
                "视觉失败后航点索引异常，刷新地图重建路径");
        }

    } else {

        Debug_FSM_State(
            "WP_JUDGE FAIL -> MAP_START",
            "ARRIVE视觉坐标不可用，"
            "跳过微调和里程计校准，继续请求地图");

        /*
         * 仍使用当前计划航点作为地图请求格点。
         * 此时车辆里程计已经接近该航点。
         */
        s_nav_state =
            FSM_ARRIVE_MAP_START;
    }
}

    break;
}


/*
 * ============================================================
 * 根据视觉误差启动一次 FineMove
 * ============================================================
 */
case FSM_WP_MOVE_START:
{
    FineMove_Command_t command;
    FineMove_StartResult_t start_result;

    if (Nav_IsCurrentTargetVisionBlacklisted()) {
        Nav_HandleVisionBlacklistWaypoint();
        break;
    }

    command.target_row =
        s_wp_target_row;

    command.target_col =
        s_wp_target_col;

    command.delta_x_cm =
        s_wp_judge_result.error_x_cm;

    command.delta_y_cm =
        s_wp_judge_result.error_y_cm;

    start_result = FineMove_Start(
        FINE_MOVE_OWNER_NAV,
        &command);

    if (start_result ==
        FINE_MOVE_START_ACCEPTED) {

        s_wp_fine_rounds++;
        s_wp_visual_before_result = s_wp_judge_result;
        s_wp_visual_before_error_cm = s_wp_judge_result.distance_cm;

        Debug_FSM_State(
            "WP_MOVE_START -> WAIT",
            "控制微调已经启动");

        s_nav_state = FSM_WP_MOVE_WAIT;
    } else {
        if (start_result == FINE_MOVE_START_BUSY) {
            s_wp_retry_due_ms = g_sys_ms + NAV_RECOVERY_RETRY_MS;
            Debug_FSM_State("WP_MOVE_START WAIT",
                            "FineMove忙，等待后重试");
        } else {
            Nav_ContinueWaypointWithoutVisual(
                "FineMove参数或运行条件拒绝，跳过视觉校准");
        }
    }

    break;
}


/*
 * ============================================================
 * 等待 FineMove 完成
 * ============================================================
 */
case FSM_WP_MOVE_WAIT:
{
    FineMove_State_t move_state;

    if (Nav_IsCurrentTargetVisionBlacklisted()) {
        Nav_HandleVisionBlacklistWaypoint();
        break;
    }

    move_state = FineMove_GetState();

    if (move_state != FINE_MOVE_STATE_DONE &&
        move_state != FINE_MOVE_STATE_FAILED) {

        break;
    }

    if (!FineMove_TakeResult(
            FINE_MOVE_OWNER_NAV,
            &s_wp_move_result)) {
        Nav_ContinueWaypointWithoutVisual(
            "无法领取FineMove结果，结果未知且不写视觉里程");
        break;
    }

    if (!s_wp_move_result.success) {
        if (s_wp_fine_rounds < NAV_FINE_MAX_ROUNDS) {
            s_wp_retry_due_ms = g_sys_ms + NAV_RECOVERY_RETRY_MS;
            s_nav_state = FSM_WP_JUDGE_START;
        } else {
            Nav_ContinueWaypointWithoutVisual(
                "FineMove执行失败且达到尝试上限，保留里程计");
        }
        break;
    }

    s_wp_move_needs_visual_check = 1U;

    /*
     * 里程计相对运动完成，不代表视觉已经居中。
     * 必须重新获取三帧坐标并判断。
     *
     * FineAdjust_JudgeStart 内部会按 FA_JUDGE_SETTLE_MS 重新稳定等待
     * （当前为100ms）。
     */
    {
        char message[96];
        snprintf(message, sizeof(message), "第%u次微调完成，重新确认",
                 (unsigned int)s_wp_fine_rounds);
        Debug_FSM_State("WP_MOVE -> JUDGE_START", message);
    }

    s_nav_state = FSM_WP_JUDGE_START;

    break;
}


/*
 * ============================================================
 * 使用最新 NO_ADJUST 视觉坐标校准里程计
 * ============================================================
 */
case FSM_WP_ODOM_CALIB:
{
    float old_x_cm;
    float old_y_cm;
    float final_x_cm;
    float final_y_cm;
    char dbg[192];
    char rounds_text[32] = "";

    if (Nav_IsCurrentTargetVisionBlacklisted()) {
        Nav_HandleVisionBlacklistWaypoint();
        break;
    }

    if (s_wp_judge_result.result !=
            FA_JUDGE_NO_ADJUST ||
        s_wp_judge_result.visual_row !=
            s_wp_target_row ||
        s_wp_judge_result.visual_col !=
            s_wp_target_col ||
        isnan(s_wp_judge_result.visual_x_cm) ||
        isinf(s_wp_judge_result.visual_x_cm) ||
        isnan(s_wp_judge_result.visual_y_cm) ||
        isinf(s_wp_judge_result.visual_y_cm)) {

        Nav_ContinueWaypointWithoutVisual(
            "视觉坐标非法，跳过本次里程计校准");
        break;
    }

    Move_Stop();

    __disable_irq();

    old_x_cm = g_odom.x_cm;
    old_y_cm = g_odom.y_cm;

    __enable_irq();

    /*
     * 写入最终视觉实际坐标，不是强行写成格子中心。
     */
    Odometry_Set_CM(
        s_wp_judge_result.visual_x_cm,
        s_wp_judge_result.visual_y_cm);

    Nav_AlignModel_OnAlignSuccess(
        s_target_idx,
        old_x_cm,
        old_y_cm,
        s_wp_judge_result.visual_x_cm,
        s_wp_judge_result.visual_y_cm);

    __disable_irq();

    final_x_cm = g_odom.x_cm;
    final_y_cm = g_odom.y_cm;

    __enable_irq();

    if (s_wp_fine_rounds != 0U) {
        snprintf(rounds_text, sizeof(rounds_text), "微调%u次 ",
                 (unsigned int)s_wp_fine_rounds);
    }
    snprintf(dbg, sizeof(dbg),
        "[导]%s%d/%d 格(%02u,%02u)确认完成 | %s里程(%.2f,%.2f)→(%.2f,%.2f)\r\n",
        s_wp_is_final ? "终点" : "航点",
        s_target_idx + 1,
        s_global_path.length,
        (unsigned int)s_wp_target_row,
        (unsigned int)s_wp_target_col,
        rounds_text,
        old_x_cm,
        old_y_cm,
        final_x_cm,
        final_y_cm);

    // Debug_Nav_Message(dbg);  // 比赛模式：关闭逐航点/终点确认详情。

    if (!s_wp_is_final) {

        /*
         * 普通中间航点：
         * 校准完成后才允许切到下一个航点。
         */
        s_target_idx++;

        s_nav_state = FSM_SWITCH;

    } else if (s_is_explicit_mission && !s_is_bomb_mission) {

        /*
         * 固定配对的底层职责到此结束：这里只报告规划路径已经执行到末端。
         * 当前配对箱子是否已从全场永久消失，统一由 Stage2 重新主动获取
         * 的一轮三帧地图确认；目标格字符和可见目标数不参与成功硬判定。
         */
        Nav_ReportExplicitMotionFinished("MOTION_FINISHED_PENDING_REVIEW");

    } else if (s_observe_relocate.path_active) {

        Nav_ObserveRelocateArrived();
        Debug_FSM_State(
            "WP_ODOM -> OBS_MAP_START",
            "观测脱离终点确认完成，停车并重新获取地图");
        s_nav_state = FSM_OBSERVE_RELOCATE_MAP_START;

    } else if (s_is_bomb_mission) {

        /*
         * 爆破 ARRIVE：
         * 不能立刻拍地图，保留原来的爆破等待期。
         * 到达合适时间后，FSM_ARRIVE 会主动发起地图请求。
         */
        Debug_FSM_State(
            "WP_ODOM -> ARRIVE",
            "爆破航点确认完成，等待场景稳定后获取地图");

        s_nav_state = FSM_ARRIVE;

    } else {

        /*
         * 普通 ARRIVE：
         * 立即主动获取三帧地图。
         */
        Debug_FSM_State("WP_ODOM -> MAP_START", "终点确认，获取新地图");

        s_nav_state = FSM_ARRIVE_MAP_START;
    }

    break;
}


/*
 * ============================================================
 * 观测脱离终点：重新获取地图
 * ============================================================
 */
case FSM_OBSERVE_RELOCATE_MAP_START:
{
    VisionRequest_StartResult_t start_result;

    Move_Stop();
    Chassis_ClearTarget();
    if (!s_observe_relocate.active ||
        !explicit_path_point_in_map(s_observe_relocate.last_target)) {
        Nav_RequestFreshMapRecovery(
            "观察换位地图请求上下文失效，改用当前位置或0205");
        break;
    }

    s_wp_target_row = (uint8_t)s_observe_relocate.last_target.row;
    s_wp_target_col = (uint8_t)s_observe_relocate.last_target.col;
    Nav_ClearMapForFreshRequest();
    start_result = VisionRequest_StartMapAt(
        VISION_REQUEST_OWNER_NAV,
        s_wp_target_row,
        s_wp_target_col);

    if (start_result == VISION_REQUEST_START_ACCEPTED) {
        s_observe_relocate.map_retry_pending = 0U;
        WirelessUart_WriteString(
            "[OBS_RELOCATE] request_new_map\r\n");
        s_nav_state = FSM_OBSERVE_RELOCATE_MAP_WAIT;
    } else if (start_result == VISION_REQUEST_START_BUSY) {
        /* Busy does not consume the retry budget. */
        s_observe_relocate.map_retry_pending = 1U;
        s_observe_relocate.map_retry_due_ms =
            g_sys_ms + NAV_OBSERVE_MAP_RETRY_MS;
        s_mission_status = 0;
        s_nav_state = FSM_OBSERVE_RELOCATE_HOLD;
        WirelessUart_WriteString(
            "[OBS_RELOCATE] map_request_busy_wait\r\n");
    } else {
        Nav_ObserveScheduleMapRetry(
            "MAP_REQUEST_REJECTED");
    }
    break;
}

case FSM_OBSERVE_RELOCATE_MAP_WAIT:
{
    VisionRequest_Status_t status = VisionRequest_GetStatus();

    Move_Stop();
    if (status == VISION_REQUEST_DONE) {
        if (!VisionRequest_TakeMapResult(
                VISION_REQUEST_OWNER_NAV, &s_arrive_map_result)) {
            (void)VisionRequest_Release(VISION_REQUEST_OWNER_NAV);
            Nav_ObserveScheduleMapRetry("MAP_RESULT_NOT_AVAILABLE");
            break;
        }
        if (!Nav_PublishArriveMap(&s_arrive_map_result)) {
            Nav_ObserveScheduleMapRetry("MAP_RESULT_INVALID");
            break;
        }

        s_observe_relocate.path_active = 0U;
        s_observe_relocate.map_retry_pending = 0U;
        s_observe_relocate.map_retry_count = 0U;
        Debug_FSM_State("OBS_MAP -> SYNC",
                        "新地图获取完成，返回正常解析与多箱规划");
        s_nav_state = FSM_SYNC;
    } else if (status == VISION_REQUEST_FAILED) {
        (void)VisionRequest_Release(VISION_REQUEST_OWNER_NAV);
        Nav_ObserveScheduleMapRetry("MAP_TRANSACTION_FAILED");
    } else if (status == VISION_REQUEST_IDLE ||
               VisionRequest_GetOwner() != VISION_REQUEST_OWNER_NAV ||
               VisionRequest_GetType() != VISION_REQUEST_TYPE_MAP) {
        Nav_ObserveScheduleMapRetry("MAP_TRANSACTION_LOST");
    }
    break;
}

case FSM_OBSERVE_RELOCATE_HOLD:
{
    Move_Stop();
    Chassis_ClearTarget();

    // 保持 mission_status=0。若感知层自然发布了新图，立即重新尝试正常规划。
    if (g_map_state.is_valid) {
        s_observe_relocate.map_retry_pending = 0U;
        Debug_FSM_State("OBS_HOLD -> SYNC",
                        "等待期间收到新地图，重新解析");
        s_nav_state = FSM_SYNC;
        break;
    }

    // 仅地图事务本身失败时低频重试；无可达空地或移动次数耗尽时
    // 不原地高速采图，保持停车并交给长期无进展看门狗。
    if (s_observe_relocate.map_retry_pending &&
        (int32_t)(g_sys_ms - s_observe_relocate.map_retry_due_ms) >= 0) {
        if (!VisionRequest_IsBusy()) {
            s_nav_state = FSM_OBSERVE_RELOCATE_MAP_START;
        } else {
            s_observe_relocate.map_retry_due_ms =
                g_sys_ms + NAV_OBSERVE_MAP_RETRY_MS;
        }
    }
    break;
}


/*
 * ============================================================
 * ARRIVE 点主动请求三帧地图
 * ============================================================
 */
case FSM_ARRIVE_MAP_START:
{
    VisionRequest_StartResult_t start_result;
    uint8_t request_row;
    uint8_t request_col;

    if (!s_is_bomb_mission && Nav_IsCurrentTargetVisionBlacklisted()) {
        Nav_HandleVisionBlacklistWaypoint();
        break;
    }

    if ((int32_t)(g_sys_ms - s_arrive_map_retry_due_ms) < 0) break;

    /*
     * 每次 ARRIVE 请求前清除旧地图，
     * 防止 FSM_SYNC 消费上一个航点的地图。
     */
    Nav_ClearMapForFreshRequest();

    Nav_GetRecoveryMapRequestCell(&request_row, &request_col);

    start_result = VisionRequest_StartMapAt(
        VISION_REQUEST_OWNER_NAV,
        request_row,
        request_col);

    if (start_result ==
        VISION_REQUEST_START_ACCEPTED) {

        Debug_FSM_State(
            "ARRIVE_MAP_START -> WAIT",
            "三帧地图请求已启动");

        s_nav_state = FSM_ARRIVE_MAP_WAIT;
    } else {
        if (s_is_bomb_mission) {
            Nav_BombMapRetryOrFail(NAV_BOMB_FAIL_MAP_REQUEST);
        } else if (start_result == VISION_REQUEST_START_BUSY) {
            s_arrive_map_retry_due_ms = g_sys_ms + NAV_RECOVERY_RETRY_MS;
            Debug_FSM_State("ARRIVE_MAP_START WAIT",
                            "地图模块忙，等待原事务完成后重试");
        } else {
            Nav_ScheduleArriveMapRetry(
                "地图请求格或事务启动被拒绝");
        }
    }

    break;
}


/*
 * ============================================================
 * 等待三帧地图结果
 * ============================================================
 */
case FSM_ARRIVE_MAP_WAIT:
{
    VisionRequest_Status_t status;

    if (!s_is_bomb_mission && Nav_IsCurrentTargetVisionBlacklisted()) {
        Nav_HandleVisionBlacklistWaypoint();
        break;
    }

    status = VisionRequest_GetStatus();

    if (status == VISION_REQUEST_DONE) {

        if (!VisionRequest_TakeMapResult(
                VISION_REQUEST_OWNER_NAV,
                &s_arrive_map_result)) {
            Nav_ScheduleArriveMapRetry(
                "无法领取地图结果，重新请求或使用最新快照");
            break;
        }

        if (!Nav_PublishArriveMap(
                &s_arrive_map_result)) {
            if (s_is_bomb_mission) {
                Nav_BombMapRetryOrFail(NAV_BOMB_FAIL_MAP_UNCERTAIN);
            } else {
                Nav_ScheduleArriveMapRetry(
                    "地图融合结果结构非法");
            }
            break;
        }

        s_arrive_map_retry_count = 0U;
        s_arrive_map_retry_due_ms = 0U;

        if (s_is_bomb_mission) {
            (void)Nav_BombHandleMapResult(&s_arrive_map_result);
            break;
        }

        if (s_arrive_map_replan_after) {
            s_arrive_map_replan_after = 0U;
            Debug_FSM_State("ARRIVE_MAP -> SYNC",
                            "恢复地图获取完成，从当前位置重新规划");
            s_nav_state = FSM_SYNC;
            break;
        }

        if (s_is_explicit_mission && !s_is_bomb_mission) {
            /* ARRIVE 视觉失败时导航层可能先取得了一轮地图；这轮结果也不
             * 承担配对成功判定，只用于安全结束底层运动并交给 Stage2。 */
            Nav_ReportExplicitMotionFinished("MOTION_FINISHED_AFTER_NAV_MAP");
            break;
        }

        Debug_FSM_State("ARRIVE_MAP -> ARRIVE", "新地图获取完成");

        /*
         * 后面继续使用原有 ARRIVE：
         * - 普通任务进入 SYNC；
         * - 观察路径交回 AUTO；
         * - 多箱段继续联合规划；
         * - 爆破任务按原逻辑处理。
         */
        s_nav_state = FSM_ARRIVE;

    } else if (status ==
               VISION_REQUEST_FAILED) {

        (void)VisionRequest_Release(
            VISION_REQUEST_OWNER_NAV);

        if (s_is_bomb_mission) {
            Nav_BombMapRetryOrFail(NAV_BOMB_FAIL_MAP_REQUEST);
        } else {
            Nav_ScheduleArriveMapRetry(
                "地图事务失败，执行快速/低频分级重试");
        }
    }

    break;
}
            // 6. 到达态：停车等待，接收视觉校准，然后切下一个点
            case FSM_ARRIVE:
            {

                if (Nav_IsCurrentTargetVisionBlacklisted() &&
                    !s_wp_vision_blacklisted) {
                    Nav_HandleVisionBlacklistWaypoint();
                    break;
                }

                // 动态读取驻留时间
                uint32_t wait_ms = (uint32_t)g_pos_param.arrive_wait_ms;

                // 爆破任务保持本地延时 n 不变：当前 n = 5s
                if (s_is_bomb_mission &&
                    s_target_idx == s_global_path.length - 1) {
                    wait_ms = 3000;
                }

                uint32_t elapsed_ms = g_sys_ms - s_arrive_wait_ms;

                // ==========================================================
                // AUTO 观测路径到达：只把“已到观察位”结果交回 AUTO。
                // 观测路径不是科目二固定推箱任务，因此不能进入 FSM_SYNC，
                // 也不能清掉刚刚得到的视觉地图。AUTO 会读取任务状态和
                // 最新识别结果，决定切入科目一还是科目二。
                // ==========================================================
                if (s_is_explicit_path_mode &&
                    s_target_idx == s_global_path.length - 1) {
                    if (elapsed_ms < wait_ms) break;

                    float current_yaw = App_IMU660RA_GetYawDeg();
                    float snapped_yaw = roundf(current_yaw / 90.0f) * 90.0f;
                    App_IMU660RA_ResetYaw(snapped_yaw);

                    Move_Stop();
                    s_mission_status = 1;
                    s_is_explicit_path_mode = 0;
                    s_is_explicit_mission = 0;
                    g_nav_mode_enabled = 0;
                    Nav_AlignModel_OnPathCancelled();
                    s_align_runtime_active = 0U;
                    s_nav_state = FSM_IDLE;

                    Debug_FSM_State("ARRIVE -> AUTO",
                                    "观察位置到达，保留最新视觉结果并交回AUTO判断科目");
                    break;
                }

                /*
                 * Map-dependent missions continue from their deterministic
                 * odometry/planner state.  Never enter a map wait/retry path
                 * for a blacklisted final target.
                 */
                if (s_wp_vision_blacklisted &&
                    s_target_idx == s_global_path.length - 1 &&
                    elapsed_ms >= wait_ms) {
                    if (s_observe_relocate.path_active) {
                        Nav_ObserveRelocateArrived();
                        Debug_FSM_State(
                            "OBS BLACKLIST -> MAP_START",
                            "观测终点按里程计确认，继续重新获取地图");
                        s_nav_state = FSM_OBSERVE_RELOCATE_MAP_START;
                        break;
                    }
                    if (s_is_bomb_mission) {
                        Move_Stop();
                        Chassis_ClearTarget();
                        s_bomb_ctx.waiting_result_map = 1U;
                        Debug_FSM_State("BOMB BLACKLIST -> MAP_START",
                                        "视觉黑名单不允许里程计伪造爆破成功");
                        s_nav_state = FSM_ARRIVE_MAP_START;
                        break;
                    }
                    if (s_global_segment_active) {
                        if (Nav_HoldAfterFirstSegmentIfRequested()) {
                            s_global_segment_active = 0U;
                            s_global_wait_map_logged = 0U;
                            break;
                        }
                        Nav_ContinueGlobalSegmentFromOdometry();
                        break;
                    }
                    if (s_is_explicit_mission) {
                        Nav_ReportExplicitMotionFinished(
                            "VISION_BLACKLIST_ODOM_TRUSTED");
                        break;
                    }
                }

                // ==========================================================
                // 多箱全局执行段末：必须等待新地图校验后再继续下一段。
                // 不会把这一小段的结束误判为整场任务完成。
                // ==========================================================
                if (s_global_segment_active &&
                    !s_is_bomb_mission &&
                    s_target_idx == s_global_path.length - 1) {
                    if (elapsed_ms < wait_ms) break;

                    if (Nav_HoldAfterFirstSegmentIfRequested()) {
                        s_global_segment_active = 0;
                        s_global_wait_map_logged = 0;
                        break;
                    }

                    if (g_map_state.is_valid == 1) {
                        float current_yaw = App_IMU660RA_GetYawDeg();
                        float snapped_yaw = roundf(current_yaw / 90.0f) * 90.0f;
                        App_IMU660RA_ResetYaw(snapped_yaw);

                        s_global_segment_active = 0;
                        s_global_wait_map_logged = 0;
                        s_committed_box = (Point_t){-1, -1};
                        s_committed_tgt = (Point_t){-1, -1};
                        s_stage1_post_arrive_map = 1U;
                        Debug_FSM_State("ARRIVE -> SYNC",
                                        "全局推箱段完成，读取新地图继续联合规划");
                        Nav_AlignModel_OnPathCancelled();
                        s_align_runtime_active = 0U;
                        s_nav_state = FSM_SYNC;
                    } else if (!s_global_wait_map_logged) {
                        Debug_FSM_State("ARRIVE",
                                        "全局推箱段完成，等待视觉新地图校验");
                        s_global_wait_map_logged = 1;
                    }
                    break;
                }

                // ==========================================================
                // 爆破最终点专用逻辑：稳定等待后只启动三帧地图事务。
                // 是否成功、失败或需要一次复核，统一由 Nav_BombHandleMapResult 决定。
                // ==========================================================
                if (s_is_bomb_mission &&
                    s_target_idx == s_global_path.length - 1) {

                    uint32_t clean_ms = (wait_ms > 1000U) ? (wait_ms - 1000U) : 0U;

                    // 前 n-1 秒：持续丢弃这段时间来的地图
                    if (elapsed_ms < clean_ms) {
                        g_map_state.is_valid = 0;
                        g_map_state.need_print = 0;
                        break;
                    }

                    // 到 n-1 秒：只清洗一次，然后放开接收新地图
                    if (!s_bomb_map_clean_done) {

                    s_bomb_map_clean_done = 1U;

                    Debug_FSM_State(
                        "ARRIVE -> MAP_START",
                        "爆破场景进入稳定阶段，主动请求三帧新地图");

                    /*
                    * 不再被动等待 g_map_state.is_valid。
                    * 主动调用通用三帧地图模块。
                    */
                    s_bomb_ctx.waiting_result_map = 1U;
                    s_nav_state = FSM_ARRIVE_MAP_START;

                    break;
                }

                    /* Result handling happens only in FSM_ARRIVE_MAP_WAIT.
                     * ARRIVE can never infer success from g_map_state alone. */
                    break;
                }

                // ==========================================================
                // 非爆破任务：保留原来的普通 ARRIVE 逻辑
                // ==========================================================
                if (elapsed_ms >= wait_ms) 
                {
                    if (s_target_idx == s_global_path.length - 1 &&
                        Nav_HoldAfterFirstSegmentIfRequested()) {
                        break;
                    }

                    // 定点视觉锚定：车停稳时，利用场地正交特性，强制将当前航向吸附到最近的 90 度
                    float current_yaw = App_IMU660RA_GetYawDeg();
                    float snapped_yaw = roundf(current_yaw / 90.0f) * 90.0f;
                    App_IMU660RA_ResetYaw(snapped_yaw);

                    if (!s_wp_vision_blacklisted &&
                        g_map_state.is_valid == 1 &&
                        !(s_is_explicit_mission &&
                          s_explicit_final_arrived)) {
                        Debug_FSM_State("ARRIVE -> SYNC", "发现新地图，放弃旧路径，触发重规划！");
                        Nav_AlignModel_OnPathCancelled();
                        s_align_runtime_active = 0U;
                        s_nav_state = FSM_SYNC;
                    } else {
                        if (!s_wp_vision_blacklisted &&
                            s_is_explicit_mission &&
                            s_explicit_final_arrived) {
                            Debug_FSM_State(
                                "ARRIVE -> COMPLETE",
                                "Stage2/3 owns the single adaptive result-map transaction; skip duplicate Nav final map");
                        }
                        s_target_idx++;
                        if (s_target_idx < s_global_path.length) {
                            Debug_FSM_State("ARRIVE -> SWITCH", "定点视觉校准完成，切入下一拐点");
                            s_nav_state = FSM_SWITCH;
                        } else {
                            Debug_FSM_State("ARRIVE -> IDLE", "最终目标到达！任务圆满结束！");
                            Move_Stop();
                            s_mission_status = 1;

                            if (s_is_explicit_mission) {
                                g_nav_mode_enabled = 0; 
                            }

                            s_is_explicit_mission = 0;
                            s_is_explicit_path_mode = 0;
                            Nav_AlignModel_OnPathCancelled();
                            s_align_runtime_active = 0U;
                            s_nav_state = FSM_IDLE;
                        }
                    }
                }
            }
            break;

        // 7. 异常态
        case FSM_ERROR:
        {
            bool was_external_task =
                (s_is_explicit_mission != 0) ||
                (s_is_explicit_path_mode != 0) ||
                (s_is_stage3_pre_bomb_mission != 0);

            Move_Stop();
            s_mission_status = -1;
            Nav_ObserveResetRecovery();
            s_stage1_post_arrive_map = 0U;

            // 外部观测路径或科目二显式任务失败时，必须明确交还控制权；
            // 普通科目一导航仍保留原来的等待新地图重试行为。
            if (was_external_task) {
                g_nav_mode_enabled = 0;
            }

            s_is_explicit_mission = 0;
            s_is_explicit_path_mode = 0;
            s_is_stage3_pre_bomb_mission = 0;
            s_explicit_final_arrived = 0U;
            s_explicit_replan_after_final_map = 0U;
            Nav_AlignModel_OnPathCancelled();
            s_align_runtime_active = 0U;
            s_nav_state = FSM_IDLE;
            break;
        }
    }
}

void Nav_ForceReset(void)
{
    Nav_EnsureAlignModelInit();
    Nav_AlignModel_OnPathCancelled();
    s_align_runtime_active = 0U;
    s_align_runtime_target_index = -1;
    memset(&s_align_runtime, 0, sizeof(s_align_runtime));

    /*
     * 1. 清理导航拥有的视觉判断事务。
     * FineAdjust_Reset 会同时处理其内部
     * VISION_REQUEST_OWNER_FINE_ADJUST 事务。
     */
    FineAdjust_Reset();

    /*
     * 2. 清理导航拥有的 FineMove。
     *
     * Cancel 后 FineMove 会进入 FAILED，
     * 因此还要 Release，避免下次 Start 返回 BUSY。
     */
    if (FineMove_GetOwner() ==
        FINE_MOVE_OWNER_NAV) {

        FineMove_State_t move_state =
            FineMove_GetState();

        if (move_state ==
            FINE_MOVE_STATE_MOVING) {

            (void)FineMove_Cancel(
                FINE_MOVE_OWNER_NAV);

            (void)FineMove_Release(
                FINE_MOVE_OWNER_NAV);

        } else if (move_state ==
                       FINE_MOVE_STATE_DONE ||
                   move_state ==
                       FINE_MOVE_STATE_FAILED) {

            (void)FineMove_Release(
                FINE_MOVE_OWNER_NAV);
        }
    }

    /*
     * 3. 清理导航拥有的地图请求。
     */
    if (VisionRequest_GetOwner() ==
        VISION_REQUEST_OWNER_NAV) {

        VisionRequest_Status_t request_status =
            VisionRequest_GetStatus();

        if (request_status ==
            VISION_REQUEST_COLLECTING) {

            (void)VisionRequest_Cancel(
                VISION_REQUEST_OWNER_NAV);

        } else if (request_status ==
                       VISION_REQUEST_DONE ||
                   request_status ==
                       VISION_REQUEST_FAILED) {

            (void)VisionRequest_Release(
                VISION_REQUEST_OWNER_NAV);
        }
    }

    s_wp_target_row = 0U;
    s_wp_target_col = 0U;
    s_wp_is_final = 0U;
    s_wp_vision_blacklisted = 0U;
    s_wp_fine_rounds = 0U;
    s_wp_component_retry_count = 0U;
    s_wp_visual_odom_divergence_count = 0U;
    s_wp_move_needs_visual_check = 0U;
    s_wp_visual_before_error_cm = 0.0f;
    memset(&s_wp_visual_before_result, 0, sizeof(s_wp_visual_before_result));

    memset(&s_wp_judge_result,
           0,
           sizeof(s_wp_judge_result));

    memset(&s_wp_move_result,
           0,
           sizeof(s_wp_move_result));

    memset(&s_arrive_map_result,
           0,
           sizeof(s_arrive_map_result));
    s_wp_retry_due_ms = 0U;
    s_arrive_map_retry_due_ms = 0U;
    s_arrive_map_retry_count = 0U;
    s_arrive_map_replan_after = 0U;
    s_path_map_recovery_count = 0U;
    s_nav_state = FSM_IDLE;
    s_arrive_wait_ms = 0U;
    s_target_idx = 0;
    memset(&s_global_path, 0, sizeof(s_global_path));
    // 强制复位时也清除锁定，允许下次重新选择
    s_committed_box = (Point_t){-1, -1};
    s_committed_tgt = (Point_t){-1, -1};
    s_p_car = (Point_t){-1, -1};
    s_p_car_confirmed = 0U;
    s_p_box = (Point_t){-1, -1};
    s_p_tgt = (Point_t){-1, -1};
    s_car_disambig_context = NAV_CAR_DISAMBIG_CONTEXT_NONE;
    s_car_candidates[0] = (Point_t){-1, -1};
    s_car_candidates[1] = (Point_t){-1, -1};
    s_car_candidate_map_frame = 0U;
    s_car_disambig_attempt = 0U;
    s_car_disambig_odom_fallback = 0U;
    s_car_disambig_average_on_fail = 0U;
    memset(&s_car_resolution, 0, sizeof(s_car_resolution));
    s_pending_explicit_path = 0U;
    memset(&s_pending_explicit_requested, 0,
           sizeof(s_pending_explicit_requested));
    s_pair_candidate_count = 0;
    s_pair_candidate_idx = -1;
    s_scene_box_count = 0;
    s_scene_target_count = 0;
    Nav_ObserveResetAll();
    s_use_multi_box_global = 0;
    s_global_segment_active = 0;
    s_global_total_pushes = 0;
    s_global_segment_pushes = 0;
    s_global_expanded_nodes = 0;
    s_global_total_cost = 0;
    s_global_wait_map_logged = 0;
    Nav_BombResetAll();
    s_current_map_frame = 0U;
    s_current_map_age_ms = 0U;
    s_current_map_used_cached = 0U;
    s_bomb_count = 0;
    s_try_bomb_idx = 0;
    s_is_explicit_mission = 0; // 切回第一关或强制重置时解除第二关接管
    s_is_explicit_path_mode = 0; // 清除 AUTO 观测路径残留，避免后续一直屏蔽地图
    s_is_stage3_pre_bomb_mission = 0;
    s_stage3_prebomb_success_count = 0U;
    s_explicit_scene_block_count = 0U;
    s_last_explicit_no_path = 0U;
    s_force_sync_from_latest = 0;
    s_sync_use_cached_once = 0U;
    s_sync_use_confirmed_car_once = 0U;
    s_mission_status = 0;
    s_mission_fail_reason = NAV_MISSION_FAIL_NONE;
    s_explicit_final_arrived = 0U;
    s_explicit_last_plan_box = (Point_t){-1, -1};
    s_explicit_last_plan_target = (Point_t){-1, -1};
    s_explicit_last_path_first = (Point_t){-1, -1};
    s_explicit_last_path_last = (Point_t){-1, -1};
    s_explicit_last_path_length = 0;
    s_explicit_last_plan_map_frame = 0U;
    s_explicit_final_map_frame = 0U;
    s_explicit_same_path_repeat = 0U;
    s_explicit_replan_after_final_map = 0U;
    Chassis_ClearTarget();
}


// ==================== [修改] 智能否决 (Smart Veto) 检测 ====================
// 【修改要点】：
// 1. 确认帧数从 5 提升到 15（约 120ms），大幅降低噪点误触发
// 2. 箱子位置容差从 1 格放宽到 2 格
// 3. 箱子计数变化引入独立的缓冲计数器，单帧波动不再直接触发
// static bool check_need_replan(void) {
//     // 没有新地图 → 直接放行
//     if (g_map_state.is_valid == 0) {
//         return false;
//     }
 
//     char temp_map[MAP_ROWS][MAP_COLS];
 
//     if (Map_Get_Snapshot(temp_map) != 1) {
//         return false;
//     }
 
//     // 遍历提取当前帧的所有箱子和第一个终点
//     Point_t new_boxes[MAX_BOXES];
//     int new_box_cnt = 0;
//     Point_t new_tgt = {-1, -1};
 
//     for (int r = 0; r < MAP_ROWS; r++) {
//         for (int c = 0; c < MAP_COLS; c++) {
//             if (temp_map[r][c] == '$' && new_box_cnt < MAX_BOXES) {
//                 new_boxes[new_box_cnt++] = (Point_t){r, c};
//             } 
//             else if (!s_is_explicit_mission && temp_map[r][c] == '.' && new_tgt.row == -1) {
//                 new_tgt = (Point_t){r, c};
//             }
//         }
//     }
 
//     // ── 核心判定：只关心「已锁定」的箱子是否显著移动 ──
//     bool need = false;
 
//     if (s_committed_box.row != -1) {
//         // 【BUG FIX】与 FSM_SYNC 保持一致：先精确匹配，精确没中再退到 1 格容差
//         // 原来的 <=2 + break 在多箱子场景会误认为"锁定箱还在"，抑制正确重规划
//         bool found = false;
        
//         // Pass 1: 精确匹配
//         for (int i = 0; i < new_box_cnt; i++) {
//             if (new_boxes[i].row == s_committed_box.row &&
//                 new_boxes[i].col == s_committed_box.col) {
//                 found = true;
//                 break;
//             }
//         }
        
//         // Pass 2: 精确没中，再放宽到 1 格容差防视觉抖动
//         if (!found) {
//             for (int i = 0; i < new_box_cnt; i++) {
//                 if (abs(new_boxes[i].row - s_committed_box.row) <= 1 &&
//                     abs(new_boxes[i].col - s_committed_box.col) <= 1) {
//                     found = true;
//                     break;
//                 }
//             }
//         }
        
//         if (!found) {
//             // 精确+1格容差都找不到 → 锁定箱真的消失或大幅移动
//             need = true;
//         }
//     }
 
//     // 终点发生变化（消失或移动超过 2 格）
    
//     // 【补丁】：如果是强制接管任务（比如炸墙），终点可能是一堵墙而不是 '.'，跳过校验！
//     if (!s_is_explicit_mission) {
//         if (s_committed_tgt.row != -1 && new_tgt.row != -1) {
//             if (abs(new_tgt.row - s_committed_tgt.row) > 2 ||
//                 abs(new_tgt.col - s_committed_tgt.col) > 2) {
//                 need = true;
//             }
//         }
//     }
 
//     // 【修改】箱子数量变化：引入独立缓冲，连续多帧计数不一致才触发
//     static int s_last_box_count = 0;
//     static uint8_t s_box_cnt_diff_frames = 0;
//     #define BOX_CNT_CONFIRM_FRAMES 10  // 箱子数量变化需要连续 10 帧确认
    
//     if (new_box_cnt != s_last_box_count) {
//         s_box_cnt_diff_frames++;
//         if (s_box_cnt_diff_frames >= BOX_CNT_CONFIRM_FRAMES) {
//             s_last_box_count = new_box_cnt;
//             s_box_cnt_diff_frames = 0;
//             need = true;
//         }
//         // 计数不一致但未达确认帧数，不触发 need
//     } else {
//         s_box_cnt_diff_frames = 0;  // 恢复一致，重置计数器
//     }
 
//     // ── 【修改】连续帧确认防抖：从 5 帧提升到 15 帧 ──
//     static uint8_t s_confirm_cnt = 0;
//     #define REPLAN_CONFIRM_FRAMES 15   // 【修改】连续 15 帧一致才确认（约 120ms @125fps）
 
//     if (need) {
//         s_confirm_cnt++;
//         if (s_confirm_cnt >= REPLAN_CONFIRM_FRAMES) {
//             s_confirm_cnt = 0;
//             g_map_state.is_valid = 0;
//             return true;   // 确认突变
//         }
//         g_map_state.is_valid = 0;
//         return false;      // 还在确认中
//     } else {
//         s_confirm_cnt = 0;
//         g_map_state.is_valid = 0;
//         return false;
//     }
// }

// ==================== [修改] 智能否决 (Smart Veto) 检测 ====================
static bool check_need_replan(void) {
    static uint8_t s_fixed_box_hidden_logged = 0U;

    // 爆破运行期只屏蔽普通箱子变化触发的重规划；物理墙检查已经在
    // FSM_TRACK 中由 Nav_BombRuntimeSafetyCheck 独立执行，不能在这里合并或关闭。
    if (s_is_bomb_mission) {
        return false;
    }

    // 多箱全局段通常只包含“走到站位 + 同方向连续推 1~4 格”。
    // 段内出现的箱子移动是预期行为，不应被当成环境突变；保留最新地图，
    // 到达段末后统一校验并重新做全局规划。
    if (s_global_segment_active) {
        return false;
    }

    // AUTO 观测路径不进入普通推箱重规划，但必须保留最新视觉帧。
    // 观测结束后 AUTO 正是依靠这张图/识别结果判断“空箱子还是有图案”。
    if (s_is_explicit_path_mode || s_observe_relocate.path_active) {
        return false;
    }

    // 没有新地图 → 直接放行
    if (g_map_state.is_valid == 0) {
        return false;
    }
 
    char temp_map[MAP_ROWS][MAP_COLS];
 
    if (Map_Get_Snapshot(temp_map) != 1) {
        return false;
    }
 
    // 遍历提取当前帧的所有箱子和第一个终点
    Point_t new_boxes[MAX_BOXES];
    int new_box_cnt = 0;
    Point_t new_tgt = {-1, -1};
 
    for (int r = 0; r < MAP_ROWS; r++) {
        for (int c = 0; c < MAP_COLS; c++) {
            if (temp_map[r][c] == '$' && new_box_cnt < MAX_BOXES) {
                new_boxes[new_box_cnt++] = (Point_t){r, c};
            } 
            // 【修改1：删除了 !s_is_explicit_mission 限制，允许第二关也捕捉 '.' 的位置】
            else if (temp_map[r][c] == '.' && new_tgt.row == -1) {
                new_tgt = (Point_t){r, c};
            }
        }
    }
 
    // ── 核心判定：只关心「已锁定」的箱子是否显著移动 ──
    bool need = false;
 
    if (s_committed_box.row != -1) {
        bool found = false;
        
        // Pass 1: 精确匹配
        for (int i = 0; i < new_box_cnt; i++) {
            if (new_boxes[i].row == s_committed_box.row &&
                new_boxes[i].col == s_committed_box.col) {
                found = true;
                break;
            }
        }
        
        // Pass 2: 精确没中，再放宽到 1 格容差防视觉抖动
        if (!found) {
            for (int i = 0; i < new_box_cnt; i++) {
                if (abs(new_boxes[i].row - s_committed_box.row) <= 1 &&
                    abs(new_boxes[i].col - s_committed_box.col) <= 1) {
                    found = true;
                    break;
                }
            }
        }
        
        if (!found) {
            // 【核心修复】：第二关推箱最后阶段，箱子必定进入车头物理盲区！
            // 绝不能因为视野暂时丢失就打断底层的物理盲推，否则会导致原位重规划死锁！
            if (s_is_explicit_mission) {
                need = false; // 豁免丢失检测，无脑信任初始规划路径！
                if (!s_fixed_box_hidden_logged) {
                    Debug_FSM_State("REPLAN BYPASS",
                                    "继续当前任务：固定推箱中箱子暂时不可见");
                    s_fixed_box_hidden_logged = 1U;
                }
            } else {
                need = true;
                s_replan_reason = NAV_REPLAN_REASON_BOX_MISSING;
                s_replan_from = s_committed_box;
            }
        } else {
            s_fixed_box_hidden_logged = 0U;
        }
    }
 
    // ── 【修改2：放开终点漂移检测，引入炸墙豁免机制】 ──
    if (s_committed_tgt.row != -1 && new_tgt.row != -1) {
        // 智能判断：如果是强制接管模式，且锁定的终点位置是一堵墙（#），说明这是去炸墙，不要报终点丢失！
        if (s_is_explicit_mission && temp_map[s_committed_tgt.row][s_committed_tgt.col] == '#') {
            // 炸墙任务豁免，安全放行
        } else {
            // 第一关，或者第二关推箱子任务：只要 '.' 飘动超过 2 格，立刻怀疑人生
            if (abs(new_tgt.row - s_committed_tgt.row) > 2 ||
                abs(new_tgt.col - s_committed_tgt.col) > 2) {
                need = true;
                s_replan_reason = NAV_REPLAN_REASON_TARGET_MOVED;
                s_replan_from = s_committed_tgt;
                s_replan_to = new_tgt;
            }
        }
    }
 
    // 箱子数量变化缓冲
    static int s_last_box_count = 0;
    static uint8_t s_box_cnt_diff_frames = 0;
    #define BOX_CNT_CONFIRM_FRAMES 10 
    
    if (new_box_cnt != s_last_box_count) {
        s_box_cnt_diff_frames++;
        if (s_box_cnt_diff_frames >= BOX_CNT_CONFIRM_FRAMES) {
            s_replan_old_count = s_last_box_count;
            s_replan_new_count = new_box_cnt;
            s_replan_reason = NAV_REPLAN_REASON_BOX_COUNT;
            s_last_box_count = new_box_cnt;
            s_box_cnt_diff_frames = 0;
            need = true;
        }
    } else {
        s_box_cnt_diff_frames = 0;
    }
 
    // ── 【修改3：动态连续帧防抖，赋予第二关更敏锐的“神经”】 ──
    static uint8_t s_confirm_cnt = 0;
    #define REPLAN_CONFIRM_FRAMES 15   // 第一关默认 15 帧防抖
 
    if (need) {
        s_confirm_cnt++;
        // 第二关一旦发现不对劲，反应更快（8帧约60ms即可触发重规划），产生清脆的顿挫感
        uint8_t target_frames = s_is_explicit_mission ? 8 : REPLAN_CONFIRM_FRAMES;
        
        if (s_confirm_cnt >= target_frames) {
            s_confirm_cnt = 0;
            g_map_state.is_valid = 0;
            return true;   // 确认突变，向 FSM_TRACK 发送重规划请求！
        }
        g_map_state.is_valid = 0;
        return false;      // 还在确认中
    } else {
        s_confirm_cnt = 0;
        g_map_state.is_valid = 0;
        return false;
    }
}


void Nav_Set_Explicit_Path(void* path_ptr) {
    PathResult_t *path = (PathResult_t *)path_ptr;
    char latest_map[MAP_ROWS][MAP_COLS];
    Point_t car_candidates[2] = {{-1, -1}, {-1, -1}};
    uint8_t car_count;
    uint32_t map_frame;
    char line[160];

    Nav_ForceReset();

    if (path == NULL || !path->success ||
        path->length <= 0 || path->length > MAX_PATH_LEN) {
        Move_Stop();
        s_mission_status = -1;
        g_nav_mode_enabled = 0;
        Debug_FSM_State("EXPLICIT PATH ERROR", "AUTO观测路径为空或无效");
        return;
    }

    // 观测任务不盲信上层的旧起点。最新地图若有两个 C，先保存任务与地图，
    // 进入和 FSM_SYNC 完全相同的异步高精度坐标消歧流程，确认 s_p_car 后再 A*。
    if (Map_Get_Snapshot(latest_map) != 1) {
        Move_Stop();
        s_mission_status = -1;
        g_nav_mode_enabled = 0;
        Debug_FSM_State("EXPLICIT PATH NO MAP",
                        "没有可靠地图快照，拒绝盲跑观测路径并交回AUTO重试");
        return;
    }

    map_frame = Map_GetValidFrameCount();
    s_pending_explicit_requested = *path;
    memcpy(s_pending_explicit_map, latest_map,
           sizeof(s_pending_explicit_map));
    s_pending_explicit_path = 1U;
    s_p_car = (Point_t){-1, -1};
    s_p_car_confirmed = 0U;
    s_mission_status = 0;
    s_mission_fail_reason = NAV_MISSION_FAIL_NONE;
    g_nav_mode_enabled = 1U;

    car_count = Nav_CollectCarCandidates(latest_map, car_candidates);
    Nav_LogCarCandidateCount("EXPLICIT_PATH", car_count, map_frame);

    if (car_count == 1U) {
        s_p_car = car_candidates[0];
        s_p_car_confirmed = 1U;
        Nav_RecordCarResolution(map_frame, car_candidates, 1U, s_p_car);
        snprintf(line, sizeof(line),
                 "[NAV_CAR_SELECTED] source=SINGLE_C map_frame=%lu "
                 "cell=(%02d,%02d)\r\n",
                 (unsigned long)map_frame,
                 s_p_car.row, s_p_car.col);
        // WirelessUart_WriteString(line);  // 比赛模式：关闭车辆选点详情。
        Nav_StartResolvedExplicitPath();
    } else if (car_count == 2U) {
        Nav_BeginCarDisambiguation(
            NAV_CAR_DISAMBIG_CONTEXT_EXPLICIT_PATH,
            car_candidates,
            map_frame);
    } else {
        if (!Nav_BeginCarOdomFallbackPosition(
                NAV_CAR_DISAMBIG_CONTEXT_EXPLICIT_PATH,
                latest_map, map_frame, car_count)) {
            Nav_RejectPendingExplicitPath(
                "EXPLICIT PATH CAR RETRY",
                "C数量异常且里程计粗格无效，交回上层重新取图",
                NAV_MISSION_FAIL_MAP_SNAPSHOT);
        }
    }
}
