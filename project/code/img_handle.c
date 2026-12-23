#include "img_handle.h"
#include <stdlib.h>
#include <string.h>


#define INTERNAL_DIR_COUNT 4
#define ASTAR_LOCAL_MODE_COUNT 2
#define ASTAR_STATE_VARIANTS (INTERNAL_DIR_COUNT * PATH_STRAIGHT_LEN_CAP + 1)
#define ASTAR_STATE_COUNT (GRID_ROWS * GRID_COLS * ASTAR_STATE_VARIANTS)
#define MAX_ASTAR_NODES (ASTAR_STATE_COUNT * 2 + 1)

/*
 * Stage-3 bomb routes are generated in two steps: the bomb selector returns
 * the chosen bomb/wall pair, then Nav_Control asks this file to rebuild the
 * full physical path and compress it to waypoints. Keep that public calling
 * convention, but remember the selected pair so only that bomb path receives
 * extra pose-correction checkpoints. Other stages keep the historical
 * corner-only output exactly as before.
 */
#define STAGE3_BOMB_CHECKPOINT_INTERVAL 3
static uint8_t s_stage3_checkpoint_request_active = 0U;
static uint8_t s_stage3_checkpoint_path_ready = 0U;
static Point_t s_stage3_checkpoint_bomb = {-1, -1};
static Point_t s_stage3_checkpoint_wall = {-1, -1};
static int s_stage3_checkpoint_path_length = 0;
static uint32_t s_stage3_checkpoint_path_signature = 0U;

static uint32_t stage3_full_path_signature(const PathResult_t *path) {
    uint32_t value = 2166136261U;
    if (path == NULL || !path->success || path->length <= 0) return 0U;
    for (int i = 0; i < path->length; i++) {
        value ^= (uint8_t)path->points[i].row;
        value *= 16777619U;
        value ^= (uint8_t)path->points[i].col;
        value *= 16777619U;
    }
    value ^= (uint32_t)path->length;
    return value;
}

static void stage3_clear_checkpoint_request(void) {
    s_stage3_checkpoint_request_active = 0U;
    s_stage3_checkpoint_path_ready = 0U;
    s_stage3_checkpoint_bomb = (Point_t){-1, -1};
    s_stage3_checkpoint_wall = (Point_t){-1, -1};
    s_stage3_checkpoint_path_length = 0;
    s_stage3_checkpoint_path_signature = 0U;
}

static void stage3_arm_checkpoint_request(Point_t bomb, Point_t wall) {
    s_stage3_checkpoint_request_active = 1U;
    s_stage3_checkpoint_path_ready = 0U;
    s_stage3_checkpoint_bomb = bomb;
    s_stage3_checkpoint_wall = wall;
    s_stage3_checkpoint_path_length = 0;
    s_stage3_checkpoint_path_signature = 0U;
}

typedef struct {
    Point_t pos;
    int16_t parent_idx;
    int16_t g;
    int16_t h;
    int16_t f;
    uint8_t last_dir;      // 0~3；4 表示起点尚无方向
    uint8_t straight_len;  // 1~PATH_STRAIGHT_LEN_CAP，达到上限后表示“上限及以上”
    uint8_t local_mode;    // 一旦进入箱子四邻域就锁定为 1，之后恢复普通最短路代价
} AStarDirNode_t;

static bool point_in_grid(Point_t p) {
    return p.row >= 0 && p.row < GRID_ROWS && p.col >= 0 && p.col < GRID_COLS;
}

static bool point_in_list(Point_t p, const Point_t list[], int count) {
    if (list == NULL || count <= 0) return false;
    for (int i = 0; i < count; i++) {
        if (list[i].row == p.row && list[i].col == p.col) return true;
    }
    return false;
}

static bool is_near_box(Point_t car, Point_t box) {
    return point_in_grid(box) &&
           get_manhattan_distance(car, box) <= PATH_BOX_LOCAL_RADIUS;
}

static uint8_t update_straight_len(uint8_t old_dir, uint8_t new_dir, uint8_t old_len) {
    if (old_dir == new_dir) {
        if (old_len < PATH_STRAIGHT_LEN_CAP) return (uint8_t)(old_len + 1);
        return PATH_STRAIGHT_LEN_CAP;
    }
    return 1;
}

static uint16_t route_state_bit(uint8_t local_mode, uint8_t dir, uint8_t straight_len) {
    // 远距离阶段保留方向/直行长度，共 8 位；进入箱子附近后恢复原始
    // (箱子位置 + 小车位置) 状态，因此所有方向合并为同一个第 8 位。
    if (local_mode) return (uint16_t)(1u << 8);
    uint8_t bit_index = (uint8_t)(dir * PATH_STRAIGHT_LEN_CAP + (straight_len - 1));
    return (uint16_t)(1u << bit_index);
}

bool points_equal(Point_t p1, Point_t p2) {
    return (p1.row == p2.row) && (p1.col == p2.col);
}

int get_manhattan_distance(Point_t p1, Point_t p2) {
    return abs(p1.row - p2.row) + abs(p1.col - p2.col);
}

// 检查是否在地图范围内且可通行。
// 0 表示空地；1/2 均视为障碍。avoid_pos 用于临时避开箱子/炸弹。
static bool is_valid_pos(uint8_t maze[GRID_ROWS][GRID_COLS], Point_t p, Point_t avoid_pos) {
    if (!point_in_grid(p)) return false;
    if (maze[p.row][p.col] != 0) return false;
    if (points_equal(p, avoid_pos)) return false;
    return true;
}

// 少拐点 A*：状态中加入“进入方向”和“当前连续直行长度”。
// 这样相同格子从不同方向到达时不会被错误合并，能够真正比较拐点数量。
PathResult_t astar_search(uint8_t maze[GRID_ROWS][GRID_COLS], Point_t start, Point_t end, Point_t avoid_pos) {
    PathResult_t result = {0};
    result.status = PLAN_STATUS_NO_PATH;

    if (!is_valid_pos(maze, start, avoid_pos) || !is_valid_pos(maze, end, avoid_pos)) {
        result.status = PLAN_STATUS_INVALID_INPUT;
        return result;
    }

    static AStarDirNode_t node_pool[MAX_ASTAR_NODES];
    static int16_t open_list[MAX_ASTAR_NODES];
    static int16_t best_g[GRID_ROWS][GRID_COLS][INTERNAL_DIR_COUNT]
                         [PATH_STRAIGHT_LEN_CAP][ASTAR_LOCAL_MODE_COUNT];

    memset(best_g, 0x7F, sizeof(best_g));

    int node_count = 0;
    int open_count = 0;
    bool hit_node_limit = false;
    const int dirs[4][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};

    node_pool[0].pos = start;
    node_pool[0].parent_idx = -1;
    node_pool[0].g = 0;
    node_pool[0].h = get_manhattan_distance(start, end) * PATH_STEP_COST;
    node_pool[0].f = node_pool[0].h;
    node_pool[0].last_dir = DIR_NONE;
    node_pool[0].straight_len = 0;
    node_pool[0].local_mode = is_near_box(start, avoid_pos) ? 1u : 0u;
    open_list[open_count++] = 0;
    node_count = 1;

    while (open_count > 0) {
        int best_open_idx = 0;
        for (int i = 1; i < open_count; i++) {
            AStarDirNode_t *cand = &node_pool[open_list[i]];
            AStarDirNode_t *best = &node_pool[open_list[best_open_idx]];
            if (cand->f < best->f ||
                (cand->f == best->f && cand->local_mode < best->local_mode) ||
                (cand->f == best->f && cand->local_mode == best->local_mode &&
                 cand->straight_len > best->straight_len) ||
                (cand->f == best->f && cand->local_mode == best->local_mode &&
                 cand->straight_len == best->straight_len && cand->h < best->h)) {
                best_open_idx = i;
            }
        }

        int curr_idx = open_list[best_open_idx];
        AStarDirNode_t current = node_pool[curr_idx];
        open_list[best_open_idx] = open_list[open_count - 1];
        open_count--;

        // 跳过已被更低代价版本替代的旧节点。
        if (current.last_dir != DIR_NONE) {
            int bucket = current.straight_len - 1;
            if (current.g != best_g[current.pos.row][current.pos.col]
                                   [current.last_dir][bucket][current.local_mode]) {
                continue;
            }
        }

        if (points_equal(current.pos, end)) {
            Point_t temp_path[MAX_PATH_LEN];
            int count = 0;
            int trace_idx = curr_idx;

            while (trace_idx != -1 && count < MAX_PATH_LEN) {
                temp_path[count++] = node_pool[trace_idx].pos;
                trace_idx = node_pool[trace_idx].parent_idx;
            }

            if (trace_idx != -1) {
                result.status = PLAN_STATUS_PATH_TOO_LONG;
                return result;
            }

            for (int i = 0; i < count; i++) {
                result.points[i] = temp_path[count - 1 - i];
            }
            result.length = count;
            result.success = true;
            result.status = PLAN_STATUS_OK;
            return result;
        }

        for (uint8_t dir = 0; dir < INTERNAL_DIR_COUNT; dir++) {
            Point_t neighbor = {
                (int8_t)(current.pos.row + dirs[dir][0]),
                (int8_t)(current.pos.col + dirs[dir][1])
            };

            if (!is_valid_pos(maze, neighbor, avoid_pos)) continue;

            bool turned = (current.last_dir != DIR_NONE && current.last_dir != dir);
            uint8_t next_straight = update_straight_len(current.last_dir, dir, current.straight_len);
            uint8_t next_local_mode = current.local_mode || is_near_box(neighbor, avoid_pos);
            int move_cost = PATH_STEP_COST;

            // 只有“尚未进入箱子四邻域”的远距离阶段才奖励长直线。
            // 进入四邻域的这一段仍按远距离模式计费，下一节点开始恢复普通最短路。
            if (!current.local_mode && turned) {
                move_cost += PATH_TURN_PENALTY;
            }

            int tentative_g = current.g + move_cost;
            int bucket = next_straight - 1;
            if (tentative_g >= best_g[neighbor.row][neighbor.col][dir][bucket][next_local_mode]) continue;
            if (node_count >= MAX_ASTAR_NODES || open_count >= MAX_ASTAR_NODES) {
                hit_node_limit = true;
                continue;
            }

            best_g[neighbor.row][neighbor.col][dir][bucket][next_local_mode] = tentative_g;

            AStarDirNode_t *next = &node_pool[node_count];
            next->pos = neighbor;
            next->parent_idx = (int16_t)curr_idx;
            next->g = (int16_t)tentative_g;
            next->h = (int16_t)(get_manhattan_distance(neighbor, end) * PATH_STEP_COST);
            next->f = (int16_t)(next->g + next->h);
            next->last_dir = dir;
            next->straight_len = next_straight;
            next->local_mode = next_local_mode;

            open_list[open_count++] = (int16_t)node_count;
            node_count++;
        }
    }

    result.status = hit_node_limit ? PLAN_STATUS_NODE_LIMIT : PLAN_STATUS_NO_PATH;
    return result;
}

// ==================== 观测脱离：最近普通空地 ====================
// 普通 A* 会按“步数 + 转弯惩罚”加权，可能为了少转弯选择更长路径。
// 这里先用 BFS 固定最短步数，再在最短路 DAG 上动态规划最少拐点，
// 从而严格满足“实际路径最短优先，等长时拐点更少”。
#define OBS_ROUTE_DIR_COUNT 4
#define OBS_ROUTE_UNSET     0xFFu

static int16_t s_obs_route_distance[GRID_ROWS][GRID_COLS];
static uint8_t s_obs_route_turns[GRID_ROWS][GRID_COLS][OBS_ROUTE_DIR_COUNT];
static uint8_t s_obs_route_parent_dir[GRID_ROWS][GRID_COLS][OBS_ROUTE_DIR_COUNT];
static uint8_t s_obs_route_queue[GRID_ROWS * GRID_COLS];

static bool observation_cell_is_passable(char cell) {
    return cell == '-' || cell == '.' || cell == 'C';
}

PathResult_t plan_nearest_observation_floor(
        const char map[GRID_ROWS][GRID_COLS],
        Point_t start,
        const Point_t avoid_goals[], int avoid_count,
        Point_t immediate_avoid,
        Point_t *out_goal,
        int *out_path_steps,
        int *out_turns,
        bool *out_reused_goal) {
    PathResult_t result = {0};
    static const int8_t dr[OBS_ROUTE_DIR_COUNT] = {-1, 1, 0, 0};
    static const int8_t dc[OBS_ROUTE_DIR_COUNT] = {0, 0, -1, 1};
    int head = 0;
    int tail = 0;
    int best_distance = 0x7FFF;
    int best_turns = 0x7FFF;
    Point_t best_goal = {-1, -1};
    uint8_t best_end_dir = DIR_NONE;
    bool has_fresh_goal = false;
    bool has_non_immediate_goal = false;

    result.status = PLAN_STATUS_INVALID_INPUT;
    if (out_goal != NULL) *out_goal = (Point_t){-1, -1};
    if (out_path_steps != NULL) *out_path_steps = 0;
    if (out_turns != NULL) *out_turns = 0;
    if (out_reused_goal != NULL) *out_reused_goal = false;

    if (map == NULL || !point_in_grid(start) ||
        !observation_cell_is_passable(map[start.row][start.col]) ||
        avoid_count < 0 || (avoid_count > 0 && avoid_goals == NULL)) {
        return result;
    }

    memset(s_obs_route_distance, 0xFF, sizeof(s_obs_route_distance));
    s_obs_route_distance[start.row][start.col] = 0;
    s_obs_route_queue[tail++] =
        (uint8_t)(start.row * GRID_COLS + start.col);

    while (head < tail) {
        uint8_t cell = s_obs_route_queue[head++];
        int row = cell / GRID_COLS;
        int col = cell % GRID_COLS;
        int16_t next_distance =
            (int16_t)(s_obs_route_distance[row][col] + 1);

        for (uint8_t dir = 0; dir < OBS_ROUTE_DIR_COUNT; dir++) {
            int next_row = row + dr[dir];
            int next_col = col + dc[dir];
            if (next_row < 0 || next_row >= GRID_ROWS ||
                next_col < 0 || next_col >= GRID_COLS ||
                s_obs_route_distance[next_row][next_col] >= 0 ||
                !observation_cell_is_passable(map[next_row][next_col])) {
                continue;
            }

            s_obs_route_distance[next_row][next_col] = next_distance;
            s_obs_route_queue[tail++] =
                (uint8_t)(next_row * GRID_COLS + next_col);
        }
    }

    // 只要还存在未尝试过的可达普通空地，就优先在这些新位置中选最近点。
    for (int row = 0; row < GRID_ROWS && !has_fresh_goal; row++) {
        for (int col = 0; col < GRID_COLS; col++) {
            Point_t candidate = {(int8_t)row, (int8_t)col};
            if (map[row][col] == '-' &&
                s_obs_route_distance[row][col] > 0 &&
                !point_in_list(candidate, avoid_goals, avoid_count)) {
                has_fresh_goal = true;
                break;
            }
        }
    }

    if (!has_fresh_goal) {
        for (int row = 0; row < GRID_ROWS && !has_non_immediate_goal; row++) {
            for (int col = 0; col < GRID_COLS; col++) {
                Point_t candidate = {(int8_t)row, (int8_t)col};
                if (map[row][col] == '-' &&
                    s_obs_route_distance[row][col] > 0 &&
                    !points_equal(candidate, immediate_avoid)) {
                    has_non_immediate_goal = true;
                    break;
                }
            }
        }
    }

    for (int row = 0; row < GRID_ROWS; row++) {
        for (int col = 0; col < GRID_COLS; col++) {
            Point_t candidate = {(int8_t)row, (int8_t)col};
            int distance = s_obs_route_distance[row][col];
            bool was_avoided = point_in_list(candidate, avoid_goals, avoid_count);
            if (map[row][col] != '-' || distance <= 0 ||
                (has_fresh_goal && was_avoided) ||
                (!has_fresh_goal && has_non_immediate_goal &&
                 points_equal(candidate, immediate_avoid))) {
                continue;
            }
            if (distance < best_distance) best_distance = distance;
        }
    }

    if (best_distance == 0x7FFF || best_distance + 1 > MAX_PATH_LEN) {
        result.status = (best_distance == 0x7FFF) ?
            PLAN_STATUS_NO_PATH : PLAN_STATUS_PATH_TOO_LONG;
        return result;
    }

    memset(s_obs_route_turns, OBS_ROUTE_UNSET, sizeof(s_obs_route_turns));
    memset(s_obs_route_parent_dir, OBS_ROUTE_UNSET,
           sizeof(s_obs_route_parent_dir));

    // 第一步没有“转弯”；parent=DIR_NONE 表示它的前驱就是起点。
    for (uint8_t dir = 0; dir < OBS_ROUTE_DIR_COUNT; dir++) {
        int row = start.row + dr[dir];
        int col = start.col + dc[dir];
        if (row >= 0 && row < GRID_ROWS &&
            col >= 0 && col < GRID_COLS &&
            s_obs_route_distance[row][col] == 1) {
            s_obs_route_turns[row][col][dir] = 0U;
            s_obs_route_parent_dir[row][col][dir] = DIR_NONE;
        }
    }

    // 仅沿 BFS 距离严格递增的边传播，因此所有参与比较的路径都同为最短路。
    for (int distance = 1; distance < best_distance; distance++) {
        for (int row = 0; row < GRID_ROWS; row++) {
            for (int col = 0; col < GRID_COLS; col++) {
                if (s_obs_route_distance[row][col] != distance) continue;

                for (uint8_t incoming = 0;
                     incoming < OBS_ROUTE_DIR_COUNT; incoming++) {
                    uint8_t turns = s_obs_route_turns[row][col][incoming];
                    if (turns == OBS_ROUTE_UNSET) continue;

                    for (uint8_t next_dir = 0;
                         next_dir < OBS_ROUTE_DIR_COUNT; next_dir++) {
                        int next_row = row + dr[next_dir];
                        int next_col = col + dc[next_dir];
                        uint8_t next_turns;
                        if (next_row < 0 || next_row >= GRID_ROWS ||
                            next_col < 0 || next_col >= GRID_COLS ||
                            s_obs_route_distance[next_row][next_col] !=
                                distance + 1) {
                            continue;
                        }

                        next_turns = (uint8_t)(turns +
                            ((incoming == next_dir) ? 0U : 1U));
                        if (next_turns <
                            s_obs_route_turns[next_row][next_col][next_dir]) {
                            s_obs_route_turns[next_row][next_col][next_dir] =
                                next_turns;
                            s_obs_route_parent_dir[next_row][next_col][next_dir] =
                                incoming;
                        }
                    }
                }
            }
        }
    }

    // 在最短距离候选中选择拐点最少者；完全相同时用行列顺序稳定决策。
    for (int row = 0; row < GRID_ROWS; row++) {
        for (int col = 0; col < GRID_COLS; col++) {
            Point_t candidate = {(int8_t)row, (int8_t)col};
            bool was_avoided = point_in_list(candidate, avoid_goals, avoid_count);
            if (map[row][col] != '-' ||
                s_obs_route_distance[row][col] != best_distance ||
                (has_fresh_goal && was_avoided) ||
                (!has_fresh_goal && has_non_immediate_goal &&
                 points_equal(candidate, immediate_avoid))) {
                continue;
            }

            for (uint8_t dir = 0; dir < OBS_ROUTE_DIR_COUNT; dir++) {
                uint8_t turns = s_obs_route_turns[row][col][dir];
                if (turns != OBS_ROUTE_UNSET && turns < best_turns) {
                    best_turns = turns;
                    best_goal = candidate;
                    best_end_dir = dir;
                }
            }
        }
    }

    if (!point_in_grid(best_goal) || best_end_dir >= OBS_ROUTE_DIR_COUNT) {
        result.status = PLAN_STATUS_NO_PATH;
        return result;
    }

    result.length = best_distance + 1;
    result.points[best_distance] = best_goal;
    {
        Point_t current = best_goal;
        uint8_t incoming = best_end_dir;

        for (int index = best_distance; index > 0; index--) {
            uint8_t parent_incoming =
                s_obs_route_parent_dir[current.row][current.col][incoming];
            current.row = (int8_t)(current.row - dr[incoming]);
            current.col = (int8_t)(current.col - dc[incoming]);
            result.points[index - 1] = current;

            if (index > 1 && parent_incoming >= OBS_ROUTE_DIR_COUNT) {
                memset(&result, 0, sizeof(result));
                result.status = PLAN_STATUS_NO_PATH;
                return result;
            }
            incoming = parent_incoming;
        }
    }

    if (!points_equal(result.points[0], start)) {
        memset(&result, 0, sizeof(result));
        result.status = PLAN_STATUS_NO_PATH;
        return result;
    }

    result.success = true;
    result.status = PLAN_STATUS_OK;
    if (out_goal != NULL) *out_goal = best_goal;
    if (out_path_steps != NULL) *out_path_steps = best_distance;
    if (out_turns != NULL) *out_turns = best_turns;
    if (out_reused_goal != NULL) *out_reused_goal = !has_fresh_goal;
    return result;
}

// 模拟原Python 中的 plan_push_path_simple
PathResult_t plan_push_path(uint8_t maze[GRID_ROWS][GRID_COLS], Point_t car_pos, Point_t yellow_pos, Point_t red_pos) {
    PathResult_t full_path = {0};
    full_path.status = PLAN_STATUS_NO_PATH;

    Point_t current_car = car_pos;
    Point_t current_yellow = yellow_pos;

    // 第一步：推到同一行
    if (current_yellow.row != red_pos.row) {
        Point_t push_target;
        push_target.col = current_yellow.col;
        
        if (current_yellow.row < red_pos.row) { // 需要向下推，车在上方
            push_target.row = current_yellow.row - 1;
        } else { // 需要向上推，车在下方
            push_target.row = current_yellow.row + 1;
        }

        // 规划车到推动位置的路径（避开黄块）
        PathResult_t p1 = astar_search(maze, current_car, push_target, current_yellow);
        if (!p1.success) { full_path.status = p1.status; return full_path; } // 规划失败

        // 将 p1 路径加入总路径 (跳过起点)
        for (int i = 1; i < p1.length; i++) {
            full_path.points[full_path.length++] = p1.points[i];
        }

        // 执行推动动作：车走到黄块原本的位置
        full_path.points[full_path.length++] = current_yellow;
        current_car = current_yellow;
        current_yellow.row = red_pos.row; // 黄块到达目标行
    }

    // 第二步：推到同一列
    if (current_yellow.col != red_pos.col) {
        Point_t push_target;
        push_target.row = current_yellow.row;

        int push_dir = 1; // 1向右, -1向左
        if (current_yellow.col < red_pos.col) { // 向右推，车在左侧
            push_target.col = current_yellow.col - 1;
        } else { // 向左推，车在右侧
            push_target.col = current_yellow.col + 1;
            push_dir = -1;
        }

        // 规划车到侧面的路径（避开黄块）
        PathResult_t p2 = astar_search(maze, current_car, push_target, current_yellow);
        if (!p2.success) { full_path.status = p2.status; return full_path; }

        for (int i = 1; i < p2.length; i++) {
            full_path.points[full_path.length++] = p2.points[i];
        }

        // 一步步推动直到重合
        while (current_yellow.col != red_pos.col) {
            full_path.points[full_path.length++] = current_yellow;
            current_car = current_yellow;
            current_yellow.col += push_dir;
        }
    }

    full_path.success = true;
    full_path.status = PLAN_STATUS_OK;
    return full_path;
}
// ==================== 联合求解器数据结构 ====================
// 定义一个4D状态：箱子在哪 + 车在哪
typedef struct {
    int8_t b_row, b_col; // 箱子坐标
    int8_t c_row, c_col; // 小车坐标
} State4D_t;

// 搜索节点
typedef struct {
    State4D_t state;
    int16_t parent_idx; // 记录是从哪个节点走过来的，用于回溯
    int16_t g;
    int16_t f;
    uint8_t last_dir;
    uint8_t straight_len;
    uint8_t local_mode; // 0=远距离少拐点，1=进入箱子附近后恢复普通规划
} Node4D_t;

// ==================== RT1064 共享搜索工作区 ====================
// 单箱 4D 和多箱 Push-level 搜索在调用链中是串行的，不会并发执行。
// 将两套最大的“节点池 + open 表 + 哈希表”放入 union，可显著降低静态 RAM，
// 同时保持全程静态分配，不使用 malloc。
typedef struct {
    uint8_t boxes[MAX_GLOBAL_BOXES];
    uint8_t car_cell;
    uint8_t last_box_cell;
    uint8_t moved_from;
    uint8_t move_dir;
    int16_t parent_idx;
    uint16_t g;
    uint16_t f;
} GlobalNode_t;

typedef struct {
    uint32_t key;
    uint16_t best_g;
    int16_t node_idx;
} GlobalHashEntry_t;

#if MAX_4D_NODES > 32767
#error "MAX_4D_NODES 超过 32767 时必须把 Node4D_t.parent_idx 和 open_list 改为 int32_t"
#endif
#if MAX_GLOBAL_NODES > 32767
#error "MAX_GLOBAL_NODES 超过 32767 时必须把全局节点索引改为 int32_t"
#endif
#if (GLOBAL_HASH_SIZE & (GLOBAL_HASH_SIZE - 1)) != 0
#error "GLOBAL_HASH_SIZE 必须是 2 的幂"
#endif

typedef union {
    struct {
        Node4D_t nodes[MAX_4D_NODES];
        int16_t open[MAX_4D_NODES];
    } local4d;
    struct {
        GlobalNode_t nodes[MAX_GLOBAL_NODES];
        int16_t open[MAX_GLOBAL_NODES];
        GlobalHashEntry_t hash[GLOBAL_HASH_SIZE];
    } global;
} PlannerSearchWorkspace_t;

// 防止后续误把节点宏调大后静态 RAM 悄悄失控。当前共享工作区约 192 KB。
#define PLANNER_WORKSPACE_LIMIT_BYTES 200000u
typedef char PlannerWorkspaceSizeCheck[
    (sizeof(PlannerSearchWorkspace_t) <= PLANNER_WORKSPACE_LIMIT_BYTES) ? 1 : -1];

static PlannerSearchWorkspace_t planner_search_ws;

#define node_pool        (planner_search_ws.local4d.nodes)
#define open_list        (planner_search_ws.local4d.open)
#define global_node_pool (planner_search_ws.global.nodes)
#define global_open_heap (planner_search_ws.global.open)
#define global_hash      (planner_search_ws.global.hash)

// 两个 4D 搜索分时复用同一闭表。正式规划需要 16 位表示
// “2 个阶段 × 4 个方向 × 2 种直行长度”。
static uint16_t closed_route_mask[GRID_ROWS][GRID_COLS][GRID_ROWS][GRID_COLS];

// ==================== 炸弹破壁专区实现 ====================

// 核心：幽灵推箱子算法寻找瓶颈
Point_t find_sokoban_bottleneck(uint8_t maze[GRID_ROWS][GRID_COLS], Point_t car_pos, Point_t box_pos, Point_t target_pos) {
    memset(closed_route_mask, 0, sizeof(closed_route_mask));
    int node_count = 0;
    int open_count = 0;

    Node4D_t start_node;
    start_node.state = (State4D_t){box_pos.row, box_pos.col, car_pos.row, car_pos.col};
    start_node.parent_idx = -1;
    start_node.g = 0;
    start_node.f = get_manhattan_distance(box_pos, target_pos) * 10;
    start_node.last_dir = DIR_NONE;
    start_node.straight_len = 0;
    start_node.local_mode = 0;
    
    node_pool[node_count] = start_node;
    open_list[open_count++] = node_count;
    node_count++;
    
    closed_route_mask[box_pos.row][box_pos.col][car_pos.row][car_pos.col] = 1;

    int dirs[4][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};
    int best_end_idx = -1;

    while (open_count > 0) {
        int best_idx = 0;
        for (int i = 1; i < open_count; i++) {
            if (node_pool[open_list[i]].f < node_pool[open_list[best_idx]].f) best_idx = i;
        }

        int curr_node_idx = open_list[best_idx];
        Node4D_t curr_node = node_pool[curr_node_idx];
        open_list[best_idx] = open_list[open_count - 1];
        open_count--;

        if (curr_node.state.b_row == target_pos.row && curr_node.state.b_col == target_pos.col) {
            best_end_idx = curr_node_idx;
            break; // 幽灵推箱子成功抵达终点
        }

        if (node_count >= MAX_4D_NODES) break; 

        for (int i = 0; i < 4; i++) {
            int next_c_row = curr_node.state.c_row + dirs[i][0];
            int next_c_col = curr_node.state.c_col + dirs[i][1];

            if (next_c_row < 0 || next_c_row >= GRID_ROWS || next_c_col < 0 || next_c_col >= GRID_COLS) continue;
            if (maze[next_c_row][next_c_col] == 2) continue; // 绝对不可破坏的死角（如边界外墙）

            State4D_t next_state = curr_node.state;
            next_state.c_row = next_c_row;
            next_state.c_col = next_c_col;
            
            // (鼓励寻找捷径)
            int move_cost = (maze[next_c_row][next_c_col] == 1) ? 6 : 1;

            if (next_c_row == curr_node.state.b_row && next_c_col == curr_node.state.b_col) {
                next_state.b_row += dirs[i][0];
                next_state.b_col += dirs[i][1];

                if (next_state.b_row < 0 || next_state.b_row >= GRID_ROWS || 
                    next_state.b_col < 0 || next_state.b_col >= GRID_COLS) continue;
                if (maze[next_state.b_row][next_state.b_col] == 2) continue;

                // 允许把箱子推入墙体
                move_cost += (maze[next_state.b_row][next_state.b_col] == 1) ? 6 : 2; 

                
            }

            if (closed_route_mask[next_state.b_row][next_state.b_col][next_state.c_row][next_state.c_col] == 0) {
                closed_route_mask[next_state.b_row][next_state.b_col][next_state.c_row][next_state.c_col] = 1;

                Node4D_t new_node;
                new_node.state = next_state;
                new_node.parent_idx = curr_node_idx;
                new_node.g = curr_node.g + move_cost;
                
                int h_box = get_manhattan_distance((Point_t){next_state.b_row, next_state.b_col}, target_pos) * 10;
                int h_car = get_manhattan_distance((Point_t){next_state.c_row, next_state.c_col}, (Point_t){next_state.b_row, next_state.b_col});
                new_node.f = new_node.g + h_box + h_car;
                new_node.last_dir = (uint8_t)i;
                new_node.straight_len = update_straight_len(curr_node.last_dir, (uint8_t)i, curr_node.straight_len);
                new_node.local_mode = 0;

                if (node_count >= MAX_4D_NODES || open_count >= MAX_4D_NODES) {
                    continue;
                }
                node_pool[node_count] = new_node;
                open_list[open_count++] = node_count;
                node_count++;
            }
        }
    }

    // 回溯路径，找到第一堵被穿透的墙
    if (best_end_idx != -1) {
        int trace_idx = best_end_idx;
        Point_t wall_to_break = {-1, -1};
        
        while (trace_idx != -1) {
            Node4D_t n = node_pool[trace_idx];
            
            // 记录路径上遇到的墙。因为是倒推，最后记录下的就是正向走遇到的第一堵墙
            if (maze[n.state.b_row][n.state.b_col] == 1) {
                wall_to_break = (Point_t){n.state.b_row, n.state.b_col};
            } else if (maze[n.state.c_row][n.state.c_col] == 1) {
                wall_to_break = (Point_t){n.state.c_row, n.state.c_col};
            }
            
            trace_idx = n.parent_idx;
        }
        return wall_to_break;
    }

    return (Point_t){-1, -1};
}

void apply_explosion(uint8_t maze[GRID_ROWS][GRID_COLS], Point_t bomb_target) {
    // 炸毁 3x3 范围内的墙体
    for (int r = bomb_target.row - 1; r <= bomb_target.row + 1; r++) {
        for (int c = bomb_target.col - 1; c <= bomb_target.col + 1; c++) {
            if (r >= 0 && r < GRID_ROWS && c >= 0 && c < GRID_COLS) {
                if(maze[r][c] == 1) { // 优化：只炸毁普通墙，保留其他地形特征
                    maze[r][c] = 0; 
                }
            }
        }
    }
}

PathResult_t plan_bomb_mission(uint8_t maze[GRID_ROWS][GRID_COLS], Point_t car_pos, Point_t bomb_pos, Point_t box_pos, Point_t target_pos, Point_t* target_breach) {
    PathResult_t result = {0};
    result.status = PLAN_STATUS_NO_PATH;
    bool hit_node_limit = false;

    uint8_t temp_maze[GRID_ROWS][GRID_COLS];
    memcpy(temp_maze, maze, sizeof(temp_maze));

    while (1) {
        // 1. 寻找最直接的瓶颈墙
        Point_t breach_pt = find_sokoban_bottleneck(temp_maze, car_pos, box_pos, target_pos);
        
        if (breach_pt.row == -1) {
            break; // 没有任何墙壁需要炸，或者彻底死局
        }

        // ==========================================
        // ✨ 新增机制：3x3 溅射伤害候选点搜索
        // ==========================================
        Point_t candidates[9];
        int cand_count = 0;

        // 优先把最核心的瓶颈墙放在第一位尝试
        candidates[cand_count++] = breach_pt;

        // 搜集周围 3x3 范围内的所有其他墙体（因为规定炸弹只能推进墙里）
        for (int r = breach_pt.row - 1; r <= breach_pt.row + 1; r++) {
            for (int c = breach_pt.col - 1; c <= breach_pt.col + 1; c++) {
                if (r >= 0 && r < GRID_ROWS && c >= 0 && c < GRID_COLS) {
                    if (r == breach_pt.row && c == breach_pt.col) continue; // 中心点已经加了
                    
                    // 只有是墙体，才可以作为替代的爆破目标
                    if (temp_maze[r][c] == 1) { 
                        candidates[cand_count++] = (Point_t){r, c};
                    }
                }
            }
        }

        // ==========================================
        // 逐一尝试将炸弹推入这些候选爆破点
        // ==========================================
        for (int i = 0; i < cand_count; i++) {
            Point_t cand_pt = candidates[i];

            // 伪装地图：挖掉当前测试的候选墙体
            uint8_t original_val = temp_maze[cand_pt.row][cand_pt.col];
            temp_maze[cand_pt.row][cand_pt.col] = 0;

            // 内部保护机制：在推炸弹阶段，黄箱子是绝对障碍物！
            uint8_t orig_box_val = temp_maze[box_pos.row][box_pos.col];
            temp_maze[box_pos.row][box_pos.col] = 2; 

            // 呼叫 4D 引擎：尝试把炸弹推到这个挖空的替代墙体位置
            result = plan_sokoban_coupled(temp_maze, car_pos, bomb_pos, cand_pt);

            // 恢复黄箱子状态和地图状态
            temp_maze[box_pos.row][box_pos.col] = orig_box_val;
            temp_maze[cand_pt.row][cand_pt.col] = original_val;

            if (result.success) {
                // 成功找到了一个绝佳的溅射爆破点！
                *target_breach = cand_pt; 
                return result; 
            }
            if (result.status == PLAN_STATUS_NODE_LIMIT) hit_node_limit = true;
        }

        // 如果连周边 3x3 所有的墙体都推不进去，说明这个区域彻底死锁
        // 只能把最核心的那个瓶颈墙标记为绝对死角(2)，去寻找下一个遥远的破绽
        temp_maze[breach_pt.row][breach_pt.col] = 2; 
    }

    result.status = hit_node_limit ? PLAN_STATUS_NODE_LIMIT : PLAN_STATUS_NO_PATH;
    return result; 
}


// ==================== 核心算法实现 ====================
PathResult_t plan_sokoban_coupled(uint8_t maze[GRID_ROWS][GRID_COLS], Point_t car_pos, Point_t box_pos, Point_t target_pos) {
    PathResult_t result = {0};
    result.status = PLAN_STATUS_NO_PATH;

    if (!point_in_grid(car_pos) || !point_in_grid(box_pos) || !point_in_grid(target_pos)) {
        result.status = PLAN_STATUS_INVALID_INPUT;
        return result;
    }

    memset(closed_route_mask, 0, sizeof(closed_route_mask));
    int node_count = 0;
    int open_count = 0;
    bool hit_node_limit = false;

    Node4D_t start_node;
    start_node.state = (State4D_t){box_pos.row, box_pos.col, car_pos.row, car_pos.col};
    start_node.parent_idx = -1;
    start_node.g = 0;
    start_node.f = get_manhattan_distance(box_pos, target_pos) *
                   PATH_STEP_COST * PATH_BOX_HEURISTIC_WEIGHT;
    start_node.last_dir = DIR_NONE;
    start_node.straight_len = 0;
    start_node.local_mode = is_near_box(car_pos, box_pos) ? 1u : 0u;

    node_pool[node_count] = start_node;
    open_list[open_count++] = node_count;
    node_count++;

    const int dirs[4][2] = {{-1, 0}, {1, 0}, {0, -1}, {0, 1}};

    while (open_count > 0) {
        int best_idx = 0;
        for (int i = 1; i < open_count; i++) {
            Node4D_t *cand = &node_pool[open_list[i]];
            Node4D_t *best = &node_pool[open_list[best_idx]];
            if (cand->f < best->f ||
                (cand->f == best->f && cand->g < best->g)) {
                best_idx = i;
            }
        }

        int curr_node_idx = open_list[best_idx];
        Node4D_t curr_node = node_pool[curr_node_idx];
        open_list[best_idx] = open_list[open_count - 1];
        open_count--;

        if (curr_node.state.b_row == target_pos.row && curr_node.state.b_col == target_pos.col) {
            Point_t temp_path[MAX_PATH_LEN];
            int path_len = 0;
            int trace_idx = curr_node_idx;

            while (trace_idx != -1 && path_len < MAX_PATH_LEN) {
                temp_path[path_len].row = node_pool[trace_idx].state.c_row;
                temp_path[path_len].col = node_pool[trace_idx].state.c_col;
                path_len++;
                trace_idx = node_pool[trace_idx].parent_idx;
            }

            if (trace_idx != -1) {
                result.status = PLAN_STATUS_PATH_TOO_LONG;
                return result;
            }

            for (int i = 0; i < path_len; i++) {
                result.points[i] = temp_path[path_len - 1 - i];
            }
            result.length = path_len;
            result.success = true;
            result.status = PLAN_STATUS_OK;
            if (s_stage3_checkpoint_request_active &&
                points_equal(box_pos, s_stage3_checkpoint_bomb) &&
                points_equal(target_pos, s_stage3_checkpoint_wall)) {
                s_stage3_checkpoint_request_active = 0U;
                s_stage3_checkpoint_path_ready = 1U;
                s_stage3_checkpoint_path_length = result.length;
                s_stage3_checkpoint_path_signature =
                    stage3_full_path_signature(&result);
            }
            return result;
        }

        for (uint8_t dir = 0; dir < INTERNAL_DIR_COUNT; dir++) {
            int next_c_row = curr_node.state.c_row + dirs[dir][0];
            int next_c_col = curr_node.state.c_col + dirs[dir][1];

            if (next_c_row < 0 || next_c_row >= GRID_ROWS ||
                next_c_col < 0 || next_c_col >= GRID_COLS) continue;
            if (maze[next_c_row][next_c_col] == 1 || maze[next_c_row][next_c_col] == 2) continue;

            State4D_t next_state = curr_node.state;
            next_state.c_row = (int8_t)next_c_row;
            next_state.c_col = (int8_t)next_c_col;

            Point_t curr_box = {curr_node.state.b_row, curr_node.state.b_col};
            Point_t next_car = {(int8_t)next_c_row, (int8_t)next_c_col};
            bool turned = (curr_node.last_dir != DIR_NONE && curr_node.last_dir != dir);
            uint8_t next_straight = update_straight_len(curr_node.last_dir, dir,
                                                        curr_node.straight_len);
            uint8_t next_local_mode = curr_node.local_mode || is_near_box(next_car, curr_box);
            int32_t move_cost = PATH_STEP_COST;

            // 远处：用转弯代价促使车辆提前对齐、走长直线。
            // 当前节点已经进入箱子四邻域后：完全恢复原来的最短可行规划。
            if (!curr_node.local_mode && turned) {
                move_cost += PATH_TURN_PENALTY;
            }

            bool is_push = (next_c_row == curr_node.state.b_row &&
                            next_c_col == curr_node.state.b_col);
            if (is_push) {
                next_state.b_row = (int8_t)(next_state.b_row + dirs[dir][0]);
                next_state.b_col = (int8_t)(next_state.b_col + dirs[dir][1]);

                if (next_state.b_row < 0 || next_state.b_row >= GRID_ROWS ||
                    next_state.b_col < 0 || next_state.b_col >= GRID_COLS) continue;
                if (maze[next_state.b_row][next_state.b_col] == 1 ||
                    maze[next_state.b_row][next_state.b_col] == 2) continue;
                if (is_deadlock(maze,
                                (Point_t){next_state.b_row, next_state.b_col},
                                target_pos)) continue;

                move_cost += PATH_PUSH_EXTRA_COST;
                // 推箱发生时车辆必然已在箱子四邻域，故不再叠加“短接近”惩罚。
                next_local_mode = 1u;
            }

            uint16_t state_bit = route_state_bit(next_local_mode, dir, next_straight);
            uint16_t *mask = &closed_route_mask[next_state.b_row][next_state.b_col]
                                                 [next_state.c_row][next_state.c_col];
            if ((*mask & state_bit) != 0) continue;
            if (node_count >= MAX_4D_NODES || open_count >= MAX_4D_NODES) {
                hit_node_limit = true;
                continue;
            }
            *mask |= state_bit;

            Node4D_t new_node;
            new_node.state = next_state;
            new_node.parent_idx = (int16_t)curr_node_idx;
            new_node.g = (int16_t)(curr_node.g + move_cost);
            new_node.last_dir = dir;
            new_node.straight_len = next_straight;
            new_node.local_mode = next_local_mode;

            int h_box = get_manhattan_distance(
                                (Point_t){next_state.b_row, next_state.b_col}, target_pos)
                            * PATH_STEP_COST * PATH_BOX_HEURISTIC_WEIGHT;
            int h_car = get_manhattan_distance(
                                (Point_t){next_state.c_row, next_state.c_col},
                                (Point_t){next_state.b_row, next_state.b_col});
            new_node.f = (int16_t)(new_node.g + h_box + h_car);

            node_pool[node_count] = new_node;
            open_list[open_count++] = (int16_t)node_count;
            node_count++;
        }
    }

    result.status = hit_node_limit ? PLAN_STATUS_NODE_LIMIT : PLAN_STATUS_NO_PATH;
    return result;
}

// 打印路径的调试函数
// void print_path_debug(PathResult_t path, const char* path_name) {
//     if (!path.success) {
//         printf("[失败] %s 规划失败！\n", path_name);
//         return;
//     }
    
//     printf("[成功] %s (总步数/拐点数: %d)\n", path_name, path.length);
//     printf("轨迹: ");
    
//     for (int i = 0; i < path.length; i++) {
//         printf("(%d,%d)", path.points[i].row, path.points[i].col);
//         if (i < path.length - 1) {
//             printf(" -> ");
//         }
//     }
//     printf("\n------------------------------------\n");
// }
// 获取两点之间的相对方向
static Direction_t get_direction(Point_t p1, Point_t p2) {
    if (p2.row < p1.row) return DIR_UP;
    if (p2.row > p1.row) return DIR_DOWN;
    if (p2.col < p1.col) return DIR_LEFT;
    if (p2.col > p1.col) return DIR_RIGHT;
    return DIR_NONE; // 原地不动
}

// 提取路径拐点
PathResult_t extract_optimal_corners(PathResult_t full_path) {
    PathResult_t corners = {0};
    const bool add_stage3_checkpoints =
        (s_stage3_checkpoint_path_ready != 0U &&
         full_path.success &&
         full_path.length == s_stage3_checkpoint_path_length &&
         stage3_full_path_signature(&full_path) ==
             s_stage3_checkpoint_path_signature);
    int last_kept_idx = 0;
    int first_push_idx = 0;

    if (add_stage3_checkpoints) {
        for (int i = 1; i < full_path.length; i++) {
            if (points_equal(full_path.points[i],
                             s_stage3_checkpoint_bomb)) {
                first_push_idx = i;
                break;
            }
        }
        /* Consume only the matching path; unrelated extraction cannot steal it. */
        stage3_clear_checkpoint_request();
    }
    corners.success = full_path.success;
    corners.status = full_path.status;

    // 如果路径失败或长度小于 2，直接返回原路径
    if (!full_path.success || full_path.length < 2) {
        return full_path;
    }

    // 1. 永远保留起点
    corners.points[corners.length++] = full_path.points[0];

    // 2. 遍历中间节点，判断方向是否发生突变
    for (int i = 1; i < full_path.length - 1; i++) {
        Point_t prev = full_path.points[i - 1];
        Point_t curr = full_path.points[i];
        Point_t next = full_path.points[i + 1];

        Direction_t dir1 = get_direction(prev, curr);
        Direction_t dir2 = get_direction(curr, next);

        // 如果进入当前点的方向和离开当前点的方向不同，说明这是一个拐点！
        if (dir1 != dir2 ||
            (add_stage3_checkpoints && first_push_idx > 0 &&
             i < first_push_idx &&
             i - last_kept_idx >= STAGE3_BOMB_CHECKPOINT_INTERVAL)) {
            corners.points[corners.length++] = curr;
            last_kept_idx = i;
        }
    }

    // 3. 永远保留终点
    corners.points[corners.length++] = full_path.points[full_path.length - 1];

    return corners;
}

// 检查如果把物体推到 pos 位置，是否会造成死锁
bool is_deadlock(uint8_t maze[GRID_ROWS][GRID_COLS], Point_t pos, Point_t target) {
    if (points_equal(pos, target)) return false; // 到了终点绝对安全

    // 探测四周是否有物理障碍物 (1是墙，2是别的箱子也算墙)
    bool w_up    = (pos.row - 1 < 0) || (maze[pos.row - 1][pos.col] != 0);
    bool w_down  = (pos.row + 1 >= GRID_ROWS) || (maze[pos.row + 1][pos.col] != 0);
    bool w_left  = (pos.col - 1 < 0) || (maze[pos.row][pos.col - 1] != 0);
    bool w_right = (pos.col + 1 >= GRID_COLS) || (maze[pos.row][pos.col + 1] != 0);

    // 核心死锁：箱子被推进了物理死角（相邻两面都有墙，绝对拉不出来）
    if ((w_up || w_down) && (w_left || w_right)) {
        return true;
    }

    return false; // 安全！
}
// ==================== 终极全局路径规划引擎 ====================
PathResult_t execute_global_mission(uint8_t maze[GRID_ROWS][GRID_COLS],
                                    Point_t car_pos, Point_t box_pos, Point_t tgt_pos, Point_t bomb_pos,
                                    Point_t* out_breach_pt)
{
    PathResult_t final_path = {0};
    final_path.status = PLAN_STATUS_NO_PATH;
    bool hit_node_limit = false;

    if (out_breach_pt == NULL) {
        final_path.status = PLAN_STATUS_INVALID_INPUT;
        return final_path;
    }
    out_breach_pt->row = -1;
    out_breach_pt->col = -1;

    if (box_pos.row != -1) {
        // 1. 计算普通路线
        maze[box_pos.row][box_pos.col] = 0;
        PathResult_t normal_plan = plan_sokoban_coupled(maze, car_pos, box_pos, tgt_pos);
        if (normal_plan.status == PLAN_STATUS_NODE_LIMIT) hit_node_limit = true;

        bool use_bomb = false;
        PathResult_t best_bomb_path = {0};
        Point_t best_breach_pt = {-1, -1};

        // 2. 计算爆破路线与比价
        if (bomb_pos.row != -1 && point_in_grid(bomb_pos)) {
            uint8_t old_bomb_cell = maze[bomb_pos.row][bomb_pos.col];
            maze[bomb_pos.row][bomb_pos.col] = 0;
            PathResult_t bomb_path = plan_bomb_mission(
                maze, car_pos, bomb_pos, box_pos, tgt_pos, &best_breach_pt);
            maze[bomb_pos.row][bomb_pos.col] = old_bomb_cell;

            if (bomb_path.status == PLAN_STATUS_NODE_LIMIT) hit_node_limit = true;

            if (bomb_path.success) {
                if (!normal_plan.success) {
                    use_bomb = true;
                    best_bomb_path = bomb_path;
                } else {
                    uint8_t temp_maze[GRID_ROWS][GRID_COLS];
                    memcpy(temp_maze, maze, sizeof(temp_maze));
                    apply_explosion(temp_maze, best_breach_pt);
                    temp_maze[box_pos.row][box_pos.col] = 0;

                    Point_t car_after_bomb = bomb_path.points[bomb_path.length - 1];
                    PathResult_t post_bomb_plan = plan_sokoban_coupled(
                        temp_maze, car_after_bomb, box_pos, tgt_pos);
                    if (post_bomb_plan.status == PLAN_STATUS_NODE_LIMIT) hit_node_limit = true;

                    if (post_bomb_plan.success) {
                        int bomb_total_cost = bomb_path.length + post_bomb_plan.length + 5;
                        if (bomb_total_cost < normal_plan.length) {
                            use_bomb = true;
                            best_bomb_path = bomb_path;
                        }
                    }
                }
            }
        }

        // 3. 最终决策
        if (use_bomb) {
            *out_breach_pt = best_breach_pt;
            return extract_optimal_corners(best_bomb_path);
        }
        if (normal_plan.success) {
            return extract_optimal_corners(normal_plan);
        }

        if (normal_plan.status == PLAN_STATUS_INVALID_INPUT ||
            normal_plan.status == PLAN_STATUS_PATH_TOO_LONG) {
            final_path.status = normal_plan.status;
            return final_path;
        }
    } else {
        // 无箱子模式，直接去终点
        PathResult_t direct_plan = astar_search(
            maze, car_pos, tgt_pos, (Point_t){-1, -1});
        if (direct_plan.success) return extract_optimal_corners(direct_plan);
        return direct_plan;
    }

    final_path.status = hit_node_limit ? PLAN_STATUS_NODE_LIMIT : PLAN_STATUS_NO_PATH;
    return final_path;
}


// ==================== 多箱 Push-level 全局规划器 ====================
// 节点只记录“所有箱子布局 + 小车当前可达区域 + 上一次推动的箱子位置”。
// 每次扩展只模拟一次推箱；小车走到推动站位的过程由 BFS 计算，不进入全局节点池。
// Exact car_cell + move_dir are part of state identity; region is not.
static uint8_t global_push_dist[MAX_GLOBAL_BOXES][GRID_ROWS][GRID_COLS];
static int16_t global_reach_dist[GRID_ROWS][GRID_COLS];
static Point_t global_bfs_queue[GRID_ROWS * GRID_COLS];

#define GLOBAL_ROUTE_STATE_COUNT (GRID_ROWS * GRID_COLS * INTERNAL_DIR_COUNT)
static uint16_t global_reach_cost[GRID_ROWS][GRID_COLS][INTERNAL_DIR_COUNT];
static uint16_t global_route_queue[GLOBAL_ROUTE_STATE_COUNT];
static uint8_t global_route_in_queue[GLOBAL_ROUTE_STATE_COUNT];



static uint8_t global_point_to_cell(Point_t p) {
    return (uint8_t)(p.row * GRID_COLS + p.col);
}

static Point_t global_cell_to_point(uint8_t cell) {
    Point_t p;
    p.row = (int8_t)(cell / GRID_COLS);
    p.col = (int8_t)(cell % GRID_COLS);
    return p;
}

static bool global_cell_in_boxes(const uint8_t boxes[], int box_count, uint8_t cell) {
    for (int i = 0; i < box_count; i++) {
        if (boxes[i] == cell) return true;
    }
    return false;
}

static void global_sort_cells(uint8_t cells[], int count) {
    for (int i = 1; i < count; i++) {
        uint8_t v = cells[i];
        int j = i - 1;
        while (j >= 0 && cells[j] > v) {
            cells[j + 1] = cells[j];
            j--;
        }
        cells[j + 1] = v;
    }
}

static bool global_is_floor(uint8_t maze[GRID_ROWS][GRID_COLS], Point_t p) {
    return point_in_grid(p) && maze[p.row][p.col] == 0;
}

// 在固定箱子布局下计算小车可达区域和到各格的最短步数。
// 返回当前可达区域的最小格编号，用于将“同一区域内不同车位”合并成一个全局状态。
// The region id is now only a validity check for the exact car state.
static uint8_t global_compute_reachable(uint8_t maze[GRID_ROWS][GRID_COLS],
                                        const uint8_t boxes[], int box_count,
                                        uint8_t start_cell) {
    for (int r = 0; r < GRID_ROWS; r++) {
        for (int c = 0; c < GRID_COLS; c++) {
            global_reach_dist[r][c] = -1;
        }
    }

    Point_t start = global_cell_to_point(start_cell);
    if (!global_is_floor(maze, start) || global_cell_in_boxes(boxes, box_count, start_cell)) {
        return 0xFF;
    }

    int q_head = 0, q_tail = 0;
    global_bfs_queue[q_tail++] = start;
    global_reach_dist[start.row][start.col] = 0;
    uint8_t min_cell = start_cell;
    static const int8_t dr[4] = {-1, 1, 0, 0};
    static const int8_t dc[4] = {0, 0, -1, 1};

    while (q_head < q_tail) {
        Point_t cur = global_bfs_queue[q_head++];
        uint8_t cur_cell = global_point_to_cell(cur);
        if (cur_cell < min_cell) min_cell = cur_cell;

        for (int d = 0; d < 4; d++) {
            Point_t nxt = {(int8_t)(cur.row + dr[d]), (int8_t)(cur.col + dc[d])};
            if (!global_is_floor(maze, nxt)) continue;
            if (global_reach_dist[nxt.row][nxt.col] >= 0) continue;
            uint8_t nxt_cell = global_point_to_cell(nxt);
            if (global_cell_in_boxes(boxes, box_count, nxt_cell)) continue;
            global_reach_dist[nxt.row][nxt.col] = (int16_t)(global_reach_dist[cur.row][cur.col] + 1);
            global_bfs_queue[q_tail++] = nxt;
        }
    }
    return min_cell;
}

// Minimum route cost for every arrival direction. The previous push direction
// is the car heading; DIR_NONE lets the initial route start without a turn.
static void global_compute_route_costs(uint8_t maze[GRID_ROWS][GRID_COLS],
                                       const uint8_t boxes[], int box_count,
                                       uint8_t start_cell, uint8_t start_dir) {
    memset(global_reach_cost, 0xFF, sizeof(global_reach_cost));
    memset(global_route_in_queue, 0, sizeof(global_route_in_queue));

    Point_t start = global_cell_to_point(start_cell);
    if (!global_is_floor(maze, start) ||
        global_cell_in_boxes(boxes, box_count, start_cell)) {
        return;
    }

    int q_head = 0;
    int q_tail = 0;
    int q_count = 0;
    int first_dir = (start_dir < INTERNAL_DIR_COUNT) ? start_dir : 0;
    int last_dir = (start_dir < INTERNAL_DIR_COUNT) ?
                       start_dir : INTERNAL_DIR_COUNT - 1;

    for (int dir = first_dir; dir <= last_dir; dir++) {
        uint16_t state = (uint16_t)(start_cell * INTERNAL_DIR_COUNT + dir);
        global_reach_cost[start.row][start.col][dir] = 0;
        global_route_queue[q_tail] = state;
        q_tail = (q_tail + 1) % GLOBAL_ROUTE_STATE_COUNT;
        q_count++;
        global_route_in_queue[state] = 1;
    }

    static const int8_t dr[4] = {-1, 1, 0, 0};
    static const int8_t dc[4] = {0, 0, -1, 1};

    while (q_count > 0) {
        uint16_t state = global_route_queue[q_head];
        q_head = (q_head + 1) % GLOBAL_ROUTE_STATE_COUNT;
        q_count--;
        global_route_in_queue[state] = 0;

        uint8_t cell = (uint8_t)(state / INTERNAL_DIR_COUNT);
        uint8_t incoming_dir = (uint8_t)(state % INTERNAL_DIR_COUNT);
        Point_t cur = global_cell_to_point(cell);
        uint16_t current_cost = global_reach_cost[cur.row][cur.col][incoming_dir];

        for (uint8_t dir = 0; dir < INTERNAL_DIR_COUNT; dir++) {
            Point_t nxt = {
                (int8_t)(cur.row + dr[dir]),
                (int8_t)(cur.col + dc[dir])
            };
            if (!global_is_floor(maze, nxt)) continue;

            uint8_t next_cell = global_point_to_cell(nxt);
            if (global_cell_in_boxes(boxes, box_count, next_cell)) continue;

            uint32_t next_cost32 = (uint32_t)current_cost + GLOBAL_WALK_COST;
            if (incoming_dir != dir) next_cost32 += GLOBAL_TURN_COST;
            if (next_cost32 >= 0xFFFFu) continue;

            uint16_t next_cost = (uint16_t)next_cost32;
            if (next_cost >= global_reach_cost[nxt.row][nxt.col][dir]) continue;
            global_reach_cost[nxt.row][nxt.col][dir] = next_cost;

            uint16_t next_state =
                (uint16_t)(next_cell * INTERNAL_DIR_COUNT + dir);
            if (!global_route_in_queue[next_state]) {
                global_route_queue[q_tail] = next_state;
                q_tail = (q_tail + 1) % GLOBAL_ROUTE_STATE_COUNT;
                q_count++;
                global_route_in_queue[next_state] = 1;
            }
        }
    }
}

static bool global_is_target_cell(uint8_t cell, const uint8_t targets[], int target_count) {
    for (int i = 0; i < target_count; i++) {
        if (targets[i] == cell) return true;
    }
    return false;
}

static bool global_goal_reached(const uint8_t boxes[], int box_count,
                                const uint8_t targets[], int target_count) {
    for (int i = 0; i < box_count; i++) {
        if (!global_is_target_cell(boxes[i], targets, target_count)) return false;
    }
    return true;
}

// 反向“拉箱”BFS：从每个目标反推箱子可到达的格子。
// 反推 x -> p 时，要求 p 和 p-dir（小车推动站位）均为空地。
static void global_build_push_dist(uint8_t maze[GRID_ROWS][GRID_COLS],
                                   const uint8_t targets[], int target_count) {
    static const int8_t dr[4] = {-1, 1, 0, 0};
    static const int8_t dc[4] = {0, 0, -1, 1};

    for (int t = 0; t < MAX_GLOBAL_BOXES; t++) {
        memset(global_push_dist[t], 0xFF, sizeof(global_push_dist[t]));
    }

    for (int t = 0; t < target_count; t++) {
        Point_t target = global_cell_to_point(targets[t]);
        int q_head = 0, q_tail = 0;
        global_bfs_queue[q_tail++] = target;
        global_push_dist[t][target.row][target.col] = 0;

        while (q_head < q_tail) {
            Point_t cur = global_bfs_queue[q_head++];
            uint8_t cur_dist = global_push_dist[t][cur.row][cur.col];

            for (int d = 0; d < 4; d++) {
                Point_t prev = {(int8_t)(cur.row - dr[d]), (int8_t)(cur.col - dc[d])};
                Point_t stand = {(int8_t)(prev.row - dr[d]), (int8_t)(prev.col - dc[d])};
                if (!global_is_floor(maze, prev) || !global_is_floor(maze, stand)) continue;
                if (global_push_dist[t][prev.row][prev.col] != 0xFF) continue;
                global_push_dist[t][prev.row][prev.col] = (uint8_t)(cur_dist + 1);
                global_bfs_queue[q_tail++] = prev;
            }
        }
    }
}

// 使用位掩码 DP 求“当前箱子到任意目标的一一匹配最小剩余推动数”。
// 该值忽略其他箱子的相互阻挡，因此不会高估，可作为 A* 启发式。
static uint32_t global_assignment_heuristic(const uint8_t boxes[], int box_count,
                                            int target_count) {
    const uint32_t INF = 0x3FFFFFFFu;
    uint32_t dp[1u << MAX_GLOBAL_BOXES];
    int max_mask = 1 << target_count;
    for (int i = 0; i < max_mask; i++) dp[i] = INF;
    dp[0] = 0;

    for (int mask = 0; mask < max_mask; mask++) {
        if (dp[mask] == INF) continue;
        int assigned = 0;
        for (int x = mask; x; x >>= 1) assigned += x & 1;
        if (assigned >= box_count) continue;
        Point_t box = global_cell_to_point(boxes[assigned]);

        for (int t = 0; t < target_count; t++) {
            if (mask & (1 << t)) continue;
            uint8_t d = global_push_dist[t][box.row][box.col];
            if (d == 0xFF) continue;
            int next_mask = mask | (1 << t);
            uint32_t val = dp[mask] + (uint32_t)d * GLOBAL_PUSH_COST;
            if (val < dp[next_mask]) dp[next_mask] = val;
        }
    }

    uint32_t best = INF;
    for (int mask = 0; mask < max_mask; mask++) {
        int bits = 0;
        for (int x = mask; x; x >>= 1) bits += x & 1;
        if (bits == box_count && dp[mask] < best) best = dp[mask];
    }
    return best;
}

static bool global_box_has_any_target_route(uint8_t box_cell, int target_count) {
    Point_t p = global_cell_to_point(box_cell);
    for (int t = 0; t < target_count; t++) {
        if (global_push_dist[t][p.row][p.col] != 0xFF) return true;
    }
    return false;
}

static uint32_t global_state_key(const GlobalNode_t *node, int box_count) {
    uint32_t h = 2166136261u;
    h ^= (uint32_t)box_count; h *= 16777619u;
    for (int i = 0; i < box_count; i++) {
        h ^= node->boxes[i]; h *= 16777619u;
    }
    h ^= node->car_cell; h *= 16777619u;
    h ^= node->last_box_cell; h *= 16777619u;
    h ^= node->move_dir; h *= 16777619u;
    return h;
}

static bool global_same_state(const GlobalNode_t *a, const GlobalNode_t *b, int box_count) {
    if (a->car_cell != b->car_cell ||
        a->last_box_cell != b->last_box_cell ||
        a->move_dir != b->move_dir) return false;
    return memcmp(a->boxes, b->boxes, (size_t)box_count) == 0;
}

// 返回：-1=未见过；>=0=对应哈希槽。
static int global_hash_find_slot(const GlobalNode_t *node, int box_count, uint32_t key,
                                 bool *found_same_state) {
    uint32_t slot = (uint32_t)key & (GLOBAL_HASH_SIZE - 1u);
    *found_same_state = false;

    for (uint32_t probe = 0; probe < GLOBAL_HASH_SIZE; probe++) {
        GlobalHashEntry_t *entry = &global_hash[slot];
        if (entry->node_idx < 0) return (int)slot;
        if (entry->key == key &&
            global_same_state(node, &global_node_pool[entry->node_idx], box_count)) {
            *found_same_state = true;
            return (int)slot;
        }
        slot = (slot + 1u) & (GLOBAL_HASH_SIZE - 1u);
    }
    return -1;
}

static bool global_node_is_current_best(int node_idx, int box_count) {
    GlobalNode_t *node = &global_node_pool[node_idx];
    uint32_t key = global_state_key(node, box_count);
    bool found = false;
    int slot = global_hash_find_slot(node, box_count, key, &found);
    return slot >= 0 && found && global_hash[slot].node_idx == node_idx &&
           global_hash[slot].best_g == node->g;
}

static bool global_heap_better(int lhs_idx, int rhs_idx) {
    const GlobalNode_t *a = &global_node_pool[lhs_idx];
    const GlobalNode_t *b = &global_node_pool[rhs_idx];
    if (a->f != b->f) return a->f < b->f;
    if (a->g != b->g) return a->g > b->g; // 同 f 时偏向更深入节点
    return lhs_idx < rhs_idx;
}

static void global_heap_push(int16_t node_idx, int *heap_count) {
    int i = (*heap_count)++;
    global_open_heap[i] = node_idx;
    while (i > 0) {
        int parent = (i - 1) / 2;
        if (!global_heap_better(global_open_heap[i], global_open_heap[parent])) break;
        int16_t tmp = global_open_heap[i];
        global_open_heap[i] = global_open_heap[parent];
        global_open_heap[parent] = tmp;
        i = parent;
    }
}

static int16_t global_heap_pop(int *heap_count) {
    int16_t result = global_open_heap[0];
    (*heap_count)--;
    if (*heap_count <= 0) return result;
    global_open_heap[0] = global_open_heap[*heap_count];
    int i = 0;
    while (1) {
        int left = i * 2 + 1;
        int right = left + 1;
        int best = i;
        if (left < *heap_count && global_heap_better(global_open_heap[left], global_open_heap[best])) best = left;
        if (right < *heap_count && global_heap_better(global_open_heap[right], global_open_heap[best])) best = right;
        if (best == i) break;
        int16_t tmp = global_open_heap[i];
        global_open_heap[i] = global_open_heap[best];
        global_open_heap[best] = tmp;
        i = best;
    }
    return result;
}

static bool global_reconstruct_actions(int goal_idx, GlobalPushPlan_t *plan) {
    GlobalPushAction_t reversed[MAX_GLOBAL_PUSH_ACTIONS];
    int count = 0;
    int idx = goal_idx;

    while (idx >= 0 && global_node_pool[idx].parent_idx >= 0) {
        if (count >= MAX_GLOBAL_PUSH_ACTIONS) {
            plan->status = PLAN_STATUS_PATH_TOO_LONG;
            return false;
        }
        GlobalNode_t *n = &global_node_pool[idx];
        Point_t from = global_cell_to_point(n->moved_from);
        static const int8_t dr[4] = {-1, 1, 0, 0};
        static const int8_t dc[4] = {0, 0, -1, 1};
        Point_t to = {(int8_t)(from.row + dr[n->move_dir]),
                      (int8_t)(from.col + dc[n->move_dir])};
        reversed[count++] = (GlobalPushAction_t){from, to, (Direction_t)n->move_dir};
        idx = n->parent_idx;
    }

    for (int i = 0; i < count; i++) {
        plan->actions[i] = reversed[count - 1 - i];
    }
    plan->action_count = count;
    return true;
}

GlobalPushPlan_t plan_all_boxes_global(uint8_t maze[GRID_ROWS][GRID_COLS],
                                       Point_t car_pos,
                                       Point_t boxes[], int box_count,
                                       Point_t targets[], int target_count) {
    GlobalPushPlan_t plan;
    memset(&plan, 0, sizeof(plan));
    plan.status = PLAN_STATUS_NO_PATH;

    if (!point_in_grid(car_pos) || box_count <= 0 || box_count > MAX_GLOBAL_BOXES ||
        target_count < box_count || target_count > MAX_GLOBAL_BOXES) {
        plan.status = PLAN_STATUS_INVALID_INPUT;
        return plan;
    }

    uint8_t wall_maze[GRID_ROWS][GRID_COLS];
    memcpy(wall_maze, maze, sizeof(wall_maze));
    uint8_t target_cells[MAX_GLOBAL_BOXES];

    for (int i = 0; i < box_count; i++) {
        if (!point_in_grid(boxes[i])) {
            plan.status = PLAN_STATUS_INVALID_INPUT;
            return plan;
        }
        // 调用者可传入“所有箱子已标成障碍”的基础图；全局规划器内部统一清除箱子格。
        wall_maze[boxes[i].row][boxes[i].col] = 0;
    }
    for (int i = 0; i < target_count; i++) {
        if (!point_in_grid(targets[i])) {
            plan.status = PLAN_STATUS_INVALID_INPUT;
            return plan;
        }
        target_cells[i] = global_point_to_cell(targets[i]);
    }
    if (!global_is_floor(wall_maze, car_pos)) {
        plan.status = PLAN_STATUS_INVALID_INPUT;
        return plan;
    }

    global_build_push_dist(wall_maze, target_cells, target_count);
    memset(global_hash, 0, sizeof(global_hash));
    for (int i = 0; i < GLOBAL_HASH_SIZE; i++) global_hash[i].node_idx = -1;

    GlobalNode_t start;
    memset(&start, 0, sizeof(start));
    for (int i = 0; i < box_count; i++) start.boxes[i] = global_point_to_cell(boxes[i]);
    global_sort_cells(start.boxes, box_count);
    start.car_cell = global_point_to_cell(car_pos);
    start.last_box_cell = 0xFF;
    start.moved_from = 0xFF;
    start.move_dir = DIR_NONE;
    start.parent_idx = -1;
    start.g = 0;
    if (global_compute_reachable(wall_maze, start.boxes, box_count,
                                 start.car_cell) == 0xFF) {
        plan.status = PLAN_STATUS_INVALID_INPUT;
        return plan;
    }

    uint32_t h0 = global_assignment_heuristic(start.boxes, box_count, target_count);
    if (h0 >= 0x3FFFFFFFu) {
        plan.status = PLAN_STATUS_NO_PATH;
        return plan;
    }
    uint32_t start_f32 = h0 * GLOBAL_HEURISTIC_WEIGHT;
    start.f = (uint16_t)(start_f32 > 65535u ? 65535u : start_f32);

    int node_count = 1;
    int heap_count = 0;
    global_node_pool[0] = start;
    global_heap_push(0, &heap_count);

    uint32_t start_key = global_state_key(&start, box_count);
    bool found = false;
    int start_slot = global_hash_find_slot(&start, box_count, start_key, &found);
    if (start_slot < 0) {
        plan.status = PLAN_STATUS_NODE_LIMIT;
        return plan;
    }
        global_hash[start_slot].key = start_key;
    global_hash[start_slot].best_g = 0;
    global_hash[start_slot].node_idx = 0;

    static const int8_t dr[4] = {-1, 1, 0, 0};
    static const int8_t dc[4] = {0, 0, -1, 1};
    bool hit_node_limit = false;
    int best_goal_idx = -1;
    uint16_t best_goal_cost = 0xFFFFu;
    int refinement_stop = -1;

    while (heap_count > 0) {
        int curr_idx = global_heap_pop(&heap_count);
        if (!global_node_is_current_best(curr_idx, box_count)) continue;
        GlobalNode_t current = global_node_pool[curr_idx];
        plan.expanded_nodes++;

        if (global_goal_reached(current.boxes, box_count, target_cells, target_count)) {
            if (current.g < best_goal_cost) {
                best_goal_idx = curr_idx;
                best_goal_cost = current.g;
            }
            if (refinement_stop < 0) {
                refinement_stop = plan.expanded_nodes + GLOBAL_GOAL_REFINEMENT_NODES;
            }
            if (plan.expanded_nodes >= refinement_stop) break;
            continue;
        }
        if (best_goal_idx >= 0 && plan.expanded_nodes >= refinement_stop) break;
        if (best_goal_idx >= 0 && current.g >= best_goal_cost) continue;


        // BFS 同时给出各推动站位的最短步数。
        uint8_t region = global_compute_reachable(wall_maze, current.boxes, box_count, current.car_cell);
        if (region == 0xFF) continue;
        // Add heading and turn cost after the reachability BFS.
        global_compute_route_costs(wall_maze, current.boxes, box_count,
                                   current.car_cell, current.move_dir);

        for (int b = 0; b < box_count; b++) {
            Point_t box = global_cell_to_point(current.boxes[b]);
            for (uint8_t dir = 0; dir < 4; dir++) {
                Point_t dest = {(int8_t)(box.row + dr[dir]), (int8_t)(box.col + dc[dir])};
                Point_t stand = {(int8_t)(box.row - dr[dir]), (int8_t)(box.col - dc[dir])};
                if (!global_is_floor(wall_maze, dest) || !global_is_floor(wall_maze, stand)) continue;

                uint8_t dest_cell = global_point_to_cell(dest);
                uint8_t stand_cell = global_point_to_cell(stand);
                if (global_cell_in_boxes(current.boxes, box_count, dest_cell)) continue;
                if (global_cell_in_boxes(current.boxes, box_count, stand_cell)) continue;
                if (global_reach_dist[stand.row][stand.col] < 0) continue;

                uint16_t approach_cost = 0xFFFFu;
                for (uint8_t incoming_dir = 0;
                     incoming_dir < INTERNAL_DIR_COUNT;
                     incoming_dir++) {
                    uint16_t cost =
                        global_reach_cost[stand.row][stand.col][incoming_dir];
                    if (cost == 0xFFFFu) continue;
                    uint32_t aligned_cost = (uint32_t)cost +
                        ((incoming_dir != dir) ? GLOBAL_TURN_COST : 0u);
                    if (aligned_cost < approach_cost) {
                        approach_cost = (uint16_t)aligned_cost;
                    }
                }
                if (approach_cost == 0xFFFFu) continue;
                if (!global_box_has_any_target_route(dest_cell, target_count)) continue;

                if (node_count >= MAX_GLOBAL_NODES || heap_count >= MAX_GLOBAL_NODES) {
                    hit_node_limit = true;
                    continue;
                }

                GlobalNode_t next = current;
                next.parent_idx = (int16_t)curr_idx;
                next.moved_from = current.boxes[b];
                next.move_dir = dir;
                next.car_cell = current.boxes[b]; // 推完后车在箱子的旧位置
                next.boxes[b] = dest_cell;
                global_sort_cells(next.boxes, box_count);
                next.last_box_cell = dest_cell;

                uint32_t switch_cost = (current.last_box_cell != 0xFF &&
                                        current.last_box_cell != current.boxes[b])
                                           ? GLOBAL_BOX_SWITCH_PENALTY : 0u;
                uint32_t next_g32 = (uint32_t)current.g + GLOBAL_PUSH_COST +
                                    approach_cost +
                                    switch_cost;
                if (next_g32 > 65535u) continue;
                next.g = (uint16_t)next_g32;

                uint32_t h = global_assignment_heuristic(next.boxes, box_count, target_count);
                if (h >= 0x3FFFFFFFu) continue;
                if (best_goal_idx >= 0 && next_g32 + h >= best_goal_cost) continue;

                uint32_t next_f32 = next_g32 + h * GLOBAL_HEURISTIC_WEIGHT;
                next.f = (uint16_t)(next_f32 > 65535u ? 65535u : next_f32);

                uint32_t key = global_state_key(&next, box_count);
                bool same = false;
                int slot = global_hash_find_slot(&next, box_count, key, &same);
                if (slot < 0) {
                    hit_node_limit = true;
                    continue;
                }
                if (same && global_hash[slot].best_g <= next.g) continue;

                int new_idx = node_count++;
                global_node_pool[new_idx] = next;
                                global_hash[slot].key = key;
                global_hash[slot].best_g = next.g;
                global_hash[slot].node_idx = (int16_t)new_idx;
                global_heap_push((int16_t)new_idx, &heap_count);
            }
        }
    }
    if (best_goal_idx >= 0) {
        plan.success = global_reconstruct_actions(best_goal_idx, &plan);
        if (plan.success) {
            plan.status = PLAN_STATUS_OK;
            plan.total_cost = (int)best_goal_cost;
        }
        return plan;
    }


    plan.status = hit_node_limit ? PLAN_STATUS_NODE_LIMIT : PLAN_STATUS_NO_PATH;
    return plan;
}

PathResult_t build_global_next_motion_segment(uint8_t maze[GRID_ROWS][GRID_COLS],
                                              Point_t car_pos,
                                              Point_t boxes[], int box_count,
                                              const GlobalPushPlan_t *plan,
                                              Point_t *out_box_start,
                                              Point_t *out_box_end,
                                              int *out_consumed_actions) {
    PathResult_t full = {0};
    full.status = PLAN_STATUS_NO_PATH;
    if (out_box_start) *out_box_start = (Point_t){-1, -1};
    if (out_box_end) *out_box_end = (Point_t){-1, -1};
    if (out_consumed_actions) *out_consumed_actions = 0;

    if (plan == NULL || !plan->success || plan->action_count <= 0 ||
        !point_in_grid(car_pos) || box_count <= 0 || box_count > MAX_GLOBAL_BOXES) {
        full.status = PLAN_STATUS_INVALID_INPUT;
        return full;
    }

    const GlobalPushAction_t *first = &plan->actions[0];
    int consume = 1;
    while (consume < plan->action_count && consume < GLOBAL_EXEC_MAX_PUSHES_PER_SEGMENT) {
        const GlobalPushAction_t *prev = &plan->actions[consume - 1];
        const GlobalPushAction_t *cur = &plan->actions[consume];
        if (cur->dir != first->dir || !points_equal(cur->box_from, prev->box_to)) break;
        consume++;
    }

    uint8_t move_maze[GRID_ROWS][GRID_COLS];
    memcpy(move_maze, maze, sizeof(move_maze));
    // 无论调用者是否已将箱子标障碍，这里都明确设置，防止小车绕行穿箱。
    for (int i = 0; i < box_count; i++) {
        if (point_in_grid(boxes[i])) move_maze[boxes[i].row][boxes[i].col] = 1;
    }

    static const int8_t dr[4] = {-1, 1, 0, 0};
    static const int8_t dc[4] = {0, 0, -1, 1};
    Point_t stand = {(int8_t)(first->box_from.row - dr[first->dir]),
                     (int8_t)(first->box_from.col - dc[first->dir])};

    PathResult_t approach = astar_search(move_maze, car_pos, stand, first->box_from);
    if (!approach.success) return approach;

    for (int i = 0; i < approach.length; i++) {
        if (full.length >= MAX_PATH_LEN) {
            full.success = false;
            full.status = PLAN_STATUS_PATH_TOO_LONG;
            return full;
        }
        full.points[full.length++] = approach.points[i];
    }

    for (int i = 0; i < consume; i++) {
        if (full.length >= MAX_PATH_LEN) {
            full.success = false;
            full.status = PLAN_STATUS_PATH_TOO_LONG;
            return full;
        }
        // 推一次后，车进入箱子推动前的位置。
        if (full.length == 0 || !points_equal(full.points[full.length - 1], plan->actions[i].box_from)) {
            full.points[full.length++] = plan->actions[i].box_from;
        }
    }

    full.success = true;
    full.status = PLAN_STATUS_OK;
    if (out_box_start) *out_box_start = first->box_from;
    if (out_box_end) *out_box_end = plan->actions[consume - 1].box_to;
    if (out_consumed_actions) *out_consumed_actions = consume;
    return extract_optimal_corners(full);
}

PathResult_t plan_all_boxes_global_next_segment(uint8_t maze[GRID_ROWS][GRID_COLS],
                                                Point_t car_pos,
                                                Point_t boxes[], int box_count,
                                                Point_t targets[], int target_count,
                                                Point_t *out_box_start,
                                                Point_t *out_box_end,
                                                int *out_total_pushes,
                                                int *out_expanded_nodes,
                                                int *out_total_cost,
                                                int *out_segment_pushes) {
    GlobalPushPlan_t plan = plan_all_boxes_global(maze, car_pos, boxes, box_count,
                                                  targets, target_count);
    if (out_total_pushes) *out_total_pushes = plan.action_count;
    if (out_expanded_nodes) *out_expanded_nodes = plan.expanded_nodes;
    if (out_total_cost) *out_total_cost = plan.total_cost;
    if (out_segment_pushes) *out_segment_pushes = 0;

    if (!plan.success) {
        PathResult_t result = {0};
        result.status = plan.status;
        return result;
    }

    return build_global_next_motion_segment(maze, car_pos, boxes, box_count, &plan,
                                            out_box_start, out_box_end,
                                            out_segment_pushes);
}

// ==================== 新增：极速 2D BFS 评估器 ====================
static int get_2d_path_length(uint8_t maze[GRID_ROWS][GRID_COLS], Point_t start, Point_t end) {
    uint8_t visited[GRID_ROWS][GRID_COLS];
    memset(visited, 0, sizeof(visited));
    
    Point_t q[GRID_ROWS * GRID_COLS];
    int dist[GRID_ROWS * GRID_COLS];
    int head = 0, tail = 0;
    
    q[tail] = start;
    dist[tail++] = 0;
    visited[start.row][start.col] = 1;
    
    int dirs[4][2] = {{-1,0}, {1,0}, {0,-1}, {0,1}};
    
    while(head < tail) {
        Point_t curr = q[head];
        int d = dist[head++];
        if(curr.row == end.row && curr.col == end.col) return d;
        for(int i=0; i<4; i++) {
            int nr = curr.row + dirs[i][0], nc = curr.col + dirs[i][1];
            if(nr>=0 && nr<GRID_ROWS && nc>=0 && nc<GRID_COLS) {
                if(!visited[nr][nc] && maze[nr][nc] == 0) {
                    visited[nr][nc] = 1;
                    q[tail] = (Point_t){nr, nc};
                    dist[tail++] = d + 1;
                }
            }
        }
    }
    return 9999;
}

// ==================== 新增：获取最优箱子分配 ====================
typedef struct {
    int box_count;
    int dest_count;
    int dist[MAX_BOX_ASSIGNMENT][MAX_BOX_ASSIGNMENT];
    uint8_t used_dest[MAX_BOX_ASSIGNMENT];
    int current_perm[MAX_BOX_ASSIGNMENT];
    int best_perm[MAX_BOX_ASSIGNMENT];
    int best_cost;
} AssignmentSearch_t;

static void assignment_dfs(AssignmentSearch_t *ctx, int box_idx, int cost_so_far) {
    if (cost_so_far >= ctx->best_cost) return;
    if (box_idx >= ctx->box_count) {
        ctx->best_cost = cost_so_far;
        for (int i = 0; i < ctx->box_count; i++) {
            ctx->best_perm[i] = ctx->current_perm[i];
        }
        return;
    }

    for (int t = 0; t < ctx->dest_count; t++) {
        if (ctx->used_dest[t]) continue;
        int d = ctx->dist[box_idx][t];
        if (d >= 9999) continue;

        ctx->used_dest[t] = 1;
        ctx->current_perm[box_idx] = t;
        assignment_dfs(ctx, box_idx + 1, cost_so_far + d);
        ctx->used_dest[t] = 0;
    }
}

static void get_best_permutation(uint8_t maze[GRID_ROWS][GRID_COLS],
                                 Point_t boxes[], int box_count,
                                 Point_t dests[], int dest_count,
                                 int best_perm_out[]) {
    for (int i = 0; i < MAX_BOX_ASSIGNMENT; i++) best_perm_out[i] = -1;

    if (box_count <= 0 || dest_count <= 0 || box_count > dest_count ||
        box_count > MAX_BOX_ASSIGNMENT || dest_count > MAX_BOX_ASSIGNMENT) {
        return;
    }

    AssignmentSearch_t ctx;
    memset(&ctx, 0, sizeof(ctx));
    ctx.box_count = box_count;
    ctx.dest_count = dest_count;
    ctx.best_cost = 0x3FFFFFFF;

    for (int b = 0; b < box_count; b++) {
        for (int t = 0; t < dest_count; t++) {
            ctx.dist[b][t] = get_2d_path_length(maze, boxes[b], dests[t]);
        }
    }

    assignment_dfs(&ctx, 0, 0);
    if (ctx.best_cost == 0x3FFFFFFF) return;

    for (int i = 0; i < box_count; i++) {
        best_perm_out[i] = ctx.best_perm[i];
    }
}

static int get_optimal_assignment_cost(uint8_t maze[GRID_ROWS][GRID_COLS], Point_t boxes[], int box_count, Point_t dests[], int dest_count) {
    int perm[MAX_BOX_ASSIGNMENT];
    get_best_permutation(maze, boxes, box_count, dests, dest_count, perm);
    if (box_count <= 0 || perm[0] == -1) return 9999;

    int cost = 0;
    for (int i = 0; i < box_count; i++) {
        cost += get_2d_path_length(maze, boxes[i], dests[perm[i]]);
    }
    return cost;
}

// ==================== 新增：4D 物理幽灵测算 ====================
// 引入车身位置校验，彻底识破物理死角；同时保留搜索状态，避免把
// NODE_LIMIT/INVALID_INPUT 错当成已经证明的死锁。
static int evaluate_boxes_with_ghost_4d(
        uint8_t base_maze[GRID_ROWS][GRID_COLS],
        Point_t car_pos,
        Point_t boxes[], int box_count,
        Point_t dests[], int dest_count,
        PlanStatus_t *out_status) {
    GlobalPushPlan_t plan = plan_all_boxes_global(base_maze, car_pos,
                                                  boxes, box_count,
                                                  dests, dest_count);
    if (out_status != NULL) *out_status = plan.status;
    if (!plan.success) return 99999;
    return plan.total_cost;
}


// 固定对应任务的物理可行性验证：只允许 fixed_box 被推动到 fixed_target，
// 其余箱子全部保持实体障碍。用于“科目二 + 炸弹”开荒方案筛选。
static int evaluate_fixed_pair_with_ghost_4d(
        uint8_t base_maze[GRID_ROWS][GRID_COLS],
        Point_t car_pos,
        Point_t boxes[], int box_count,
        Point_t fixed_box,
        Point_t fixed_target,
        PlanStatus_t *out_status) {
    if (out_status != NULL) *out_status = PLAN_STATUS_INVALID_INPUT;
    if (!point_in_grid(car_pos) || !point_in_grid(fixed_box) ||
        !point_in_grid(fixed_target)) {
        return 99999;
    }

    uint8_t fixed_maze[GRID_ROWS][GRID_COLS];
    memcpy(fixed_maze, base_maze, sizeof(fixed_maze));

    // 先把所有普通箱子设为不可穿越障碍，只放开当前指定箱子。
    for (int i = 0; i < box_count; i++) {
        if (point_in_grid(boxes[i])) {
            fixed_maze[boxes[i].row][boxes[i].col] = 2;
        }
    }
    fixed_maze[fixed_box.row][fixed_box.col] = 0;

    PathResult_t path = plan_sokoban_coupled(
        fixed_maze, car_pos, fixed_box, fixed_target);
    if (out_status != NULL) *out_status = path.status;
    if (!path.success) return 99999;
    return path.length;
}

static int estimate_box_task_cost(
        uint8_t maze[GRID_ROWS][GRID_COLS],
        Point_t boxes[], int box_count,
        Point_t dests[], int dest_count,
        bool fixed_pair_mode,
        Point_t fixed_box,
        Point_t fixed_target) {
    if (fixed_pair_mode) {
        if (!point_in_grid(fixed_box) || !point_in_grid(fixed_target)) return 9999;
        return get_2d_path_length(maze, fixed_box, fixed_target);
    }
    return get_optimal_assignment_cost(maze, boxes, box_count, dests, dest_count);
}

static int evaluate_box_task_with_ghost_4d(
        uint8_t maze[GRID_ROWS][GRID_COLS],
        Point_t car_pos,
        Point_t boxes[], int box_count,
        Point_t dests[], int dest_count,
        bool fixed_pair_mode,
        Point_t fixed_box,
        Point_t fixed_target,
        PlanStatus_t *out_status) {
    if (fixed_pair_mode) {
        return evaluate_fixed_pair_with_ghost_4d(
            maze, car_pos, boxes, box_count, fixed_box, fixed_target,
            out_status);
    }
    return evaluate_boxes_with_ghost_4d(
        maze, car_pos, boxes, box_count, dests, dest_count,
        out_status);
}

// ==================== 炸弹开荒空间评估 ====================
// 统计在当前墙体、炸弹和普通箱子约束下，小车从 start 实际能够到达的空地数量。
// 炸弹优先叠加模式不只看“炸掉了几块墙”，而是优先选择真正扩大可行驶区域的方案。
static int count_reachable_drive_space(uint8_t maze[GRID_ROWS][GRID_COLS],
                                       Point_t start,
                                       Point_t boxes[], int box_count) {
    if (!point_in_grid(start)) return 0;

    uint8_t blocked[GRID_ROWS][GRID_COLS];
    memcpy(blocked, maze, sizeof(blocked));
    for (int i = 0; i < box_count; i++) {
        if (point_in_grid(boxes[i])) blocked[boxes[i].row][boxes[i].col] = 2;
    }

    if (blocked[start.row][start.col] != 0) return 0;

    Point_t queue[GRID_ROWS * GRID_COLS];
    uint8_t visited[GRID_ROWS][GRID_COLS] = {{0}};
    int head = 0, tail = 0, count = 0;
    static const int dr[4] = {-1, 1, 0, 0};
    static const int dc[4] = {0, 0, -1, 1};

    queue[tail++] = start;
    visited[start.row][start.col] = 1;

    while (head < tail) {
        Point_t cur = queue[head++];
        count++;
        for (int d = 0; d < 4; d++) {
            int nr = cur.row + dr[d];
            int nc = cur.col + dc[d];
            if (nr < 0 || nr >= GRID_ROWS || nc < 0 || nc >= GRID_COLS) continue;
            if (visited[nr][nc] || blocked[nr][nc] != 0) continue;
            visited[nr][nc] = 1;
            queue[tail++] = (Point_t){nr, nc};
        }
    }
    return count;
}

/* Stage-3-only perception and geometric precision audit. */
#define STAGE3_RISK_GAIN_MARGIN (GLOBAL_TURN_COST * 2)

typedef struct {
    uint16_t box_mask;
    uint16_t dest_mask;
    uint8_t reachable_boxes;
    uint8_t reachable_dests;
    uint8_t valid;
} Stage3ObservationAudit_t;

typedef struct {
    uint8_t valid;
    uint8_t tier;
    uint8_t all_observable;
    uint8_t dest_gain;
    uint8_t box_gain;
    uint8_t bombs_used;
    int nominal_gain;
    int effective_gain;
    int legacy_rank;
    int nominal_cost;
    int effective_cost;
} Stage3CandidateScore_t;

static uint8_t s_stage3_grid_blocked[GRID_ROWS][GRID_COLS];
static uint8_t s_stage3_grid_visited[GRID_ROWS][GRID_COLS];
static Point_t s_stage3_grid_queue[GRID_ROWS * GRID_COLS];

static bool stage3_blocked_at(uint8_t grid[GRID_ROWS][GRID_COLS],
                              int row, int col) {
    return row < 0 || row >= GRID_ROWS || col < 0 || col >= GRID_COLS ||
           grid[row][col] != 0;
}

static int stage3_local_geometry_risk(
        uint8_t grid[GRID_ROWS][GRID_COLS], int row, int col) {
    bool up = stage3_blocked_at(grid, row - 1, col);
    bool down = stage3_blocked_at(grid, row + 1, col);
    bool left = stage3_blocked_at(grid, row, col - 1);
    bool right = stage3_blocked_at(grid, row, col + 1);
    int orth = (int)up + (int)down + (int)left + (int)right;
    int diagonal = 0;
    int risk = orth * 2;

    diagonal += stage3_blocked_at(grid, row - 1, col - 1) ? 1 : 0;
    diagonal += stage3_blocked_at(grid, row - 1, col + 1) ? 1 : 0;
    diagonal += stage3_blocked_at(grid, row + 1, col - 1) ? 1 : 0;
    diagonal += stage3_blocked_at(grid, row + 1, col + 1) ? 1 : 0;
    risk += diagonal;
    if (orth > 0) risk += 1;
    if ((up && down) || (left && right)) risk += 10;
    if ((up || down) && (left || right)) risk += 4;
    if (orth >= 3) risk += 12;
    return risk;
}

static int measure_reachable_drive_space(
        uint8_t maze[GRID_ROWS][GRID_COLS], Point_t start,
        Point_t boxes[], int box_count, int *out_geometry_risk) {
    int head = 0;
    int tail = 0;
    int count = 0;
    int risk_sum = 0;
    static const int8_t dr[4] = {-1, 1, 0, 0};
    static const int8_t dc[4] = {0, 0, -1, 1};

    if (out_geometry_risk != NULL) *out_geometry_risk = 0;
    if (!point_in_grid(start)) return 0;

    memcpy(s_stage3_grid_blocked, maze, sizeof(s_stage3_grid_blocked));
    for (int i = 0; i < box_count; i++) {
        if (point_in_grid(boxes[i])) {
            s_stage3_grid_blocked[boxes[i].row][boxes[i].col] = 2;
        }
    }
    if (s_stage3_grid_blocked[start.row][start.col] != 0) return 0;

    memset(s_stage3_grid_visited, 0, sizeof(s_stage3_grid_visited));
    s_stage3_grid_queue[tail++] = start;
    s_stage3_grid_visited[start.row][start.col] = 1U;
    while (head < tail) {
        Point_t cur = s_stage3_grid_queue[head++];
        count++;
        risk_sum += stage3_local_geometry_risk(
            s_stage3_grid_blocked, cur.row, cur.col);
        for (int d = 0; d < 4; d++) {
            int nr = (int)cur.row + dr[d];
            int nc = (int)cur.col + dc[d];
            if (nr < 0 || nr >= GRID_ROWS || nc < 0 || nc >= GRID_COLS ||
                s_stage3_grid_visited[nr][nc] ||
                s_stage3_grid_blocked[nr][nc] != 0) {
                continue;
            }
            s_stage3_grid_visited[nr][nc] = 1U;
            s_stage3_grid_queue[tail++] = (Point_t){(int8_t)nr, (int8_t)nc};
        }
    }

    if (out_geometry_risk != NULL && count > 0) {
        *out_geometry_risk = (risk_sum * 8 + count / 2) / count;
    }
    return count;
}

static bool stage3_object_is_observable(Point_t object) {
    static const int8_t dr[4] = {-1, 1, 0, 0};
    static const int8_t dc[4] = {0, 0, -1, 1};
    if (!point_in_grid(object)) return false;
    for (int d = 0; d < 4; d++) {
        int row = (int)object.row + dr[d];
        int col = (int)object.col + dc[d];
        if (row >= 0 && row < GRID_ROWS && col >= 0 && col < GRID_COLS &&
            s_stage3_grid_blocked[row][col] == 0 &&
            s_stage3_grid_visited[row][col]) {
            return true;
        }
    }
    return false;
}

static Stage3ObservationAudit_t stage3_collect_observation_from_last_reach(
        Point_t boxes[], int box_count, Point_t dests[], int dest_count,
        int reachable_space) {
    Stage3ObservationAudit_t audit;
    memset(&audit, 0, sizeof(audit));
    if (reachable_space <= 0 || box_count < 0 || box_count > 16 ||
        dest_count < 0 || dest_count > 16) {
        return audit;
    }

    for (int i = 0; i < box_count; i++) {
        if (!point_in_grid(boxes[i])) return audit;
        if (stage3_object_is_observable(boxes[i])) {
            audit.box_mask |= (uint16_t)(1U << i);
            audit.reachable_boxes++;
        }
    }
    for (int i = 0; i < dest_count; i++) {
        if (!point_in_grid(dests[i])) return audit;
        if (stage3_object_is_observable(dests[i])) {
            audit.dest_mask |= (uint16_t)(1U << i);
            audit.reachable_dests++;
        }
    }
    audit.valid = 1U;
    return audit;
}
static bool stage3_observation_all(const Stage3ObservationAudit_t *audit,
                                   int box_count, int dest_count) {
    return audit != NULL && audit->valid &&
           audit->reachable_boxes == box_count &&
           audit->reachable_dests == dest_count;
}

static bool stage3_observation_monotonic(
        const Stage3ObservationAudit_t *base,
        const Stage3ObservationAudit_t *post) {
    return base != NULL && post != NULL && base->valid && post->valid &&
           (post->box_mask & base->box_mask) == base->box_mask &&
           (post->dest_mask & base->dest_mask) == base->dest_mask;
}

static int stage3_coarse_observation_priority(
        const Stage3ObservationAudit_t *base,
        const Stage3ObservationAudit_t *post,
        int box_count, int dest_count) {
    int dest_gain;
    int box_gain;
    int rank = 0;
    if (!stage3_observation_monotonic(base, post)) return 0;
    dest_gain = (int)post->reachable_dests - (int)base->reachable_dests;
    box_gain = (int)post->reachable_boxes - (int)base->reachable_boxes;
    if (dest_gain > 0) rank = 3000 + dest_gain * 100 + box_gain * 10;
    else if (box_gain > 0) rank = 2000 + box_gain * 10;
    if (rank > 0 && stage3_observation_all(post, box_count, dest_count)) {
        rank += 500;
    }
    return rank;
}

static int stage3_precision_score(int area_risk, int box_count, int dest_count) {
    int attention_units = box_count + dest_count;
    if (attention_units < 1) attention_units = 1;
    if (attention_units > 16) attention_units = 16;
    if (area_risk < 0) area_risk = 0;
    return area_risk * attention_units;
}

static Stage3CandidateScore_t stage3_make_candidate_score(
        const Stage3ObservationAudit_t *base_obs,
        const Stage3ObservationAudit_t *post_obs,
        int box_count, int dest_count,
        PlanStatus_t base_task_status, int base_task_cost,
        int nominal_cost, int base_precision, int candidate_precision,
        int legacy_rank, int bombs_used) {
    Stage3CandidateScore_t score;
    int dest_gain;
    int box_gain;
    memset(&score, 0, sizeof(score));

    if (!stage3_observation_monotonic(base_obs, post_obs)) return score;
    dest_gain = (int)post_obs->reachable_dests - (int)base_obs->reachable_dests;
    box_gain = (int)post_obs->reachable_boxes - (int)base_obs->reachable_boxes;
    score.dest_gain = (uint8_t)((dest_gain > 0) ? dest_gain : 0);
    score.box_gain = (uint8_t)((box_gain > 0) ? box_gain : 0);
    score.all_observable = stage3_observation_all(
        post_obs, box_count, dest_count) ? 1U : 0U;
    score.bombs_used = (uint8_t)bombs_used;
    score.legacy_rank = legacy_rank;
    score.nominal_cost = nominal_cost;
    score.effective_cost = nominal_cost + candidate_precision;

    if (base_task_status == PLAN_STATUS_OK && base_task_cost < 99999) {
        score.nominal_gain = base_task_cost - nominal_cost;
        score.effective_gain =
            (base_task_cost + base_precision) - score.effective_cost;
    }

    if (dest_gain > 0) score.tier = 5U;
    else if (box_gain > 0) score.tier = 4U;
    else if (base_task_status == PLAN_STATUS_NO_PATH) score.tier = 3U;
    else if (!stage3_observation_all(base_obs, box_count, dest_count)) {
        return score;
    } else if (score.effective_gain >= STAGE3_RISK_GAIN_MARGIN) {
        score.tier = 2U;
    } else if (score.nominal_gain > 0) {
        score.tier = 1U;
    } else {
        return score;
    }

    score.valid = 1U;
    return score;
}

static bool stage3_candidate_better(const Stage3CandidateScore_t *lhs,
                                    const Stage3CandidateScore_t *rhs) {
    if (lhs == NULL || !lhs->valid) return false;
    if (rhs == NULL || !rhs->valid) return true;
    if (lhs->tier != rhs->tier) return lhs->tier > rhs->tier;
    if (lhs->tier >= 4U) {
        if (lhs->all_observable != rhs->all_observable) {
            return lhs->all_observable > rhs->all_observable;
        }
        if (lhs->dest_gain != rhs->dest_gain) return lhs->dest_gain > rhs->dest_gain;
        if (lhs->box_gain != rhs->box_gain) return lhs->box_gain > rhs->box_gain;
    } else if (lhs->tier == 3U) {
        if (lhs->legacy_rank != rhs->legacy_rank) {
            return lhs->legacy_rank > rhs->legacy_rank;
        }
    } else if (lhs->tier == 2U) {
        if (lhs->effective_gain != rhs->effective_gain) {
            return lhs->effective_gain > rhs->effective_gain;
        }
    } else if (lhs->nominal_gain != rhs->nominal_gain) {
        return lhs->nominal_gain > rhs->nominal_gain;
    }

    if (lhs->effective_cost != rhs->effective_cost) {
        return lhs->effective_cost < rhs->effective_cost;
    }
    if (lhs->bombs_used != rhs->bombs_used) return lhs->bombs_used < rhs->bombs_used;
    if (lhs->nominal_cost != rhs->nominal_cost) {
        return lhs->nominal_cost < rhs->nominal_cost;
    }
    return lhs->legacy_rank > rhs->legacy_rank;
}


// 科目三炸弹优先模式下的“箱子周边清墙”评分。
// 当当前箱局本身已经可解时，炸弹不应为了最大化远处可达空间而跑远；
// 优先选择爆炸 3x3 范围能清掉箱子四邻/近邻墙体的爆破点。
static int score_box_nearby_wall_opening(uint8_t maze[GRID_ROWS][GRID_COLS],
                                         Point_t wall,
                                         Point_t boxes[], int box_count,
                                         bool fixed_pair_mode,
                                         Point_t fixed_box) {
    if (!point_in_grid(wall)) return 0;

    int score = 0;
    int best_center_dist = 9999;

    for (int bi = 0; bi < box_count || fixed_pair_mode; bi++) {
        Point_t box = fixed_pair_mode ? fixed_box : boxes[bi];
        if (!point_in_grid(box)) {
            if (fixed_pair_mode) break;
            continue;
        }

        int center_dist = get_manhattan_distance(wall, box);
        if (center_dist < best_center_dist) best_center_dist = center_dist;

        for (int r = wall.row - 1; r <= wall.row + 1; r++) {
            for (int c = wall.col - 1; c <= wall.col + 1; c++) {
                Point_t blast_cell = {(int8_t)r, (int8_t)c};
                if (!point_in_grid(blast_cell)) continue;
                if (maze[r][c] != 1) continue;

                int d = get_manhattan_distance(blast_cell, box);
                if (d == 1) {
                    score += 1200;   // 直接清箱子四邻墙：最高优先级
                } else if (d == 2) {
                    score += 260;    // 清箱子近邻墙：次级优先级
                } else if (d == 3) {
                    score += 60;     // 仍靠近箱子，作为弱优先级
                }
            }
        }

        if (fixed_pair_mode) break;
    }

    // 如果 3x3 内没有直接命中箱子近邻墙，但爆破中心本身很靠近箱子，
    // 也给一点弱分，避免所有候选分数都为 0 时完全退回远处开荒。
    if (score == 0 && best_center_dist <= 3) {
        score += (4 - best_center_dist) * 30;
    }

    return score;
}


// ==================== 科目三防重复爆破记忆 ====================
// 如果地图刷新/感知延迟导致已经炸过的墙格仍被识别成 1，
// 单纯依赖 maze[r][c] == 1 会反复选择同一处爆破点。
// 只在 force_bomb && !fixed_pair_mode 的科目三前置爆破中启用，
// 不影响科目一/科目二原有推箱与固定对应逻辑。
#define STAGE3_BLAST_HISTORY_MAX 8
#define STAGE3_MAX_BOMBS         4
static Point_t s_stage3_blast_history[STAGE3_BLAST_HISTORY_MAX];
static uint8_t s_stage3_blast_history_count = 0;

typedef struct {
    uint8_t proposal_valid;
    uint8_t active;
    Point_t first_wall;
    Point_t second_wall;
    Point_t second_bomb;
} Stage3BombComboCommitment_t;

static Stage3BombComboCommitment_t s_stage3_combo_commitment;

static void stage3_clear_combo_commitment(void) {
    memset(&s_stage3_combo_commitment, 0, sizeof(s_stage3_combo_commitment));
    s_stage3_combo_commitment.first_wall = (Point_t){-1, -1};
    s_stage3_combo_commitment.second_wall = (Point_t){-1, -1};
    s_stage3_combo_commitment.second_bomb = (Point_t){-1, -1};
}

static void stage3_set_combo_proposal(Point_t first_wall,
                                      Point_t second_wall,
                                      Point_t second_bomb) {
    stage3_clear_combo_commitment();
    s_stage3_combo_commitment.proposal_valid = 1U;
    s_stage3_combo_commitment.first_wall = first_wall;
    s_stage3_combo_commitment.second_wall = second_wall;
    s_stage3_combo_commitment.second_bomb = second_bomb;
}

static bool stage3_blast_history_contains(Point_t wall) {
    if (!point_in_grid(wall)) return true;

    for (uint8_t i = 0; i < s_stage3_blast_history_count; i++) {
        Point_t old = s_stage3_blast_history[i];
        if (!point_in_grid(old)) continue;

        // 炸弹是 3x3 爆破；如果新的目标落在上一爆破中心 3x3 内，
        // 理论上已经被炸过，下一轮不应再作为目标。
        if (abs((int)wall.row - (int)old.row) <= 1 &&
            abs((int)wall.col - (int)old.col) <= 1) {
            return true;
        }
    }
    return false;
}

void reset_stage3_blast_history(void) {
    memset(s_stage3_blast_history, 0, sizeof(s_stage3_blast_history));
    s_stage3_blast_history_count = 0U;
    stage3_clear_combo_commitment();
    stage3_clear_checkpoint_request();
}

void commit_stage3_blast_history(Point_t wall) {
    if (!point_in_grid(wall)) return;

    bool already_covered = false;
    for (uint8_t i = 0; i < s_stage3_blast_history_count; i++) {
        Point_t old = s_stage3_blast_history[i];
        if (abs((int)wall.row - (int)old.row) <= 1 &&
            abs((int)wall.col - (int)old.col) <= 1) {
            already_covered = true;
            break;
        }
    }

    if (!already_covered) {
        if (s_stage3_blast_history_count < STAGE3_BLAST_HISTORY_MAX) {
            s_stage3_blast_history[s_stage3_blast_history_count++] = wall;
        } else {
            for (uint8_t i = 1; i < STAGE3_BLAST_HISTORY_MAX; i++) {
                s_stage3_blast_history[i - 1] = s_stage3_blast_history[i];
            }
            s_stage3_blast_history[STAGE3_BLAST_HISTORY_MAX - 1] = wall;
        }
    }

    // 两弹方案只有在第一爆破点经过新地图确认后才变成有效承诺。
    if (s_stage3_combo_commitment.proposal_valid) {
        if (points_equal(wall, s_stage3_combo_commitment.first_wall)) {
            s_stage3_combo_commitment.proposal_valid = 0U;
            s_stage3_combo_commitment.active = 1U;
        } else {
            stage3_clear_combo_commitment();
        }
    }
}
static bool stage3_should_skip_wall_by_history(bool force_bomb,
                                               bool fixed_pair_mode,
                                               Point_t wall) {
    return (force_bomb && !fixed_pair_mode &&
            stage3_blast_history_contains(wall));
}


#define BOMB_COST_INF 999999

// 将完整推弹路径换算成与全局推箱规划一致的代价量纲。
static bool stage3_route_obstacle(
        uint8_t maze[GRID_ROWS][GRID_COLS], int row, int col,
        Point_t breach, Point_t moving_bomb) {
    Point_t p = {(int8_t)row, (int8_t)col};
    if (row < 0 || row >= GRID_ROWS || col < 0 || col >= GRID_COLS) return true;
    if (points_equal(p, breach) || points_equal(p, moving_bomb)) return true;
    return maze[row][col] != 0;
}

/*
 * The input must be the uncompressed, one-cell-at-a-time 4D route. Besides
 * the historical walk/turn/push cost, return a non-negative precision risk:
 * walls close to the vehicle, one-cell corridors, near-wall turns/pushes and
 * long straight runs all increase odometry-drift exposure.
 */
static int bomb_full_route_cost_same_units(
        uint8_t physical_maze[GRID_ROWS][GRID_COLS],
        const PathResult_t *path, Point_t bomb_start, Point_t breach,
        int *out_route_risk) {
    int cost = 0;
    int risk = 0;
    int straight_run = 0;
    bool push_contact_started = false;
    Direction_t previous_dir = DIR_NONE;
    Point_t bomb = bomb_start;

    if (out_route_risk != NULL) *out_route_risk = BOMB_COST_INF;
    if (physical_maze == NULL || path == NULL || !path->success ||
        path->length <= 0 || !point_in_grid(bomb_start) ||
        !point_in_grid(breach)) {
        return BOMB_COST_INF;
    }

    for (int i = 1; i < path->length; i++) {
        Point_t from = path->points[i - 1];
        Point_t to = path->points[i];
        int dr = (int)to.row - (int)from.row;
        int dc = (int)to.col - (int)from.col;
        bool is_push;
        bool turned;
        bool up;
        bool down;
        bool left;
        bool right;
        int orth;
        int diagonal = 0;
        Direction_t dir;

        /* Reject a corner-compressed path: risk must inspect every grid step. */
        if (abs(dr) + abs(dc) != 1) return BOMB_COST_INF;
        dir = get_direction(from, to);
        if (dir == DIR_NONE) return BOMB_COST_INF;
        is_push = points_equal(to, bomb);
        turned = previous_dir != DIR_NONE && previous_dir != dir;
        if (turned) {
            straight_run = 1;
            cost += GLOBAL_TURN_COST;
        } else if (!push_contact_started &&
                   straight_run >= STAGE3_BOMB_CHECKPOINT_INTERVAL) {
            /* Before contact, execution inserts a pose checkpoint here. */
            straight_run = 1;
            risk += 2;
        } else {
            straight_run++;
        }
        if (is_push) {
            push_contact_started = true;
            Point_t next_bomb = {
                (int8_t)((int)bomb.row + dr),
                (int8_t)((int)bomb.col + dc)
            };
            if (!point_in_grid(next_bomb)) return BOMB_COST_INF;
            bomb = next_bomb;
            cost += GLOBAL_PUSH_COST;
        } else {
            cost += GLOBAL_WALK_COST;
        }

        up = stage3_route_obstacle(
            physical_maze, to.row - 1, to.col, breach, bomb);
        down = stage3_route_obstacle(
            physical_maze, to.row + 1, to.col, breach, bomb);
        left = stage3_route_obstacle(
            physical_maze, to.row, to.col - 1, breach, bomb);
        right = stage3_route_obstacle(
            physical_maze, to.row, to.col + 1, breach, bomb);
        orth = (int)up + (int)down + (int)left + (int)right;
        diagonal += stage3_route_obstacle(
            physical_maze, to.row - 1, to.col - 1, breach, bomb) ? 1 : 0;
        diagonal += stage3_route_obstacle(
            physical_maze, to.row - 1, to.col + 1, breach, bomb) ? 1 : 0;
        diagonal += stage3_route_obstacle(
            physical_maze, to.row + 1, to.col - 1, breach, bomb) ? 1 : 0;
        diagonal += stage3_route_obstacle(
            physical_maze, to.row + 1, to.col + 1, breach, bomb) ? 1 : 0;

        risk += orth * 2 + diagonal;
        if (orth > 0) risk += 2;
        if ((up && down) || (left && right)) risk += 12;
        if (turned && orth > 0) risk += 8;

        if (push_contact_started &&
            straight_run > STAGE3_BOMB_CHECKPOINT_INTERVAL) {
            /* No stop-and-correct checkpoints are allowed after bomb contact. */
            risk += 2;
        }
        if (is_push) risk += 4 + ((orth > 0) ? 6 : 0);

        previous_dir = dir;
        if (cost >= BOMB_COST_INF || risk >= BOMB_COST_INF) {
            return BOMB_COST_INF;
        }
    }

    if (out_route_risk != NULL) *out_route_risk = risk;
    return cost;
}
// 激活的第二弹承诺只提供候选坐标，绝不复用旧路径。每次都在爆破后的
// 最新地图上重新验证推弹可达性和完整箱局，失败后清除承诺并回到常规搜索。
static bool try_stage3_committed_second_bomb(
        uint8_t maze[GRID_ROWS][GRID_COLS],
        uint8_t base_maze[GRID_ROWS][GRID_COLS],
        Point_t car_pos,
        Point_t bombs[], int bomb_count,
        Point_t boxes[], int box_count,
        Point_t dests[], int dest_count,
        int base_task_cost,
        PlanStatus_t base_task_status,
        const Stage3ObservationAudit_t *base_obs,
        int base_area_risk,
        Point_t *out_breach_pt,
        Point_t *out_target_box) {
    int route_risk = BOMB_COST_INF;
    int post_area_risk = 0;
    int base_precision;
    int candidate_precision;
    Stage3CandidateScore_t score;
    if (!s_stage3_combo_commitment.active) return false;

    Point_t bomb = s_stage3_combo_commitment.second_bomb;
    Point_t wall = s_stage3_combo_commitment.second_wall;
    stage3_clear_combo_commitment();

    if (!point_in_grid(bomb) || !point_in_grid(wall) ||
        maze[wall.row][wall.col] != 1 ||
        !point_in_list(bomb, bombs, bomb_count) ||
        point_in_list(wall, boxes, box_count) ||
        point_in_list(wall, bombs, bomb_count) ||
        stage3_blast_history_contains(wall)) {
        return false;
    }

    uint8_t bomb_route[GRID_ROWS][GRID_COLS];
    memcpy(bomb_route, base_maze, sizeof(bomb_route));
    for (int i = 0; i < box_count; i++) {
        bomb_route[boxes[i].row][boxes[i].col] = 2;
    }
    bomb_route[bomb.row][bomb.col] = 0;
    bomb_route[wall.row][wall.col] = 0;

    PathResult_t path = plan_sokoban_coupled(
        bomb_route, car_pos, bomb, wall);
    if (!path.success) return false;

    int bomb_cost = bomb_full_route_cost_same_units(
        bomb_route, &path, bomb, wall, &route_risk);
    if (bomb_cost >= BOMB_COST_INF || route_risk >= BOMB_COST_INF) return false;

    uint8_t sim[GRID_ROWS][GRID_COLS];
    memcpy(sim, base_maze, sizeof(sim));
    sim[bomb.row][bomb.col] = 0;
    apply_explosion(sim, wall);

    PlanStatus_t post_status = PLAN_STATUS_INVALID_INPUT;
    Point_t car_after = path.points[path.length - 1];
    int post_cost = evaluate_box_task_with_ghost_4d(
        sim, car_after, boxes, box_count, dests, dest_count,
        false, (Point_t){-1, -1}, (Point_t){-1, -1},
        &post_status);
    if (post_status != PLAN_STATUS_OK || post_cost >= 99999 ||
        bomb_cost > BOMB_COST_INF - post_cost - GLOBAL_TURN_COST) {
        return false;
    }
    if (base_task_status != PLAN_STATUS_OK &&
        base_task_status != PLAN_STATUS_NO_PATH) {
        return false;
    }

    int total_cost = bomb_cost + post_cost + GLOBAL_TURN_COST;
    int post_reachable_space = measure_reachable_drive_space(
        sim, car_after, boxes, box_count, &post_area_risk);
    Stage3ObservationAudit_t post_obs =
        stage3_collect_observation_from_last_reach(
            boxes, box_count, dests, dest_count, post_reachable_space);
    base_precision = stage3_precision_score(
        base_area_risk, box_count, dest_count);
    candidate_precision = route_risk + stage3_precision_score(
        post_area_risk, box_count, dest_count);
    score = stage3_make_candidate_score(
        base_obs, &post_obs, box_count, dest_count,
        base_task_status, base_task_cost, total_cost,
        base_precision, candidate_precision, 0, 1);
    /* A stale two-bomb promise must not bypass a newly available perception opening. */
    if (!score.valid || score.tier < 4U || !score.all_observable) {
        return false;
    }

    *out_target_box = bomb;
    *out_breach_pt = wall;
    stage3_arm_checkpoint_request(bomb, wall);
    return true;
}
static int make_bomb_opening_rank(uint8_t maze[GRID_ROWS][GRID_COLS],
                                  Point_t first_wall,
                                  int actual_gain,
                                  int task_cost,
                                  bool force_bomb,
                                  bool fixed_pair_mode,
                                  bool base_task_solvable,
                                  Point_t boxes[], int box_count,
                                  Point_t fixed_box) {
    int near_box_score = score_box_nearby_wall_opening(
        maze, first_wall, boxes, box_count, fixed_pair_mode, fixed_box);

    // 当前箱局已经可解：粗筛首先偏向爆破后箱子估算路径更短的候选。
    // 最终是否真的下发，仍由后面的同量纲净收益门槛决定。
    if (force_bomb && !fixed_pair_mode && base_task_solvable) {
        int bounded_task_cost = task_cost;
        if (bounded_task_cost < 0) bounded_task_cost = 9999;
        if (bounded_task_cost > 9999) bounded_task_cost = 9999;
        return (9999 - bounded_task_cost) * 100000 +
               near_box_score * 100 + actual_gain;
    }

    // 当前箱局不可解但某个爆破后可解：优先选能真正解除箱局的点，
    // 同时在可解候选之间偏向清箱子周边墙体。
    if (task_cost < 99999) {
        return 1000000 + near_box_score * 1000 + actual_gain;
    }

    // 当前箱局暂时仍不能证明可解，但候选能清理箱子周边墙体：
    // 科目三场景下仍应优先作为“死锁箱开空挡”的尝试，避免完全退回远处大空间开荒。
    if (force_bomb && !fixed_pair_mode && near_box_score > 0) {
        return 500000 + near_box_score * 1000 + actual_gain;
    }

    // 仍不能证明可解且也没有箱子周边收益时，才退回原来的“可达空间增量”开荒逻辑。
    return actual_gain;
}

// ==================== 连招组合器数据结构 ====================
typedef struct {
    Point_t w1, b1;
    Point_t w2, b2;
    int score2d;
    int obs_priority_est;
    int risk_gain_est;
    int legacy_rank_est;
} Combo_t;

#define TOP_K 24
#define TOP_K_PER_FIRST_ACTION 2
static Combo_t top_combos[TOP_K];

static void combo_reset_slot(Combo_t *slot) {
    if (slot == NULL) return;
    memset(slot, 0, sizeof(*slot));
    slot->w1 = (Point_t){-1, -1};
    slot->b1 = (Point_t){-1, -1};
    slot->w2 = (Point_t){-1, -1};
    slot->b2 = (Point_t){-1, -1};
    slot->score2d = 99999;
    slot->obs_priority_est = -1;
    slot->risk_gain_est = -1;
    slot->legacy_rank_est = -1;
}

static bool combo_estimate_better(const Combo_t *lhs, const Combo_t *rhs) {
    if (lhs->obs_priority_est != rhs->obs_priority_est) {
        return lhs->obs_priority_est > rhs->obs_priority_est;
    }
    if (lhs->risk_gain_est != rhs->risk_gain_est) {
        return lhs->risk_gain_est > rhs->risk_gain_est;
    }
    if (lhs->legacy_rank_est != rhs->legacy_rank_est) {
        return lhs->legacy_rank_est > rhs->legacy_rank_est;
    }
    return lhs->score2d < rhs->score2d;
}

static bool combo_same_full_choice(const Combo_t *lhs, const Combo_t *rhs) {
    return points_equal(lhs->w1, rhs->w1) && points_equal(lhs->b1, rhs->b1) &&
           points_equal(lhs->w2, rhs->w2) && points_equal(lhs->b2, rhs->b2);
}

static void combo_remove_at(int idx) {
    if (idx < 0 || idx >= TOP_K) return;
    for (int i = idx; i < TOP_K - 1; i++) top_combos[i] = top_combos[i + 1];
    combo_reset_slot(&top_combos[TOP_K - 1]);
}

static void insert_combo(Point_t w1, Point_t b1, Point_t w2, Point_t b2,
                         int score, int obs_priority_est,
                         int risk_gain_est, int legacy_rank_est,
                         bool diversify_first_action) {
    Combo_t candidate;
    int same_first_count = 0;
    int worst_same_first = -1;
    memset(&candidate, 0, sizeof(candidate));
    candidate.w1 = w1;
    candidate.b1 = b1;
    candidate.w2 = w2;
    candidate.b2 = b2;
    candidate.score2d = score;
    candidate.obs_priority_est = obs_priority_est;
    candidate.risk_gain_est = risk_gain_est;
    candidate.legacy_rank_est = legacy_rank_est;

    if (diversify_first_action) {
        for (int i = 0; i < TOP_K && top_combos[i].score2d < 99999; i++) {
            if (combo_same_full_choice(&candidate, &top_combos[i])) {
                if (!combo_estimate_better(&candidate, &top_combos[i])) return;
                combo_remove_at(i);
                break;
            }
        }

        for (int i = 0; i < TOP_K && top_combos[i].score2d < 99999; i++) {
            if (points_equal(candidate.w1, top_combos[i].w1) &&
                points_equal(candidate.b1, top_combos[i].b1)) {
                same_first_count++;
                worst_same_first = i;
            }
        }
        if (same_first_count >= TOP_K_PER_FIRST_ACTION) {
            if (worst_same_first < 0 ||
                !combo_estimate_better(&candidate, &top_combos[worst_same_first])) {
                return;
            }
            combo_remove_at(worst_same_first);
        }
    }

    if (!combo_estimate_better(&candidate, &top_combos[TOP_K - 1])) return;
    int idx = TOP_K - 1;
    while (idx > 0 && combo_estimate_better(&candidate, &top_combos[idx - 1])) {
        top_combos[idx] = top_combos[idx - 1];
        idx--;
    }
    top_combos[idx] = candidate;
}
static bool execute_pre_bomb_mission_internal(uint8_t maze[GRID_ROWS][GRID_COLS],
                                               Point_t car_pos,
                                               Point_t bombs[], int bomb_count,
                                               Point_t boxes[], int box_count,
                                               Point_t dests[], int dest_count,
                                               bool force_bomb,
                                               bool fixed_pair_mode,
                                               Point_t fixed_box,
                                               Point_t fixed_target,
                                               Point_t* out_breach_pt,
                                               Point_t* out_target_box)
{
    const bool stage3_priority_mode = force_bomb && !fixed_pair_mode;
    if (stage3_priority_mode) stage3_clear_checkpoint_request();
    if (out_breach_pt == NULL || out_target_box == NULL) {
        if (stage3_priority_mode) stage3_clear_combo_commitment();
        return false;
    }
    *out_breach_pt = (Point_t){-1, -1};
    *out_target_box = (Point_t){-1, -1};
    if (maze == NULL || !point_in_grid(car_pos) ||
        bombs == NULL || bomb_count <= 0 ||
        bomb_count > STAGE3_MAX_BOMBS ||
        box_count < 0 || box_count > MAX_GLOBAL_BOXES ||
        (box_count > 0 && boxes == NULL)) {
        if (stage3_priority_mode) stage3_clear_combo_commitment();
        return false;
    }
    if (fixed_pair_mode) {
        if (!point_in_grid(fixed_box) || !point_in_grid(fixed_target)) return false;
    } else if (boxes == NULL || box_count <= 0 || dests == NULL ||
               dest_count < box_count || dest_count > MAX_GLOBAL_BOXES) {
        if (stage3_priority_mode) stage3_clear_combo_commitment();
        return false;
    }

    for (int i = 0; i < bomb_count; i++) {
        if (!point_in_grid(bombs[i])) {
            if (stage3_priority_mode) stage3_clear_combo_commitment();
            return false;
        }
    }
    for (int i = 0; i < box_count; i++) {
        if (!point_in_grid(boxes[i])) {
            if (stage3_priority_mode) stage3_clear_combo_commitment();
            return false;
        }
    }
    if (!fixed_pair_mode) {
        for (int i = 0; i < dest_count; i++) {
            if (!point_in_grid(dests[i])) {
                if (stage3_priority_mode) stage3_clear_combo_commitment();
                return false;
            }
        }
    }

    uint8_t base_maze[GRID_ROWS][GRID_COLS];
    memcpy(base_maze, maze, sizeof(base_maze));
    
    // 炸弹始终作为实体障碍。自由匹配模式由多箱全局引擎追踪所有箱子；
    // 固定对应模式则只放开当前指定箱子，其余箱子保持不可穿越障碍。
    for (int k = 0; k < bomb_count; k++) {
        if (point_in_grid(bombs[k])) base_maze[bombs[k].row][bombs[k].col] = 2;
    }
    for (int b = 0; b < box_count; b++) {
        if (!point_in_grid(boxes[b])) continue;
        base_maze[boxes[b].row][boxes[b].col] = fixed_pair_mode ? 2 : 0;
    }
    if (fixed_pair_mode) {
        if (!point_in_grid(fixed_box) || !point_in_grid(fixed_target)) return false;
        base_maze[fixed_box.row][fixed_box.col] = 0;
    }

    // 1. 保守模式下，当前图已有完整解就不主动炸墙；炸弹优先模式跳过此判断。
    PlanStatus_t base_task_status = PLAN_STATUS_INVALID_INPUT;
    int base_task_cost = evaluate_box_task_with_ghost_4d(
        base_maze, car_pos, boxes, box_count, dests, dest_count,
        fixed_pair_mode, fixed_box, fixed_target, &base_task_status);
    bool base_task_solvable =
        (base_task_status == PLAN_STATUS_OK && base_task_cost < 99999);

 
    Stage3ObservationAudit_t base_obs;
    int base_area_risk = 0;
    int base_reachable_space = 0;
    int base_precision = 0;
    memset(&base_obs, 0, sizeof(base_obs));
    if (stage3_priority_mode) {
        base_reachable_space = measure_reachable_drive_space(
            base_maze, car_pos, boxes, box_count, &base_area_risk);
        base_obs = stage3_collect_observation_from_last_reach(
            boxes, box_count, dests, dest_count, base_reachable_space);
        base_precision = stage3_precision_score(
            base_area_risk, box_count, dest_count);
        if (!base_obs.valid || base_reachable_space <= 0) {
            stage3_clear_combo_commitment();
            return false;
        }
    }

    // 自由科目三只接受两种已知状态：OK 做严格捷径比较，NO_PATH 做救援。
    // 节点池耗尽或输入/路径状态异常都属于未知，必须有界 no-op。
    if (stage3_priority_mode &&
        base_task_status != PLAN_STATUS_OK &&
        base_task_status != PLAN_STATUS_NO_PATH) {
        stage3_clear_combo_commitment();
        return false;
    }

    if (stage3_priority_mode && s_stage3_combo_commitment.active) {
        if (try_stage3_committed_second_bomb(
                maze, base_maze, car_pos,
                bombs, bomb_count, boxes, box_count, dests, dest_count,
                base_task_cost, base_task_status,
                &base_obs, base_area_risk,
                out_breach_pt, out_target_box)) {
            return true;
        }
        // 验证失败时承诺已清除，继续常规候选搜索。
    }
    if (stage3_priority_mode && s_stage3_combo_commitment.proposal_valid) {
        // 未经 commit 又重新进入规划，说明上一提案未被确认，禁止残留激活。
        stage3_clear_combo_commitment();
    }

    if (!force_bomb && base_task_solvable) {
        return false;
    }

    if (!stage3_priority_mode) {
        base_reachable_space =
            count_reachable_drive_space(base_maze, car_pos, boxes, box_count);
    }

    // 2. 收集表面可炸毁的内墙候选点 (过滤周围全是墙的死砖，优化算力)
    Point_t candidates[64];
    int cand_count = 0;
    int dirs[4][2] = {{-1,0}, {1,0}, {0,-1}, {0,1}};
    for (int r = 0; r < GRID_ROWS; r++) {
        for (int c = 0; c < GRID_COLS; c++) {
            Point_t wall_candidate = {(int8_t)r, (int8_t)c};
            if (stage3_priority_mode &&
                (r == 0 || r == GRID_ROWS - 1 ||
                 c == 0 || c == GRID_COLS - 1)) {
                continue;
            }
            // 候选必须是真实内墙。历史版本中普通箱子和内墙都可能编码为 1，
            // 会把炸弹错误地推向箱子；这里再用实体坐标表做一次硬排除。
            if (maze[r][c] == 1 &&
                !stage3_should_skip_wall_by_history(force_bomb, fixed_pair_mode, wall_candidate) &&
                !point_in_list(wall_candidate, boxes, box_count) &&
                !point_in_list(wall_candidate, bombs, bomb_count)) {
                bool has_space = false;
                for(int d=0; d<4; d++) {
                    int nr = r+dirs[d][0], nc = c+dirs[d][1];
                    if(nr>=0 && nr<GRID_ROWS && nc>=0 && nc<GRID_COLS && base_maze[nr][nc] == 0) {
                        has_space = true; break;
                    }
                }
                if(has_space && cand_count < 64) candidates[cand_count++] = (Point_t){r, c};
            }
        }
    }

    for (int i = 0; i < TOP_K; i++) {
        combo_reset_slot(&top_combos[i]);
    }

    // 3. 开始【多步前瞻推演】：模拟 1 颗炸弹，以及 2 颗炸弹连招的所有组合！
    for (int i = 0; i < cand_count; i++) {
        Point_t w1 = candidates[i];
        for (int b1 = 0; b1 < bomb_count; b1++) {
            uint8_t sim1[GRID_ROWS][GRID_COLS];
            memcpy(sim1, base_maze, sizeof(sim1));
            sim1[bombs[b1].row][bombs[b1].col] = 0; // 模拟消耗炸弹1
            apply_explosion(sim1, w1);

            int dist1 = get_manhattan_distance(bombs[b1], w1);
            /*
             * Stage 3 uses the fixed-cost reachability/observation audit here.
             * Full box physics is intentionally deferred to the bounded TOP_K
             * verification below; stage 1/2 keep the historical estimator.
             */
            int score1 = 9999;

            int area_risk1 = 0;
            int space_after_1;
            int obs_priority1 = 0;
            int risk_gain1 = 0;
            Stage3ObservationAudit_t obs1;
            memset(&obs1, 0, sizeof(obs1));
            if (stage3_priority_mode) {
                space_after_1 = measure_reachable_drive_space(
                    sim1, car_pos, boxes, box_count, &area_risk1);
                obs1 = stage3_collect_observation_from_last_reach(
                    boxes, box_count, dests, dest_count, space_after_1);
                obs_priority1 = stage3_coarse_observation_priority(
                    &base_obs, &obs1, box_count, dest_count);
                risk_gain1 = base_precision - stage3_precision_score(
                    area_risk1, box_count, dest_count);
                if (risk_gain1 < 0) risk_gain1 = 0;
            } else {
                score1 = estimate_box_task_cost(
                    sim1, boxes, box_count, dests, dest_count,
                    fixed_pair_mode, fixed_box, fixed_target);
                space_after_1 = count_reachable_drive_space(
                    sim1, car_pos, boxes, box_count);
            }
            int gain1 = space_after_1 - base_reachable_space;
            if (gain1 < 0) gain1 = 0;

            if (stage3_priority_mode || score1 < 9999) {
                int coarse_score = (score1 < 9999) ? score1 : 5000;
                int rank1 = make_bomb_opening_rank(
                    maze, w1, gain1,
                    (score1 < 9999) ? score1 : 99999,
                    force_bomb, fixed_pair_mode, base_task_solvable,
                    boxes, box_count, fixed_box);
                insert_combo(w1, bombs[b1],
                             (Point_t){-1,-1}, (Point_t){-1,-1},
                             coarse_score + dist1,
                             obs_priority1, risk_gain1, rank1,
                             stage3_priority_mode);
            }

            /*
             * A solvable and already observable map keeps the historical
             * one-bomb replan policy. If perception is still blocked, retain
             * two-bomb setups because the second blast may be the first one
             * that actually opens an observation neighbour.
             */
            if (stage3_priority_mode && base_task_solvable &&
                stage3_observation_all(&base_obs, box_count, dest_count)) {
                continue;
            }
            for (int j = 0; j < cand_count; j++) {
                if (i == j) continue;
                Point_t w2 = candidates[j];
                if (sim1[w2.row][w2.col] == 0) continue; // 剪枝：墙已经被前一个炸弹余波摧毁了

                for (int b2 = 0; b2 < bomb_count; b2++) {
                    if (b1 == b2) continue;
                    
                    uint8_t sim2[GRID_ROWS][GRID_COLS];
                    memcpy(sim2, sim1, sizeof(sim2));
                    sim2[bombs[b2].row][bombs[b2].col] = 0; // 模拟消耗炸弹2
                    apply_explosion(sim2, w2);

                    /* Avoid factorial assignment work for every stage-3 pair. */
                    int score2 = 9999;
                    int dist2 = get_manhattan_distance(bombs[b2], w2);
                    int area_risk2 = 0;
                    int space_after_2;
                    int obs_priority2 = 0;
                    int risk_gain2 = 0;
                    Stage3ObservationAudit_t obs2;
                    memset(&obs2, 0, sizeof(obs2));
                    if (stage3_priority_mode) {
                        space_after_2 = measure_reachable_drive_space(
                            sim2, car_pos, boxes, box_count, &area_risk2);
                        obs2 = stage3_collect_observation_from_last_reach(
                            boxes, box_count, dests, dest_count, space_after_2);
                        obs_priority2 = stage3_coarse_observation_priority(
                            &base_obs, &obs2, box_count, dest_count);
                        risk_gain2 = base_precision - stage3_precision_score(
                            area_risk2, box_count, dest_count);
                        if (risk_gain2 < 0) risk_gain2 = 0;
                    } else {
                        score2 = estimate_box_task_cost(
                            sim2, boxes, box_count, dests, dest_count,
                            fixed_pair_mode, fixed_box, fixed_target);
                        space_after_2 = count_reachable_drive_space(
                            sim2, car_pos, boxes, box_count);
                    }
                    int gain2 = space_after_2 - base_reachable_space;
                    if (gain2 < 0) gain2 = 0;

                    if ((!stage3_priority_mode && score2 < 9999) ||
                        (stage3_priority_mode &&
                         (gain2 > 0 || obs_priority2 > 0 ||
                          risk_gain2 >= STAGE3_RISK_GAIN_MARGIN))) {
                        int coarse_score = (score2 < 9999) ? score2 : 5000;
                        int rank2 = make_bomb_opening_rank(
                            maze, w1, gain2,
                            (score2 < 9999) ? score2 : 99999,
                            force_bomb, fixed_pair_mode, base_task_solvable,
                            boxes, box_count, fixed_box);
                        insert_combo(w1, bombs[b1], w2, bombs[b2],
                                     coarse_score + dist1 + dist2 + 5,
                                     obs_priority2, risk_gain2, rank2,
                                     stage3_priority_mode);
                    }
                }
            }
        }
    }

    // 4. 4D物理裁判：推弹路线必须可执行，爆破后完整箱局必须可解。
    // NODE_LIMIT属于未知，不能再靠“空间增加”绕过安全门槛。
    int best_4d_cost = BOMB_COST_INF;
    int best_rank_score = -1;
    Stage3CandidateScore_t best_stage3_score;
    Combo_t best_cmb;
    memset(&best_stage3_score, 0, sizeof(best_stage3_score));
    memset(&best_cmb, 0, sizeof(best_cmb));
    best_cmb.b1.row = -1;

    for (int k = 0; k < TOP_K; k++) {
        Combo_t *cmb = &top_combos[k];
        int route_risk = 0;
        int bombs_used = 1;
        if (cmb->score2d >= 99999) continue;

        uint8_t bomb_route1[GRID_ROWS][GRID_COLS];
        memcpy(bomb_route1, base_maze, sizeof(bomb_route1));
        for (int b = 0; b < box_count; b++) {
            bomb_route1[boxes[b].row][boxes[b].col] = 2;
        }
        bomb_route1[cmb->b1.row][cmb->b1.col] = 0;
        bomb_route1[cmb->w1.row][cmb->w1.col] = 0;
        PathResult_t p1 = plan_sokoban_coupled(
            bomb_route1, car_pos, cmb->b1, cmb->w1);
        if (!p1.success) continue;

        int bomb_cost = bomb_full_route_cost_same_units(
            bomb_route1, &p1, cmb->b1, cmb->w1, &route_risk);
        if (bomb_cost >= BOMB_COST_INF || route_risk >= BOMB_COST_INF) continue;

        uint8_t final_sim[GRID_ROWS][GRID_COLS];
        memcpy(final_sim, base_maze, sizeof(final_sim));
        final_sim[cmb->b1.row][cmb->b1.col] = 0;
        apply_explosion(final_sim, cmb->w1);
        Point_t car_after = p1.points[p1.length - 1];
        int combo_penalty = stage3_priority_mode ? GLOBAL_TURN_COST : 0;

        if (cmb->w2.row != -1) {
            int route_risk2 = 0;
            uint8_t bomb_route2[GRID_ROWS][GRID_COLS];
            memcpy(bomb_route2, final_sim, sizeof(bomb_route2));
            for (int b = 0; b < box_count; b++) {
                bomb_route2[boxes[b].row][boxes[b].col] = 2;
            }
            bomb_route2[cmb->b2.row][cmb->b2.col] = 0;
            bomb_route2[cmb->w2.row][cmb->w2.col] = 0;
            PathResult_t p2 = plan_sokoban_coupled(
                bomb_route2, car_after, cmb->b2, cmb->w2);
            if (!p2.success) continue;

            int bomb_cost2 = bomb_full_route_cost_same_units(
                bomb_route2, &p2, cmb->b2, cmb->w2, &route_risk2);
            if (bomb_cost2 >= BOMB_COST_INF || route_risk2 >= BOMB_COST_INF ||
                bomb_cost > BOMB_COST_INF - bomb_cost2 - 10 ||
                route_risk > BOMB_COST_INF - route_risk2) {
                continue;
            }
            bomb_cost += bomb_cost2;
            route_risk += route_risk2;
            combo_penalty = 10;
            bombs_used = 2;
            final_sim[cmb->b2.row][cmb->b2.col] = 0;
            apply_explosion(final_sim, cmb->w2);
            car_after = p2.points[p2.length - 1];
        }

        PlanStatus_t box_status = PLAN_STATUS_INVALID_INPUT;
        int box_cost = evaluate_box_task_with_ghost_4d(
            final_sim, car_after, boxes, box_count, dests, dest_count,
            fixed_pair_mode, fixed_box, fixed_target, &box_status);
        if (box_status != PLAN_STATUS_OK || box_cost >= 99999 ||
            bomb_cost > BOMB_COST_INF - box_cost - combo_penalty) {
            continue;
        }

        int current_4d_cost = bomb_cost + box_cost + combo_penalty;
        int post_area_risk = 0;
        int reachable_after;
        Stage3ObservationAudit_t post_obs;
        memset(&post_obs, 0, sizeof(post_obs));
        if (stage3_priority_mode) {
            reachable_after = measure_reachable_drive_space(
                final_sim, car_after, boxes, box_count, &post_area_risk);
            post_obs = stage3_collect_observation_from_last_reach(
                boxes, box_count, dests, dest_count, reachable_after);
        } else {
            reachable_after = count_reachable_drive_space(
                final_sim, car_after, boxes, box_count);
        }
        int actual_gain = reachable_after - base_reachable_space;
        if (actual_gain < 0) actual_gain = 0;

        int legacy_rank = make_bomb_opening_rank(
            maze, cmb->w1, actual_gain, box_cost,
            force_bomb, fixed_pair_mode, base_task_solvable,
            boxes, box_count, fixed_box);
        if (stage3_priority_mode) {
            int candidate_precision = route_risk + stage3_precision_score(
                post_area_risk, box_count, dest_count);
            Stage3CandidateScore_t candidate_score = stage3_make_candidate_score(
                &base_obs, &post_obs, box_count, dest_count,
                base_task_status, base_task_cost, current_4d_cost,
                base_precision, candidate_precision, legacy_rank, bombs_used);
            if (!candidate_score.valid) continue;
            if (stage3_candidate_better(&candidate_score, &best_stage3_score)) {
                best_stage3_score = candidate_score;
                best_4d_cost = current_4d_cost;
                best_cmb = *cmb;
            }
        } else if (legacy_rank > best_rank_score ||
                   (legacy_rank == best_rank_score &&
                    current_4d_cost < best_4d_cost)) {
            best_rank_score = legacy_rank;
            best_4d_cost = current_4d_cost;
            best_cmb = *cmb;
        }
    }

    /* Revalidate the selected wall against the original sensed map. */
    if (best_cmb.b1.row != -1 &&
        point_in_grid(best_cmb.w1) &&
        maze[best_cmb.w1.row][best_cmb.w1.col] == 1 &&
        !stage3_should_skip_wall_by_history(force_bomb, fixed_pair_mode, best_cmb.w1) &&
        !point_in_list(best_cmb.w1, boxes, box_count) &&
        !point_in_list(best_cmb.w1, bombs, bomb_count)) {
        *out_target_box = best_cmb.b1;
        *out_breach_pt = best_cmb.w1;

        if (stage3_priority_mode) {
            if (point_in_grid(best_cmb.w2) && point_in_grid(best_cmb.b2)) {
                stage3_set_combo_proposal(
                    best_cmb.w1, best_cmb.w2, best_cmb.b2);
            } else {
                stage3_clear_combo_commitment();
            }
            stage3_arm_checkpoint_request(best_cmb.b1, best_cmb.w1);
        }        return true;
    }

    // 兜底：TOP_K 预筛选可能被“近箱/空间收益很高但物理上推不到”的墙体占满。
    // map3 就会出现这种情况：候选排序总把同一堵高分墙放进前列，4D 裁判全部失败，
    // 最终没有任何爆破下发。这里不再相信预筛选，直接对所有单炸弹候选做一次
    // 4D 物理可达扫描，优先选择能清理箱子周边墙体的可执行方案。
    int fallback_best_cost = 999999;
    int fallback_best_rank = -1;
    Stage3CandidateScore_t fallback_stage3_score;
    Point_t fallback_wall = {-1, -1};
    Point_t fallback_bomb = {-1, -1};
    memset(&fallback_stage3_score, 0, sizeof(fallback_stage3_score));

    for (int i = 0; i < cand_count; i++) {
        Point_t w = candidates[i];
        if (!point_in_grid(w) || maze[w.row][w.col] != 1) continue;
        if (stage3_should_skip_wall_by_history(force_bomb, fixed_pair_mode, w)) continue;
        if (point_in_list(w, boxes, box_count) ||
            point_in_list(w, bombs, bomb_count)) {
            continue;
        }

        for (int b = 0; b < bomb_count; b++) {
            int route_risk = 0;
            if (!point_in_grid(bombs[b])) continue;

            uint8_t bomb_route[GRID_ROWS][GRID_COLS];
            memcpy(bomb_route, base_maze, sizeof(bomb_route));
            for (int bi = 0; bi < box_count; bi++) {
                if (point_in_grid(boxes[bi])) {
                    bomb_route[boxes[bi].row][boxes[bi].col] = 2;
                }
            }
            bomb_route[bombs[b].row][bombs[b].col] = 0;
            bomb_route[w.row][w.col] = 0;

            PathResult_t p = plan_sokoban_coupled(
                bomb_route, car_pos, bombs[b], w);
            if (!p.success) continue;
            int bomb_cost = bomb_full_route_cost_same_units(
                bomb_route, &p, bombs[b], w, &route_risk);
            if (bomb_cost >= BOMB_COST_INF || route_risk >= BOMB_COST_INF) continue;

            uint8_t sim[GRID_ROWS][GRID_COLS];
            memcpy(sim, base_maze, sizeof(sim));
            sim[bombs[b].row][bombs[b].col] = 0;
            apply_explosion(sim, w);

            Point_t car_after = p.points[p.length - 1];
            PlanStatus_t box_status = PLAN_STATUS_INVALID_INPUT;
            int box_cost = evaluate_box_task_with_ghost_4d(
                sim, car_after, boxes, box_count, dests, dest_count,
                fixed_pair_mode, fixed_box, fixed_target, &box_status);
            int transition_margin =
                stage3_priority_mode ? GLOBAL_TURN_COST : 0;
            if (box_status != PLAN_STATUS_OK || box_cost >= 99999 ||
                bomb_cost > BOMB_COST_INF - box_cost - transition_margin) {
                continue;
            }

            int post_area_risk = 0;
            int reachable_after;
            Stage3ObservationAudit_t post_obs;
            memset(&post_obs, 0, sizeof(post_obs));
            if (stage3_priority_mode) {
                reachable_after = measure_reachable_drive_space(
                    sim, car_after, boxes, box_count, &post_area_risk);
                post_obs = stage3_collect_observation_from_last_reach(
                    boxes, box_count, dests, dest_count, reachable_after);
            } else {
                reachable_after = count_reachable_drive_space(
                    sim, car_after, boxes, box_count);
            }
            int actual_gain = reachable_after - base_reachable_space;
            if (actual_gain < 0) actual_gain = 0;

            int total_cost = bomb_cost + box_cost + transition_margin;
            int legacy_rank = make_bomb_opening_rank(
                maze, w, actual_gain, box_cost,
                force_bomb, fixed_pair_mode, base_task_solvable,
                boxes, box_count, fixed_box);
            if (stage3_priority_mode) {
                int candidate_precision = route_risk + stage3_precision_score(
                    post_area_risk, box_count, dest_count);
                Stage3CandidateScore_t candidate_score =
                    stage3_make_candidate_score(
                        &base_obs, &post_obs, box_count, dest_count,
                        base_task_status, base_task_cost, total_cost,
                        base_precision, candidate_precision, legacy_rank, 1);
                if (!candidate_score.valid) continue;
                if (stage3_candidate_better(
                        &candidate_score, &fallback_stage3_score)) {
                    fallback_stage3_score = candidate_score;
                    fallback_best_cost = total_cost;
                    fallback_wall = w;
                    fallback_bomb = bombs[b];
                }
            } else if (legacy_rank > fallback_best_rank ||
                       (legacy_rank == fallback_best_rank &&
                        total_cost < fallback_best_cost)) {
                fallback_best_rank = legacy_rank;
                fallback_best_cost = total_cost;
                fallback_wall = w;
                fallback_bomb = bombs[b];
            }
        }
    }
    if (fallback_bomb.row != -1) {
        *out_target_box = fallback_bomb;
        *out_breach_pt = fallback_wall;
        if (stage3_priority_mode) {
            stage3_clear_combo_commitment();
            stage3_arm_checkpoint_request(fallback_bomb, fallback_wall);
        }
        return true;
    }

    return false;
}

bool execute_stage2_pre_bomb_mission(uint8_t maze[GRID_ROWS][GRID_COLS],
                                     Point_t car_pos,
                                     Point_t bombs[], int bomb_count,
                                     Point_t boxes[], int box_count,
                                     Point_t dests[], int dest_count,
                                     Point_t* out_breach_pt,
                                     Point_t* out_target_box) {
    return execute_pre_bomb_mission_internal(
        maze, car_pos, bombs, bomb_count, boxes, box_count,
        dests, dest_count,
        false, false, (Point_t){-1, -1}, (Point_t){-1, -1},
        out_breach_pt, out_target_box);
}

bool execute_priority_bomb_mission(uint8_t maze[GRID_ROWS][GRID_COLS],
                                   Point_t car_pos,
                                   Point_t bombs[], int bomb_count,
                                   Point_t boxes[], int box_count,
                                   Point_t dests[], int dest_count,
                                   Point_t* out_breach_pt,
                                   Point_t* out_target_box) {
    return execute_pre_bomb_mission_internal(
        maze, car_pos, bombs, bomb_count, boxes, box_count,
        dests, dest_count,
        true, false, (Point_t){-1, -1}, (Point_t){-1, -1},
        out_breach_pt, out_target_box);
}

bool execute_priority_bomb_mission_fixed_pair(
                                   uint8_t maze[GRID_ROWS][GRID_COLS],
                                   Point_t car_pos,
                                   Point_t bombs[], int bomb_count,
                                   Point_t boxes[], int box_count,
                                   Point_t fixed_box,
                                   Point_t fixed_target,
                                   Point_t* out_breach_pt,
                                   Point_t* out_target_box) {
    return execute_pre_bomb_mission_internal(
        maze, car_pos, bombs, bomb_count, boxes, box_count,
        NULL, 0,
        true, true, fixed_box, fixed_target,
        out_breach_pt, out_target_box);
}


// ==================== Recognition visit route planning ====================
#define RECOGNITION_ROUTE_INF 30000

static int16_t s_recognition_dist[GRID_ROWS][GRID_COLS];
static Point_t s_recognition_queue[GRID_ROWS * GRID_COLS];
static Point_t s_recognition_observers[MAX_RECOGNITION_TARGETS][4];
static uint8_t s_recognition_observer_count[MAX_RECOGNITION_TARGETS];
static int16_t s_recognition_pair_dist[MAX_RECOGNITION_TARGETS][MAX_RECOGNITION_TARGETS];
static int16_t s_recognition_start_dist[MAX_RECOGNITION_TARGETS];

static void recognition_bfs(uint8_t maze[GRID_ROWS][GRID_COLS],
                            const Point_t sources[], int source_count) {
    static const int8_t dr[4] = {-1, 1, 0, 0};
    static const int8_t dc[4] = {0, 0, -1, 1};
    int head = 0;
    int tail = 0;

    for (int r = 0; r < GRID_ROWS; r++) {
        for (int c = 0; c < GRID_COLS; c++) {
            s_recognition_dist[r][c] = -1;
        }
    }

    for (int i = 0; i < source_count; i++) {
        Point_t p = sources[i];
        if (!point_in_grid(p) || maze[p.row][p.col] != 0 ||
            s_recognition_dist[p.row][p.col] >= 0) {
            continue;
        }
        s_recognition_dist[p.row][p.col] = 0;
        s_recognition_queue[tail++] = p;
    }

    while (head < tail) {
        Point_t cur = s_recognition_queue[head++];
        int16_t next_dist = (int16_t)(s_recognition_dist[cur.row][cur.col] + 1);
        for (int d = 0; d < 4; d++) {
            Point_t next = {
                (int8_t)(cur.row + dr[d]),
                (int8_t)(cur.col + dc[d])
            };
            if (!point_in_grid(next) || maze[next.row][next.col] != 0 ||
                s_recognition_dist[next.row][next.col] >= 0) {
                continue;
            }
            s_recognition_dist[next.row][next.col] = next_dist;
            s_recognition_queue[tail++] = next;
        }
    }
}

static int recognition_min_observer_distance(int target_idx) {
    int best = RECOGNITION_ROUTE_INF;
    for (int i = 0; i < s_recognition_observer_count[target_idx]; i++) {
        Point_t p = s_recognition_observers[target_idx][i];
        int dist = s_recognition_dist[p.row][p.col];
        if (dist >= 0 && dist < best) best = dist;
    }
    return best;
}

static int recognition_route_cost(const int order[], int count) {
    if (count <= 0) return 0;
    if (order == NULL || order[0] < 0 ||
        order[0] >= MAX_RECOGNITION_TARGETS) {
        return RECOGNITION_ROUTE_INF;
    }
    int cost = s_recognition_start_dist[order[0]];
    if (cost >= RECOGNITION_ROUTE_INF) return RECOGNITION_ROUTE_INF;

    for (int i = 1; i < count; i++) {
        if (order[i - 1] < 0 || order[i - 1] >= MAX_RECOGNITION_TARGETS ||
            order[i] < 0 || order[i] >= MAX_RECOGNITION_TARGETS) {
            return RECOGNITION_ROUTE_INF;
        }
        int edge = s_recognition_pair_dist[order[i - 1]][order[i]];
        if (edge >= RECOGNITION_ROUTE_INF ||
            cost > RECOGNITION_ROUTE_INF - edge) {
            return RECOGNITION_ROUTE_INF;
        }
        cost += edge;
    }
    return cost;
}

static void recognition_reverse(int order[], int left, int right) {
    while (left < right) {
        int tmp = order[left];
        order[left] = order[right];
        order[right] = tmp;
        left++;
        right--;
    }
}

RecognitionRoutePlan_t plan_recognition_route(
    uint8_t maze[GRID_ROWS][GRID_COLS],
    Point_t car_pos,
    const Point_t targets[],
    int target_count) {
    static const int8_t dr[4] = {-1, 1, 0, 0};
    static const int8_t dc[4] = {0, 0, -1, 1};
    RecognitionRoutePlan_t result;
    int best_order[MAX_RECOGNITION_TARGETS];
    int candidate[MAX_RECOGNITION_TARGETS];
    uint8_t used[MAX_RECOGNITION_TARGETS];
    int best_cost = RECOGNITION_ROUTE_INF;

    memset(&result, 0, sizeof(result));
    result.estimated_steps = -1;
    if (maze == NULL || targets == NULL || target_count <= 0 ||
        target_count > MAX_RECOGNITION_TARGETS || !point_in_grid(car_pos)) {
        return result;
    }

    for (int i = 0; i < target_count; i++) {
        s_recognition_observer_count[i] = 0;
        for (int d = 0; d < 4; d++) {
            Point_t observer = {
                (int8_t)(targets[i].row + dr[d]),
                (int8_t)(targets[i].col + dc[d])
            };
            if (!point_in_grid(observer) ||
                maze[observer.row][observer.col] != 0) {
                continue;
            }
            s_recognition_observers[i][s_recognition_observer_count[i]++] = observer;
        }
        result.target_indices[i] = i;
    }
    result.count = target_count;

    recognition_bfs(maze, &car_pos, 1);
    for (int i = 0; i < target_count; i++) {
        s_recognition_start_dist[i] =
            (int16_t)recognition_min_observer_distance(i);
    }

    for (int i = 0; i < target_count; i++) {
        recognition_bfs(maze, s_recognition_observers[i],
                        s_recognition_observer_count[i]);
        for (int j = 0; j < target_count; j++) {
            s_recognition_pair_dist[i][j] = (i == j) ? 0 :
                (int16_t)recognition_min_observer_distance(j);
        }
    }

    /* Reachable-nearest fallback is also useful when one object is isolated. */
    for (int i = 1; i < target_count; i++) {
        int value = result.target_indices[i];
        int j = i - 1;
        while (j >= 0 &&
               s_recognition_start_dist[result.target_indices[j]] >
                   s_recognition_start_dist[value]) {
            result.target_indices[j + 1] = result.target_indices[j];
            j--;
        }
        result.target_indices[j + 1] = value;
    }

    /* Try every reachable first object, then greedily complete the open tour. */
    for (int first = 0; first < target_count; first++) {
        if (s_recognition_start_dist[first] >= RECOGNITION_ROUTE_INF) continue;
        memset(used, 0, sizeof(used));
        for (int i = 0; i < target_count; i++) candidate[i] = -1;
        candidate[0] = first;
        used[first] = 1;

        for (int pos = 1; pos < target_count; pos++) {
            int next_idx = -1;
            int next_dist = RECOGNITION_ROUTE_INF;
            int prev = candidate[pos - 1];
            for (int i = 0; i < target_count; i++) {
                int edge;
                if (used[i]) continue;
                edge = s_recognition_pair_dist[prev][i];
                if (edge < next_dist) {
                    next_dist = edge;
                    next_idx = i;
                }
            }
            if (next_idx < 0) break;
            candidate[pos] = next_idx;
            used[next_idx] = 1;
        }

        int cost = recognition_route_cost(candidate, target_count);
        if (cost < best_cost) {
            best_cost = cost;
            memcpy(best_order, candidate,
                   (size_t)target_count * sizeof(best_order[0]));
        }
    }

    if (best_cost >= RECOGNITION_ROUTE_INF) return result;

    /* 2-opt removes crossings and expensive detours from the greedy tour. */
    int improved = 1;
    int pass = 0;
    while (improved && pass++ < MAX_RECOGNITION_TARGETS * 2) {
        improved = 0;
        for (int left = 0; left < target_count - 1 && !improved; left++) {
            for (int right = left + 1; right < target_count; right++) {
                recognition_reverse(best_order, left, right);
                int cost = recognition_route_cost(best_order, target_count);
                if (cost < best_cost) {
                    best_cost = cost;
                    improved = 1;
                    break;
                }
                recognition_reverse(best_order, left, right);
            }
        }
    }

    memcpy(result.target_indices, best_order,
           (size_t)target_count * sizeof(result.target_indices[0]));
    result.estimated_steps = best_cost;
    result.success = true;
    return result;
}
