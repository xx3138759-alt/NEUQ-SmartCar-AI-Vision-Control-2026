#ifndef IMG_HANDLE_H
#define IMG_HANDLE_H

#include <stdint.h>
#include <stdbool.h>

#define GRID_ROWS 16
#define GRID_COLS 12
#define MAX_PATH_LEN 512

// ==================== 路径平滑/少拐点参数 ====================
// 所有代价均为相对权重：单步代价越小、转弯代价越大，路径越愿意提前对齐后走长直线。
#define PATH_STEP_COST                         10
#define PATH_TURN_PENALTY                      35
#define PATH_NEAR_BOX_TURN_PENALTY             55
#define PATH_SHORT_SEGMENT_NEAR_BOX_PENALTY    90
#define PATH_PUSH_SHORT_APPROACH_PENALTY       110
#define PATH_PUSH_EXTRA_COST                    5

// 推箱前希望小车至少保持多少格同方向直行；不足时不会直接判死，而是施加高惩罚，
// 因此狭窄地图仍然可以找到可行路径。
#define PATH_MIN_STRAIGHT_BEFORE_PUSH           2

// 这里只区分“刚走 1 格”和“已经连续走 2 格及以上”，可用 8 位位图压缩状态。
#define PATH_STRAIGHT_LEN_CAP                   2

// 箱子朝目标移动的启发式权重。数值越大越快但越贪心；2 在速度和路径形状间较平衡。
#define PATH_BOX_HEURISTIC_WEIGHT               2

// 距离当前箱子不超过该曼哈顿距离时，切换回普通最短路模式。
#define PATH_BOX_LOCAL_RADIUS                    1

// 4D 联合搜索节点池。RT1064 内存版使用 12000；达到上限时会返回 NODE_LIMIT，
// 由上层自动回退/重试，而不是误判成无解。节点池与多箱池会复用同一块 RAM。
#define MAX_4D_NODES                         12000

// 多箱目标分配的最大规模。
#define MAX_BOX_ASSIGNMENT                       8
// 坐标点结构体
typedef struct {
    int8_t row;
    int8_t col;
} Point_t;

// A* 节点结构体
typedef struct {
    Point_t pos;
    Point_t parent;
    int16_t g;
    int16_t h;
    int16_t f;
    bool is_valid;
} AStarNode_t;

// 规划结果状态：用于区分“真正无路”和“节点池耗尽”。
typedef enum {
    PLAN_STATUS_OK = 0,
    PLAN_STATUS_NO_PATH,
    PLAN_STATUS_NODE_LIMIT,
    PLAN_STATUS_INVALID_INPUT,
    PLAN_STATUS_PATH_TOO_LONG
} PlanStatus_t;

// 路径结果结构体
typedef struct {
    Point_t points[MAX_PATH_LEN];
    int length;
    bool success;
    PlanStatus_t status;
} PathResult_t;

// 定义方向枚举
typedef enum {
    DIR_UP, DIR_DOWN, DIR_LEFT, DIR_RIGHT, DIR_NONE
} Direction_t;

// 函数声明
bool points_equal(Point_t p1, Point_t p2);
int get_manhattan_distance(Point_t p1, Point_t p2);

// 核心 A* 算法
// maze: 0表示可通行, 1表示墙壁
// avoid_pos: 需要额外避开的点，如果不需要避开，传入 {-1, -1}
PathResult_t astar_search(uint8_t maze[GRID_ROWS][GRID_COLS], Point_t start, Point_t end, Point_t avoid_pos);

// 观测脱离专用普通行驶规划：
// - 起点为当前车辆格；
// - 仅 '-'、'.'、'C' 可通行，终点必须是 '-'；
// - 先最小化实际步数，等长时再最小化拐点数；
// - avoid_goals 只影响终点选择。若所有可达 '-' 都在该列表中，会自动回退复用；
// - 回退复用时，只要还有其他可达点，就不选择 immediate_avoid，避免立即往返。
PathResult_t plan_nearest_observation_floor(
    const char map[GRID_ROWS][GRID_COLS],
    Point_t start,
    const Point_t avoid_goals[], int avoid_count,
    Point_t immediate_avoid,
    Point_t *out_goal,
    int *out_path_steps,
    int *out_turns,
    bool *out_reused_goal);

// 推箱子路径规划
// 返回完整的车移动路径
PathResult_t plan_push_path(uint8_t maze[GRID_ROWS][GRID_COLS], Point_t car_pos, Point_t yellow_pos, Point_t red_pos);


// ==================== 炸弹破壁专区 ====================

// 寻找推箱子任务的真正瓶颈墙体（允许穿墙的 4D A*）
Point_t find_sokoban_bottleneck(uint8_t maze[GRID_ROWS][GRID_COLS], Point_t car_pos, Point_t box_pos, Point_t target_pos);

// 应用 3x3 爆炸效果，将墙体炸毁（数组置 0）
void apply_explosion(uint8_t maze[GRID_ROWS][GRID_COLS], Point_t bomb_target);

// 炸弹推演总控函数 (增加 box_pos 和 target_pos 传参)
PathResult_t plan_bomb_mission(uint8_t maze[GRID_ROWS][GRID_COLS], Point_t car_pos, Point_t bomb_pos, Point_t box_pos, Point_t target_pos, Point_t* target_breach);


bool is_deadlock(uint8_t maze[GRID_ROWS][GRID_COLS], Point_t pos, Point_t target);




PathResult_t plan_sokoban_coupled(uint8_t maze[GRID_ROWS][GRID_COLS], Point_t car_pos, Point_t box_pos, Point_t target_pos);

void print_path_debug(PathResult_t path, const char* path_name);

PathResult_t extract_optimal_corners(PathResult_t full_path);

// ==================== 终极全局规划接口 ====================
// 输入：全局地图、各元素的起始坐标。
// 输出：直接给底盘盲跑的拐点数组。如果选了爆破流，out_breach_pt 会带出爆破点坐标。
PathResult_t execute_global_mission(uint8_t maze[GRID_ROWS][GRID_COLS], 
                                    Point_t car_pos, Point_t box_pos, Point_t tgt_pos, Point_t bomb_pos, 
                                    Point_t* out_breach_pt);


// ==================== 自由配对场景：前置开荒炸弹引擎 ====================
// 保守模式：当前箱局本身可完整求解时不主动使用炸弹；主要作为无解后的开路手段。
bool execute_stage2_pre_bomb_mission(uint8_t maze[GRID_ROWS][GRID_COLS], 
                                     Point_t car_pos, 
                                     Point_t bombs[], int bomb_count, 
                                     Point_t boxes[], int box_count, 
                                     Point_t dests[], int dest_count, 
                                     Point_t* out_breach_pt, 
                                     Point_t* out_target_box);

// 炸弹捷径模式：可解箱局只返回严格降低“推弹 + 后续推箱”总代价的安全候选。
bool execute_priority_bomb_mission(uint8_t maze[GRID_ROWS][GRID_COLS],
                                   Point_t car_pos,
                                   Point_t bombs[], int bomb_count,
                                   Point_t boxes[], int box_count,
                                   Point_t dests[], int dest_count,
                                   Point_t* out_breach_pt,
                                   Point_t* out_target_box);

// 固定对应场景（科目二 + 炸弹）：优先选择扩大空间的爆破方案，但爆破后必须保证
// 当前指定的箱子仍能到达其指定目标；其他普通箱子始终作为不可穿越障碍。
bool execute_priority_bomb_mission_fixed_pair(
                                   uint8_t maze[GRID_ROWS][GRID_COLS],
                                   Point_t car_pos,
                                   Point_t bombs[], int bomb_count,
                                   Point_t boxes[], int box_count,
                                   Point_t fixed_box,
                                   Point_t fixed_target,
                                   Point_t* out_breach_pt,
                                   Point_t* out_target_box);

// 科目三爆破历史按任务清空，且只能在三帧地图确认爆破成功后提交。
void reset_stage3_blast_history(void);
void commit_stage3_blast_history(Point_t confirmed_wall);


// ==================== 多箱 Push-level 全局规划 ====================
// 该规划器只把“推动任意箱子一格”作为全局搜索动作；小车在箱子之间的走位
// 仅用快速 BFS 计算可达性和距离，因此不会把每个车轮移动格都放入全局节点池。
// 科目一、以及没有固定箱子-终点对应关系的炸弹科目，可使用该接口。
#define MAX_GLOBAL_BOXES                 MAX_BOX_ASSIGNMENT
#define MAX_GLOBAL_PUSH_ACTIONS          128
#define MAX_GLOBAL_NODES                6144
#define GLOBAL_HASH_SIZE                4096
#define GLOBAL_EXEC_MAX_PUSHES_PER_SEGMENT 4

// 全局代价：优先减少推箱次数，其次减少小车走位与频繁换箱。
#define GLOBAL_PUSH_COST                 128
#define GLOBAL_WALK_COST                   1
#define GLOBAL_TURN_COST                   4
#define GLOBAL_BOX_SWITCH_PENALTY          8
// 2 表示加权 A*：优先快速找到高质量完整方案，属于“相对全局最优”；
// 改为 1 可恢复可采纳启发式下的严格代价最优，但节点数会明显增加。
#define GLOBAL_HEURISTIC_WEIGHT            2
#define GLOBAL_GOAL_REFINEMENT_NODES      256

// RT1064 内存预算说明：
// 1) 单箱 4D 与多箱全局搜索不会同时运行，img_handle.c 将二者节点池放进 union 复用；
// 2) 3072 个 Push-level 状态用于快速寻找完整解，达到上限会退回单箱保底；
// 3) 不使用 malloc，避免堆碎片和运行期内存抖动。

typedef struct {
    Point_t box_from;       // 推动前箱子位置
    Point_t box_to;         // 推动后箱子位置
    Direction_t dir;        // 推动方向
} GlobalPushAction_t;

typedef struct {
    GlobalPushAction_t actions[MAX_GLOBAL_PUSH_ACTIONS];
    int action_count;
    int total_cost;
    int expanded_nodes;
    bool success;
    PlanStatus_t status;
} GlobalPushPlan_t;

// 求解所有箱子的联合推箱序列。箱子在该模式下没有固定身份，最终由搜索自动决定
// 哪个箱子进入哪个目标；因此自然允许 A -> B -> A 这类交错推动。
GlobalPushPlan_t plan_all_boxes_global(
    uint8_t maze[GRID_ROWS][GRID_COLS],
    Point_t car_pos,
    Point_t boxes[], int box_count,
    Point_t targets[], int target_count);

// 根据完整全局推箱序列，生成“下一段可直接交给底盘执行的拐点路径”。
// 当前实现会合并同一箱子、同一方向的连续推动，最多一次执行
// GLOBAL_EXEC_MAX_PUSHES_PER_SEGMENT 格；执行完成后用新地图重新校验/规划。
PathResult_t build_global_next_motion_segment(
    uint8_t maze[GRID_ROWS][GRID_COLS],
    Point_t car_pos,
    Point_t boxes[], int box_count,
    const GlobalPushPlan_t *plan,
    Point_t *out_box_start,
    Point_t *out_box_end,
    int *out_consumed_actions);

// 便捷封装：一次完成多箱全局搜索，并返回下一段拐点。
PathResult_t plan_all_boxes_global_next_segment(
    uint8_t maze[GRID_ROWS][GRID_COLS],
    Point_t car_pos,
    Point_t boxes[], int box_count,
    Point_t targets[], int target_count,
    Point_t *out_box_start,
    Point_t *out_box_end,
    int *out_total_pushes,
    int *out_expanded_nodes,
    int *out_total_cost,
    int *out_segment_pushes);

// ==================== Recognition visit route planning ====================
// Plans the order in which object cells should be observed. The planner uses
// the four walkable neighbouring cells of every object as possible observation
// cells, so the cost reflects walls and other physical obstacles instead of
// straight-line distance. Returned indices refer to the input targets array.
#define MAX_RECOGNITION_TARGETS 20

typedef struct {
    int target_indices[MAX_RECOGNITION_TARGETS];
    int count;
    int estimated_steps;
    bool success;
} RecognitionRoutePlan_t;

RecognitionRoutePlan_t plan_recognition_route(
    uint8_t maze[GRID_ROWS][GRID_COLS],
    Point_t car_pos,
    const Point_t targets[],
    int target_count);

#endif // IMG_HANDLE_H
