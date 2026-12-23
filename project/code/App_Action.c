#include "zf_common_headfile.h"
#include "App_Action.h"
#include "App_Control.h"
#include "App_Posture.h"    // 必须引入，用于自动转身
#include "Map_Perception.h"
#include "mecanum_config.h"
#include "Driver_Uart.h"
#include "Logic_Stage2.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static Action_Status_t s_act_status = ACT_IDLE;
static PathResult_t s_act_path;
static int s_act_target_idx = 0;

static int8_t s_act_tgt_row = -1;
static int8_t s_act_tgt_col = -1;
static uint8_t s_act_enable_obs = 0;
static int8_t s_act_obs_row = -1;
static int8_t s_act_obs_col = -1;
static int8_t s_obs_fail_tgt_row = -1;
static int8_t s_obs_fail_tgt_col = -1;
static Point_t s_obs_failed[4];
static uint8_t s_obs_failed_count = 0U;
static uint32_t s_obs_fail_map_frame = 0U;
static uint8_t s_obs_session_active = 0U;
static int8_t s_obs_session_tgt_row = -1;
static int8_t s_obs_session_tgt_col = -1;

static void App_Action_ResetObservationFailures(int target_row,
                                                int target_col,
                                                uint32_t map_frame)
{
    s_obs_fail_tgt_row = (int8_t)target_row;
    s_obs_fail_tgt_col = (int8_t)target_col;
    s_obs_fail_map_frame = map_frame;
    s_obs_failed_count = 0U;
    memset(s_obs_failed, 0, sizeof(s_obs_failed));
}

static uint8_t App_Action_ObservationSessionMatches(int target_row, int target_col)
{
    return (uint8_t)(s_obs_session_active &&
                     s_obs_session_tgt_row == target_row &&
                     s_obs_session_tgt_col == target_col);
}

static void App_Action_PrepareObservationFailureScope(int target_row,
                                                      int target_col,
                                                      uint32_t map_frame)
{
    if (s_obs_session_active &&
        !App_Action_ObservationSessionMatches(target_row, target_col)) {
        App_Action_EndObservationSession();
    }

    if (App_Action_ObservationSessionMatches(target_row, target_col)) {
        /* 同一对象的复认会话内，地图更新不能让失败观测位重新参与候选。 */
        s_obs_fail_tgt_row = (int8_t)target_row;
        s_obs_fail_tgt_col = (int8_t)target_col;
        s_obs_fail_map_frame = map_frame;
        return;
    }

    if (s_obs_fail_tgt_row != target_row ||
        s_obs_fail_tgt_col != target_col ||
        s_obs_fail_map_frame != map_frame) {
        App_Action_ResetObservationFailures(target_row, target_col, map_frame);
    }
}

static uint8_t App_Action_ObservationFailed(Point_t point)
{
    for (uint8_t i = 0U; i < s_obs_failed_count; i++) {
        if (s_obs_failed[i].row == point.row &&
            s_obs_failed[i].col == point.col) return 1U;
    }
    return 0U;
}

static void App_Action_RecordObservationFailure(Point_t point)
{
    if (point.row < 0 || point.row >= GRID_ROWS ||
        point.col < 0 || point.col >= GRID_COLS ||
        App_Action_ObservationFailed(point)) return;
    if (s_obs_failed_count < 4U) {
        s_obs_failed[s_obs_failed_count++] = point;
    }
}

static uint8_t App_Action_IsStageScan(void)
{
    Game_Mode_t mode = Logic_Get_GameMode();
    return (mode == GAME_MODE_STAGE2 || mode == GAME_MODE_STAGE3) ? 1U : 0U;
}

void App_Action_Init(void)
{
    s_act_status = ACT_IDLE;
    App_Action_EndObservationSession();
}

void App_Action_BeginObservationSession(int target_row, int target_col)
{
    uint32_t map_frame = Map_GetValidFrameCount();

    if (!App_Action_ObservationSessionMatches(target_row, target_col)) {
        App_Action_ResetObservationFailures(target_row, target_col, map_frame);
    } else {
        s_obs_fail_map_frame = map_frame;
    }

    s_obs_session_active = 1U;
    s_obs_session_tgt_row = (int8_t)target_row;
    s_obs_session_tgt_col = (int8_t)target_col;
}

void App_Action_EndObservationSession(void)
{
    s_obs_session_active = 0U;
    s_obs_session_tgt_row = -1;
    s_obs_session_tgt_col = -1;
    App_Action_ResetObservationFailures(-1, -1, 0U);
}

void App_Action_Stop(void) {
    if (s_act_status == ACT_RUNNING || s_act_status == ACT_OBSERVING) {
        Move_Stop();
        App_Posture_Stop(); // 同时停止姿态调整
        s_act_status = ACT_IDLE;
        if (!App_Action_IsStageScan()) {
            WirelessUart_WriteString("[ACTION] Approach Stopped.\r\n");
        }
    }
}

Action_Status_t App_Action_GetStatus(void) { return s_act_status; }

uint8_t App_Action_GetObservationGrid(int *row, int *col)
{
    if (s_act_obs_row < 0 || s_act_obs_col < 0) return 0U;
    if (row != NULL) *row = s_act_obs_row;
    if (col != NULL) *col = s_act_obs_col;
    return 1U;
}

uint8_t App_Action_RejectCurrentObservation(void)
{
    Point_t point = {s_act_obs_row, s_act_obs_col};

    if (point.row < 0 || point.row >= GRID_ROWS ||
        point.col < 0 || point.col >= GRID_COLS) return 0U;

    App_Action_RecordObservationFailure(point);
    if (!App_Action_ObservationFailed(point)) return 0U;

    /* 视觉已经在该格完成取样；这里只释放本次抵近状态，失败集合保留，
     * 让紧接着对同一目标的 Start_Approach 选择另一个相邻格。 */
    if (s_act_status == ACT_RUNNING) Move_Stop();
    if (s_act_status == ACT_OBSERVING) App_Posture_Stop();
    s_act_status = ACT_IDLE;
    return 1U;
}

static Point_t Get_Car_Grid_Pos(void) {
    Point_t p;
    p.row = (int8_t)roundf((g_odom.x_cm - GRID_OFFSET_CM) / GRID_SIZE_CM);
    p.col = (int8_t)roundf((g_odom.y_cm - GRID_OFFSET_CM) / GRID_SIZE_CM);
    if (p.row < 0) p.row = 0; if (p.row >= GRID_ROWS) p.row = GRID_ROWS - 1;
    if (p.col < 0) p.col = 0; if (p.col >= GRID_COLS) p.col = GRID_COLS - 1;
    return p;
}

// 【修改】启动战术抵近 (5 参数版本，接收外部地图快照)
void App_Action_Start_Approach(int tgt_x, int tgt_y, Action_App_Mode_t mode, 
                               uint8_t enable_obs, const char (*map_snapshot)[MAP_COLS]) {
    uint32_t map_frame = Map_GetValidFrameCount();

    App_Action_PrepareObservationFailureScope(tgt_x, tgt_y, map_frame);
    s_act_tgt_row = (int8_t)tgt_x;
    s_act_tgt_col = (int8_t)tgt_y;
    s_act_enable_obs = enable_obs;
    s_act_obs_row = -1;
    s_act_obs_col = -1;

    uint8_t algo_maze[GRID_ROWS][GRID_COLS] = {0}; 
    char local_map[MAP_ROWS][MAP_COLS];

    // ============================================================
    // 【核心修改】：优先使用调用者传入的地图快照，杜绝二次 Snapshot 导致的空地图问题
    // ============================================================
    if (map_snapshot != NULL) {
        // 直接复制调用者已经成功获取的地图
        for (int r = 0; r < MAP_ROWS; r++)
            for (int c = 0; c < MAP_COLS; c++)
                local_map[r][c] = map_snapshot[r][c];
    } else {
        // 兼容旧调用路径（不推荐）：自行获取快照
        if (Map_Get_Snapshot(local_map) != 1) {
            if (!App_Action_IsStageScan()) {
                WirelessUart_WriteString("[ACTION] WARNING: No map_snapshot AND Map_Get_Snapshot failed! Using empty map.\r\n");
            }
            for(int i=0; i<GRID_ROWS; i++) 
                for(int j=0; j<GRID_COLS; j++) {
                    algo_maze[i][j] = 0;
                    local_map[i][j] = '0';
                }
        }
    }

    // 生成 A* 障碍图（基于确定性地图）
    // App_Action.c 中修改 App_Action_Start_Approach 函数
        for (int r = 0; r < MAP_ROWS; r++) {
            for (int c = 0; c < MAP_COLS; c++) {
                char val = local_map[r][c];
                // 增加对炸弹 't' 和 '*' 的阻挡判定
                if (val == '#' || val == '$' || val == 't' || val == '*') {
                    algo_maze[r][c] = 1;
                } else {
                    algo_maze[r][c] = 0; 
                }
            }
        }
    Point_t car_p = Get_Car_Grid_Pos();

    // 2. 虚拟脱困机制 (防卡墙与卡箱子)
    if (algo_maze[car_p.row][car_p.col] == 1) {
        Point_t escapes[4] = {
            {car_p.row-1, car_p.col}, {car_p.row+1, car_p.col}, 
            {car_p.row, car_p.col-1}, {car_p.row, car_p.col+1}
        };
        for(int e = 0; e < 4; e++) {
            Point_t ep = escapes[e];
            if (ep.row >= 0 && ep.row < GRID_ROWS && ep.col >= 0 && ep.col < GRID_COLS) {
                if (algo_maze[ep.row][ep.col] == 0) {
                    car_p = ep;
                    if (!App_Action_IsStageScan()) {
                        WirelessUart_WriteString("[ACTION] Car in WALL! Escaping virtual start to empty space.\r\n");
                    }
                    break;
                }
            }
        }
    }

    Point_t tgt_p = {s_act_tgt_row, s_act_tgt_col};

    // 3. 找候选四邻域
    int dx = tgt_p.row - car_p.row;
    int dy = tgt_p.col - car_p.col;
    Point_t candidates[4] = {{tgt_p.row-1, tgt_p.col}, {tgt_p.row+1, tgt_p.col}, {tgt_p.row, tgt_p.col-1}, {tgt_p.row, tgt_p.col+1}};
    int pref[4];
    
    if (mode == APP_MODE_X_AXIS || (mode == APP_MODE_AUTO && abs(dx) >= abs(dy))) {
        if (dx > 0) { pref[0]=0; pref[1]=1; } else { pref[0]=1; pref[1]=0; }
        if (dy > 0) { pref[2]=2; pref[3]=3; } else { pref[2]=3; pref[3]=2; }
    } else {
        if (dy > 0) { pref[0]=2; pref[1]=3; } else { pref[0]=3; pref[1]=2; }
        if (dx > 0) { pref[2]=0; pref[3]=1; } else { pref[2]=1; pref[3]=0; }
    }

    // 4. 试探 A* 寻路
    bool plan_success = false;
    for (int i = 0; i < 4; i++) {
        Point_t test_p = candidates[pref[i]];
        
        // 边界检查
        if (test_p.row < 0 || test_p.row >= GRID_ROWS || test_p.col < 0 || test_p.col >= GRID_COLS) continue;

        /* 会话内失败格保持到当前对象识别结束；普通调用仍由新地图版本刷新。 */
        if (App_Action_ObservationFailed(test_p)) continue;
        
        // 排除墙壁和黄箱子
        if (algo_maze[test_p.row][test_p.col] == 1) continue;

        // ==========================================================
        // 【核心逻辑 2：禁停区！】
        // 现在 local_map 来自调用者传入的确定性快照，禁停判断绝对可靠！
        // ==========================================================
        // 目的地和箱子都是禁停区
        if (local_map[test_p.row][test_p.col] == '.' || 
        local_map[test_p.row][test_p.col] == '$') continue;

        // 只有真正的空地，才会被放行进行路径规划
        PathResult_t res = astar_search(algo_maze, car_p, test_p, (Point_t){-1, -1});
        if (res.success) {
            s_act_path = extract_optimal_corners(res);
            plan_success = true;
            s_act_obs_row = test_p.row;
            s_act_obs_col = test_p.col;
            if (!App_Action_IsStageScan()) {
                char buf[256];
                snprintf(buf, sizeof(buf), "[ACT] Path OK! Tgt(%d,%d)->Nb(%d,%d)\r\n",
                         tgt_p.row, tgt_p.col, test_p.row, test_p.col);
                WirelessUart_WriteString(buf);
            }
            break;
        }
    }

    if (!plan_success) {
        if (!App_Action_IsStageScan()) {
            WirelessUart_WriteString("[ACTION] FAILED! All neighbors blocked or unreachable.\r\n");
        }
        s_act_status = ACT_FAILED;
        return;
    }

    // 5. 原地判定与触发
    if (s_act_path.length < 2) {
        s_act_obs_row = car_p.row;
        s_act_obs_col = car_p.col;
        if (s_act_enable_obs) {
            App_Posture_LookAt_Grid(car_p.row, car_p.col, s_act_tgt_row, s_act_tgt_col);
            s_act_status = ACT_OBSERVING;
        } else {
            s_act_status = ACT_ARRIVED;
        }
        return;
    }

    // s_act_target_idx = 1; 
    // s_act_status = ACT_RUNNING;
    // Move_To(GRID_ROW_TO_X_CM(s_act_path.points[s_act_target_idx].row), GRID_COL_TO_Y_CM(s_act_path.points[s_act_target_idx].col));
    // 【核心修改】：不自己跑了，把算好的 A* 路径直接灌入第一关的底层引擎！
// 【核心修改】：不自己跑了，把算好的 A* 路径直接灌入第一关的底层引擎！
    // 声明为 void* 避开类型检查
    extern void Nav_Set_Explicit_Path(void* path_ptr); 
    
    // 直接把路径变量的地址丢进去，编译器会自动转成 void*
   {
    char buf[256];

    snprintf(buf, sizeof(buf),
             "[ACTION_PLAN] target=(%d,%d) obs=(%d,%d) "
             "car=(%d,%d) path_len=%d "
             "first=(%d,%d) last=(%d,%d)\r\n",
             s_act_tgt_row,
             s_act_tgt_col,
             s_act_obs_row,
             s_act_obs_col,
             car_p.row,
             car_p.col,
             s_act_path.length,
             s_act_path.points[0].row,
             s_act_path.points[0].col,
             s_act_path.points[s_act_path.length - 1].row,
             s_act_path.points[s_act_path.length - 1].col);

    WirelessUart_WriteString(buf);
}

Nav_Set_Explicit_Path(&s_act_path);
s_act_status = ACT_RUNNING;
}

// 独立的动作追踪轮询机 (此函数无需修改)
// 独立的动作追踪轮询机
// 独立的动作追踪轮询机
void App_Action_Update(void)
{
    static int s_last_nav_status = 999;

    if (s_act_status == ACT_RUNNING)
    {
        int status = Nav_Get_Mission_Status();

        /*
         * 只在任务状态改变时打印。
         * mission:
         *   0  = 导航仍在执行
         *   1  = 导航成功
         *  -1  = 导航失败
         */
        if (status != s_last_nav_status)
        {
            char buf[256];

            snprintf(buf, sizeof(buf),
                     "[ACTION_NAV] mission=%d nav_state=%d fail_reason=%d "
                     "target=(%d,%d) obs=(%d,%d) path_len=%d\r\n",
                     status,
                     Nav_Get_StateCode(),
                     (int)Nav_Get_Mission_FailReason(),
                     s_act_tgt_row,
                     s_act_tgt_col,
                     s_act_obs_row,
                     s_act_obs_col,
                     s_act_path.length);

            WirelessUart_WriteString(buf);
            s_last_nav_status = status;
        }

        if (status == 1)
        {
            char buf[192];

            Move_Stop();

            snprintf(buf, sizeof(buf),
                     "[ACTION_NAV_DONE] target=(%d,%d) "
                     "obs=(%d,%d) enable_obs=%u\r\n",
                     s_act_tgt_row,
                     s_act_tgt_col,
                     s_act_obs_row,
                     s_act_obs_col,
                     (unsigned int)s_act_enable_obs);

            WirelessUart_WriteString(buf);

            if (s_act_enable_obs)
            {
                int arr_r;
                int arr_c;

                /*
                 * 防止异常情况下 path.length 为 0，
                 * 导致 points[-1] 数组越界。
                 */
                if (s_act_path.length > 0)
                {
                    arr_r =
                        s_act_path.points[s_act_path.length - 1].row;
                    arr_c =
                        s_act_path.points[s_act_path.length - 1].col;
                }
                else
                {
                    arr_r = s_act_obs_row;
                    arr_c = s_act_obs_col;
                }

                snprintf(buf, sizeof(buf),
                         "[ACTION_POSTURE_START] from=(%d,%d) "
                         "look_at=(%d,%d)\r\n",
                         arr_r,
                         arr_c,
                         s_act_tgt_row,
                         s_act_tgt_col);

                WirelessUart_WriteString(buf);

                App_Posture_LookAt_Grid(
                    arr_r,
                    arr_c,
                    s_act_tgt_row,
                    s_act_tgt_col);

                s_act_status = ACT_OBSERVING;
            }
            else
            {
                s_act_status = ACT_ARRIVED;
            }
        }
        else if (status == -1)
        {
            char buf[256];

            snprintf(buf, sizeof(buf),
                     "[ACTION_NAV_FAIL] nav_state=%d fail_reason=%d "
                     "target=(%d,%d) obs=(%d,%d)\r\n",
                     Nav_Get_StateCode(),
                     (int)Nav_Get_Mission_FailReason(),
                     s_act_tgt_row,
                     s_act_tgt_col,
                     s_act_obs_row,
                     s_act_obs_col);

            WirelessUart_WriteString(buf);

            App_Action_RecordObservationFailure(
                (Point_t){s_act_obs_row, s_act_obs_col});

            s_act_status = ACT_FAILED;
        }
    }
    else if (s_act_status == ACT_OBSERVING)
    {
        if (App_Posture_GetStatus() == POSTURE_DONE)
        {
            char buf[192];

            snprintf(buf, sizeof(buf),
                     "[ACTION_OBS_READY] obs=(%d,%d) "
                     "target=(%d,%d)\r\n",
                     s_act_obs_row,
                     s_act_obs_col,
                     s_act_tgt_row,
                     s_act_tgt_col);

            WirelessUart_WriteString(buf);

            s_act_status = ACT_ARRIVED;
        }
    }
}
