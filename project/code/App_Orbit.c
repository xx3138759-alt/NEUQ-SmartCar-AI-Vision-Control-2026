// =====================================================================
//  App_Orbit.c — 定点环绕多面特征提取模块
//
//  运动学约束：
//    箱子占据目标网格中心，是实体障碍。从一个四邻域面前往相邻面时，
//    必须先 Move_To 到两面之间的八邻域角点（对角位置），再 Move_To
//    到下一个面的正对位置，形成 "L 形" 路径，严禁对角线斜切。
//
//  面编号约定（CW 序，以目标为原点的偏移量）：
//    face[0] = (+1,  0)   右侧面
//    face[1] = ( 0, +1)   +Y 侧面
//    face[2] = (-1,  0)   左侧面
//    face[3] = ( 0, -1)   -Y 侧面
//
//  角点编号（corner[i] 位于 face[i] 与 face[(i+1)%4] 之间）：
//    corner[0] = (+1, +1)
//    corner[1] = (-1, +1)
//    corner[2] = (-1, -1)
//    corner[3] = (+1, -1)
//
//  依赖模块（仅调用其公开接口，不触碰内部实现）：
//    App_Control : Move_To(), Move_Stop(), g_odom, g_pos_param
//    App_Posture : App_Posture_LookAt_Grid(), App_Posture_GetStatus()
// =====================================================================


#include "App_Orbit.h"
#include "App_Control.h"
#include "App_Posture.h"
#include "img_handle.h"     // GRID_SIZE_CM, GRID_OFFSET_CM
#include <math.h>

// ======================== 查找表 ========================

// 四邻域面偏移 (CW 序: 右 → +Y → 左 → -Y)
static const int8_t FACE_DX[4] = { +1,   0,  -1,   0 };
static const int8_t FACE_DY[4] = {  0,  +1,   0,  -1 };

// 八邻域角点偏移 (corner[i] 夹在 face[i] 与 face[(i+1)%4] 之间)
static const int8_t CORNER_DX[4] = { +1,  -1,  -1,  +1 };
static const int8_t CORNER_DY[4] = { +1,  +1,  -1,  -1 };

// ======================== 内部状态 ========================

static Orbit_Status_t s_status     = ORBIT_IDLE;
static Orbit_Dir_t    s_dir        = ORBIT_DIR_CW;

static int  s_tgt_x, s_tgt_y;          // 环绕目标（箱子）网格坐标
static int  s_start_face;              // 起始面索引 (0~3)，用于闭环终止判定
static int  s_cur_face;                // 当前所在面索引
static int  s_next_face;               // 正在前往的下一个面索引
static uint8_t s_returning_home;       // 标记：当前这一段是否是返回起始面

// Move_To 子目标（物理坐标, cm）
static float s_waypoint_x_cm;
static float s_waypoint_y_cm;

// ====== 找到原本的这一行： ======
// static uint32_t s_observe_start_us;

// ====== 替换为以下两行： ======
extern volatile uint32_t g_sys_ms;       // 引入系统的全局毫秒时间戳
static uint32_t s_observe_start_ms = 0;  // 改为毫秒级计时变量

// ※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※
// ※  观测驻留时间（毫秒）— 暂定 1000ms                          ※
// ※  【TODO】未来替换为等待视觉模块识别完成标志位                    ※
// ※  替换方式：在 ORBIT_OBSERVE 分支中，将定时器判定                ※
// ※           改为轮询 Vision_GetClassifyDone() == 1 即可         ※
// ※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※
#define ORBIT_OBSERVE_MS   1000U

// 到达距离阈值 (cm)，略大于位置环死区以确保可靠检测
#define ORBIT_ARRIVE_CM    4.0f

// ======================== 辅助函数 ========================

// 网格坐标 → 物理坐标 (cm)
static inline float grid2cm(int g)
{
    return (float)g * GRID_SIZE_CM + GRID_OFFSET_CM;
}

// 物理坐标 → 网格坐标 (四舍五入)
static inline int cm2grid(float cm)
{
    return (int)roundf((cm - GRID_OFFSET_CM) / GRID_SIZE_CM);
}

// 根据小车当前网格位置判断处于目标的哪个四邻域面
// 返回 0~3 表示面索引，-1 表示不在合法四邻域面上
static int detect_face_index(int car_gx, int car_gy, int tgt_x, int tgt_y)
{
    int dx = car_gx - tgt_x;
    int dy = car_gy - tgt_y;
    for (int i = 0; i < 4; i++)
    {
        if (FACE_DX[i] == dx && FACE_DY[i] == dy)
            return i;
    }
    return -1;
}

// 检查里程计当前位置是否已到达设定的路径点
// 检查里程计当前位置是否已到达设定的路径点
static uint8_t check_waypoint_arrived(void)
{
    float dx = g_odom.x_cm - s_waypoint_x_cm;
    float dy = g_odom.y_cm - s_waypoint_y_cm;
    float dist = sqrtf(dx * dx + dy * dy);
    
    // 获取当前物理速度，用于判断是否被静摩擦卡住
    float cur_speed = sqrtf(powf(g_odom.vx_global, 2) + powf(g_odom.vy_global, 2));

    static uint32_t s_stuck_start_ms = 0;
    extern volatile uint32_t g_sys_ms;

    if (dist <= ORBIT_ARRIVE_CM) {
        s_stuck_start_ms = 0;
        return 1; // 完美到达
    } 
    else if (dist <= ORBIT_ARRIVE_CM + 3.0f && cur_speed < 1.0f) {
        // 卡在死区边缘推不动了
        if (s_stuck_start_ms == 0) s_stuck_start_ms = g_sys_ms;
        else if (g_sys_ms - s_stuck_start_ms > 200) { 
            s_stuck_start_ms = 0;
            // WirelessUart_WriteString("[ORBIT] Corner stall detected, force arrived!\r\n");
            return 1; // 卡死200ms，强行判定到达，打断死锁！
        }
    } 
    else {
        s_stuck_start_ms = 0;
    }
    return 0;
}

// 发出 Move_To 指令并记录目标路径点
static void issue_move_to_grid(int gx, int gy)
{
    s_waypoint_x_cm = grid2cm(gx);
    s_waypoint_y_cm = grid2cm(gy);

    // 【关键】清除 App_Action 遗留的锁轴标志
    // 环绕机动是 2D 运动（角点走对角、面走正交），不可锁任何轴，
    // 否则位置环只看单轴误差，垂直方向的 Move_To 会被瞬间判定"已到达"
    g_pos_locked_axis = 0;

    Move_To(s_waypoint_x_cm, s_waypoint_y_cm);
}

// 计算从 cur_face 出发，沿 dir 方向的下一个面索引
// 计算从 cur_face 出发，沿 dir 方向的下一个面索引
static int calc_next_face(int cur_face, Orbit_Dir_t dir)
{
    // 面定义: 0=右(+X), 1=上(+Y), 2=左(-X), 3=下(-Y)
    if (dir == ORBIT_DIR_CW)
        return (cur_face + 3) % 4;        // CW顺时针: 左(2)→上(1)→右(0)→下(3) (索引递减)
    else
        return (cur_face + 1) % 4;        // CCW逆时针: 左(2)→下(3)→右(0)→上(1) (索引递增)
}

// 获取从 cur_face 前往 next_face 时的中转角点索引
static int calc_corner_index(int cur_face, Orbit_Dir_t dir)
{
    if (dir == ORBIT_DIR_CW)
        return calc_next_face(cur_face, dir);  // CW时，角点索引总是等于下一个面的索引
    else
        return cur_face;                       // CCW时，角点索引总是等于当前面的索引
}

// ======================== 公开接口 ========================

void App_Orbit_Init(void)
{
    s_status = ORBIT_IDLE;
}

void App_Orbit_Stop(void)
{
    if (s_status != ORBIT_IDLE && s_status != ORBIT_DONE)
    {
        Move_Stop();
        App_Posture_Stop();
    }
    s_status = ORBIT_IDLE;
}

Orbit_Status_t App_Orbit_GetStatus(void)
{
    return s_status;
}

void App_Orbit_Start(int tgt_x, int tgt_y, Orbit_Dir_t dir)
{
    // 1. 读取小车当前网格位置
    int car_gx = cm2grid(g_odom.x_cm);
    int car_gy = cm2grid(g_odom.y_cm);

    // 2. 判断当前处于目标的哪个面
    int face = detect_face_index(car_gx, car_gy, tgt_x, tgt_y);
    if (face < 0)
    {
        // 小车不在目标的四邻域面上，无法启动环绕
        // 静默忽略（可在此添加串口报错输出）
        s_status = ORBIT_IDLE;
        return;
    }

    // 3. 初始化内部状态
    s_tgt_x      = tgt_x;
    s_tgt_y      = tgt_y;
    s_dir        = dir;
    s_start_face = face;
    s_cur_face   = face;
    s_returning_home = 0;

    // 4. 进入等待指令状态（起始面已完成观测，等 ORBIT NEXT 出发）
    s_status = ORBIT_WAIT_CMD;
}

void App_Orbit_Next(void)
{
    if (s_status != ORBIT_WAIT_CMD)
        return;     // 只在等待态响应

    // 1. 计算下一个目标面
    s_next_face = calc_next_face(s_cur_face, s_dir);

    // 2. 判断是否是最后一圈回到起始面
    s_returning_home = (s_next_face == s_start_face) ? 1 : 0;

    // 3. 计算中转角点的网格坐标
    int ci = calc_corner_index(s_cur_face, s_dir);
    int corner_gx = s_tgt_x + CORNER_DX[ci];
    int corner_gy = s_tgt_y + CORNER_DY[ci];

    // 4. 发出 Move_To 前往角点
    issue_move_to_grid(corner_gx, corner_gy);
    s_status = ORBIT_MOVE_CORNER;
}

// ======================== 主循环轮询 ========================

void App_Orbit_Update(void)
{
    switch (s_status)
    {
    // ---- 空闲 / 完成 / 等待指令：无需处理 ----
    case ORBIT_IDLE:
    case ORBIT_DONE:
    case ORBIT_WAIT_CMD:
        break;

    // ---- 阶段1：移动到中转角点 ----
    case ORBIT_MOVE_CORNER:
    {
        if (!check_waypoint_arrived())
            break;  // 尚未到达，继续等待

        // 到达角点 → 立刻发出 Move_To 前往下一个面
        int face_gx = s_tgt_x + FACE_DX[s_next_face];
        int face_gy = s_tgt_y + FACE_DY[s_next_face];
        issue_move_to_grid(face_gx, face_gy);
        s_status = ORBIT_MOVE_FACE;
        break;
    }

    // ---- 阶段2：移动到下一个邻域面 ----
    case ORBIT_MOVE_FACE:
    {
        if (!check_waypoint_arrived())
            break;

        // 到达面 → 停车，然后启动姿态对准
        Move_Stop();

        int face_gx = s_tgt_x + FACE_DX[s_next_face];
        int face_gy = s_tgt_y + FACE_DY[s_next_face];
        App_Posture_LookAt_Grid(face_gx, face_gy, s_tgt_x, s_tgt_y);
        s_status = ORBIT_POSTURE;
        break;
    }

    // ---- 阶段3：等待姿态对准完成 ----
    case ORBIT_POSTURE:
    {
        if (App_Posture_GetStatus() != POSTURE_DONE)
            break;

        // 对准完成 → 启动观测驻留定时器
        s_observe_start_ms = g_sys_ms;   // 【修改这里】：使用你的系统时间戳
        s_status = ORBIT_OBSERVE;
        break;
    }

    // ---- 阶段4：观测驻留 ----
    case ORBIT_OBSERVE:
    {
        // ※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※
        // ※  【TODO】替换点：将下面的定时器判定改为            ※
        // ※    if (Vision_GetClassifyDone()) { ... }         ※
        // ※  即可无缝切换为"等待视觉识别完成"逻辑              ※
        // ※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※※
        uint32_t elapsed_ms = g_sys_ms - s_observe_start_ms;
        // 【核心修复】：去掉多余的 * 1000U，只等 1000 毫秒！
        if (elapsed_ms < ORBIT_OBSERVE_MS)
            break;  // 驻留时间未到

        // 观测完成 → 更新当前面索引
        s_cur_face = s_next_face;

        // 判断是否已完成闭环（回到起始面）
        if (s_returning_home)
        {
            s_status = ORBIT_DONE;   // 环绕任务彻底完成
            WirelessUart_WriteString("[ORBIT] SUCCESS! Orbit Mission Completed.\r\n");
        }
        else
        {
            s_status = ORBIT_WAIT_CMD;  // 阻塞，等待下一次 ORBIT NEXT
            WirelessUart_WriteString("[ORBIT] Ready for NEXT.\r\n");
        }
        break;
    }

    default:
        s_status = ORBIT_IDLE;
        break;
    }
}
