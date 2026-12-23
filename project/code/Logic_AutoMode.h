#ifndef _LOGIC_AUTO_MODE_H_
#define _LOGIC_AUTO_MODE_H_

#include "zf_common_headfile.h"
#include "Map_Perception.h"
#include "Vision2_Perception.h"
#include "App_Action.h"
#include "App_Control.h"
#include "App_Odometry.h"
#include "Nav_Control.h"
#include "Logic_Stage2.h"
#include "Driver_Uart.h"
#include "img_handle.h"
#include <math.h>
#include <stdio.h>
#include <stdlib.h>

// ============================================================================
// 自动模式仲裁层
// 流程：
//   START -> 出发到 0205 -> 等有效地图 -> 找最近箱子 -> 抵近识别
//   20/21 -> Stage1 普通 NAV（首箱判科目时都视为“无有效图案”）
//   10~19 -> 预载首箱 -> Stage2 箱子优先匹配
// ============================================================================

#define AUTO_BOOT_GRID_R              2
#define AUTO_BOOT_GRID_C              5
#define AUTO_BOOT_READY_TOLERANCE_CM  8.0f
#define AUTO_VISION_CONFIRM_FRAMES    3
#define AUTO_VISION_TIMEOUT_MS        3000U	
#define AUTO_WAIT_MAP_PRINT_MS        500U
// 科目三前置爆破次数上限。默认只做一次，避免 map3 这类图在识别前反复推炸弹；
// 如果实测需要连续预炸多颗，可改成 2 或 3。
#define AUTO_STAGE3_PRE_BOMB_MAX     5

typedef enum {
    AUTO_STATE_WAIT_BOOT_0205 = 0,
    AUTO_STATE_WAIT_VALID_MAP,
    AUTO_STATE_WAIT_STAGE3_PRE_BOMB,
    AUTO_STATE_SELECT_NEAREST_BOX,
    AUTO_STATE_WAIT_APPROACH,
    AUTO_STATE_READ_BOX_VISION,
    AUTO_STATE_DONE
} Logic_AutoMode_State_t;

static Logic_AutoMode_State_t s_auto_state = AUTO_STATE_WAIT_BOOT_0205;
static uint8_t s_auto_wait_boot_printed = 0;
static uint8_t s_auto_wait_map_printed = 0;
static uint8_t s_auto_handoff_printed = 0;
static uint8_t s_auto_released_to_mode = 0;
static uint8_t s_auto_boot_handoff_done = 0;
static uint32_t s_auto_last_wait_map_print_ms = 0;
static uint32_t s_auto_vision_wait_start_ms = 0;
static int s_auto_vision_last_val = -1;
static uint8_t s_auto_vision_same_cnt = 0;
static int s_auto_target_box_r = -1;
static int s_auto_target_box_c = -1;
static uint8_t s_auto_stage3_prebomb_cnt = 0;
static uint8_t s_auto_stage3_prebomb_done = 0;
static char s_auto_map_snapshot[MAP_ROWS][MAP_COLS];

extern volatile uint32_t g_sys_ms;
extern uint8_t g_nav_mode_enabled;

static uint8_t Logic_AutoMode_IsActive(void)
{
    if (s_auto_released_to_mode) return 0;
    return (s_auto_state != AUTO_STATE_WAIT_BOOT_0205) ? 1 : 0;
}

static uint8_t Logic_AutoMode_IsMotionOwner(void)
{
    if (s_auto_released_to_mode) return 0;
    return (s_auto_state == AUTO_STATE_SELECT_NEAREST_BOX ||
            s_auto_state == AUTO_STATE_WAIT_STAGE3_PRE_BOMB ||
            s_auto_state == AUTO_STATE_WAIT_APPROACH) ? 1 : 0;
}

// 一旦开机预动作已经交棒给 AUTO，就永久禁止旧 DZ_BOOT 周期任务恢复，
// 避免 AUTO 释放到 Stage1/Stage2 后又出现 WAIT_VALID_MISSION_MAP -> FIRST_NAV_ON。
static uint8_t Logic_AutoMode_BootHandoffDone(void)
{
    return s_auto_boot_handoff_done;
}

static float AutoMode_AbsF(float x)
{
    return (x >= 0.0f) ? x : -x;
}

static void AutoMode_GetCarGrid(int *r, int *c)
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

static uint8_t AutoMode_IsBoot0205Ready(void)
{
    const float target_x = (float)AUTO_BOOT_GRID_R * GRID_SIZE_CM + GRID_OFFSET_CM;
    const float target_y = (float)AUTO_BOOT_GRID_C * GRID_SIZE_CM + GRID_OFFSET_CM;

    return (AutoMode_AbsF(g_odom.x_cm - target_x) <= AUTO_BOOT_READY_TOLERANCE_CM &&
            AutoMode_AbsF(g_odom.y_cm - target_y) <= AUTO_BOOT_READY_TOLERANCE_CM) ? 1 : 0;
}

static void AutoMode_ClearMapFlag(void)
{
    __disable_irq();
    g_map_state.is_valid = 0;
    g_map_state.need_print = 0;
    __enable_irq();
}

static void AutoMode_LockOrdinaryNav(void)
{
    g_nav_mode_enabled = 0;
    Nav_ForceReset();
}

static uint8_t AutoMode_CopyMapSnapshot(void)
{
    if (Map_Get_Snapshot(s_auto_map_snapshot) != 1) {
        return 0;
    }
    /*
     * 不在这里清 g_map_state.is_valid。
     * AUTO 只复制一份地图用于选箱；随后 App_Action_Start_Approach() 会
     * 立刻把观测路径交给 Nav_Set_Explicit_Path()。新版 Nav_Control 会从
     * Map_Get_Snapshot() 重新读取最新地图来做“墙/箱子/炸弹避障重规划”。
     * 若这里提前清掉有效标志，Nav_Set_Explicit_Path() 会拿不到可靠地图，
     * 表现为 ACT Path OK 后立刻 Nav_FSM reported error。
     */
    return 1;
}

static int AutoMode_CountBoxesInSnapshot(void)
{
    int count = 0;
    for (int r = 0; r < MAP_ROWS; r++) {
        for (int c = 0; c < MAP_COLS; c++) {
            if (s_auto_map_snapshot[r][c] == '$') count++;
        }
    }
    return count;
}

static int AutoMode_CountBombsInSnapshot(void)
{
    int count = 0;
    for (int r = 0; r < MAP_ROWS; r++) {
        for (int c = 0; c < MAP_COLS; c++) {
            if (s_auto_map_snapshot[r][c] == '*' || s_auto_map_snapshot[r][c] == 't') count++;
        }
    }
    return count;
}

static uint8_t AutoMode_SelectNearestBox(int *out_r, int *out_c, int *out_count)
{
    int car_r, car_c;
    int best_r = -1;
    int best_c = -1;
    int best_dist = 999999;
    int count = 0;

    AutoMode_GetCarGrid(&car_r, &car_c);

    for (int r = 0; r < MAP_ROWS; r++) {
        for (int c = 0; c < MAP_COLS; c++) {
            if (s_auto_map_snapshot[r][c] == '$') {
                int dr = r - car_r;
                int dc = c - car_c;
                int dist = dr * dr + dc * dc;
                count++;
                if (dist < best_dist) {
                    best_dist = dist;
                    best_r = r;
                    best_c = c;
                }
            }
        }
    }

    if (out_count != NULL) *out_count = count;
    if (out_r != NULL) *out_r = best_r;
    if (out_c != NULL) *out_c = best_c;
    return (best_r >= 0 && best_c >= 0) ? 1 : 0;
}

static Action_App_Mode_t AutoMode_DetermineApproachMode(const char map[MAP_ROWS][MAP_COLS], int r, int c)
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

static const char *AutoMode_ValueMeaning(int value)
{
    if (value >= 10 && value <= 19) return "数字箱子";
    if (value == 20) return "无有效图案(首箱判定按科目一)";
    if (value == 21) return "空箱子(科目一)";
    if (value >= 0 && value <= 9) return "目的地数字(箱子阶段忽略)";
    return "非法识别值";
}

static void AutoMode_ReleaseToStage1(void)
{
    /*
     * 不要在这里清除地图有效标志。
     * 观察箱子前后的场景通常没有变化，如果清掉最后一张地图，Stage1 会一直
     * 等待“下一张发生变化的新地图”而保持停车。Logic_Set_GameMode(STAGE1)
     * 会设置一次性启动请求，随后由 Nav_Start_Stage1_From_Latest_Map() 直接
     * 使用当前最新地图进入 SYNC/PLAN。
     */
    s_auto_released_to_mode = 1;
    s_auto_state = AUTO_STATE_DONE;
    Logic_Set_GameMode(GAME_MODE_STAGE1);
    WirelessUart_WriteString("[AUTO] HANDOFF_STAGE1: 已释放 AUTO，使用最新地图立即由第一关 NAV 接管。\r\n");
}

static void AutoMode_ReleaseToStage2(int value)
{
    char buf[220];

    Logic_Stage2_Set_Preload_Box(s_auto_target_box_r, s_auto_target_box_c, value);
    AutoMode_ClearMapFlag();
    s_auto_released_to_mode = 1;
    s_auto_state = AUTO_STATE_DONE;
    Logic_Set_GameMode(GAME_MODE_STAGE2);

    sprintf(buf,
            "[AUTO] HANDOFF_STAGE2: 首箱 Box(%d,%d)=[%02d] 已预载，Stage2 将先扫箱子再扫目的地。\r\n",
            s_auto_target_box_r,
            s_auto_target_box_c,
            value);
    WirelessUart_WriteString(buf);
}

static void AutoMode_PrintDecision(int value)
{
    char buf[240];

    /* 首箱科目判定阶段：20 与 21 都表示没有有效分类图案，统一进入科目一。 */
    if (value == 20 || value == 21) {
        sprintf(buf,
                "[AUTO] VISION_LOCK [%02d] @Box(%d,%d): %s -> OPEN_MODE=STAGE1_NAV\r\n",
                value, s_auto_target_box_r, s_auto_target_box_c,
                AutoMode_ValueMeaning(value));
        WirelessUart_WriteString(buf);
        AutoMode_ReleaseToStage1();
    } else if (value >= 10 && value <= 19) {
        sprintf(buf,
                "[AUTO] VISION_LOCK [%02d] @Box(%d,%d): %s -> OPEN_MODE=STAGE2_MATCH\r\n",
                value, s_auto_target_box_r, s_auto_target_box_c,
                AutoMode_ValueMeaning(value));
        WirelessUart_WriteString(buf);
        AutoMode_ReleaseToStage2(value);
    } else {
        sprintf(buf,
                "[AUTO] VISION_LOCK [%02d] @Box(%d,%d): %s -> NO_MODE_SWITCH\r\n",
                value, s_auto_target_box_r, s_auto_target_box_c,
                AutoMode_ValueMeaning(value));
        WirelessUart_WriteString(buf);
    }
}

static void Logic_AutoMode_Update(void)
{
    char buf[220];

    if (s_auto_released_to_mode) {
        return;
    }

    if (Logic_AutoMode_IsActive()) {
        if (s_auto_state != AUTO_STATE_WAIT_APPROACH &&
            s_auto_state != AUTO_STATE_SELECT_NEAREST_BOX &&
            s_auto_state != AUTO_STATE_WAIT_STAGE3_PRE_BOMB) {
            g_nav_mode_enabled = 0;
        }
        /*
         * 观测路径执行期间必须把新地图留给 Nav_Control 做剩余路径安全检查。
         * 原逻辑在 WAIT_APPROACH 中先清 is_valid，会让导航层看不到路径前方
         * 新出现/仍存在的其他箱子和炸弹，从而继续盲跑并误推实体。
         */
        if (g_map_state.is_valid &&
            s_auto_state != AUTO_STATE_WAIT_VALID_MAP &&
            s_auto_state != AUTO_STATE_SELECT_NEAREST_BOX &&
            s_auto_state != AUTO_STATE_WAIT_STAGE3_PRE_BOMB &&
            s_auto_state != AUTO_STATE_WAIT_APPROACH) {
            AutoMode_ClearMapFlag();
        }
    }

    switch (s_auto_state) {
    case AUTO_STATE_WAIT_BOOT_0205:
        if (!s_auto_wait_boot_printed) {
            s_auto_wait_boot_printed = 1;
            WirelessUart_WriteString("[AUTO] WAIT_BOOT_0205: 等 START 后完成出发动作并 SET 到 0205。\r\n");
        }

        if (!AutoMode_IsBoot0205Ready()) {
            return;
        }

        s_auto_boot_handoff_done = 1;
        AutoMode_LockOrdinaryNav();
        Chassis_ClearTarget();
        AutoMode_ClearMapFlag();

        s_auto_state = AUTO_STATE_WAIT_VALID_MAP;
        s_auto_wait_map_printed = 0;
        s_auto_last_wait_map_print_ms = 0;
        s_auto_stage3_prebomb_cnt = 0;
        s_auto_stage3_prebomb_done = 0;

        if (!s_auto_handoff_printed) {
            s_auto_handoff_printed = 1;
            WirelessUart_WriteString("[DZ_BOOT] HANDOFF_AUTO: SET 02,05 done, disable FIRST_NAV_ON and hand control to AUTO.\r\n");
        }

        sprintf(buf,
                "[AUTO] BOOT_0205_READY odom=(%.1f,%.1f) grid=(%02d,%02d), wait fresh valid map.\r\n",
                g_odom.x_cm, g_odom.y_cm,
                AUTO_BOOT_GRID_R, AUTO_BOOT_GRID_C);
        WirelessUart_WriteString(buf);
        return;

    case AUTO_STATE_WAIT_VALID_MAP:
        g_nav_mode_enabled = 0;
        if (g_map_state.is_valid) {
            if (!AutoMode_CopyMapSnapshot()) return;
            int box_count = AutoMode_CountBoxesInSnapshot();
            int bomb_count = AutoMode_CountBombsInSnapshot();
            if (box_count <= 0) {
                WirelessUart_WriteString("[AUTO] MAP_RECEIVED but no box '$', keep waiting fresh map.\r\n");
                return;
            }

            // 科目三前置：在靠近箱子、读取图案、判断科目一/二之前，
            // 先执行一次可行炸弹爆破。这样后续 Stage1/Stage2 不再反复插入炸弹任务。
            if (!s_auto_stage3_prebomb_done &&
                bomb_count > 0 &&
                s_auto_stage3_prebomb_cnt < AUTO_STAGE3_PRE_BOMB_MAX) {
                s_auto_stage3_prebomb_cnt++;
                sprintf(buf,
                        "[AUTO/STAGE3] PRE_BOMB_START bombs=%d boxes=%d attempt=%u/%u, before course decision.\r\n",
                        bomb_count, box_count,
                        (unsigned int)s_auto_stage3_prebomb_cnt,
                        (unsigned int)AUTO_STAGE3_PRE_BOMB_MAX);
                WirelessUart_WriteString(buf);
                Nav_Start_Stage3_PreBomb_From_Latest_Map();
                s_auto_state = AUTO_STATE_WAIT_STAGE3_PRE_BOMB;
                return;
            }

            s_auto_stage3_prebomb_done = 1;
            sprintf(buf, "[AUTO] VALID_MAP_RECEIVED boxes=%d bombs=%d, start select nearest box.\r\n",
                    box_count, bomb_count);
            WirelessUart_WriteString(buf);
            s_auto_state = AUTO_STATE_SELECT_NEAREST_BOX;
            return;
        }

        if (!s_auto_wait_map_printed ||
            (g_sys_ms - s_auto_last_wait_map_print_ms) >= AUTO_WAIT_MAP_PRINT_MS) {
            s_auto_wait_map_printed = 1;
            s_auto_last_wait_map_print_ms = g_sys_ms;
            sprintf(buf, "[AUTO] WAIT_VALID_MAP odom=(%.1f,%.1f) nav_locked=1\r\n", g_odom.x_cm, g_odom.y_cm);
            // WirelessUart_WriteString(buf);  // 比赛模式：不周期打印等图心跳。
        }
        return;

    case AUTO_STATE_WAIT_STAGE3_PRE_BOMB: {
        int nav_status = Nav_Get_Mission_Status();
        if (nav_status == 0) {
            return;
        }

        g_nav_mode_enabled = 0;
        if (nav_status < 0) {
            WirelessUart_WriteString("[AUTO/STAGE3] PRE_BOMB_FAILED, skip stage3 and continue course decision.\r\n");
            s_auto_stage3_prebomb_done = 1;
            s_auto_state = AUTO_STATE_SELECT_NEAREST_BOX;
            return;
        }

        if (g_map_state.is_valid) {
            // 真实执行过爆破时，Nav_Control 会等新地图到达后才返回成功。
            // 回到 WAIT_VALID_MAP，用新地图重新决定是否还需要预爆破/选择观察箱。
            WirelessUart_WriteString("[AUTO/STAGE3] PRE_BOMB_DONE with fresh map, resync before course decision.\r\n");
            s_auto_state = AUTO_STATE_WAIT_VALID_MAP;
        } else {
            // 没有可行爆破时是 no-op，不要再次尝试同一帧，直接进入原 AUTO 识别流程。
            WirelessUart_WriteString("[AUTO/STAGE3] NO_VALID_PRE_BOMB, continue course decision on current snapshot.\r\n");
            s_auto_stage3_prebomb_done = 1;
            s_auto_state = AUTO_STATE_SELECT_NEAREST_BOX;
        }
        return;
    }

    case AUTO_STATE_SELECT_NEAREST_BOX: {
        int box_r, box_c, box_count;
        int car_r, car_c;
        if (!AutoMode_SelectNearestBox(&box_r, &box_c, &box_count)) {
            WirelessUart_WriteString("[AUTO] SELECT_BOX failed: no '$' in snapshot, back to wait map.\r\n");
            s_auto_state = AUTO_STATE_WAIT_VALID_MAP;
            return;
        }

        AutoMode_GetCarGrid(&car_r, &car_c);
        s_auto_target_box_r = box_r;
        s_auto_target_box_c = box_c;

        Action_App_Mode_t mode = AutoMode_DetermineApproachMode(s_auto_map_snapshot, box_r, box_c);
        sprintf(buf,
                "[AUTO] SELECT_NEAREST_BOX car=(%d,%d) box=(%d,%d) boxes=%d approach_mode=%d\r\n",
                car_r, car_c, box_r, box_c, box_count, (int)mode);
        WirelessUart_WriteString(buf);

        g_nav_mode_enabled = 0;
        /*
         * 不清地图有效标志：Nav_Set_Explicit_Path() 需要读取这张最新地图，
         * 用所有 #/$/
         */
        App_Action_Start_Approach(box_r, box_c, mode, 1, s_auto_map_snapshot);
        s_auto_state = AUTO_STATE_WAIT_APPROACH;
        return;
    }

    case AUTO_STATE_WAIT_APPROACH: {
        /*
         * 不在这里消费地图标志。App_Action/Nav_Control 正在执行观测路径，
         * 最新地图需要用于检查剩余路径是否穿过其他箱子、炸弹或墙。
         */
        Action_Status_t st = App_Action_GetStatus();
        if (st == ACT_ARRIVED) {
            WirelessUart_WriteString("[AUTO] APPROACH_DONE, start reading Vision2 for box mode decision.\r\n");
            __disable_irq();
            g_vision2_state.is_valid = 0;
            __enable_irq();
            s_auto_vision_wait_start_ms = g_sys_ms;
            s_auto_vision_last_val = -1;
            s_auto_vision_same_cnt = 0;
            s_auto_state = AUTO_STATE_READ_BOX_VISION;
        } else if (st == ACT_FAILED) {
            WirelessUart_WriteString("[AUTO] APPROACH_FAILED, stop at protected node.\r\n");
            g_nav_mode_enabled = 0;
            s_auto_state = AUTO_STATE_DONE;
        }
        return;
    }

    case AUTO_STATE_READ_BOX_VISION:
        g_nav_mode_enabled = 0;
        Chassis_ClearTarget();
        if (g_map_state.is_valid) {
            AutoMode_ClearMapFlag();
        }

        if (g_vision2_state.is_valid) {
            int value;
            __disable_irq();
            value = (int)g_vision2_state.value;
            g_vision2_state.is_valid = 0;
            __enable_irq();

            if (value == s_auto_vision_last_val) {
                if (s_auto_vision_same_cnt < 250) s_auto_vision_same_cnt++;
            } else {
                s_auto_vision_last_val = value;
                s_auto_vision_same_cnt = 1;
            }

            sprintf(buf,
                    "[AUTO] VISION_FRAME [%02d] meaning=%s confirm=%u/%u\r\n",
                    value, AutoMode_ValueMeaning(value),
                    (unsigned int)s_auto_vision_same_cnt,
                    (unsigned int)AUTO_VISION_CONFIRM_FRAMES);
            WirelessUart_WriteString(buf);

            if (s_auto_vision_same_cnt >= AUTO_VISION_CONFIRM_FRAMES) {
                AutoMode_PrintDecision(value);
                if (!s_auto_released_to_mode) {
                    /*
                     * 0~9 等目的地值在箱子判定阶段不应把 AUTO 永久送入 DONE。
                     * 保持在读取状态并重新确认，直到得到 20/21、10~19，或超时。
                     */
                    s_auto_vision_last_val = -1;
                    s_auto_vision_same_cnt = 0;
                }
            }
            return;
        }

        if ((g_sys_ms - s_auto_vision_wait_start_ms) >= AUTO_VISION_TIMEOUT_MS) {
            WirelessUart_WriteString("[AUTO] VISION_TIMEOUT: no stable Vision2 result, stop at protected node.\r\n");
            s_auto_state = AUTO_STATE_DONE;
        }
        return;

    case AUTO_STATE_DONE:
    default:
        g_nav_mode_enabled = 0;
        Chassis_ClearTarget();
        if (g_map_state.is_valid) {
            AutoMode_ClearMapFlag();
        }
        return;
    }
}

#endif // _LOGIC_AUTO_MODE_H_
