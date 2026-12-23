#ifndef _LOGIC_STAGE2_H_
#define _LOGIC_STAGE2_H_

#include "zf_common_headfile.h"

// 全局任务模式
typedef enum {
    GAME_MODE_IDLE = 0,
    GAME_MODE_STAGE1,
    GAME_MODE_STAGE2,
    GAME_MODE_STAGE3
} Game_Mode_t;

// 箱子-目的地匹配结果
#define MAX_PAIRS 10

typedef enum {
    STAGE2_PAIR_BY_NUMBER = 0,
    STAGE2_PAIR_BY_ELIMINATION,
    STAGE2_PAIR_BY_SINGLE_REMAINING
} Stage2_PairSource_t;

typedef struct {
    int box_row, box_col;
    int original_box_row, original_box_col;
    int dest_row, dest_col;
    int number;
    int dest_number;
    Stage2_PairSource_t source;
    uint8_t is_completed; // 0:未完成, 1:成功, 2:失败, 3:本轮跳过
} Box_Dest_Pair_t;

extern Box_Dest_Pair_t g_pairs[MAX_PAIRS];
extern int g_pair_count;

// Stage2 状态机
typedef enum {
    STAGE2_IDLE = 0,
    STAGE2_PRE_BOMB_SCAN,
    STAGE2_PRE_BOMB_EXEC,
    STAGE2_INIT_MAP,
    STAGE2_SELECT_TARGET,
    STAGE2_WAIT_APPROACH,
    STAGE2_READ_VISION,
    STAGE2_REFRESH_BOX_MAP,
    STAGE2_DONE,
    STAGE2_PUSH_SELECT,
    STAGE2_PUSH_MONITOR,
    STAGE2_PUSH_REFRESH_START,
    STAGE2_PUSH_REFRESH_WAIT,
    STAGE2_SINGLE_RESCUE_START,
    STAGE2_SINGLE_RESCUE_WAIT,
    STAGE2_HIDDEN_RECOVERY,
    STAGE2_INCOMPLETE
} Logic_Stage2_State_t;

typedef enum {
    STAGE2_RESULT_RUNNING = 0,
    STAGE2_RESULT_SUCCESS,
    STAGE2_RESULT_INCOMPLETE
} Logic_Stage2_Result_t;

typedef enum {
    STAGE2_PUSH_FAIL_NONE = 0,
    STAGE2_PUSH_FAIL_NAV,
    STAGE2_PUSH_FAIL_MAP_REQUEST,
    STAGE2_PUSH_FAIL_MAP_REFRESH_TIMEOUT,
    STAGE2_PUSH_FAIL_NO_NEW_FRAME,
    STAGE2_PUSH_FAIL_STALE_BOX_COORD,
    STAGE2_PUSH_FAIL_TARGET_CHANGED,
    STAGE2_PUSH_FAIL_MAP_INCONSISTENT,
    STAGE2_PUSH_FAIL_FINE_ADJUST_EXHAUSTED,
    STAGE2_PUSH_FAIL_VISUAL_ODOM_DIVERGENCE
} Stage2_PushFailReason_t;

void Logic_Set_GameMode(Game_Mode_t mode);
Game_Mode_t Logic_Get_GameMode(void);
void Logic_Global_Update(void);

void Logic_Stage2_Init(void);
void Logic_Stage2_Start(void);
void Logic_Stage2_Stop(void);
void Logic_Stage2_Update(void);
void Logic_Stage2_ConfigNextStart(uint8_t use_preload,
                                  uint8_t bomb_enable,
                                  uint8_t auto_return_home);
uint8_t Logic_Stage2_IsFinished(void);
uint8_t Logic_Stage2_IsBusy(void);
uint8_t Logic_Stage2_IsTerminal(void);
Logic_Stage2_Result_t Logic_Stage2_GetResult(void);
Logic_Stage2_State_t Logic_Stage2_GetState(void);
uint32_t Logic_Stage2_GetProgressCounter(void);
uint8_t Logic_Stage2_IsWatchdogWaitAllowed(void);
const char *Logic_Stage2_GetFailureReason(void);

// AUTO 仲裁层在识别首个数字箱子后调用：Stage2 启动时直接把该箱子当作已识别箱子。
void Logic_Stage2_Set_Preload_Box(int row, int col, int number);

// AUTO 首箱科目判定统一入口：
// 20/21 都按“无有效图案”进入科目一；10~19 预载首箱并进入科目二。
// 返回 1 表示已经完成模式切换，0 表示该值不用于首箱科目判定。
uint8_t Logic_Apply_Auto_BoxMode_Decision(int value, int box_row, int box_col);

#endif // _LOGIC_STAGE2_H_
