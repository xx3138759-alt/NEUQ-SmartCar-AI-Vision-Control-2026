#ifndef _FINE_ADJUST_H_
#define _FINE_ADJUST_H_

#include <stdint.h>
#include "Vision_Position.h"

typedef enum {
    FA_VISION_INVALID = 0,
    FA_WAIT_STABLE,
    FA_CENTER_OK,
    FA_NEED_CALIB_ONLY,
    FA_NEED_FINE_ADJUST,
    FA_CONFLICT
} FineAdjust_Result_t;

typedef enum {
    FA_CTRL_IDLE = 0,
    FA_CTRL_MOVING,
    FA_CTRL_DONE,
    FA_CTRL_FAILED
} FineAdjust_CtrlState_t;

typedef enum {
    FA_JUDGE_REQUEST_FAILED = 0,
    FA_JUDGE_NO_ADJUST,
    FA_JUDGE_NEED_ADJUST,
    FA_JUDGE_TARGET_MISMATCH
} FineAdjust_VisionJudge_t;


/*
 * 判断任务调用者。
 *
 * 作用：
 * 防止 NAV 启动的判断结果被 ReturnHome 或串口调试错误领取。
 */
typedef enum {
    FA_JUDGE_CALLER_NONE = 0,
    FA_JUDGE_CALLER_UART,
    FA_JUDGE_CALLER_NAV,
    FA_JUDGE_CALLER_RETURN_HOME,
    FA_JUDGE_CALLER_RACE_0205
} FineAdjust_JudgeCaller_t;


/*
 * 启动判断任务时的返回值。
 */
typedef enum {
    FA_JUDGE_START_REJECTED = 0,
    FA_JUDGE_START_ACCEPTED,
    FA_JUDGE_START_BUSY,
    FA_JUDGE_START_BAD_TARGET,
    FA_JUDGE_START_VISION_BUSY,
    FA_JUDGE_START_BAD_CALLER
} FineAdjust_JudgeStartResult_t;


/*
 * 异步判断任务状态。
 */
typedef enum {
    FA_JUDGE_STATE_IDLE = 0,
    FA_JUDGE_STATE_SETTLING,
    FA_JUDGE_STATE_WAITING_RESULT,
    FA_JUDGE_STATE_DONE,
    FA_JUDGE_STATE_FAILED
} FineAdjust_JudgeState_t;

typedef struct {
    FineAdjust_VisionJudge_t result;
    uint8_t target_row;
    uint8_t target_col;
    uint8_t visual_row;
    uint8_t visual_col;
    float target_x_cm;
    float target_y_cm;
    float visual_x_cm;
    float visual_y_cm;
    float error_x_cm;
    float error_y_cm;
    float distance_cm;
    uint8_t vision_frame_count;
    uint32_t vision_frame_ids[VISION_POSITION_SAMPLE_COUNT];
} FineAdjust_VisionJudgeResult_t;

void FineAdjust_Reset(void);
FineAdjust_Result_t FineAdjust_DebugCheck(int row, int col);
uint8_t FineAdjust_PrintVisionCheck(void);
uint8_t FineAdjust_StartVisionMove(void);
uint8_t FineAdjust_StartVisionMoveToCell(int row, int col);
void FineAdjust_Update(void);
void FineAdjust_Stop(void);
uint8_t FineAdjust_IsBusy(void);
FineAdjust_CtrlState_t FineAdjust_GetCtrlState(void);
// Manual-only odometry write, called by the explicit FA ZERO/ODOMZERO/CLR/RESETODOM UART commands.
uint8_t FineAdjust_ResetOdomZero(void);
uint8_t FineAdjust_PrintStatus(void);

/*
 * ==================== 通用格子中心判断接口 ====================
 *
 * 注意：
 * 1. FineAdjust_JudgeStart 不停车；
 * 2. 不开启或关闭导航；
 * 3. 不修改里程计；
 * 4. 不直接执行微调运动；
 * 5. 调用者必须保证车辆已经准备停车。
 */
FineAdjust_JudgeStartResult_t FineAdjust_JudgeStart(
    FineAdjust_JudgeCaller_t caller,
    int row,
    int col);

FineAdjust_JudgeState_t FineAdjust_JudgeGetState(void);

uint8_t FineAdjust_JudgeTakeResult(
    FineAdjust_JudgeCaller_t caller,
    FineAdjust_VisionJudgeResult_t *out);

uint8_t FineAdjust_JudgeCancel(
    FineAdjust_JudgeCaller_t caller);


/*
 * 纯计算函数。
 * 可直接用已经采集好的三帧结果进行判断。
 */
FineAdjust_VisionJudge_t FineAdjust_EvaluateVisionResult(
    int row,
    int col,
    const VisionPosition_ThreeFrameResult_t *vision,
    FineAdjust_VisionJudgeResult_t *out);


/*
 * 串口调试兼容包装。
 * FA JUDGE 指令继续调用此函数。
 */
uint8_t FineAdjust_StartVisionJudge(int row, int col);


/*
 * 仅保留为调试快照接口。
 * 新状态机应优先使用 FineAdjust_JudgeTakeResult。
 */
uint8_t FineAdjust_GetLastVisionJudge(
    FineAdjust_VisionJudgeResult_t *out);

#endif
