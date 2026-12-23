#ifndef _VISION_CALIB_H_
#define _VISION_CALIB_H_

#include "zf_common_headfile.h"

// 视觉校准状态：里程计先回到校准物理点，再用“2秒视觉平均 + X/Y分轴移动”的方式修正。
typedef enum {
    VCAL_STATE_IDLE = 0,
    VCAL_STATE_ODOM_GOTO_TARGET,
    VCAL_STATE_SAMPLE_VISUAL_ROUND,
    VCAL_STATE_AXIS_X_MOVING,
    VCAL_STATE_AXIS_Y_MOVING,
    VCAL_STATE_DONE,
    VCAL_STATE_FAILED
} VisionCalib_State_t;

typedef enum {
    VCAL_SOURCE_NONE = 0,
    VCAL_SOURCE_SERIAL_DEBUG,
    VCAL_SOURCE_RETURN_HOME
} VisionCalib_Source_t;

void Vision_Calib_Init(void);
void Vision_Calib_Update(void);
void Vision_Calib_Stop(void);

uint8_t Vision_Calib_IsBusy(void);
uint8_t Vision_Calib_IsDone(void);
uint8_t Vision_Calib_IsFailed(void);
VisionCalib_State_t Vision_Calib_GetState(void);
const char *Vision_Calib_GetStateName(void);
const char *Vision_Calib_GetFinishReason(void);

// 串口调试校准点：随机放车后，用串口指定高精度校准点，例如 VCAL START 2.50 5.50。
uint8_t Vision_Calib_StartDebug(float target_x_grid, float target_y_grid);

// 返航校准：里程计回到 0205 中心；视觉目标由上电预走到 0205 后自动学习，可用串口手动覆盖。
uint8_t Vision_Calib_StartReturnHome(void);
void Vision_Calib_SetReturnHomeTarget(float x_grid, float y_grid);
void Vision_Calib_GetReturnHomeTarget(float *x_grid, float *y_grid);

// 上电出发区预走到 0205 后调用：清旧帧 -> 收集2帧视觉坐标 -> 作为返航视觉目标。
void Vision_Calib_ResetReturnHomeLearn(void);
uint8_t Vision_Calib_UpdateReturnHomeLearn(void);
uint8_t Vision_Calib_IsReturnHomeLearnDone(void);

// UART8 行拦截层调用：obj_upper 必须是大写后的首词，args 是可修改参数串。
uint8_t Vision_Calib_Tune_HandleCommand(const char *obj_upper, char *args);

#endif // _VISION_CALIB_H_
