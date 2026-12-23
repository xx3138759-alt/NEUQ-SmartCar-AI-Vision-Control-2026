#ifndef _APP_POSTURE_H_
#define _APP_POSTURE_H_

#include "zf_common_headfile.h"

// 姿态动作执行状态
typedef enum {
    POSTURE_IDLE = 0,
    POSTURE_TURNING,    // 正在原地自旋对准
    POSTURE_DONE        // 已经锁定目标观测角度
} Posture_Status_t;

// 初始化姿态模块
void App_Posture_Init(void);

// 放入 10ms 主循环的独立轮询器
void App_Posture_Update(void); 

// 紧急停止当前的姿态调整
void App_Posture_Stop(void);   

// 启动观测指令
// 启动观测指令
// 参数：car_x, car_y (小车物理停稳的网格), tgt_x, tgt_y (需要盯着的目标网格)
void App_Posture_LookAt_Grid(int car_x, int car_y, int tgt_x, int tgt_y);

// 获取当前姿态状态，供上层 FSM 查询
Posture_Status_t App_Posture_GetStatus(void);
float App_Posture_GetTargetYawDeg(void);

#endif // _APP_POSTURE_H_
