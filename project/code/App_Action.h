#ifndef _APP_ACTION_H_
#define _APP_ACTION_H_

#include "zf_common_headfile.h"
#include "img_handle.h"

// 抵近模式枚举
typedef enum {
    APP_MODE_AUTO = 0,  // 智能四邻域
    APP_MODE_X_AXIS,    // 强制 X 轴邻域
    APP_MODE_Y_AXIS     // 强制 Y 轴邻域
} Action_App_Mode_t;

// 动作执行状态
typedef enum {
    ACT_IDLE = 0,
    ACT_RUNNING,        // 正在平移抵近
    ACT_OBSERVING,      // 正在等待姿态模块对准
    ACT_ARRIVED,        // 成功完成所有动作
    ACT_FAILED          // 动作失败
} Action_Status_t;

// 外部调用接口
void App_Action_Init(void);
void App_Action_Update(void); // 放入主循环调度
void App_Action_Stop(void);   // 紧急停止
Action_Status_t App_Action_GetStatus(void);
uint8_t App_Action_GetObservationGrid(int *row, int *col);
// Stage2/3 对同一对象连续换观测位时开启会话：地图帧变化不清空失败观测格。
// 换对象、识别成功或明确暂缓时必须结束会话。
void App_Action_BeginObservationSession(int target_row, int target_col);
void App_Action_EndObservationSession(void);
// 将当前观测格加入失败集合；会话内跨地图帧保持，非会话调用仍按地图版本隔离。
// Stage2/3 在视觉三帧无法形成多数结果时调用，下一次抵近同一目标会换观测格。
uint8_t App_Action_RejectCurrentObservation(void);

// 【修改】：启动战术抵近 (5 个参数，调用者必须传入已获取的地图快照)
//  map_snapshot: 由调用者提供的 MAP_ROWS x MAP_COLS 地图二维数组指针
//                传 NULL 时内部会自行调用 Map_Get_Snapshot（兼容旧代码，但不推荐）
void App_Action_Start_Approach(int tgt_x, int tgt_y, Action_App_Mode_t mode, 
                               uint8_t enable_obs, const char (*map_snapshot)[MAP_COLS]);

#endif // _APP_ACTION_H_
