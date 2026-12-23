#ifndef _RETURN_HOME_H_
#define _RETURN_HOME_H_

#include "zf_common_headfile.h"
#include "img_handle.h"

// 返航区域枚举 (对应 HOME 1 / HOME 2)
typedef enum {
    RH_ZONE_AUTO = 0, // 自动关间恢复：VCAL返航校准 -> 回发车区停1s -> 出0205 -> 重启AUTO
    RH_ZONE_1 = 1,   // 手动回发车区 1
    RH_ZONE_2 = 2    // 手动回发车区 2 (当前默认仍强制区1)
} ReturnHome_Zone_t;

// 返航执行状态机 (必须严格匹配 Driver_Uart.c 中的字符串映射)
typedef enum {
    RH_IDLE = 0,
    RH_PLANNING,   // 正在等待视觉校准、关间等待或生成恢复流程
    RH_FOLLOWING,  // 正在依照目标点行驶
    RH_ARRIVED,    // 成功抵达终点/已完成关间恢复
    RH_FAILED      // 寻路失败、视觉校准失败或受困
} ReturnHome_State_t;

// 外部调用接口 (供 main.c 和 Driver_Uart.c 调用)
void Return_Home_Init(void);
void Return_Home_Update(void);
void Return_Home_Start(ReturnHome_Zone_t zone);
void Return_Home_StartFixedOrder(void);
void Return_Home_Stop(void);
ReturnHome_State_t Return_Home_GetState(void);

// 关间恢复结束后，ReturnHome 会置位此请求；main 消费后调用 Logic_AutoMode_RestartFrom0205()。
uint8_t Return_Home_ConsumeAutoRestartRequest(void);

// 兼容旧 H0205 调参接口：实际参数已转移到 Vision_Calib 的返航默认校准点。
// 当前默认 (2.46, 5.43)，仅供旧视觉微调流程作为观测目标；该流程不再提交里程计。
void Return_Home_Set0205CalibGrid(float x_grid, float y_grid);
void Return_Home_Get0205CalibGrid(float *x_grid, float *y_grid);

#endif // _RETURN_HOME_H_
