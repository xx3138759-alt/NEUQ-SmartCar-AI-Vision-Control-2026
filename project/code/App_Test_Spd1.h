#ifndef _APP_TEST_SPD1_H
#define _APP_TEST_SPD1_H

#include "zf_common_headfile.h"

// 自动化测试接口：传入轮子索引 (0=LF, 1=RF, 2=LB, 3=RB)
void App_Test_Spd1_Start_Single(uint8_t wheel_idx);
void App_Test_Spd1_Stop(void);

// 手动开环调试接口
void App_Test_Spd1_Set_OPWM(uint8_t mask, float pwm_val);
void App_Test_Spd1_Clear_OPWM(void);

// 10ms 周期调度
void App_Test_Spd1_Update(void);

#endif