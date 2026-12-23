#ifndef _LOGIC_RACE_ORDER_H_
#define _LOGIC_RACE_ORDER_H_

#include "zf_common_headfile.h"

#define RACE_BOOT_GRID_R  2U
#define RACE_BOOT_GRID_C  5U

#ifndef RACE_TEST_STOP_AFTER_STAGE1_FIRST_SEGMENT
#define RACE_TEST_STOP_AFTER_STAGE1_FIRST_SEGMENT 0
#endif

typedef enum {
    RACE_ORDER_WAIT_START = 0,

    RACE_ORDER_BOOT_TO_0205_STAGE1,
    RACE_ORDER_STAGE1_RUNNING,
    RACE_ORDER_STAGE1_FIRST_SEGMENT_HOLD,
    RACE_ORDER_STAGE1_FINISH_VERIFY,
    RACE_ORDER_STAGE1_RETURN_HOME,
    RACE_ORDER_HOME_TO_STAGE2,

    RACE_ORDER_BOOT_TO_0205_STAGE2,
    RACE_ORDER_STAGE2_RUNNING,
    RACE_ORDER_STAGE2_INCOMPLETE,
    RACE_ORDER_STAGE2_FINISH_VERIFY,
    RACE_ORDER_STAGE2_RETURN_HOME,
    RACE_ORDER_HOME_TO_STAGE3,

    RACE_ORDER_BOOT_TO_0205_STAGE3,
    RACE_ORDER_STAGE3_RUNNING,
    RACE_ORDER_STAGE3_INCOMPLETE,
    RACE_ORDER_STAGE3_RETURN_HOME,
    RACE_ORDER_HOME_TO_FINISH,

    RACE_ORDER_FINISHED
} Race_Order_State_t;

typedef enum {
    RACE_HOME_AFTER_NONE = 0,
    RACE_HOME_AFTER_START_STAGE2,
    RACE_HOME_AFTER_START_STAGE3,
    RACE_HOME_AFTER_FINISH
} Race_HomeAfterAction_t;

void Logic_RaceOrder_Init(void);
void Logic_RaceOrder_Update(void);
Race_Order_State_t Logic_RaceOrder_GetState(void);
uint8_t Logic_RaceOrder_IsActive(void);
uint8_t Logic_RaceOrder_BootHandoffDone(void);
void Race_StartFallbackHome(uint8_t stage, const char *reason);
void Race_CompleteHomeHandoff(void);

/*
 * 串口手动控制接管时调用：取消比赛事务、清空返航/关卡上下文并
 * 终止顺序调度。串口抢占逻辑仍负责下发接管后的手动底盘指令。
 */
void Logic_RaceOrder_StopForManual(void);

#endif
