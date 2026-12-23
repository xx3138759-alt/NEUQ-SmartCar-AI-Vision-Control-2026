#ifndef _APP_AUTO_MODE_H_
#define _APP_AUTO_MODE_H_

#include "Logic_AutoMode.h"

// AUTO 应用层入口：负责 main 与自动模式仲裁之间的胶水逻辑。
// 说明：当前 Logic_AutoMode 仍是 header-only 结构，重启函数需要访问其内部状态，
// 因此这里暂以 static inline 承接，后续整体拆 Logic_AutoMode 时再迁移到 App_AutoMode.c。
static inline void App_AutoMode_RestartFrom0205(void)
{
    AutoMode_LockOrdinaryNav();
    Chassis_ClearTarget();
    AutoMode_ClearMapFlag();

    s_auto_state = AUTO_STATE_WAIT_VALID_MAP;
    s_auto_wait_boot_printed = 1;
    s_auto_wait_map_printed = 0;
    s_auto_handoff_printed = 1;
    s_auto_released_to_mode = 0;
    s_auto_boot_handoff_done = 1;
    s_auto_last_wait_map_print_ms = 0;
    s_auto_vision_wait_start_ms = 0;
    s_auto_vision_last_val = -1;
    s_auto_vision_same_cnt = 0;
    s_auto_target_box_r = -1;
    s_auto_target_box_c = -1;
    s_auto_stage3_prebomb_cnt = 0;
    s_auto_stage3_prebomb_done = 0;

    WirelessUart_WriteString("[AUTO] RESTART_FROM_0205: inter-round recovery done, wait fresh valid map.\r\n");
}

#endif // _APP_AUTO_MODE_H_
