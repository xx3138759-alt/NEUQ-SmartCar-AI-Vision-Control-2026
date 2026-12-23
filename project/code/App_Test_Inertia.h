#ifndef _APP_TEST_INERTIA_H
#define _APP_TEST_INERTIA_H

#include "zf_common_headfile.h"
#include <stdint.h>

// 测试方向 (body frame)
typedef enum {
    INERTIA_DIR_FORWARD  = 0,  // +X
    INERTIA_DIR_BACKWARD = 1,  // -X
    INERTIA_DIR_LEFT     = 2,  // +Y
    INERTIA_DIR_RIGHT    = 3,  // -Y
} Inertia_Dir_t;

// 启动一次惯性测试: 闭环加速到 v，匀速后瞬断动力，测滑行距离
// 调用后状态机自动运行，结果通过无线串口打印
void App_Test_Inertia_Start(Inertia_Dir_t dir, float target_speed_cms);

// 紧急中止
void App_Test_Inertia_Stop(void);

// 主循环调度 (和 App_Test_Spd1_Update 同级, 放在 main while 里)
void App_Test_Inertia_Update(void);

#endif