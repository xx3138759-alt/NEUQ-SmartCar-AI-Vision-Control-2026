#ifndef _APP_MONITOR_H
#define _APP_MONITOR_H

#include "zf_common_headfile.h"

// 监视器初始化
void App_Monitor_Init(void);

// 监视器持续更新 (放在 main.c 的 while(1) 中)
void App_Monitor_Update(void);

#endif // _APP_MONITOR_H