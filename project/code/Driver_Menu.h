#ifndef _DRIVER_MENU_H_
#define _DRIVER_MENU_H_

#include "zf_common_headfile.h"
#include "Driver_Key.h" 

// 页面枚举 (一定要包含 PAGE_NAV_CTRL)
typedef enum {
    PAGE_DASHBOARD = 0, // 仪表盘
    PAGE_TUNING    = 1, // PID 底层调参
    PAGE_NAV_CTRL  = 2, // 导航高层控制 [新增]
    PAGE_WAVE      = 3, // 四轮波形监控
    PAGE_MAX            
} Page_t;

void Menu_Init(void);
void Menu_Task(void);

#endif