#ifndef _DRIVER_KEY_H
#define _DRIVER_KEY_H

#include "zf_common_headfile.h"

// 键位逻辑重定义 (两边控制状态，中间控制数据)
typedef enum {
    KEY_NONE  = 0,
    KEY_BACK  = 1,   // 左1: 返回/切页/改步长
    KEY_DOWN  = 2,   // 左2: 下移/减小
    KEY_UP    = 3,   // 右2: 上移/增加
    KEY_ENTER = 4    // 右1: 确认/编辑/执行
} Key_t;

void Driver_Key_Init(void);
Key_t Driver_Key_Get_Event(void);
uint8_t Driver_Key_Check_EStop(void); // [新增] 全局急停检测

// 任意键持续按下 0.5s 后触发一次；App_KeyStart_Update 会把它等价转成 START 串口命令。
uint8_t Driver_Key_Check_StartHold500ms(void);

// 上电 START 闸门：长按任意物理按键 0.5s，延时 1s 后注入 "START\n"。
// 第一版不使用蜂鸣 GPIO，避免占用 B9 等电机方向引脚。
void App_KeyStart_Init(void);
void App_KeyStart_Update(void);

#endif