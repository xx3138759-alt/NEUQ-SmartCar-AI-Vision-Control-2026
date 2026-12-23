#ifndef _APP_ORBIT_H_
#define _APP_ORBIT_H_

#include "zf_common_headfile.h"

// =====================================================================
//  App_Orbit — 定点环绕多面特征提取模块
//  功能：围绕目标箱子的四个邻域面，按 CW/CCW 方向逐面机动、对准、观测
//  约束：所有面间机动经由八邻域角点中转，禁止对角线斜切穿越箱体
// =====================================================================

// ---- 环绕方向 ----
typedef enum {
    ORBIT_DIR_CW  = 0,   // 顺时针 (face 序号递增方向)
    ORBIT_DIR_CCW = 1    // 逆时针 (face 序号递减方向)
} Orbit_Dir_t;

// ---- 环绕状态机 ----
typedef enum {
    ORBIT_IDLE = 0,       // 空闲，未启动
    ORBIT_WAIT_CMD,       // 已完成当前面观测，阻塞等待 ORBIT NEXT
    ORBIT_MOVE_CORNER,    // 正在 Move_To 中转角点
    ORBIT_MOVE_FACE,      // 正在 Move_To 下一个邻域面
    ORBIT_POSTURE,        // 等待 App_Posture 对准箱子中心
    ORBIT_OBSERVE,        // 观测驻留计时中（暂定1秒，待替换为视觉标志位）
    ORBIT_DONE            // 环绕完成，已回到起始面
} Orbit_Status_t;

// ---- 外部接口 ----

// 初始化模块（上电调一次）
void App_Orbit_Init(void);

// 主循环轮询（放在 while(1) 中，与 App_Action_Update / App_Posture_Update 同级）
void App_Orbit_Update(void);

// 紧急停止，立刻中止所有环绕动作
void App_Orbit_Stop(void);

// 启动环绕任务
//   tgt_x, tgt_y : 目标箱子的网格坐标
//   dir           : 环绕方向 (CW / CCW)
// 前置条件：小车已停在目标的某个四邻域面上，且已完成首次对准观测
void App_Orbit_Start(int tgt_x, int tgt_y, Orbit_Dir_t dir);

// 单步触发：从 ORBIT_WAIT_CMD 状态恢复，驱动前往下一个面
void App_Orbit_Next(void);

// 查询当前状态
Orbit_Status_t App_Orbit_GetStatus(void);

#endif // _APP_ORBIT_H_
