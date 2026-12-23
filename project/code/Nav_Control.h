#ifndef _NAV_CONTROL_H_
#define _NAV_CONTROL_H_

#include "zf_common_headfile.h"


#define MAX_BOXES   8
#define MAX_TARGETS 8

// 炸弹叠加开关：科目一（自由匹配）和科目二（固定对应）都适用。
// 1：只要存在安全且能扩大空间的爆破方案，就优先使用炸弹。
// 0：关闭炸弹优先，恢复普通推箱流程。
#define STAGE3_BOMB_FIRST_ENABLE 1

typedef enum {
    NAV_MISSION_FAIL_NONE = 0,
    NAV_MISSION_FAIL_NAV,
    NAV_MISSION_FAIL_MAP_SNAPSHOT,
    NAV_MISSION_FAIL_FINE_ADJUST_EXHAUSTED,
    NAV_MISSION_FAIL_VISUAL_ODOM_DIVERGENCE
} Nav_MissionFailReason_t;


// 连接1：完成感知层-导航层连接 (7态FSM入口)
void Map_Nav_Link(void);

// [新增] 强制重置导航状态机接口
void Nav_ForceReset(void);


// 新增的强制推箱子 API
void Nav_Set_Explicit_Mission(int box_r, int box_c, int tgt_r, int tgt_c);
int Nav_Get_Mission_Status(void);
Nav_MissionFailReason_t Nav_Get_Mission_FailReason(void);
uint32_t Nav_Get_ProgressCounter(void);
int Nav_Get_StateCode(void);
void Nav_Set_AutoReturnOnStageComplete(uint8_t enable);
void Nav_Set_BombPriorityEnable(uint8_t enable);
uint8_t Nav_Get_BombPriorityEnable(void);
void Nav_Set_StopAfterFirstSegment(uint8_t enable);
uint8_t Nav_Get_FirstSegmentDone(void);
void Nav_ReplanAfterStuckRecovery(void);

// AUTO 识别为空箱子后切入科目一：不等待地图变化，直接用最新完整快照启动一次规划。
void Nav_Start_Stage1_From_Latest_Map(void);

// 科目三前置爆破接口：AUTO 在箱子图案识别前调用。
// 只执行一次可行爆破；若无可行爆破则快速返回成功 no-op。
void Nav_Start_Stage3_PreBomb_From_Latest_Map(void);

// AUTO 观察路径接口：仅负责行驶到观察位并回报完成。
// 它与 Nav_Set_Explicit_Mission() 的科目二固定推箱接管相互独立。
// 使用 void* 保持现有工程接口兼容，内部按 PathResult_t* 解析。
void Nav_Set_Explicit_Path(void* path_ptr);

#endif // _NAV_CONTROL_H_
