#ifndef _VISION2_PERCEPTION_H_
#define _VISION2_PERCEPTION_H_

#include "zf_common_headfile.h"

// 第二块视觉模块的数据结构
typedef struct {
    uint8_t  value;          // 解析出的两位数数值 (00-99)
    uint8_t  is_valid;       // 1 = 数据有效且已更新
    uint32_t last_update_ms; // 记录收到最新数据的时间戳
} Vision2_State_t;

extern Vision2_State_t g_vision2_state;

// 核心接口
void Vision2_Init(void);
void Vision2_RxPushByte(uint8_t ch);
void Vision2_Poll(void);

#endif