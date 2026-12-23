#ifndef _RACE_FLOW_H_
#define _RACE_FLOW_H_

#include <stdint.h>

typedef enum {
    RACE_FLOW_AUTO_DETECT = 0,
    RACE_FLOW_FIXED_ORDER = 1
} Race_Flow_Mode_t;

#ifndef RACE_FLOW_DEFAULT_MODE
#define RACE_FLOW_DEFAULT_MODE RACE_FLOW_FIXED_ORDER
#endif

void Race_Flow_Init(void);
Race_Flow_Mode_t Race_GetFlowMode(void);
void Race_SetFlowMode(Race_Flow_Mode_t mode);
const char *Race_Flow_ModeName(Race_Flow_Mode_t mode);
uint8_t Race_Flow_IsFixedOrder(void);

#endif
