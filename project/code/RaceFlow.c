#include "RaceFlow.h"
#include "Driver_Uart.h"
#include <stdio.h>

static Race_Flow_Mode_t s_race_flow_mode = RACE_FLOW_DEFAULT_MODE;

static void Race_Flow_PrintCurrentMode(void)
{
    char buf[64];
    sprintf(buf, "[RACE] FLOW=%s\r\n", Race_Flow_ModeName(s_race_flow_mode));
    WirelessUart_WriteString(buf);
}

void Race_Flow_Init(void)
{
    s_race_flow_mode = RACE_FLOW_DEFAULT_MODE;
    Race_Flow_PrintCurrentMode();
}

Race_Flow_Mode_t Race_GetFlowMode(void)
{
    return s_race_flow_mode;
}

void Race_SetFlowMode(Race_Flow_Mode_t mode)
{
    if (mode == RACE_FLOW_AUTO_DETECT ||
        mode == RACE_FLOW_FIXED_ORDER) {
        s_race_flow_mode = mode;
        Race_Flow_PrintCurrentMode();
    }
}

const char *Race_Flow_ModeName(Race_Flow_Mode_t mode)
{
    switch (mode) {
    case RACE_FLOW_AUTO_DETECT:
        return "AUTO_DETECT";
    case RACE_FLOW_FIXED_ORDER:
        return "FIXED_ORDER";
    default:
        return "UNKNOWN";
    }
}

uint8_t Race_Flow_IsFixedOrder(void)
{
    return (s_race_flow_mode == RACE_FLOW_FIXED_ORDER) ? 1u : 0u;
}
