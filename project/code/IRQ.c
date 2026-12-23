/**
  * @file    IRQ.c
  * @brief   【中断管理中心】统一管理定时器中断与外设中断
  *
  * @irq     PIT_Handler() : 控制周期中断 (建议10ms/20ms)
  * -> 调用 App_Control_Loop()
  * -> 调用 App_Logic_Check()
  *
  * @irq     UART_Handler(): 串口接收中断 -> 调用 Driver_Uart_Receive()
  *
  * @warning 中断函数内严禁使用耗时操作 (如长延时、printf屏幕刷新)！
  * 保持中断“快进快出”。
  */


#include "zf_common_headfile.h"
#include "App_Debug.h"
#include "Departure_Zone_Action.h"
#include "Driver_Uart.h"
#include <string.h>

#define UART8_CMD_LINE_BUF_MAX  128

static char s_uart8_cmd_line[UART8_CMD_LINE_BUF_MAX];
static uint16_t s_uart8_cmd_len = 0;

static void UART8_ForwardLineToProtocol(const char *line, uint16_t len)
{
    for (uint16_t i = 0; i < len; i++) {
        Departure_Zone_Action_Tune_RxPushByte((uint8_t)line[i]);
    }
}

static char *UART8_LTrimAscii(char *s)
{
    while (*s == ' ' || *s == '\t') s++;
    return s;
}

static void UART8_RTrimAsciiInplace(char *s)
{
    size_t n = strlen(s);
    while (n > 0) {
        char c = s[n - 1];
        if (c == ' ' || c == '\t' || c == '\r' || c == '\n') {
            s[n - 1] = '\0';
            n--;
        } else {
            break;
        }
    }
}

static void UART8_UpperAsciiInplace(char *s)
{
    for (; *s; s++) {
        if (*s >= 'a' && *s <= 'z') {
            *s = (char)(*s - ('a' - 'A'));
        }
    }
}

static uint8_t UART8_HandleEncCommandIfMatch(char *line)
{
    char work[UART8_CMD_LINE_BUF_MAX];
    char *p;

    strncpy(work, line, sizeof(work) - 1);
    work[sizeof(work) - 1] = '\0';
    UART8_RTrimAsciiInplace(work);

    p = UART8_LTrimAscii(work);
    UART8_UpperAsciiInplace(p);

    if (0 == strcmp(p, "ENCVOFA ON")) {
        Debug_EncoderVofa_SetEnable(1u);
        return 1;
    }

    if (0 == strcmp(p, "ENCVOFA OFF")) {
        Debug_EncoderVofa_SetEnable(0u);
        return 1;
    }

    // 支持：ENC GET / ENC RAW / ENC:GET：单次快照
    if (0 == strcmp(p, "ENC GET") ||
        0 == strcmp(p, "ENC RAW") ||
        0 == strcmp(p, "ENC:GET")) {
        Debug_Encoder_ReplySnapshot();
        return 1;
    }

    // 支持：ENC ON / ENC:ON：每 100ms 连续输出一行原始脉冲和换算速度
    if (0 == strcmp(p, "ENC ON") ||
        0 == strcmp(p, "ENC:ON")) {
        Debug_Encoder_StreamSetEnable(1);
        return 1;
    }

    // 支持：ENC OFF / ENC:OFF：关闭连续输出
    if (0 == strcmp(p, "ENC OFF") ||
        0 == strcmp(p, "ENC:OFF")) {
        Debug_Encoder_StreamSetEnable(0);
        return 1;
    }

    return 0;
}

/******无线串口******/
void UART8_RX_IRQ(void)
{
    // drain FIFO：把 UART8 里已有的所有字节尽快读走
    while (LPUART_GetStatusFlags(LPUART8) & kLPUART_RxDataRegFullFlag)
    {
        uint8_t ch = LPUART_ReadByte(LPUART8);

        // ENC 调试命令优先拦截。
        // 不是 ENC 命令时，整行原样转发给原来的 DZ -> IMU -> WirelessTune 协议链。
        if (s_uart8_cmd_len < (UART8_CMD_LINE_BUF_MAX - 1)) {
            s_uart8_cmd_line[s_uart8_cmd_len++] = (char)ch;
        } else {
            UART8_ForwardLineToProtocol(s_uart8_cmd_line, s_uart8_cmd_len);
            Departure_Zone_Action_Tune_RxPushByte(ch);
            s_uart8_cmd_len = 0;
            return;
        }

        if (ch == '\n') {
            s_uart8_cmd_line[s_uart8_cmd_len] = '\0';

            if (!UART8_HandleEncCommandIfMatch(s_uart8_cmd_line)) {
                // 【无线串口调参拦截链】
                // DZ 命令优先处理：DZ DOWN:10 / DZ GET / DZ OFF
                // 若不是 DZ 命令，会继续转发给 IMU 拦截层；
                // 若也不是 IMU 命令，最终原样进入旧 WirelessTune_Poll 协议。
                UART8_ForwardLineToProtocol(s_uart8_cmd_line, s_uart8_cmd_len);
            }

            s_uart8_cmd_len = 0;
        }
    }
}



void UART4_RX_IRQ(void)
{
    while (LPUART_GetStatusFlags(LPUART4) & kLPUART_RxDataRegFullFlag)
    {
        uint8_t ch = LPUART_ReadByte(LPUART4);
        
        // 【核心 2：感知数据流】
        Map_RxPushByte(ch); 

        // [修改] 删除或注释掉 Vision2_RxPushByte(ch);
        // UART4 现在仅作为第一块视觉/地图模块的专属串口
    }
}

// [修改] 补充 UART1 的中断逻辑，接管原先的 Vision2
void UART1_Rx_IRQ(void)
{
    while (LPUART_GetStatusFlags(LPUART1) & kLPUART_RxDataRegFullFlag)
    {
        uint8_t ch = LPUART_ReadByte(LPUART1);
        Vision2_RxPushByte(ch);  // 将接收到的字节直接喂给视觉模块2的环形缓冲
    }
}

void UART2_Rx_IRQ(void)//现无线串口
{
    // printf("Yes!");
}
