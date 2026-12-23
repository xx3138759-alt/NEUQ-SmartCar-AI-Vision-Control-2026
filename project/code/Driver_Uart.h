#ifndef _DRIVER_UART_H
#define _DRIVER_UART_H

// 声明：串口初始化、字节发送函数、接收中断回调

#include <stdint.h>

void MyUART_init(void);
void WirelessTune_Poll(void);


void WirelessUart_RxPushByte(uint8_t ch);           // ISR 调用：入 RX ring
void WirelessUart_WriteString(const char *s);       // 非阻塞：入 TX ring
void WirelessUart_TxPoll(uint32_t budget_bytes);    // 主循环调用：发 TX ring

// 新增：向无线串口 TX 环形缓冲区压入单字节（透视镜专用）
void WirelessUart_TxPushByte(uint8_t ch);

typedef struct {
    uint32_t rx_dropped_bytes;
    uint32_t tx_dropped_messages;
    uint32_t tx_dropped_bytes;
} WirelessUart_OverflowStats_t;

void WirelessUart_GetOverflowStats(WirelessUart_OverflowStats_t *out);

// UART4 vision link. This bounded blocking write is only for low-rate main-loop requests.
uint8_t VisionUart_Write(const uint8_t *data, uint32_t len);
#endif
