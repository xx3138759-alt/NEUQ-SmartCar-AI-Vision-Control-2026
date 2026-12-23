#include "Vision2_Perception.h"

Vision2_State_t g_vision2_state;

// ===================== 专属接收环形缓冲区 =====================
// 视觉模块单帧仅 4 字节，256 字节的缓冲绰绰有余
#define VIS2_RX_SZ 256
static uint8_t s_vis2_buf[VIS2_RX_SZ];
static volatile uint16_t s_vis2_head = 0, s_vis2_tail = 0;

extern volatile uint32_t g_sys_ms; // 借用现有的系统毫秒时间戳

void Vision2_Init(void) {
    s_vis2_head = s_vis2_tail = 0;
    g_vision2_state.is_valid = 0;
    g_vision2_state.value = 0;
    
    // [新增] 初始化 UART1，波特率假设为 115200 (请与 OpenART 保持一致)
    uart_init(UART_1, 115200, UART1_TX_B12, UART1_RX_B13);
    
    // [新增] 必须开启 UART1 的接收中断，否则进不了 isr.c 的处理函数
    uart_rx_interrupt(UART_1, 1);
}

// 在串口 RX 中断中调用，复杂度 O(1)
void Vision2_RxPushByte(uint8_t ch) {
    uint16_t next = (uint16_t)((s_vis2_head + 1) & (VIS2_RX_SZ - 1));
    if (next != s_vis2_tail) {
        s_vis2_buf[s_vis2_head] = ch;
        s_vis2_head = next;
    }
}

static uint8_t Vision2_RxReadByte(uint8_t *out) {
    if (s_vis2_head == s_vis2_tail) return 0;
    *out = s_vis2_buf[s_vis2_tail];
    s_vis2_tail = (uint16_t)((s_vis2_tail + 1) & (VIS2_RX_SZ - 1));
    return 1;
}

// ===================== 状态机解析器 =====================
static uint8_t s_parse_state = 0; // 0:找'[', 1:收十位, 2:收个位, 3:找']'
static uint8_t s_tens = 0;
static uint8_t s_units = 0;

void Vision2_Poll(void) {
    uint8_t ch;
    // 只要环形缓冲区有数据，就一直掏出来丢进状态机解析
    while (Vision2_RxReadByte(&ch)) {
        
        // 核心容错：无论当前处于什么状态，只要意外收到 '['，立刻重新开始解析
        if (ch == '[' && s_parse_state != 0) {
            s_parse_state = 1;
            continue;
        }

        switch (s_parse_state) {
            case 0: // 等待帧头 '['
                if (ch == '[') {
                    s_parse_state = 1; 
                }
                break;
                
            case 1: // 接收十位数字
                if (ch >= '0' && ch <= '9') {
                    s_tens = ch - '0';
                    s_parse_state = 2;
                } else {
                    s_parse_state = 0; // 不是数字，属于脏数据，状态机复位
                }
                break;
                
            case 2: // 接收个位数字
                if (ch >= '0' && ch <= '9') {
                    s_units = ch - '0';
                    s_parse_state = 3;
                } else {
                    s_parse_state = 0;
                }
                break;
                
            case 3: // 等待帧尾 ']'
                if (ch == ']') {
                    // 完美！抓到完整一帧 [xx]
                    __disable_irq(); // 关中断保护全局变量写入
                    g_vision2_state.value = s_tens * 10 + s_units;
                    g_vision2_state.is_valid = 1;
                    g_vision2_state.last_update_ms = g_sys_ms;
                    __enable_irq();  // 开中断
                }
                s_parse_state = 0; // 解析完成（或失败），复位去等下一个 '['
                break;
                
            default:
                s_parse_state = 0;
                break;
        }
    }
}