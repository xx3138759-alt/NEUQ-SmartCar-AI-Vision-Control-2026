#include "App_Log.h"
#include <stdio.h>

// 静态环形缓冲区与首尾指针 (volatile 确保中断内外的数据同步)
static uint8_t  s_log_tx_buffer[LOG_TX_BUF_SIZE];
static volatile uint16_t s_log_tx_head = 0; // 生产者：填弹指针
static volatile uint16_t s_log_tx_tail = 0; // 消费者：击发指针

static char s_temp_str[256];  // 临时字符串缓冲，用于 sprintf

// 模块初始化 (请在 main 函数外设初始化阶段调用)
void App_Log_Init(void)
{
    // 1. 初始化串口1 (高速 460800 波特率)
    uart_init(LOG_UART, LOG_BAUDRATE, LOG_TX_PIN, LOG_RX_PIN);
    
    // 2. 初始状态必须关闭 TX 空闲中断，防止一上电就陷入无限中断卡死单片机
    uart_tx_interrupt(LOG_UART, 0);
}

// 生产者任务：格式化数据并压入 FIFO (请放在 50ms 降频任务中调度)
// 把临时字符串缓冲从 128 加大到 256，防止超长截断


void App_Log_Add_Task(App_Log_Data_t *data)
{
//     // 组装 14 列全景数据 (\r\n 结尾)
//     int len = snprintf(s_temp_str, sizeof(s_temp_str),
//                        "%d,%d,%d,%d,%d,%.2f,%.2f,%.2f,%d,%d,%d,%d,%d,%d\r\n",
//                        data->timestamp,
//                        data->target_x, data->target_y,
//                        data->actual_x, data->actual_y,
//                        data->yaw, data->pitch, data->roll,
//                        data->speed_lf, data->speed_rf, data->speed_lb, data->speed_rb,
//                        data->state_node,
//                        data->error_flag);

//     if (len <= 0 || len >= sizeof(s_temp_str)) return; // 防止越界

// 组装 8 列专属测试数据 (\r\n 结尾)，方便直接保存为 CSV
// int len = snprintf(s_temp_str, sizeof(s_temp_str),
//                    "%u,%.3f,%.3f,%.4f,%.1f,%.2f,%.1f,%d,%d,%d,%d\r\n",
//                    data->timestamp,
//                    data->raw_wz,        // 原始LSB
//                    data->cal_wz,        // deg/s
//                    data->bias_gz,       // 偏置
//                    data->temperature,   // 温度°C
//                    data->yaw,
//                    data->target_vy,
//                    data->speed_lf, data->speed_rf,
//                    data->speed_lb, data->speed_rb);
int len = snprintf(s_temp_str, sizeof(s_temp_str),
                   "%u,%.3f,%.3f,%.4f,%.1f,%.2f,%.1f,%d,%d,%d,%d,%.1f,%.1f,%.3f,%d\r\n",
                   data->timestamp,
                   data->raw_wz,
                   data->cal_wz,
                   data->bias_gz,
                   data->temperature,
                   data->yaw,
                   data->target_vy,
                   data->speed_lf, data->speed_rf,
                   data->speed_lb, data->speed_rb,
                   data->odom_x,       // [新增]
                   data->odom_y,       // [新增]
                   data->enc_wz,       // [新增]
                   data->test_phase);  // [新增]
                       
    if (len <= 0 || len >= sizeof(s_temp_str)) return;

   // 2. 压入 RingBuffer (此处需要开启“临界区”保护)
    uint32_t primask = DisableGlobalIRQ(); // 记录当前中断状态并关闭全局中断
    
    for (int i = 0; i < len; i++)
    {
        uint16_t next_head = (s_log_tx_head + 1) % LOG_TX_BUF_SIZE;
        if (next_head != s_log_tx_tail) // 缓冲区没满
        {
            s_log_tx_buffer[s_log_tx_head] = s_temp_str[i];
            s_log_tx_head = next_head;
        }
        else 
        {
            // 如果日志积压满了，宁可丢弃最新这帧，也绝不阻塞死等
            break; 
        }
    }
    
    EnableGlobalIRQ(primask); // 恢复之前的中断状态

    // 3. 扣动扳机：唤醒 UART1 的 TX 空闲中断，让硬件在后台接管发送
    uart_tx_interrupt(LOG_UART, 1);
}

// 消费者核心逻辑：在硬件 TX 中断里被调用
// 消费者核心逻辑：在硬件 TX 中断里被调用
// 消费者核心逻辑：在硬件 TX 中断里被调用
void App_Log_Tx_Interrupt_Handler(void)
{
    // 检查缓冲区里是否还有子弹
    if (s_log_tx_head != s_log_tx_tail)
    {
        // 核心提速优化：跨过库函数，直接把字节拍进 NXP RT1064 的 LPUART 数据寄存器
        LPUART3->DATA = s_log_tx_buffer[s_log_tx_tail];  // [修改] LPUART1 改为 LPUART3
        
        // 尾指针后移
        s_log_tx_tail = (s_log_tx_tail + 1) % LOG_TX_BUF_SIZE;
    }
    else
    {
        uart_tx_interrupt(LOG_UART, 0);
    }
}

// 在 App_Log.c 中新增这个函数
void App_Log_Add_FFT_Task(App_Log_FFT_Data_t *data)
{
    // 组装 5 列数据，格式极简以节省串口开销
    int len = snprintf(s_temp_str, sizeof(s_temp_str),
                       "%u,%.2f,%.2f,%.2f,%.2f\r\n",
                       data->timestamp,
                       data->raw_speed_lf, 
                       data->raw_speed_rf,
                       data->raw_speed_lb, 
                       data->raw_speed_rb);
                       
    if (len <= 0 || len >= sizeof(s_temp_str)) return;

    // 压入 RingBuffer (临界区保护)
    uint32_t primask = DisableGlobalIRQ(); 
    
    for (int i = 0; i < len; i++)
    {
        uint16_t next_head = (s_log_tx_head + 1) % LOG_TX_BUF_SIZE;
        if (next_head != s_log_tx_tail) 
        {
            s_log_tx_buffer[s_log_tx_head] = s_temp_str[i];
            s_log_tx_head = next_head;
        }
        else 
        {
            break; // 宁丢弃不阻塞
        }
    }
    
    EnableGlobalIRQ(primask); 
    uart_tx_interrupt(LOG_UART, 1);
}

void App_Log_Add_Launch_Task(App_Log_Launch_Data_t *data)
{
    int len = snprintf(s_temp_str, sizeof(s_temp_str),
                       "%u,%u,%d,%d,%d,%d,%d,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.6f,%.3f,%.3f,%.3f\r\n",
                       data->timestamp_ms,
                       (unsigned int)data->test_id,
                       (int)data->test_pwm,
                       (int)data->pwm_lf,
                       (int)data->pwm_rf,
                       (int)data->pwm_lb,
                       (int)data->pwm_rb,
                       data->actual_speed_lf,
                       data->actual_speed_rf,
                       data->actual_speed_lb,
                       data->actual_speed_rb,
                       data->filtered_speed_lf,
                       data->filtered_speed_rf,
                       data->filtered_speed_lb,
                       data->filtered_speed_rb,
                       data->chassis_vx,
                       data->chassis_vy,
                       data->chassis_wz,
                       data->forward_dist_cm,
                       data->yaw_deg,
                       data->gyro_z_deg_s);

    if (len <= 0 || len >= sizeof(s_temp_str)) return;

    uint32_t primask = DisableGlobalIRQ();

    for (int i = 0; i < len; i++)
    {
        uint16_t next_head = (s_log_tx_head + 1) % LOG_TX_BUF_SIZE;
        if (next_head != s_log_tx_tail)
        {
            s_log_tx_buffer[s_log_tx_head] = s_temp_str[i];
            s_log_tx_head = next_head;
        }
        else
        {
            break;
        }
    }

    EnableGlobalIRQ(primask);
    uart_tx_interrupt(LOG_UART, 1);
}
