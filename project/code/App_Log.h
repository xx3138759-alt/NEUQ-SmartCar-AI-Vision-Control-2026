#ifndef _APP_LOG_H_
#define _APP_LOG_H_

#include <stdint.h>

typedef struct App_Log_Launch_Data {
    uint32_t timestamp_ms;
    uint16_t test_id;
    int16_t test_pwm;
    int16_t pwm_lf;
    int16_t pwm_rf;
    int16_t pwm_lb;
    int16_t pwm_rb;
    float actual_speed_lf;
    float actual_speed_rf;
    float actual_speed_lb;
    float actual_speed_rb;
    float filtered_speed_lf;
    float filtered_speed_rf;
    float filtered_speed_lb;
    float filtered_speed_rb;
    float chassis_vx;
    float chassis_vy;
    float chassis_wz;
    float forward_dist_cm;
    float yaw_deg;
    float gyro_z_deg_s;
} App_Log_Launch_Data_t;

#include "zf_common_headfile.h"

// ================= 硬件与配置宏定义 =================
#define LOG_UART             UART_3           // [修改] 改为串口3
#define LOG_BAUDRATE         460800 
#define LOG_TX_PIN           UART3_TX_B22     // [修改] 对应串口3 TX
#define LOG_RX_PIN           UART3_RX_B23     // [修改] 对应串口3 RX
#define LOG_TX_BUF_SIZE      2048

// ================= 日志数据结构体 (全功能版) =================
// typedef struct {
//     // 1. 时间轴
//     uint32_t timestamp;  // 时间戳 (ms)
    
//     // 2. 视觉与坐标 (宏观轨迹)
//     int16_t  target_x;   
//     int16_t  target_y;   
//     int16_t  actual_x;   
//     int16_t  actual_y;   
    
//     // 3. 姿态数据 (排查撞箱子倾斜/打滑失控)
//     float    yaw;        
//     float    pitch;
//     float    roll;

//     // 4. 底盘四大电机真实转速 (排查单一麦轮悬空、打滑或编码器断线)
//     int16_t  speed_lf;   // 左前轮实际速度
//     int16_t  speed_rf;   // 右前轮实际速度
//     int16_t  speed_lb;   // 左后轮实际速度
//     int16_t  speed_rb;   // 右后轮实际速度
    
//     // 5. 状态与红线
//     uint8_t  state_node; // 状态机
//     uint8_t  error_flag; // 异常/掉帧标志
// } App_Log_Data_t;

// typedef struct {
//     uint32_t timestamp;
//     float raw_wz;        // 原始LSB，用于Allan方差
//     float cal_wz;        // 处理后 deg/s，用于调试
//     float bias_gz;       // 偏置估计值
//     float temperature;   // 【新增】芯片温度 (°C)
//     float yaw;
//     float target_vy;
//     int16_t speed_lf;
//     int16_t speed_rf;
//     int16_t speed_lb;
//     int16_t speed_rb;
// } App_Log_Data_t;

typedef struct {
    uint32_t timestamp;
    float raw_wz;        // 原始LSB
    float cal_wz;        // 处理后 deg/s
    float bias_gz;       // 偏置估计值
    float temperature;   // 芯片温度 (°C)
    float yaw;
    float target_vy;
    int16_t speed_lf;
    int16_t speed_rf;
    int16_t speed_lb;
    int16_t speed_rb;
    // ===== [新增] 漂移实验专用字段 =====
    float odom_x;        // 里程计 X (cm)
    float odom_y;        // 里程计 Y (cm)
    float enc_wz;        // 编码器正解角速度 (deg/s)
    uint8_t test_phase;  // 测试阶段 (0=空闲, 1-4=测试阶段)
} App_Log_Data_t;

// 在 App_Log.h 尾部新增 FFT 专用的数据结构和函数声明
typedef struct {
    uint32_t timestamp;
    float raw_speed_lf;
    float raw_speed_rf;
    float raw_speed_lb;
    float raw_speed_rb;
} App_Log_FFT_Data_t;

void App_Log_Add_FFT_Task(App_Log_FFT_Data_t *data);
void App_Log_Add_Launch_Task(App_Log_Launch_Data_t *data);
// ================= 外部调用接口 =================
void App_Log_Init(void);
void App_Log_Add_Task(App_Log_Data_t *data);
void App_Log_Tx_Interrupt_Handler(void);

#endif