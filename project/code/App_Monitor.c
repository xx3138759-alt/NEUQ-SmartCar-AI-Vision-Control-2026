#include "zf_common_headfile.h"
#include "Vision_Position.h"
#include <math.h>
#include <stdio.h>

extern volatile uint32_t g_sys_ms;


// ================== [硬件管脚配置] ==================
#define BUZZER_PIN B11      // 根据原理图，蜂鸣器控制管脚为 B11
#define MONITOR_PRINT_ENABLE 0


// ================== [监视器参数配置] ==================
// 监视时间窗口：每隔多久做一次结算比对 (ms)
#define MONITOR_INTERVAL_MS   500   

// 条件 A：里程计主观位移阈值 (cm) - 500ms内编码器积分大于此值，说明轮子在疯转
#define STALL_ODOM_THRES_CM   15.0f 

// 条件 B：视觉客观位移阈值 (cm) - 500ms内视觉移动小于此值，说明现实中车没动
#define STALL_VIS_THRES_CM    4.0f  

// 条件 C：视觉存活超时时间 (ms) - 如果最新一帧地图已经是 800ms 前的，说明视觉卡死了，不触发误判
#define VISION_TIMEOUT_MS     800   

// ================== [历史状态缓存] ==================
static float s_old_odom_x = 0.0f;
static float s_old_odom_y = 0.0f;
static float s_old_vis_x  = 0.0f;
static float s_old_vis_y  = 0.0f;
static uint32_t s_old_vis_frame_count = 0U;
static uint32_t s_last_check_ms = 0;

void App_Monitor_Init(void) {
    s_last_check_ms = 0;
    
    // 【新增】蜂鸣器初始化
    // 管脚B11，方向GPO(输出)，初始状态0(低电平不响)，工作模式GPO_PUSH_PULL(推挽输出)
    gpio_init(BUZZER_PIN, GPO, 0, GPO_PUSH_PULL);
}


void App_Monitor_Update(void) {
    // 严格按时间窗口切片结算
    if (g_sys_ms - s_last_check_ms >= MONITOR_INTERVAL_MS) {
        VisionPosition_Snapshot_t position;
        uint8_t position_valid = VisionPosition_GetSnapshot(&position);
        float vis_x_cm = ((float)position.x_centi_grid * GRID_SIZE_CM) / 100.0f;
        float vis_y_cm = ((float)position.y_centi_grid * GRID_SIZE_CM) / 100.0f;
        uint8_t vision_updated_in_window =
            (position_valid && position.valid_frame_count != s_old_vis_frame_count) ? 1U : 0U;
        
        // 1. 初始化阶段 (刚开机的第一拍)
        if (s_last_check_ms == 0) {
            s_old_odom_x = g_odom_local.x_cm;
            s_old_odom_y = g_odom_local.y_cm;
            s_old_vis_x  = vis_x_cm;
            s_old_vis_y  = vis_y_cm;
            s_old_vis_frame_count = position.valid_frame_count;
            s_last_check_ms = g_sys_ms;
            return;
        }

        // 2. 计算里程计主观位移 (Delta_Local)
        float dx_odom = g_odom_local.x_cm - s_old_odom_x;
        float dy_odom = g_odom_local.y_cm - s_old_odom_y;
        float dist_odom = sqrtf(dx_odom*dx_odom + dy_odom*dy_odom);

        // 3. 计算视觉客观位移 (Delta_Global)
        float dx_vis = vis_x_cm - s_old_vis_x;
        float dy_vis = vis_y_cm - s_old_vis_y;
        float dist_vis = sqrtf(dx_vis*dx_vis + dy_vis*dy_vis);

        // 4. 防误判：视觉存活确认
        uint8_t vision_is_alive =
            (position_valid && vision_updated_in_window &&
             (g_sys_ms - position.last_update_ms) < VISION_TIMEOUT_MS) ? 1U : 0U;

        // 5. 核心判定矩阵！
        if (g_nav_mode_enabled && vision_is_alive) {
            if (dist_odom > STALL_ODOM_THRES_CM && dist_vis < STALL_VIS_THRES_CM) {
                
                // ===== 侦察到卡墙！=====
                #if MONITOR_PRINT_ENABLE
                char buf[128];
                sprintf(buf, "\r\n[MONITOR WARNING] STALL DETECTED! \r\n");
                WirelessUart_WriteString(buf);
                sprintf(buf, "-> Odom Delta: %.1f cm (Spinning!)\r\n", dist_odom);
                WirelessUart_WriteString(buf);
                sprintf(buf, "-> Vis  Delta: %.1f cm (Stuck!)\r\n\r\n", dist_vis);
                WirelessUart_WriteString(buf);
                #endif
                
                // 【新增】触发蜂鸣器鸣叫 (拉高电平)
                gpio_set_level(BUZZER_PIN, 1); 
                
                // 【留坑】：这里就是之后加“物理刹车 + 坐标对齐 + 强行重规划”的地方
            } else {
                // 没有卡墙，关闭蜂鸣器
                gpio_set_level(BUZZER_PIN, 0); 
            }
        } else {
            // 不在自主导航模式（如手柄接管时），强制关闭蜂鸣器防止一直叫
            gpio_set_level(BUZZER_PIN, 0); 
        }

        // 6. 滚动历史缓存
        s_old_odom_x = g_odom_local.x_cm;
        s_old_odom_y = g_odom_local.y_cm;
        s_old_vis_x  = vis_x_cm;
        s_old_vis_y  = vis_y_cm;
        s_old_vis_frame_count = position.valid_frame_count;
        s_last_check_ms = g_sys_ms;
    }
}
