#include "zf_common_headfile.h"
#include "Driver_Menu.h"
#include "zf_device_ips200.h"
#include "App_Control.h"
#include "Driver_Motor.h"// 用于急停指令
#include <stdio.h>

// ================= 颜色与 UI 常量 =================
#define COLOR_BG            RGB565_BLACK
#define COLOR_TEXT          RGB565_WHITE
#define COLOR_HL_BG         RGB565_WHITE
#define COLOR_HL_TEXT       RGB565_BLACK
#define COLOR_EDIT_TEXT     RGB565_RED
#define COLOR_ESTOP         RGB565_RED

extern volatile uint32_t g_sys_ms;

// ================= 全局状态变量 =================
static uint8_t s_is_locked    = 1;             // 【新增】上帝视角锁屏标志，开机默认上锁
static Page_t  s_current_page = PAGE_TUNING;   // 解锁后的安全着陆页
static uint8_t s_need_redraw  = 1; 
static uint8_t s_cursor_line  = 0; 
static uint8_t s_is_editing   = 0;             // 【修复】恢复被意外覆盖的编辑状态标志

// 【急停与步长控制】
static uint8_t s_estop_active = 0;
static uint8_t s_step_level   = 1; // 0=x0.1, 1=x1.0, 2=x10.0
static const float s_step_mults[] = {0.1f, 1.0f, 10.0f};

// 【波形页焦点】
static uint8_t s_wave_focus   = 0; // 0=LF, 1=RF, 2=LB, 3=RB
static const char* s_wheel_names[] = {"LF", "RF", "LB", "RB"};

// ================= 菜单数据结构 =================
// val_ptr == NULL 表示这是一个功能按钮
typedef struct {
    const char* name;     
    float* val_ptr;  
    float  base_step;     
} MenuItem_t;

// --- 调参页数据 ---
static MenuItem_t s_tune_items[] = {
    {"LF Kp", &pid_lf.Kp, 0.1f},
    {"LF Ki", &pid_lf.Ki, 0.05f},
    {"RF Kp", &pid_rf.Kp, 0.1f},
    {"RF Ki", &pid_rf.Ki, 0.05f},
    {"[Save Config]", NULL, 0} // 固化按键
};
#define TUNE_MAX (sizeof(s_tune_items) / sizeof(s_tune_items[0]))

// --- 导航控制页数据 ---
static float s_nav_target_x = 0;
static float s_nav_target_y = 0;
static float s_nav_dist     = 100.0f;

static MenuItem_t s_nav_items[] = {
    {"Target X",  &s_nav_target_x, 10.0f},
    {"Target Y",  &s_nav_target_y, 10.0f},
    {"Move Dist", &s_nav_dist,     10.0f},
    {"[EXECUTE GO!]", NULL, 0} // 触发寻迹
};
#define NAV_MAX (sizeof(s_nav_items) / sizeof(s_nav_items[0]))


// ==========================================
// 核心绘制：全局顶部状态栏 (永远显示在顶部 0~15 行)
// ==========================================
// ==========================================
// 核心绘制：全局顶部状态栏 (永远显示在顶部 0~15 行)
// ==========================================
static void Draw_TopStatusBar(void)
{
    char buf[40];
    ips200_set_color(COLOR_TEXT, COLOR_BG);
    
    // 获取新版地图状态
    uint8_t has_map = g_map_state.is_valid;
    
    // 渲染状态栏文本 T:时间 | MAP状态 | 步长倍率 | 页码
    sprintf(buf, "T:%-4ds MAP:%-3s x%-4.1f [%d/%d]  ", 
            g_sys_ms/1000, 
            has_map ? "OK " : "LOS", 
            s_step_mults[s_step_level],
            s_current_page + 1, PAGE_MAX);
            
    ips200_show_string(0, 0, buf);
    ips200_draw_line(0, 16, 319, 16, RGB565_YELLOW);
}

// ==========================================
// 通用菜单渲染函数 (给 Tuning 和 Nav 用)
// ==========================================
static void Draw_GenericMenu(MenuItem_t* items, uint8_t max_items, uint8_t full_redraw, const char* title)
{
    char buf[40];
    if (full_redraw) {
        ips200_clear();
        ips200_show_string(0, 0, buf);
        static uint8_t s_top_line_drawn = 0;
        if (!s_top_line_drawn) { // 顶部分割线是静态的，仅需绘制一次
            ips200_draw_line(0, 16, 319, 16, RGB565_YELLOW);
            s_top_line_drawn = 1;
        }
}
    
    for (uint8_t i = 0; i < max_items; i++) {
        uint16_t y_pos = 45 + (i * 20);
        
        // 1. 颜色控制
        if (i == s_cursor_line) {
            if (s_is_editing) ips200_set_color(COLOR_EDIT_TEXT, COLOR_HL_BG); 
            else              ips200_set_color(COLOR_HL_TEXT, COLOR_HL_BG); 
        } else {
            ips200_set_color(COLOR_TEXT, COLOR_BG);
        }
        
        // 2. 文本格式化
        if (items[i].val_ptr == NULL) {
            sprintf(buf, " %-16s           ", items[i].name); // 功能按钮
        } else {
            sprintf(buf, " %-10s: %-8.2f   ", items[i].name, *items[i].val_ptr); // 数据
        }
        
        ips200_show_string(0, y_pos, buf);
    }
    ips200_set_color(COLOR_TEXT, COLOR_BG); // 恢复默认
}

// ==========================================
// 绘制：封面锁屏页 (0 被动耗时)
// ==========================================
static void Draw_CoverPage(uint8_t full_redraw)
{
    if (full_redraw) {
        ips200_clear();
        ips200_set_color(RGB565_GREEN, COLOR_BG);
        ips200_show_string(60, 80, ">>> SYSTEM READY <<<");
        ips200_set_color(COLOR_TEXT, COLOR_BG);
        ips200_show_string(40, 120, "[PRESS ENTER TO UNLOCK]");
        ips200_draw_line(0, 150, 319, 150, RGB565_YELLOW);
    }
}

// ==========================================
// 绘制：各独立页面
// ==========================================
static void Draw_Dashboard(uint8_t full_redraw)
{
    if (full_redraw) {
        ips200_clear(); 
        ips200_show_string(0, 20, "=== SYSTEM DASHBOARD ===");
        ips200_draw_line(0, 38, 319, 38, RGB565_YELLOW);
    }
    char buf[32];
    sprintf(buf, "Odom X : %-6.1f cm  ", g_odom.x_cm);          ips200_show_string(0, 45, buf);
    sprintf(buf, "Odom Y : %-6.1f cm  ", g_odom.y_cm);          ips200_show_string(0, 65, buf);
    sprintf(buf, "IMU Yaw: %-6.2f deg ", g_imu_data.yaw_total_deg); ips200_show_string(0, 85, buf);
}

static void Draw_Scope(uint8_t full_redraw)
{
    if (full_redraw) {
        ips200_clear();
        ips200_show_string(0, 20, "=== SPEED SCOPE ===");
        ips200_show_string(0, 40, "Press UP/DOWN to switch wheel");
        ips200_draw_line(0, 58, 319, 58, RGB565_YELLOW);
    }
    
    Motor_Info_t* target_info = &info_lf;
    if (s_wave_focus == 1) target_info = &info_rf;
    if (s_wave_focus == 2) target_info = &info_lb;
    if (s_wave_focus == 3) target_info = &info_rb;

    char buf[40];
    ips200_set_color(RGB565_GREEN, COLOR_BG);
    sprintf(buf, "[%s] TGT Spd: %-6.1f cm/s  ", s_wheel_names[s_wave_focus], target_info->target_speed);
    ips200_show_string(0, 70, buf);
    
    ips200_set_color(RGB565_CYAN, COLOR_BG);
    sprintf(buf, "[%s] CUR Spd: %-6.1f cm/s  ", s_wheel_names[s_wave_focus], target_info->current_speed);
    ips200_show_string(0, 90, buf);
    
    ips200_set_color(COLOR_TEXT, COLOR_BG);
}

// ==========================================
// 初始化
// ==========================================
void Menu_Init(void)
{
    ips200_set_dir(IPS200_CROSSWISE); // 横屏
    ips200_init(IPS200_TYPE_SPI);
    ips200_set_color(COLOR_TEXT, COLOR_BG);
    ips200_clear();
    s_need_redraw = 1;
}

// ==========================================
// 菜单总导演
// ==========================================
void Menu_Task(void)
{
    // 1. 最高优先级：全局急停拦截
    if (Driver_Key_Check_EStop()) {
        s_estop_active = 1;
        Motor_Set_PWM(0,0,0,0); // 硬件切断输出
    }
    
    if (s_estop_active) {
        static uint8_t s_estop_drawn = 0;
        if (!s_estop_drawn) { // 仅在触发瞬间刷屏一次，保护主循环算力
            ips200_set_color(COLOR_TEXT, COLOR_ESTOP);
            ips200_full(COLOR_ESTOP);
            ips200_show_string(60, 110, "EMERGENCY STOP!");
            ips200_show_string(40, 130, "Reset Board to Recover");
            s_estop_drawn = 1;
        }
        return; 
    }
    uint8_t force_refresh = 0; 
    Key_t key = Driver_Key_Get_Event();
    
    // 2. 状态机解析
    // 2. 状态机解析
    if (key != KEY_NONE) 
    {
        force_refresh = 1; 

        // --- 【上帝视角：锁屏拦截与状态切换】 ---
        if (s_is_locked) {
            if (key == KEY_ENTER) {
                s_is_locked = 0;               // 解锁
                s_current_page = PAGE_TUNING;  // 强制安全着陆到静态调参页
                s_need_redraw = 1;
            }
            key = KEY_NONE; // 锁屏态下，丢弃所有其他按键
        } 
        else {
            // 【重新上锁机制】：在调参页首行双击/长按 BACK 上锁
            // 注：此处使用 500ms 内连按两次 BACK 模拟长按上锁，无需修改底层按键驱动
            if (key == KEY_BACK && s_current_page == PAGE_TUNING) {
                static uint32_t last_back_ms = 0;
                if (g_sys_ms - last_back_ms < 500) { 
                    s_is_locked = 1;      // 重新上锁
                    s_need_redraw = 1;
                    key = KEY_NONE;       // 拦截此次按键，不触发返回切页
                }
                last_back_ms = g_sys_ms;
            }
        }

        // 仅在未锁屏且按键未被拦截时，执行原编辑逻辑
        if (!s_is_locked && key != KEY_NONE) {
        if (s_is_editing)
        {
            // === 【红字修改模式】 ===
            MenuItem_t* cur_item = (s_current_page == PAGE_TUNING) ? &s_tune_items[s_cursor_line] : &s_nav_items[s_cursor_line];
            
            if (key == KEY_BACK) {
                // 编辑状态下按返回：切换步长 (变速齿轮)
                s_step_level = (s_step_level + 1) % 3;
            }
            else if (key == KEY_UP)   *cur_item->val_ptr += (cur_item->base_step * s_step_mults[s_step_level]);
            else if (key == KEY_DOWN) *cur_item->val_ptr -= (cur_item->base_step * s_step_mults[s_step_level]);
            else if (key == KEY_ENTER) s_is_editing = 0; // 确认保存
        } 
        else 
        {
            // === 【光标浏览模式】 ===
            if (key == KEY_BACK) {
                s_current_page++;
                if (s_current_page >= PAGE_MAX) s_current_page = PAGE_DASHBOARD;
                s_cursor_line = 0; s_need_redraw = 1;
            } 
            else if (key == KEY_UP) {
                if (s_current_page == PAGE_WAVE) s_wave_focus = (s_wave_focus == 0) ? 3 : (s_wave_focus - 1);
                else if (s_cursor_line > 0) s_cursor_line--;
            } 
            else if (key == KEY_DOWN) {
                if (s_current_page == PAGE_WAVE) s_wave_focus = (s_wave_focus + 1) % 4;
                else {
                    uint8_t max_line = (s_current_page == PAGE_TUNING) ? TUNE_MAX : ((s_current_page == PAGE_NAV_CTRL) ? NAV_MAX : 1);
                    if (s_cursor_line < max_line - 1) s_cursor_line++;
                }
            } 
            else if (key == KEY_ENTER) {
                // 处理确认键动作
                if (s_current_page == PAGE_TUNING || s_current_page == PAGE_NAV_CTRL) {
                    MenuItem_t* cur_item = (s_current_page == PAGE_TUNING) ? &s_tune_items[s_cursor_line] : &s_nav_items[s_cursor_line];
                    
                    if (cur_item->val_ptr != NULL) {
                        s_is_editing = 1; // 是数据，进入红字修改态
                    } else {
                        // 是功能按钮！执行对应动作
                        if (cur_item->name[1] == 'S') {
                            // "[Save Config]"
                            ips200_show_string(0, 200, "Saved to Flash! (Sim)"); // 模拟保存
                        } else if (cur_item->name[1] == 'E') {
                            // "[EXECUTE GO!]"
                           // 一键发车！
                            ips200_show_string(0, 200, ">> DEPARTING! <<     ");
                        }
                    }
                }
            }
        }
        } // 【修复】闭合 if (!s_is_locked && key != KEY_NONE)
    } // 【修复】闭合 if (key != KEY_NONE)

// 3. 帧率限速 (300ms，按键触发时破除限速以保证跟手)
    static uint32_t last_draw_ms = 0;
    if (!force_refresh && (g_sys_ms - last_draw_ms < 300)) return;
    last_draw_ms = g_sys_ms;

    // 4. 执行渲染
    if (s_is_locked) {
        Draw_CoverPage(s_need_redraw); // 锁屏态下，只画封面，不画顶部状态栏
    } else {
        Draw_TopStatusBar(); // 全局状态栏
        
        switch (s_current_page) {
        case PAGE_DASHBOARD: 
            Draw_Dashboard(s_need_redraw); 
            break;
        case PAGE_TUNING:    
            // 纯静态菜单：仅在有按键操作或切页时才执行重绘，极大节省 SPI 开销
            if (force_refresh || s_need_redraw) 
                Draw_GenericMenu(s_tune_items, TUNE_MAX, s_need_redraw, "=== PID TUNING ==="); 
            break;
        case PAGE_NAV_CTRL:  
            // 纯静态菜单：仅在有按键操作或切页时才执行重绘
            if (force_refresh || s_need_redraw) 
                Draw_GenericMenu(s_nav_items, NAV_MAX, s_need_redraw, "=== NAV CONTROL ==="); 
            break;
      case PAGE_WAVE:      
            Draw_Scope(s_need_redraw);
            break;
        default:
            break; // 【修复】处理 PAGE_MAX，消除 -Wswitch 警告
        }
    } // 【修复】闭合 else 分支 (Draw_TopStatusBar 所在分支)
    
    s_need_redraw = 0;
}