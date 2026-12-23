#include "App_Test_Spd1.h"
#include "App_Control.h"
#include "Driver_Motor.h"
#include "App_Debug.h"
#include <stdio.h>
#include <math.h>

static uint8_t s_opwm_manual_mode = 0;
static int16_t s_raw_pwm[4] = {0};

// === 闭环同步微速探测参数 ===
#define SPD1_TARGET_STEP     0.1f     // 目标速度每次增加 0.1 cm/s
#define SPD1_STEP_TIME_MS    50       // 每 50ms 提速一次
#define SPD1_SPEED_THRES     1.2f     // 破除静摩擦的抓拍速度 (cm/s)
#define SPD1_MAX_TARGET      15.0f    // 安全保护极限速度
#define SPD1_HOLD_TIME_MS    2000     // 发车后，闭环匀速维持时间 (ms)

typedef enum {
    SPD1_IDLE = 0,
    SPD1_RAMP_UP,           // 闭环匀加速，各自寻找静摩擦突破点
    SPD1_HOLD_MIN_SPD,      // 锁定最小发车速度，闭环匀速跑直线两秒
    SPD1_DONE
} spd1_state_t;

static spd1_state_t s_state = SPD1_IDLE;
static uint32_t s_last_time = 0;
static float s_test_target_spd = 0.0f;

static uint8_t s_captured[4] = {0};
static int16_t s_deadzone[4] = {0};

// ================== 手动 OPWM ==================
void App_Test_Spd1_Set_OPWM(uint8_t mask, float pwm_val) {
    App_Test_Spd1_Stop();   
    Chassis_ClearTarget();  
    Control_Suspend_PID(1); 
    s_opwm_manual_mode = 1;
    if (mask & 0x01) s_raw_pwm[0] = (int16_t)pwm_val;
    if (mask & 0x02) s_raw_pwm[1] = (int16_t)pwm_val;
    if (mask & 0x04) s_raw_pwm[2] = (int16_t)pwm_val;
    if (mask & 0x08) s_raw_pwm[3] = (int16_t)pwm_val;
}

void App_Test_Spd1_Clear_OPWM(void) {
    s_opwm_manual_mode = 0;
    Control_Suspend_PID(0); 
    for(int i=0; i<4; i++) s_raw_pwm[i] = 0;
    Motor_Set_PWM(0,0,0,0); 
}

// ================== 闭环自动化探测模块 ==================
void App_Test_Spd1_Start_Single(uint8_t wheel_idx)
{
    App_Test_Spd1_Clear_OPWM(); 
    
    // 强制切入纯轮速模式，屏蔽顶层运动学的干扰
    Control_SetMode(MODE_WHEEL); 
    // 【关键】必须确保 PID 是放开的，我们要依靠 PID 来克服摩擦力
    Control_Suspend_PID(0);      
    
    // 强制剥离旧的死区参数，还原纯净环境
    pid_lf.dead_zone = 0; pid_rf.dead_zone = 0;
    pid_lb.dead_zone = 0; pid_rb.dead_zone = 0;

    // 清空历史积分，防止起步抽搐
    pid_lf.output = 0; pid_rf.output = 0;
    pid_lb.output = 0; pid_rb.output = 0;
    
    s_captured[0] = s_captured[1] = s_captured[2] = s_captured[3] = 0;
    s_deadzone[0] = s_deadzone[1] = s_deadzone[2] = s_deadzone[3] = 0;
    s_test_target_spd = 0.0f;
    
    s_state = SPD1_RAMP_UP;
    s_last_time = g_sys_ms;
    
    Debug_Channel_Set(DBG_CH_DEADZONE, 1); 
    
    extern void WirelessUart_WriteString(const char *s);
    WirelessUart_WriteString("\r\n[TEST] Closed-Loop Ramping Started...\r\n");
}

void App_Test_Spd1_Stop(void)
{
    s_state = SPD1_IDLE;
    info_lf.target_speed = 0; info_rf.target_speed = 0;
    info_lb.target_speed = 0; info_rb.target_speed = 0;
    Motor_Set_PWM(0,0,0,0);
}

void App_Test_Spd1_Update(void)
{
    if (s_opwm_manual_mode) {
        Motor_Set_PWM(s_raw_pwm[0], s_raw_pwm[1], s_raw_pwm[2], s_raw_pwm[3]);
        info_lf.current_pwm = s_raw_pwm[0]; info_rf.current_pwm = s_raw_pwm[1];
        info_lb.current_pwm = s_raw_pwm[2]; info_rb.current_pwm = s_raw_pwm[3];
        return; 
    }

    if (s_state == SPD1_IDLE) return;

    uint32_t now = g_sys_ms;

    // ----------------------------------------------------
    // 阶段一：目标速度同步爬升，依靠 PID 各自寻找突破点
    // ----------------------------------------------------
    if (s_state == SPD1_RAMP_UP) 
    {
        if (now - s_last_time < SPD1_STEP_TIME_MS) return;
        s_last_time = now;

        Control_SetMode(MODE_WHEEL); // 持续锁定底层模式
        s_test_target_spd += SPD1_TARGET_STEP;

        // 四个轮子给定【完全相同】的目标速度，保证直行意图
        // info_lf.target_speed = s_test_target_spd;
        // info_rf.target_speed = s_test_target_spd;
        // info_lb.target_speed = s_test_target_spd;
        // info_rb.target_speed = s_test_target_spd;

        // 【后退】四轮全负
        // info_lf.target_speed = s_captured[0] ? -SPD1_SPEED_THRES : -s_test_target_spd;
        // info_rf.target_speed = s_captured[1] ? -SPD1_SPEED_THRES : -s_test_target_spd;
        // info_lb.target_speed = s_captured[2] ? -SPD1_SPEED_THRES : -s_test_target_spd;
        // info_rb.target_speed = s_captured[3] ? -SPD1_SPEED_THRES : -s_test_target_spd;


        // 【左移】LF负, RF正, LB正, RB负
        // info_lf.target_speed = s_captured[0] ? -SPD1_SPEED_THRES : -s_test_target_spd;
        // info_rf.target_speed = s_captured[1] ?  SPD1_SPEED_THRES :  s_test_target_spd;
        // info_lb.target_speed = s_captured[2] ?  SPD1_SPEED_THRES :  s_test_target_spd;
        // info_rb.target_speed = s_captured[3] ? -SPD1_SPEED_THRES : -s_test_target_spd;

        // 【右移】LF正, RF负, LB负, RB正
        info_lf.target_speed = s_captured[0] ?  SPD1_SPEED_THRES :  s_test_target_spd;
        info_rf.target_speed = s_captured[1] ? -SPD1_SPEED_THRES : -s_test_target_spd;
        info_lb.target_speed = s_captured[2] ? -SPD1_SPEED_THRES : -s_test_target_spd;
        info_rb.target_speed = s_captured[3] ?  SPD1_SPEED_THRES :  s_test_target_spd;

        // 瞬间抓拍：突破阈值的瞬间，抓下该轮当前的闭环 PWM
        if (!s_captured[0] && fabsf(info_lf.current_speed) > SPD1_SPEED_THRES) {
            s_deadzone[0] = (int16_t)info_lf.current_pwm; s_captured[0] = 1;
        }
        if (!s_captured[1] && fabsf(info_rf.current_speed) > SPD1_SPEED_THRES) {
            s_deadzone[1] = (int16_t)info_rf.current_pwm; s_captured[1] = 1;
        }
        if (!s_captured[2] && fabsf(info_lb.current_speed) > SPD1_SPEED_THRES) {
            s_deadzone[2] = (int16_t)info_lb.current_pwm; s_captured[2] = 1;
        }
        if (!s_captured[3] && fabsf(info_rb.current_speed) > SPD1_SPEED_THRES) {
            s_deadzone[3] = (int16_t)info_rb.current_pwm; s_captured[3] = 1;
        }

        // 四个轮子都成功发车！进入阶段二
        if (s_captured[0] && s_captured[1] && s_captured[2] && s_captured[3]) 
        {
            extern void WirelessUart_WriteString(const char *s);
            char msg[64];
            sprintf(msg, "\r\n[TEST] All Active! Holding %.1f cm/s for 2s...\r\n", s_test_target_spd);
            WirelessUart_WriteString(msg);
            
            s_state = SPD1_HOLD_MIN_SPD;
            s_last_time = now;
        }
        else if (s_test_target_spd > SPD1_MAX_TARGET) 
        {
            s_state = SPD1_DONE; // 超时保护
        }
    }
    // ----------------------------------------------------
    // 阶段二：锁定刚刚试探出的“最小发车速度”，闭环直行2秒
    // ----------------------------------------------------
    else if (s_state == SPD1_HOLD_MIN_SPD)
    {
        // 继续维持阶段一结束时的极低目标速度 (闭环状态，绝对走直线)
        // info_lf.target_speed = s_test_target_spd;
        // info_rf.target_speed = s_test_target_spd;
        // info_lb.target_speed = s_test_target_spd;
        // info_rb.target_speed = s_test_target_spd;

        // 【后退】四轮全负
        // info_lf.target_speed = s_captured[0] ? -SPD1_SPEED_THRES : -s_test_target_spd;
        // info_rf.target_speed = s_captured[1] ? -SPD1_SPEED_THRES : -s_test_target_spd;
        // info_lb.target_speed = s_captured[2] ? -SPD1_SPEED_THRES : -s_test_target_spd;
        // info_rb.target_speed = s_captured[3] ? -SPD1_SPEED_THRES : -s_test_target_spd;

        // 【左移】LF负, RF正, LB正, RB负
        // info_lf.target_speed = s_captured[0] ? -SPD1_SPEED_THRES : -s_test_target_spd;
        // info_rf.target_speed = s_captured[1] ?  SPD1_SPEED_THRES :  s_test_target_spd;
        // info_lb.target_speed = s_captured[2] ?  SPD1_SPEED_THRES :  s_test_target_spd;
        // info_rb.target_speed = s_captured[3] ? -SPD1_SPEED_THRES : -s_test_target_spd;

        // 【右移】LF正, RF负, LB负, RB正
        info_lf.target_speed = s_captured[0] ?  SPD1_SPEED_THRES :  s_test_target_spd;
        info_rf.target_speed = s_captured[1] ? -SPD1_SPEED_THRES : -s_test_target_spd;
        info_lb.target_speed = s_captured[2] ? -SPD1_SPEED_THRES : -s_test_target_spd;
        info_rb.target_speed = s_captured[3] ?  SPD1_SPEED_THRES :  s_test_target_spd;

        // 运行 2 秒后结束
        if (now - s_last_time > SPD1_HOLD_TIME_MS) {
            s_state = SPD1_DONE;
        }
    }
    // ----------------------------------------------------
    // 阶段三：停车并输出最终标定报告
    // ----------------------------------------------------
    else if (s_state == SPD1_DONE)
    {
        extern void WirelessUart_WriteString(const char *s);
        char report[256];
        sprintf(report, 
            "\r\n==================================\r\n"
            "   [RESULT] 完美物理死区与最低稳态速度\r\n"
            "==================================\r\n"
            " [静摩擦突破死区 (PWM)]\r\n"
            " LF: %d\r\n"
            " RF: %d\r\n"
            " LB: %d\r\n"
            " RB: %d\r\n"
            "----------------------------------\r\n"
            " [全车闭环最低平顺直行速度]\r\n"
            " Min_Speed : %.2f cm/s\r\n"
            "==================================\r\n", 
            s_deadzone[0], s_deadzone[1], s_deadzone[2], s_deadzone[3], s_test_target_spd);
        WirelessUart_WriteString(report);
        
        App_Test_Spd1_Stop(); // 刹车断电
    }
}