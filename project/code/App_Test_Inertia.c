#include "App_Test_Inertia.h"
#include "App_Control.h"
#include "Driver_Motor.h"
#include <math.h>
#include <stdio.h>

extern volatile uint32_t g_sys_ms;
extern void WirelessUart_WriteString(const char *s);

// ========== 测试参数 ==========
#define INERTIA_HOLD_MS       500    // 到速后匀速保持 (ms)
#define INERTIA_COAST_WAIT_MS 800    // 断电后固定等待 (ms)——足够任何工况停下
#define INERTIA_RAMP_TIMEOUT  3000   // 爬速超时保护 (ms)
#define INERTIA_SPD_REACH_K   0.80f  // 达到目标的 80% 就算"到速"

typedef enum {
    IT_IDLE = 0,
    IT_RAMP,    // 闭环加速到目标
    IT_HOLD,    // 匀速保持
    IT_WAIT,    // 断电后惯性滑行
    IT_DONE,
} it_state_t;

static it_state_t s_state = IT_IDLE;
static Inertia_Dir_t s_dir = INERTIA_DIR_FORWARD;
static float s_target_spd = 0.0f;
static uint32_t s_phase_start_ms = 0;
static float s_odom_x_at_cut = 0.0f;
static float s_odom_y_at_cut = 0.0f;

// 按方向设底盘目标 (body frame)
static void set_chassis_for_dir(Inertia_Dir_t dir, float v)
{
    switch (dir) {
        case INERTIA_DIR_FORWARD:  Chassis_SetTarget( v,  0.0f, 0.0f); break;
        case INERTIA_DIR_BACKWARD: Chassis_SetTarget(-v,  0.0f, 0.0f); break;
        case INERTIA_DIR_LEFT:     Chassis_SetTarget( 0.0f,  v, 0.0f); break;
        case INERTIA_DIR_RIGHT:    Chassis_SetTarget( 0.0f, -v, 0.0f); break;
    }
}

// 读沿测试方向的位移分量 (cm)，正值=朝目标方向前进
static float axis_odom_delta(void)
{
    float dx = g_odom.x_cm - s_odom_x_at_cut;
    float dy = g_odom.y_cm - s_odom_y_at_cut;
    switch (s_dir) {
        case INERTIA_DIR_FORWARD:  return  dx;
        case INERTIA_DIR_BACKWARD: return -dx;
        case INERTIA_DIR_LEFT:     return  dy;
        case INERTIA_DIR_RIGHT:    return -dy;
    }
    return 0.0f;
}

// 底盘速度量级 (cm/s)，用四轮平均绝对值粗估
static float chassis_speed_magnitude(void)
{
    return (fabsf(info_lf.current_speed) + fabsf(info_rf.current_speed)
          + fabsf(info_lb.current_speed) + fabsf(info_rb.current_speed)) * 0.25f;
}

void App_Test_Inertia_Start(Inertia_Dir_t dir, float target_speed_cms)
{
    if (target_speed_cms <= 0.0f) return;

    s_dir = dir;
    s_target_spd = target_speed_cms;
    s_state = IT_RAMP;
    s_phase_start_ms = g_sys_ms;

    Control_Suspend_PID(0);               // 确保 PID 在工作
    set_chassis_for_dir(dir, s_target_spd);

    const char *name[] = {"FWD","BWD","LEFT","RIGHT"};
    char msg[96];
    sprintf(msg, "\r\n[INERTIA] Start dir=%s v=%.2f cm/s\r\n",
            name[dir], target_speed_cms);
    WirelessUart_WriteString(msg);
}

void App_Test_Inertia_Stop(void)
{
    s_state = IT_IDLE;
    Chassis_ClearTarget();
    Control_Suspend_PID(0);
    Motor_Set_PWM(0, 0, 0, 0);
}

void App_Test_Inertia_Update(void)
{
    if (s_state == IT_IDLE) return;

    uint32_t now = g_sys_ms;
    uint32_t elapsed = now - s_phase_start_ms;

    switch (s_state)
    {
    case IT_RAMP: {
        // 持续发布目标 (防止中途被其他模块覆盖)
        set_chassis_for_dir(s_dir, s_target_spd);

        if (chassis_speed_magnitude() >= s_target_spd * INERTIA_SPD_REACH_K) {
            s_state = IT_HOLD;
            s_phase_start_ms = now;
        }
        if (elapsed > INERTIA_RAMP_TIMEOUT) {
            WirelessUart_WriteString("[INERTIA] RAMP timeout, abort.\r\n");
            App_Test_Inertia_Stop();
        }
        break;
    }

    case IT_HOLD: {
        set_chassis_for_dir(s_dir, s_target_spd);
        if (elapsed >= INERTIA_HOLD_MS) {
            // === 瞬断动力 ===
            s_odom_x_at_cut = g_odom.x_cm;
            s_odom_y_at_cut = g_odom.y_cm;

            Control_Suspend_PID(1);        // PID 不再覆盖 PWM
            Motor_Set_PWM(0, 0, 0, 0);     // 四轮立即归零
            Chassis_ClearTarget();         // 目标也清掉 (保险)

            s_phase_start_ms = now;
            s_state = IT_WAIT;
        }
        break;
    }

    case IT_WAIT: {
        // 固定等 800ms 让车惯性释放完，不依赖速度检测，最鲁棒
        // 保险起见持续压 PWM=0 (防止某个周期被覆盖)
        Motor_Set_PWM(0, 0, 0, 0);

        if (elapsed >= INERTIA_COAST_WAIT_MS) {
            float coast = axis_odom_delta();
            float final_spd = chassis_speed_magnitude();

            char report[200];
            sprintf(report,
                "\r\n==== [INERTIA RESULT] ====\r\n"
                "  target v   : %.2f cm/s\r\n"
                "  coast dist : %+.2f cm\r\n"
                "  residual v : %.2f cm/s\r\n"
                "==========================\r\n",
                s_target_spd, coast, final_spd);
            WirelessUart_WriteString(report);

            s_state = IT_DONE;
        }
        break;
    }

    case IT_DONE:
        App_Test_Inertia_Stop();
        break;

    default: break;
    }
}