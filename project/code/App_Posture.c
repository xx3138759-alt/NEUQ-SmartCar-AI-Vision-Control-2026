#include "zf_common_headfile.h"
#include "App_IMU660RA.h"
#include "Driver_Uart.h"
#include "Logic_Stage2.h"

static Posture_Status_t s_posture_status = POSTURE_IDLE;
static float s_target_yaw = 0.0f;

static uint8_t App_Posture_IsStageScan(void)
{
    Game_Mode_t mode = Logic_Get_GameMode();
    return (mode == GAME_MODE_STAGE2 || mode == GAME_MODE_STAGE3) ? 1U : 0U;
}

static float Posture_WrapAngle360Deg(float angle_deg)
{
    while (angle_deg >= 360.0f) angle_deg -= 360.0f;
    while (angle_deg < 0.0f)    angle_deg += 360.0f;
    return angle_deg;
}

static float Posture_WrapAngleErrorDeg(float error_deg)
{
    while (error_deg > 180.0f)  error_deg -= 360.0f;
    while (error_deg < -180.0f) error_deg += 360.0f;
    return error_deg;
}

void App_Posture_Init(void) {
    s_posture_status = POSTURE_IDLE;
}

void App_Posture_Stop(void) {
    if (s_posture_status == POSTURE_TURNING) {
        Chassis_ClearTarget(); // 仅切断底盘控制，不影响其他
        s_posture_status = POSTURE_IDLE;
        if (!App_Posture_IsStageScan()) {
            WirelessUart_WriteString("[POSTURE] Observation Stopped by User.\r\n");
        }
    }
}

Posture_Status_t App_Posture_GetStatus(void) {
    return s_posture_status;
}

float App_Posture_GetTargetYawDeg(void) {
    return s_target_yaw;
}

// 核心函数：根据目标网格算出最优转身角度并下发底层
// 核心函数：根据明确的起终点算出最优转身角度
void App_Posture_LookAt_Grid(int car_x, int car_y, int tgt_x, int tgt_y) {
    // 【核心修复】：不再用 g_odom 去 roundf，直接使用传入的准确网格坐标，彻底避免四舍五入陷阱！

    float base_yaw = 0.0f;
    if (tgt_y > car_y)      base_yaw = 0.0f;    // 目标在正前 (+Y)
    else if (tgt_y < car_y) base_yaw = 180.0f;  // 目标在正后 (-Y)
    else if (tgt_x > car_x) base_yaw = -90.0f;  // 目标在正右 (+X)
    else if (tgt_x < car_x) base_yaw = 90.0f;   // 目标在正左 (-X)
    else {
        s_posture_status = POSTURE_DONE; // 起点终点重合，不需要转
        return;
    }

    float current_yaw = App_IMU660RA_GetYawDeg();
    float diff = Posture_WrapAngleErrorDeg(base_yaw - current_yaw);

    s_target_yaw = Posture_WrapAngle360Deg(current_yaw + diff);

    Chassis_SetYawTarget(s_target_yaw);
    s_posture_status = POSTURE_TURNING;

    if (!App_Posture_IsStageScan()) {
        char buf[256];
        snprintf(buf, sizeof(buf), "[POSE] C(%d,%d)->T(%d,%d) Yaw:%.1f\r\n",
                 car_x, car_y, tgt_x, tgt_y, s_target_yaw);
        WirelessUart_WriteString(buf);
    }
}

// 独立轮询机 (与抵近模块完全分离)
void App_Posture_Update(void) {
    if (s_posture_status == POSTURE_TURNING) {
        float current_yaw = App_IMU660RA_GetYawDeg();
        float yaw_err = Posture_WrapAngleErrorDeg(s_target_yaw - current_yaw);

        // 如果角度误差小于 2.0°，认为姿态调整完毕
        if (fabsf(yaw_err) < 2.0f) {
            Chassis_ClearTarget(); // 释放底层自旋闭环
            s_posture_status = POSTURE_DONE;
            if (!App_Posture_IsStageScan()) {
                WirelessUart_WriteString("[POSTURE] SUCCESS! Target Locked.\r\n");
            }
        }
    }
}
