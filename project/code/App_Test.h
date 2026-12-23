#ifndef _APP_TEST_H_
#define _APP_TEST_H_

#include "zf_common_headfile.h"

// ==================== 航向漂移自动化测试模块 ====================
// 功能：在 2.7m x 1.9m 场地内自动跑预设路径，采集全程数据
// 路径设计：矩形顺/逆时针 + S型曲线 + 直线往返，覆盖所有运动模式
//
// 用法：
//   1. 小车放在场地左下角，车头朝 Y+ 方向
//   2. 发送 "SET 1 1" 校准位置
//   3. 发送 "TEST 5" 开始 5 圈测试 (约5分钟)
//   4. 发送 "TEST 0" 或 "STOP" 可随时终止

void App_Test_Init(void);
void App_Test_Start(uint8_t num_cycles);
void App_Test_Stop(void);
// Immediately release every test mode that can own wheel targets or motor PWM.
// Intended for normal motion commands that must take control in the same cycle.
void App_Test_StopAllMotorOverrides(void);
void App_Test_Update(void);               // 主循环中非阻塞调用
uint8_t App_Test_IsRunning(void);
uint8_t App_Test_GetPhase(void);          // 0=空闲, 1=矩形CW, 2=矩形CCW, 3=S曲线, 4=直线往返

// ==================== 单向侧移自动化测试 ====================
// ==================== 单向侧移自动化测试 ====================
typedef enum {
    LAT_DIR_LEFT = 0, // 对应地图 -X
    LAT_DIR_RIGHT     // 对应地图 +X
} LatTest_Dir_t;

// 增加 iterations 参数，不要写死
void App_Test_Lateral_Start(LatTest_Dir_t dir, int iterations);
void App_Test_Lateral_Update(void);

// ==================== Open-loop PWM -> real wheel speed capture ====================
typedef enum {
    FF_TEST_WHEEL_LF = 0,
    FF_TEST_WHEEL_RF = 1,
    FF_TEST_WHEEL_LB = 2,
    FF_TEST_WHEEL_RB = 3
} FF_TestWheel_t;

void App_Test_FF_Start(FF_TestWheel_t wheel, int16_t pwm_start, int16_t pwm_step, int16_t pwm_max);
void App_Test_FF_Stop(void);
void App_Test_FF_Update(void);
uint8_t App_Test_FF_IsRunning(void);

// ==================== Load-on-ground same-PWM feedforward capture ====================
void App_Test_LoadFF_Start(int16_t start_pwm, int16_t step_pwm, float max_speed_cm_s);
void App_Test_LoadFF_Stop(void);
void App_Test_LoadFF_Update(void);
uint8_t App_Test_LoadFF_IsRunning(void);

// ==================== Lateral load-on-ground open-loop feedforward capture ====================
void App_Test_LatLoadFF_StartLeft(int16_t start_pwm, int16_t step_pwm, float max_speed_cm_s);
void App_Test_LatLoadFF_StartRight(int16_t start_pwm, int16_t step_pwm, float max_speed_cm_s);
void App_Test_LatLoadFF_Stop(void);
void App_Test_LatLoadFF_Update(void);
uint8_t App_Test_LatLoadFF_IsRunning(void);

// ==================== Spin-in-place open-loop feedforward capture ====================
void App_Test_SpinFF_StartPos(int16_t start_pwm, int16_t step_pwm, float max_speed_cm_s);
void App_Test_SpinFF_StartNeg(int16_t start_pwm, int16_t step_pwm, float max_speed_cm_s);
void App_Test_SpinFF_Stop(void);
void App_Test_SpinFF_Update(void);
uint8_t App_Test_SpinFF_IsRunning(void);

// ==================== Closed-loop steady-state feedforward fitting ====================
typedef enum {
    LATSPDFIT_DIR_YL = 0,
    LATSPDFIT_DIR_YR,
    LATSPDFIT_DIR_VX_POS,
    LATSPDFIT_DIR_VX_NEG
} LatSpdFit_Dir_t;

void App_Test_LatSpdFit_Start(LatSpdFit_Dir_t dir,
                              float start_vy_cm_s,
                              float step_vy_cm_s,
                              float max_vy_cm_s);
void App_Test_LatSpdFit_Stop(void);
void App_Test_LatSpdFit_Update(void);
void App_Test_LatSpdFit_Get(void);
uint8_t App_Test_LatSpdFit_IsRunning(void);

typedef LatSpdFit_Dir_t SpdFit_Dir_t;

#define SPDFIT_DIR_YL      LATSPDFIT_DIR_YL
#define SPDFIT_DIR_YR      LATSPDFIT_DIR_YR
#define SPDFIT_DIR_VX_POS  LATSPDFIT_DIR_VX_POS
#define SPDFIT_DIR_VX_NEG  LATSPDFIT_DIR_VX_NEG

void App_Test_SpdFit_Start(SpdFit_Dir_t dir,
                           float start_speed_cm_s,
                           float step_speed_cm_s,
                           float max_speed_cm_s);
void App_Test_SpdFit_Stop(void);
void App_Test_SpdFit_Update(void);
void App_Test_SpdFit_Get(void);
uint8_t App_Test_SpdFit_IsRunning(void);

// ==================== Load-on-ground chassis launch dead-zone capture ====================
typedef enum {
    DZLOAD_DIR_VX_POS = 0,
    DZLOAD_DIR_VX_NEG,
    DZLOAD_DIR_VY_POS,
    DZLOAD_DIR_VY_NEG,
    DZLOAD_DIR_WZ_POS,
    DZLOAD_DIR_WZ_NEG
} DZLoad_Dir_t;

void App_Test_DZLoad_Start(DZLoad_Dir_t dir, int16_t start_pwm, int16_t step_pwm, int16_t max_pwm);
void App_Test_DZLoad_Stop(void);
void App_Test_DZLoad_Update(void);
uint8_t App_Test_DZLoad_IsRunning(void);


// ==================== Fixed PWM launch response capture ====================
void LaunchTest_Start(uint16_t test_id, int16_t pwm);
uint8_t LaunchTest_IsRunning(void);
void LaunchTest_Update_10ms(void);
void LaunchTest_FillLog(App_Log_Launch_Data_t *data);

#endif
