/**
  * @file    Driver_Motor.c
  * @brief   【底层电机驱动】硬件IO操作 (PWM与方向控制)
  */

#include "Driver_Motor.h"
#include "zf_common_headfile.h" 

// ===================================================================
// PWM 与方向引脚
// 【主板接口约定】H1 -> A驱动板(前)，H2 -> B驱动板(后)
// 说明：这里“CH1/CH2”是驱动板丝印意义的通道(1PWM/1DIR, 2PWM/2DIR)
// ===================================================================

// -------------------- H1(前 / A板) 提供两路PWM+DIR --------------------
// H1: D0/B9 与 D1/B10
#define H1_PWM_D0   PWM1_MODULE3_CHA_D0
#define H1_DIR_B9   B9
#define H1_PWM_D1   PWM1_MODULE3_CHB_D1
#define H1_DIR_B10  B10

// -------------------- H2(后 / B板) 提供两路PWM+DIR --------------------
#define H2_PWM_D2   PWM2_MODULE3_CHA_D2
#define H2_DIR_B28  B28
#define H2_PWM_D3   PWM2_MODULE3_CHB_D3
#define H2_DIR_B29  B29

// ===================================================================
// 【驱动板通道 -> 轮子】
// A板(前)：CH2 -> LF，CH1 -> RF
// B板(后)：CH1 -> LB，CH2 -> RB
// ===================================================================

// PWM 映射
#define MOTOR_LF_PWM_PIN   H1_PWM_D0   // A_CH2 -> LF（你接线时把D0/B9接到2PWM/2DIR）
#define MOTOR_RF_PWM_PIN   H1_PWM_D1   // A_CH1 -> RF（D1/B10接到1PWM/1DIR）
#define MOTOR_LB_PWM_PIN   H2_PWM_D3   // B_CH1 -> LB（D3/B29接到1PWM/1DIR）
#define MOTOR_RB_PWM_PIN   H2_PWM_D2   // B_CH2 -> RB（D2/B28接到2PWM/2DIR）

// DIR 映射
#define MOTOR_LF_DIR_PIN   H1_DIR_B9
#define MOTOR_RF_DIR_PIN   H1_DIR_B10
#define MOTOR_LB_DIR_PIN   H2_DIR_B29
#define MOTOR_RB_DIR_PIN   H2_DIR_B28

#define MOTOR_PWM_FREQ     17000

// 约定：+duty = 车前进方向
#define POL_LF   (+1)
#define POL_RF   (+1)
#define POL_LB   (-1)   // 后轮需要反一下
#define POL_RB   (-1)

// ===================================================================
// 函数实现
// ===================================================================

/**
 * @brief 电机 PWM 与方向控制初始化
 */
void Driver_Motor_Init(void)
{
    // 1. 初始化 PWM (初始占空比 0)
    pwm_init(MOTOR_LF_PWM_PIN, MOTOR_PWM_FREQ, 0);
    pwm_init(MOTOR_RF_PWM_PIN, MOTOR_PWM_FREQ, 0);
    pwm_init(MOTOR_LB_PWM_PIN, MOTOR_PWM_FREQ, 0);
    pwm_init(MOTOR_RB_PWM_PIN, MOTOR_PWM_FREQ, 0);

    // 2. 初始化 方向引脚 (初始低电平)
    // 【修正点】你的库函数需要4个参数：(引脚, 方向, 默认电平, 属性配置)
    // GPO_PUSH_PULL 表示推挽输出，适合驱动电机芯片引脚
    gpio_init(MOTOR_LF_DIR_PIN, GPO, 0, GPO_PUSH_PULL);
    gpio_init(MOTOR_RF_DIR_PIN, GPO, 0, GPO_PUSH_PULL);
    gpio_init(MOTOR_LB_DIR_PIN, GPO, 0, GPO_PUSH_PULL);
    gpio_init(MOTOR_RB_DIR_PIN, GPO, 0, GPO_PUSH_PULL);
}

/**
 * @brief 设置单个电机的 PWM 和方向
 */
static void Set_Single_Motor(pwm_channel_enum pwm_pin, gpio_pin_enum dir_pin, int16_t duty)
{
    // 1. 处理方向
    if (duty >= 0) 
    {
        // 【修正点】使用 gpio_set_level 替代 gpio_set，更安全
        gpio_set_level(dir_pin, 1); 
    } 
    else 
    {
        gpio_set_level(dir_pin, 0); 
        duty = -duty;
    }

    // 2. 限幅 (PWM_DUTY_MAX = 10000)
    if (duty > PWM_DUTY_MAX) duty = PWM_DUTY_MAX;

    // 3. 输出 PWM
    pwm_set_duty(pwm_pin, duty);
}


/**
 * @brief 统一设置四个电机的 PWM (被 App_Control 调用)
 */
void Motor_Set_PWM(int16_t pwm_lf, int16_t pwm_rf, int16_t pwm_lb, int16_t pwm_rb)
{
    Set_Single_Motor(MOTOR_LF_PWM_PIN, MOTOR_LF_DIR_PIN, pwm_lf*POL_LF);
    Set_Single_Motor(MOTOR_RF_PWM_PIN, MOTOR_RF_DIR_PIN, pwm_rf*POL_RF);
    Set_Single_Motor(MOTOR_LB_PWM_PIN, MOTOR_LB_DIR_PIN, pwm_lb*POL_LB);
    Set_Single_Motor(MOTOR_RB_PWM_PIN, MOTOR_RB_DIR_PIN, pwm_rb*POL_RB);
}

