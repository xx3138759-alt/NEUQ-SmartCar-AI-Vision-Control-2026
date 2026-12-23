#ifndef _DRIVER_MOTOR_H
#define _DRIVER_MOTOR_H

#include <stdint.h>

// 初始化电机 PWM 与方向控制
void Driver_Motor_Init(void);

// 设置 PWM (给 PID 用)
void Motor_Set_PWM(int16_t pwm_lf, int16_t pwm_rf, int16_t pwm_lb, int16_t pwm_rb);

#endif
