#ifndef _FORWARD_PRELOAD_H
#define _FORWARD_PRELOAD_H

#include <stdint.h>

#define FORWARD_PRELOAD_PWM_MAX 10000

typedef struct {
    uint8_t enabled;
    int16_t lf;
    int16_t rf;
    int16_t lb;
    int16_t rb;
} Forward_Preload_Config_t;

void Forward_Preload_Init(void);
void Forward_Preload_SetEnable(uint8_t enable);
uint8_t Forward_Preload_IsEnabled(void);
uint8_t Forward_Preload_Set(uint8_t wheel_mask, int16_t pwm);
void Forward_Preload_Get(Forward_Preload_Config_t *cfg);
void Forward_Preload_Apply(int16_t *pwm_lf,
                           int16_t *pwm_rf,
                           int16_t *pwm_lb,
                           int16_t *pwm_rb);

#endif
