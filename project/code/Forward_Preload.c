#include "Forward_Preload.h"
#include "zf_common_headfile.h"

static volatile uint8_t s_forward_preload_enabled = 0;
static volatile int16_t s_forward_preload_pwm[4] = {0, 0, 0, 0};

static int16_t Forward_Preload_LimitPwm(int32_t pwm)
{
    if (pwm > FORWARD_PRELOAD_PWM_MAX) return FORWARD_PRELOAD_PWM_MAX;
    if (pwm < -FORWARD_PRELOAD_PWM_MAX) return -FORWARD_PRELOAD_PWM_MAX;
    return (int16_t)pwm;
}

void Forward_Preload_Init(void)
{
    __disable_irq();
    s_forward_preload_enabled = 0;
    s_forward_preload_pwm[0] = 0;
    s_forward_preload_pwm[1] = 0;
    s_forward_preload_pwm[2] = 0;
    s_forward_preload_pwm[3] = 0;
    __enable_irq();
}

void Forward_Preload_SetEnable(uint8_t enable)
{
    __disable_irq();
    s_forward_preload_enabled = enable ? 1u : 0u;
    __enable_irq();
}

uint8_t Forward_Preload_IsEnabled(void)
{
    uint8_t enabled;

    __disable_irq();
    enabled = s_forward_preload_enabled;
    __enable_irq();

    return enabled;
}

uint8_t Forward_Preload_Set(uint8_t wheel_mask, int16_t pwm)
{
    if ((wheel_mask == 0u) || ((wheel_mask & 0xF0u) != 0u)) return 0u;
    if ((pwm < 0) || (pwm > FORWARD_PRELOAD_PWM_MAX)) return 0u;

    __disable_irq();
    for (uint8_t i = 0u; i < 4u; i++)
    {
        if ((wheel_mask & (uint8_t)(1u << i)) != 0u)
        {
            s_forward_preload_pwm[i] = pwm;
        }
    }
    __enable_irq();

    return 1u;
}

void Forward_Preload_Get(Forward_Preload_Config_t *cfg)
{
    if (cfg == NULL) return;

    __disable_irq();
    cfg->enabled = s_forward_preload_enabled;
    cfg->lf = s_forward_preload_pwm[0];
    cfg->rf = s_forward_preload_pwm[1];
    cfg->lb = s_forward_preload_pwm[2];
    cfg->rb = s_forward_preload_pwm[3];
    __enable_irq();
}

void Forward_Preload_Apply(int16_t *pwm_lf,
                           int16_t *pwm_rf,
                           int16_t *pwm_lb,
                           int16_t *pwm_rb)
{
    uint8_t enabled;
    int16_t preload[4];

    if ((pwm_lf == NULL) || (pwm_rf == NULL) ||
        (pwm_lb == NULL) || (pwm_rb == NULL))
    {
        return;
    }

    __disable_irq();
    enabled = s_forward_preload_enabled;
    preload[0] = s_forward_preload_pwm[0];
    preload[1] = s_forward_preload_pwm[1];
    preload[2] = s_forward_preload_pwm[2];
    preload[3] = s_forward_preload_pwm[3];
    __enable_irq();

    if (!enabled) return;

    *pwm_lf = Forward_Preload_LimitPwm((int32_t)(*pwm_lf) + preload[0]);
    *pwm_rf = Forward_Preload_LimitPwm((int32_t)(*pwm_rf) + preload[1]);
    *pwm_lb = Forward_Preload_LimitPwm((int32_t)(*pwm_lb) + preload[2]);
    *pwm_rb = Forward_Preload_LimitPwm((int32_t)(*pwm_rb) + preload[3]);
}
