#ifndef _APP_DIRECT_PWM_H_
#define _APP_DIRECT_PWM_H_

#include <stdint.h>

#define CONTROL_DIRECT_PWM_MAX        10000
#define CONTROL_DIRECT_PWM_DEFAULT_MS 3000u
#define CONTROL_DIRECT_PWM_MIN_MS     80u
#define CONTROL_DIRECT_PWM_MAX_MS     3000u

uint8_t Control_DirectPwmStart(int16_t pwm_lf,
                               int16_t pwm_rf,
                               int16_t pwm_lb,
                               int16_t pwm_rb,
                               uint16_t duration_ms);
void Control_DirectPwmStop(void);
uint8_t Control_DirectPwmIsActive(void);

// Called by the UART line parser after the first token has been upper-cased.
// Returns 1 for LATPULSE, L, R, or PSTOP (including malformed commands).
uint8_t App_DirectPwm_HandleCommand(char *obj, char *args);

#endif
