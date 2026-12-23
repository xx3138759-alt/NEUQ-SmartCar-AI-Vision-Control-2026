#include "zf_common_headfile.h"
#include "App_DirectPwm.h"
#include "App_Control.h"
#include "App_Test.h"
#include "App_Test_Spd1.h"
#include "App_Action.h"
#include "App_Posture.h"
#include "Nav_Control.h"
#include "Driver_Uart.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

/* App_Control.h is legacy-encoded; keep the LATPULSE API declaration local. */
extern void Control_SetLatStartPulseEnable(uint8_t enable);
extern uint8_t Control_GetLatStartPulseEnable(void);

static char *DirectPwm_LTrimAscii(char *text)
{
    while (*text == ' ' || *text == '\t') text++;
    return text;
}

static void DirectPwm_UpperAsciiInPlace(char *text)
{
    while (text != NULL && *text != '\0')
    {
        if (*text >= 'a' && *text <= 'z')
        {
            *text = (char)(*text - ('a' - 'A'));
        }
        text++;
    }
}

static uint8_t DirectPwm_ParseLong(char **cursor, long *value)
{
    char *start;
    char *end;

    if (cursor == NULL || *cursor == NULL || value == NULL) return 0u;

    start = DirectPwm_LTrimAscii(*cursor);
    if (*start == '\0') return 0u;

    *value = strtol(start, &end, 10);
    if (end == start) return 0u;
    if (*end != '\0' && *end != ' ' && *end != '\t') return 0u;

    *cursor = end;
    return 1u;
}

static void DirectPwm_ManualTakeover(void)
{
    g_nav_mode_enabled = 0u;
    Nav_ForceReset();
    App_Action_Stop();
    App_Posture_Stop();
    App_Test_StopAllMotorOverrides();
    App_Test_Spd1_Stop();
    App_Test_Spd1_Clear_OPWM();
    Control_Suspend_PID(0u);
    Move_Stop();
    Chassis_SetYawFree();
    Chassis_ClearTarget();
}

static void DirectPwm_ReplyError(void)
{
    WirelessUart_WriteString("ERR\r\n");
}

uint8_t App_DirectPwm_HandleCommand(char *obj, char *args)
{
    uint8_t is_left;
    char *cursor;
    long value[5];
    uint8_t count = 0u;
    uint16_t duration_ms = CONTROL_DIRECT_PWM_DEFAULT_MS;
    int16_t pwm_lf;
    int16_t pwm_rf;
    int16_t pwm_lb;
    int16_t pwm_rb;
    char reply[128];

    if (obj == NULL) return 0u;

    /*
     * LATPULSE compares low-speed lateral starts with/without the static-
     * friction START_PWM. It defaults ON; OFF bypasses the pulse completely.
     */
    if (0 == strcmp(obj, "LATPULSE"))
    {
        cursor = DirectPwm_LTrimAscii((args != NULL) ? args : "");
        DirectPwm_UpperAsciiInPlace(cursor);

        if (0 == strcmp(cursor, "ON"))
        {
            Control_SetLatStartPulseEnable(1u);
            WirelessUart_WriteString("OK LATPULSE ON\r\n");
        }
        else if (0 == strcmp(cursor, "OFF"))
        {
            Control_SetLatStartPulseEnable(0u);
            WirelessUart_WriteString("OK LATPULSE OFF\r\n");
        }
        else if (0 == strcmp(cursor, "GET"))
        {
            WirelessUart_WriteString(Control_GetLatStartPulseEnable() ?
                                     "OK LATPULSE ON\r\n" :
                                     "OK LATPULSE OFF\r\n");
        }
        else
        {
            WirelessUart_WriteString("ERR LATPULSE\r\n");
        }
        return 1u;
    }

    if (0 == strcmp(obj, "PSTOP"))
    {
        cursor = DirectPwm_LTrimAscii((args != NULL) ? args : "");
        if (*cursor != '\0')
        {
            DirectPwm_ReplyError();
            return 1u;
        }

        Control_DirectPwmStop();
        WirelessUart_WriteString("OK PSTOP\r\n");
        return 1u;
    }

    if (0 == strcmp(obj, "L"))
    {
        is_left = 1u;
    }
    else if (0 == strcmp(obj, "R"))
    {
        is_left = 0u;
    }
    else
    {
        return 0u;
    }

    cursor = (args != NULL) ? args : "";
    while (count < 5u && DirectPwm_ParseLong(&cursor, &value[count]))
    {
        count++;
    }
    cursor = DirectPwm_LTrimAscii(cursor);

    if ((count != 4u && count != 5u) || *cursor != '\0')
    {
        DirectPwm_ReplyError();
        return 1u;
    }

    if (value[0] <= 0 || value[0] > CONTROL_DIRECT_PWM_MAX ||
        value[1] <= 0 || value[1] > CONTROL_DIRECT_PWM_MAX ||
        value[2] <= 0 || value[2] > CONTROL_DIRECT_PWM_MAX ||
        value[3] <= 0 || value[3] > CONTROL_DIRECT_PWM_MAX)
    {
        DirectPwm_ReplyError();
        return 1u;
    }

    if (count == 5u)
    {
        if (value[4] < CONTROL_DIRECT_PWM_MIN_MS ||
            value[4] > CONTROL_DIRECT_PWM_MAX_MS)
        {
            DirectPwm_ReplyError();
            return 1u;
        }
        duration_ms = (uint16_t)value[4];
    }

    if (is_left)
    {
        pwm_lf = (int16_t)-value[0];
        pwm_rf = (int16_t)+value[1];
        pwm_lb = (int16_t)+value[2];
        pwm_rb = (int16_t)-value[3];
    }
    else
    {
        pwm_lf = (int16_t)+value[0];
        pwm_rf = (int16_t)-value[1];
        pwm_lb = (int16_t)-value[2];
        pwm_rb = (int16_t)+value[3];
    }

    // 用途：测不同底盘运动方向下四轮的启动补偿 PWM。实验时先给四轮相同
    // PWM；若某些轮先动则适当削弱，若某些轮拖后或不动则适当增强，最终
    // 使四轮接近同时破静摩擦、车身正常起步，得到该方向可用的 START_PWM。
    DirectPwm_ManualTakeover();
    if (!Control_DirectPwmStart(pwm_lf, pwm_rf, pwm_lb, pwm_rb, duration_ms))
    {
        DirectPwm_ReplyError();
        return 1u;
    }

    sprintf(reply,
            "OK %c PWM LF=%d RF=%d LB=%d RB=%d MS=%u\r\n",
            is_left ? 'L' : 'R',
            (int)pwm_lf,
            (int)pwm_rf,
            (int)pwm_lb,
            (int)pwm_rb,
            (unsigned int)duration_ms);
    WirelessUart_WriteString(reply);
    return 1u;
}
