/**
  * @file    Driver_Uart.c
  * @brief   ���ײ�ͨ������ / ���ߵ���Э��㡿���𴮿��ֽ��շ�����ѭ�����н���������ȸ���
  *
  * @func    Uart_Send_Byte() : ���͵����ֽ�
  * @func    Uart_IRQHandler(): �����жϷ����� (�����ݴ���RingBuffer)
  *
  * @note    ���ļ����������ݰ����壡
  * �����������Ʋ� App_Protocol.c����ֹ�жϴ���ʱ�������
  *
  * ��ҪԼ����
  * 1) ISR ֻ���ֽ��� FIFO�������� isr.c �ѵ��� debug_interrupr_handler() �����ˣ�
  * 2) ���ļ�ֻ����ѭ�������������ж������ַ�������/printf ���ػ�
  */

#include "App_Debug.h"
#include "zf_common_headfile.h"
#include "App_Control.h"
#include "App_IMU660RA.h"
#include "Forward_Preload.h"
#include "App_Test_Spd1.h"
#include "App_DirectPwm.h"
#include "Fine_Adjust.h"
#include "Logic_RaceOrder.h"
#include "Vision_Request.h"
#include "zf_common_debug.h"

#include <string.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>

extern void Debug_FFDBG2_Start(uint8_t wheel, float scale);
extern void Debug_FFDBG2_StartAll(float scale);
extern void Debug_FFDBG2_Stop(void);
extern void Control_SpinSpd_Start(uint8_t dir, float speed_cm_s);
extern void Control_SpinSpd_Stop(void);
extern void Control_SpinSpd_Get(uint8_t *active,
                                uint8_t *dir,
                                float *speed_cm_s,
                                uint8_t *using_spin_ff);

#define DRIVER_UART_SPINSPD_DIR_CCW  0u
#define DRIVER_UART_SPINSPD_DIR_CW   1u
#define DRIVER_UART_DZLOAD_CMD_MAX_PWM 1500
#define VISION_UART_TX_MAX_LEN         32U
// ====================== �ɵ�������Χ������׶�Aȷ�ϣ� ======================
#define TUNE_KP_MIN        (0.0f)
#define TUNE_KI_MIN        (0.0f)
#define TUNE_KD_MIN        (0.0f)

#define TUNE_SPD_MIN       (-200.0f)
#define TUNE_SPD_MAX       (200.0f)

#define TUNE_MAXPWM_MIN    (0.0f)
#define TUNE_MAXPWM_MAX    (10000.0f)   // �� PWM_DUTY_MAX=10000 ����

// DEADPWM Լ����0 <= dead < max���ϸ�С�ڣ�
#define TUNE_DEAD_MIN      (0.0f)

#define TUNE_FF_MIN        (0.0f)
#define TUNE_FF_MAX        (10000.0f)

#define NAV_SPD_MIN    (0.0f)
#define NAV_SPD_MAX    (150.0f)   // NAVģʽ��ȫ����


// ====================== ����ƴ������ ======================
#define TUNE_LINE_BUF_MAX          (128)   // һ��������󳤶ȣ�����ֹ���ռ䣩
#define TUNE_RX_CHUNK              (64)    // ÿ�δ� FIFO �������ֽ�
#define TUNE_PROCESS_BUDGET_BYTES  (128)   // ÿ�� Poll ��ദ�������ֽڣ�������ѭ����̫�ã�

static char   s_line_buf[TUNE_LINE_BUF_MAX];
static uint16 s_line_len = 0;
static uint8  s_discard_mode = 0;          // ��������ģʽ��ֱ������ \n��
static uint8  s_overflow_pending = 0;      // �Ƿ���Ҫ������ \n ���һ�� LINE_TOO_LONG

uint8_t g_sim_vis_enable = 0;
int16_t g_sim_vis_angle = 0;
//=========λ�ñջ�-========
// [�� Driver_Uart.c �� parse_param ö�ٸ�������]

// Driver_Uart.c

// λ�û�����ö��
typedef enum {
    POS_PARAM_UNKNOWN = 0,
    POS_PARAM_KP,
    POS_PARAM_KI,
    POS_PARAM_KD,
    POS_PARAM_MAX,  // ����ٶ�
    POS_PARAM_TOL,  // ������ֵ
    POS_PARAM_WAIT, // ��������ͣ��פ��ʱ��
    POS_PARAM_MIN,  // MOV/NAV λ�û�����ٶ�
} pos_tune_param_t;

// ================== [����] ODOM �ںϲ���ö�� ==================
typedef enum {
    ODOM_PARAM_UNKNOWN = 0,
    ODOM_PARAM_KSTOP, // ͣ��ʱ�Ӿ�����ϵ��
    ODOM_PARAM_HR,
} odom_tune_param_t;

// ��������
static odom_tune_param_t parse_odom_param(const char *p)
{
    if (0 == strcmp(p, "KSTOP")) return ODOM_PARAM_KSTOP;
    if (0 == strcmp(p, "HR"))    return ODOM_PARAM_HR;    // [����]
    return ODOM_PARAM_UNKNOWN;
}

// ��������
static pos_tune_param_t parse_pos_param(const char *p)
{
    if (0 == strcmp(p, "KP"))  return POS_PARAM_KP;
    if (0 == strcmp(p, "KI"))  return POS_PARAM_KI;
    if (0 == strcmp(p, "KD"))  return POS_PARAM_KD;
    if (0 == strcmp(p, "MAX")) return POS_PARAM_MAX;
    if (0 == strcmp(p, "TOL")) return POS_PARAM_TOL;
    if (0 == strcmp(p, "WAIT"))return POS_PARAM_WAIT; // ������������ WAIT ָ��
    if (0 == strcmp(p, "MIN") || 0 == strcmp(p, "MINSPD")) return POS_PARAM_MIN;
    return POS_PARAM_UNKNOWN;
}

// Yaw-rate loop parameter enum
typedef enum {
    YRATE_PARAM_UNKNOWN = 0,
    YRATE_PARAM_KP,
    YRATE_PARAM_KI,
    YRATE_PARAM_KD,
    YRATE_PARAM_MAX,
    YRATE_PARAM_ILIM,
    YRATE_PARAM_DZ,
} yrate_tune_param_t;

static yrate_tune_param_t parse_yrate_param(const char *p, const char **canon_name)
{
    if (0 == strcmp(p, "KP"))   { if (canon_name) *canon_name = "KP";   return YRATE_PARAM_KP; }
    if (0 == strcmp(p, "KI"))   { if (canon_name) *canon_name = "KI";   return YRATE_PARAM_KI; }
    if (0 == strcmp(p, "KD"))   { if (canon_name) *canon_name = "KD";   return YRATE_PARAM_KD; }
    if (0 == strcmp(p, "MAX"))  { if (canon_name) *canon_name = "MAX";  return YRATE_PARAM_MAX; }
    if (0 == strcmp(p, "ILIM")) { if (canon_name) *canon_name = "ILIM"; return YRATE_PARAM_ILIM; }
    if (0 == strcmp(p, "DZ"))   { if (canon_name) *canon_name = "DZ";   return YRATE_PARAM_DZ; }
    return YRATE_PARAM_UNKNOWN;
}


// �� Driver_Uart.c ���޸���ռ�꣺

// ��ռ�꣺�յ��ֶ�ָ��ʱ�����׹ر�ȫ�ֵ�����ս���ֽ�����̬�۲⣡
#define NAV_MANUAL_TAKEOVER()  do { \
    Logic_RaceOrder_StopForManual(); \
    g_nav_mode_enabled = 0; \
    Nav_ForceReset(); \
    Move_Stop(); \
    App_Action_Stop(); \
    App_Posture_Stop(); \
} while (0)
#define CHASSIS_MANUAL_TAKEOVER()  do { \
    Logic_RaceOrder_StopForManual(); \
    g_nav_mode_enabled = 0; \
    Nav_ForceReset(); \
    App_Test_Spd1_Stop(); \
    App_Test_Spd1_Clear_OPWM(); \
    Control_Suspend_PID(0); \
    App_Action_Stop(); \
    App_Posture_Stop(); \
} while (0)
#define WHEEL_MANUAL_TAKEOVER()  do { \
    Logic_RaceOrder_StopForManual(); \
    g_nav_mode_enabled = 0; \
    Nav_ForceReset(); \
    Move_Stop(); \
    App_Action_Stop(); \
    App_Posture_Stop(); \
    App_Test_StopAllMotorOverrides(); \
    Control_Suspend_PID(0); \
} while (0)
//===========λ�ñջ�=================

void MyUART_init(void)
{
    /*UART4��ʼ��*/
    //UART4Ϊ��OA��λ��ͨ�ŵĴ���
    uart_init(UART_4, 921600, UART4_TX_C16, UART4_RX_C17);
    uart_rx_interrupt(UART_4, 1);                                     // ʹ�ܶ�Ӧ���ڽ����ж�

}

uint8_t VisionUart_Write(const uint8_t *data, uint32_t len)
{
    if (data == NULL || len == 0U || len > VISION_UART_TX_MAX_LEN) {
        return 0U;
    }

    uart_write_buffer(UART_4, data, len);
    return 1U;
}

// ====================== UART8 RX/TX ring (minimal, non-blocking) ======================
#define WUART8_RX_SZ   1024u   // ���� 2^n
#define WUART8_TX_SZ   4096u   // ���� 2^n

static volatile uint16_t s_rx_head = 0, s_rx_tail = 0;
static uint8_t s_rx_buf[WUART8_RX_SZ];
static volatile uint32_t s_rx_overflow = 0;

void WirelessUart_RxPushByte(uint8_t ch)
{
    uint16_t next = (uint16_t)((s_rx_head + 1u) & (WUART8_RX_SZ - 1u));
    if (next == s_rx_tail) { s_rx_overflow++; return; } // ���˾Ͷ�����������
    s_rx_buf[s_rx_head] = ch;
    s_rx_head = next;
}

static uint32_t WirelessUart_RxRead(uint8_t *dst, uint32_t max_len)
{
    uint32_t n = 0;
    while (n < max_len && s_rx_tail != s_rx_head)
    {
        dst[n++] = s_rx_buf[s_rx_tail];
        s_rx_tail = (uint16_t)((s_rx_tail + 1u) & (WUART8_RX_SZ - 1u));
    }
    return n;
}

static uint16_t s_tx_head = 0, s_tx_tail = 0;
static uint8_t s_tx_buf[WUART8_TX_SZ];
static volatile uint32_t s_tx_overflow = 0;
static volatile uint32_t s_tx_overflow_bytes = 0;

void WirelessUart_WriteString(const char *s)
{
    size_t length;
    uint16_t free_bytes;
    uint16_t head;
    size_t i;

    if (s == NULL) return;
    length = strlen(s);
    if (length == 0U) return;

    __disable_irq();
    free_bytes = (uint16_t)((s_tx_tail - s_tx_head - 1U) &
                            (WUART8_TX_SZ - 1U));
    if (length > (size_t)free_bytes) {
        s_tx_overflow++;
        s_tx_overflow_bytes += (uint32_t)length;
        __enable_irq();
        return;
    }

    head = s_tx_head;
    for (i = 0U; i < length; i++) {
        s_tx_buf[head] = (uint8_t)s[i];
        head = (uint16_t)((head + 1U) & (WUART8_TX_SZ - 1U));
    }
    s_tx_head = head;
    __enable_irq();
}

void WirelessUart_TxPushByte(uint8_t ch)
{
    // ������һ��ͷ��λ��
    uint16_t next = (uint16_t)((s_tx_head + 1u) & (WUART8_TX_SZ - 1u));
    // ������������˾Ͷ�������֤����������ѭ����
    if (next == s_tx_tail) { 
        s_tx_overflow++;
        s_tx_overflow_bytes++;
        return; 
    } 
    s_tx_buf[s_tx_head] = ch;
    s_tx_head = next;
}

void WirelessUart_GetOverflowStats(WirelessUart_OverflowStats_t *out)
{
    if (out == NULL) return;
    __disable_irq();
    out->rx_dropped_bytes = s_rx_overflow;
    out->tx_dropped_messages = s_tx_overflow;
    out->tx_dropped_bytes = s_tx_overflow_bytes;
    __enable_irq();
}

// budget_bytes��ÿ����ѭ����ೢ�Է��Ͷ����ֽڣ�����ռ��̫��
void WirelessUart_TxPoll(uint32_t budget_bytes)
{
    while (budget_bytes--)
    {
        if (s_tx_tail == s_tx_head) break; // ��
        if (!(LPUART_GetStatusFlags(LPUART8) & kLPUART_TxDataRegEmptyFlag)) break;

        LPUART_WriteByte(LPUART8, s_tx_buf[s_tx_tail]);
        s_tx_tail = (uint16_t)((s_tx_tail + 1u) & (WUART8_TX_SZ - 1u));
    }
}


// ====================== ���ߺ��� ======================
static void uart_reply_str(const char *s)
{
    WirelessUart_WriteString(s);   // ������
}

static void reply_err(const char *reason)
{
    char out[64];
    // �����ERR <REASON>\r\n
    sprintf(out, "ERR %s\r\n", (reason != NULL) ? reason : "UNKNOWN");
    uart_reply_str(out);
}

static void reply_ok(const char *obj, const char *param, float value)
{
    char out[80];
    // �����OK <OBJ> <PARAM>=<VALUE>\r\n
    sprintf(out, "OK %s %s=%.3f\r\n", obj, param, value);
    uart_reply_str(out);
}

static void reply_forward_preload_get(void)
{
    Forward_Preload_Config_t cfg;
    char out[128];

    Forward_Preload_Get(&cfg);
    sprintf(out, "OK FPRE EN=%u LF=%d RF=%d LB=%d RB=%d\r\n",
            cfg.enabled, cfg.lf, cfg.rf, cfg.lb, cfg.rb);
    uart_reply_str(out);
}
// ������ ASCII �Ŀո�/Tab������� UTF-8 �ֽ��� isspace ���²�ȷ����Ϊ��
static char *ltrim_ascii(char *s)
{
    while (*s == ' ' || *s == '\t') s++;
    return s;
}

static void rtrim_ascii_inplace(char *s)
{
    size_t n = strlen(s);
    while (n > 0)
    {
        char c = s[n - 1];
        if (c == ' ' || c == '\t' || c == '\r')
        {
            s[n - 1] = '\0';
            n--;
        }
        else break;
    }
}

// ASCII ת��д��ֻ���� a-z��
static void upper_ascii_inplace(char *s)
{
    for (; *s; s++)
    {
        if (*s >= 'a' && *s <= 'z') *s = (char)(*s - ('a' - 'A'));
    }
}

// ���ҷָ�����Ӣ��ð�� ':' �� UTF-8 ȫ��ð�� '��'(EF BC 9A)
// ���طָ���ָ�룬��ͨ�� delim_len ���طָ������ȣ�1 �� 3��
static char *find_colon(char *s, int *delim_len)
{
    for (char *p = s; *p; p++)
    {
        if (*p == ':')
        {
            if (delim_len) *delim_len = 1;
            return p;
        }

        // UTF-8 �� = 0xEF 0xBC 0x9A
        if ((unsigned char)p[0] == 0xEF &&
            (unsigned char)p[1] == 0xBC &&
            (unsigned char)p[2] == 0x9A)
        {
            if (delim_len) *delim_len = 3;
            return p;
        }
    }
    return NULL;
}

typedef enum
{
    PARAM_UNKNOWN = 0,
    PARAM_KP,
    PARAM_KI,
    PARAM_KD,
    PARAM_MAXPWM,
    PARAM_DEADPWM,
    PARAM_SPD,
    PARAM_KS,
    PARAM_KV,
    PARAM_KA,

} tune_param_t;

// ֧�ֱ�����MP->MAXPWM, DP->DEADPWM������������ϰ�ߣ�
static tune_param_t parse_param(const char *p, const char **canon_name)
{
    if (0 == strcmp(p, "KP"))      { if (canon_name) *canon_name = "KP";      return PARAM_KP; }
    if (0 == strcmp(p, "KI"))      { if (canon_name) *canon_name = "KI";      return PARAM_KI; }
    if (0 == strcmp(p, "KD"))      { if (canon_name) *canon_name = "KD";      return PARAM_KD; }
    if (0 == strcmp(p, "SPD"))     { if (canon_name) *canon_name = "SPD";     return PARAM_SPD; }
    if (0 == strcmp(p, "KS"))      { if (canon_name) *canon_name = "KS";      return PARAM_KS; }
    if (0 == strcmp(p, "KV"))      { if (canon_name) *canon_name = "KV";      return PARAM_KV; }
    if (0 == strcmp(p, "KA"))      { if (canon_name) *canon_name = "KA";      return PARAM_KA; }

    if (0 == strcmp(p, "MAXPWM") || 0 == strcmp(p, "MP"))
    { if (canon_name) *canon_name = "MAXPWM"; return PARAM_MAXPWM; }

    if (0 == strcmp(p, "DEADPWM") || 0 == strcmp(p, "DP"))
    { if (canon_name) *canon_name = "DEADPWM"; return PARAM_DEADPWM; }

    return PARAM_UNKNOWN;
}

// ====================== ���������̲���������ֻ���� OBJ=ALL�� ======================
typedef enum
{
    CHS_PARAM_UNKNOWN = 0,
    CHS_PARAM_VX,
    CHS_PARAM_VY,
    CHS_PARAM_WZ,       // W / WZ��ͳһ���� WZ����λ rad/s��
    CHS_PARAM_WDEG,     // deg/s ���룬�ڲ�ת rad/s������ WZ
    CHS_PARAM_VEC,      // VX,VY,WZ ����
    CHS_PARAM_CHSCLR,   // ���� VX/VY/WZ ������ CHASSIS
    CHS_PARAM_MAXWSPD,  // ������٣�cm/s��
    CHS_PARAM_RAMP,     // speed target ramp enable
    CHS_PARAM_TRN,      // ����ת��ָ�� (Turn)
    CHS_PARAM_YAW,      // ��ʽ yaw mode / ���ݾ���ת��
} chs_param_t;

static chs_param_t parse_chassis_param(const char *p, const char **canon_name)
{
    if (0 == strcmp(p, "VX"))      { if (canon_name) *canon_name = "VX";      return CHS_PARAM_VX; }
    if (0 == strcmp(p, "VY"))      { if (canon_name) *canon_name = "VY";      return CHS_PARAM_VY; }

    // W �� WZ ͬ�壺����ʾ rad/s ���룻����ͳһ�� WZ
    if (0 == strcmp(p, "W") || 0 == strcmp(p, "WZ"))
    { if (canon_name) *canon_name = "WZ"; return CHS_PARAM_WZ; }

    if (0 == strcmp(p, "WDEG"))
    { if (canon_name) *canon_name = "WZ"; return CHS_PARAM_WDEG; }

    if (0 == strcmp(p, "VEC"))
    { if (canon_name) *canon_name = "VEC"; return CHS_PARAM_VEC; }

    if (0 == strcmp(p, "CHSCLR"))
    { if (canon_name) *canon_name = "CHSCLR"; return CHS_PARAM_CHSCLR; }

    if (0 == strcmp(p, "MAXWSPD"))
    { if (canon_name) *canon_name = "MAXWSPD"; return CHS_PARAM_MAXWSPD; }

    if (0 == strcmp(p, "RAMP"))
    { if (canon_name) *canon_name = "RAMP"; return CHS_PARAM_RAMP; }

    if (0 == strcmp(p, "TRN"))
    { if (canon_name) *canon_name = "TRN"; return CHS_PARAM_TRN; }

    if (0 == strcmp(p, "YAW"))
    { if (canon_name) *canon_name = "YAW"; return CHS_PARAM_YAW; }

    return CHS_PARAM_UNKNOWN;
}

static const char *ltrim_ascii_const(const char *s)
{
    while (*s == ' ' || *s == '\t') s++;
    return s;
}

// �ϸ���� float������ǰ��ո񣬵������������ַ�
static int parse_float_strict(const char *s, float *out)
{
    if (!s || !out) return 0;

    s = ltrim_ascii_const(s);
    if (*s == '\0') return 0;

    char *endptr = NULL;
    float v = strtof(s, &endptr);
    if (endptr == s) return 0;

    endptr = (char *)ltrim_ascii_const(endptr);
    if (*endptr != '\0') return 0;

    if (isnan(v) || isinf(v)) return 0;

    *out = v;
    return 1;
}

// ���� "a, b, c" ���� float�����ŷָ����ɴ��ո�
static int parse_vec3(const char *s, float *a, float *b, float *c)
{
    if (!s || !a || !b || !c) return 0;

    const char *p = ltrim_ascii_const(s);
    if (*p == '\0') return 0;

    char *end = NULL;

    float v1 = strtof(p, &end);
    if (end == p || isnan(v1) || isinf(v1)) return 0;
    p = ltrim_ascii_const(end);
    if (*p != ',') return 0;
    p = ltrim_ascii_const(p + 1);

    float v2 = strtof(p, &end);
    if (end == p || isnan(v2) || isinf(v2)) return 0;
    p = ltrim_ascii_const(end);
    if (*p != ',') return 0;
    p = ltrim_ascii_const(p + 1);

    float v3 = strtof(p, &end);
    if (end == p || isnan(v3) || isinf(v3)) return 0;
    p = ltrim_ascii_const(end);
    if (*p != '\0') return 0;

    *a = v1; *b = v2; *c = v3;
    return 1;
}

static void reply_lateral_low_ff_scales(const char *command,
                                        Control_FF_Group_t group)
{
    char out[128];
    float lf = Control_GetLateralLowFeedForwardScale(group, CONTROL_WHEEL_LF);
    float rf = Control_GetLateralLowFeedForwardScale(group, CONTROL_WHEEL_RF);
    float lb = Control_GetLateralLowFeedForwardScale(group, CONTROL_WHEEL_LB);
    float rb = Control_GetLateralLowFeedForwardScale(group, CONTROL_WHEEL_RB);

    sprintf(out,
            "OK %s LF=%.2f RF=%.2f LB=%.2f RB=%.2f\r\n",
            command, lf, rf, lb, rb);
    uart_reply_str(out);
}

// ALL GET ׷�����������ģʽ + VX/VY/WZ + maxwspd +����ѡ������������Ŀ��
static void reply_get_chassis_append(void)
{
    float vx, vy, wz;
    float maxw = Chassis_GetMaxWheelSpeed();
    float vlf, vrf, vlb, vrb;

    Chassis_GetTarget(&vx, &vy, &wz);
    Chassis_GetLastWheelTarget(&vlf, &vrf, &vlb, &vrb);

    const char *mode_str = (Control_GetMode() == MODE_CHASSIS) ? "CHASSIS" : "WHEEL";

    char out[256];
    sprintf(out,
            "OK ALL MODE=%s VX=%.3f VY=%.3f WZ=%.3f WDEG=%.3f MAXWSPD=%.3f "
            "VLF=%.3f VRF=%.3f VLB=%.3f VRB=%.3f\r\n",
            mode_str,
            vx, vy, wz, wz * MECANUM_RAD2DEG,
            maxw,
            vlf, vrf, vlb, vrb);

    uart_reply_str(out);
    reply_lateral_low_ff_scales("YLFSCALE", CONTROL_FF_GROUP_Y_LEFT);
    reply_lateral_low_ff_scales("YRFSCALE", CONTROL_FF_GROUP_Y_RIGHT);
}


static const char *yaw_mode_to_str(Chassis_YawMode_t mode)
{
    switch (mode)
    {
        case CHASSIS_YAW_FREE: return "FREE";
        case CHASSIS_YAW_LOCK: return "LOCK";
        case CHASSIS_YAW_RATE: return "RATE";
        default: return "UNKNOWN";
    }
}

static void reply_get_yaw_mode(void)
{
    Chassis_YawMode_t mode = Chassis_GetYawMode();
    float target = Chassis_GetYawTarget();

    char out[96];
    sprintf(out, "OK ALL YAW MODE=%s TARGET=%.1f\r\n", yaw_mode_to_str(mode), target);
    uart_reply_str(out);
}

// YRATE GET output
static void reply_get_yrate(void)
{
    YawRate_PID_t pid;
    float target;
    float feedback;
    float final;
    float error;
    char out[220];

    Control_GetYawRatePid(&pid);
    Control_GetYawRateDebug(&target, &feedback, &final, &error);

    sprintf(out,
            "OK YRATE KP=%.6f KI=%.6f KD=%.6f MAX=%.6f ILIM=%.6f DZ=%.6f WT=%.6f WF=%.6f WO=%.6f ERR=%.6f\r\n",
            pid.Kp,
            pid.Ki,
            pid.Kd,
            pid.max_output,
            pid.integral_limit,
            pid.dead_zone,
            target,
            feedback,
            final,
            error);
    uart_reply_str(out);
}

static void reply_get_low_speed_pid(void)
{
    float seg0_kp;
    float seg0_ki;
    float seg0_kd;
    float seg1_kp;
    float seg1_ki;
    float seg1_kd;
    uint8_t seg;
    Control_SpeedPidMode_t mode;
    char out[192];

    Control_GetLowSpeedPidAllGains(&seg0_kp, &seg0_ki, &seg0_kd,
                                   &seg1_kp, &seg1_ki, &seg1_kd,
                                   &seg);
    mode = Control_GetSpeedPidMode();
    sprintf(out,
            "OK SPDLOW MODE=%s SEG=%u SEG0_KP=%.3f SEG0_KI=%.3f SEG0_KD=%.3f SEG1_KP=%.3f SEG1_KI=%.3f SEG1_KD=%.3f\r\n",
            (mode == CONTROL_SPEED_PID_MODE_AGGRESSIVE) ? "AGGR" : "SAFE",
            seg, seg0_kp, seg0_ki, seg0_kd, seg1_kp, seg1_ki, seg1_kd);
    uart_reply_str(out);
}

// Wheel mask: bit0=LF bit1=RF bit2=LB bit3=RB
static int parse_obj_mask(const char *obj, uint8 *mask, const char **canon_name)
{
    if (0 == strcmp(obj, "LF")) { if (mask) *mask = 0x01; if (canon_name) *canon_name = "LF"; return 1; }
    if (0 == strcmp(obj, "RF")) { if (mask) *mask = 0x02; if (canon_name) *canon_name = "RF"; return 1; }
    if (0 == strcmp(obj, "LB")) { if (mask) *mask = 0x04; if (canon_name) *canon_name = "LB"; return 1; }
    if (0 == strcmp(obj, "RB")) { if (mask) *mask = 0x08; if (canon_name) *canon_name = "RB"; return 1; }
    if (0 == strcmp(obj, "ALL")){ if (mask) *mask = 0x0F; if (canon_name) *canon_name = "ALL";return 1; }
    return 0;
}

static char *ff_next_token(char **cursor)
{
    char *start;
    char *p;

    if (cursor == NULL || *cursor == NULL) return NULL;

    p = ltrim_ascii(*cursor);
    if (*p == '\0')
    {
        *cursor = p;
        return NULL;
    }

    start = p;
    while (*p && *p != ' ' && *p != '\t') p++;
    if (*p != '\0')
    {
        *p = '\0';
        p++;
    }

    *cursor = p;
    return start;
}

static int parse_ff_group(const char *name,
                          Control_FF_Group_t *group,
                          const char **canon_name)
{
    if (0 == strcmp(name, "SPD"))
    {
        if (group) *group = CONTROL_FF_GROUP_SPD;
        if (canon_name) *canon_name = "SPD";
        return 1;
    }
    if (0 == strcmp(name, "YL"))
    {
        if (group) *group = CONTROL_FF_GROUP_Y_LEFT;
        if (canon_name) *canon_name = "YL";
        return 1;
    }
    if (0 == strcmp(name, "YR"))
    {
        if (group) *group = CONTROL_FF_GROUP_Y_RIGHT;
        if (canon_name) *canon_name = "YR";
        return 1;
    }
    if (0 == strcmp(name, "CCW"))
    {
        if (group) *group = CONTROL_FF_GROUP_W_CCW;
        if (canon_name) *canon_name = "CCW";
        return 1;
    }
    if (0 == strcmp(name, "CW"))
    {
        if (group) *group = CONTROL_FF_GROUP_W_CW;
        if (canon_name) *canon_name = "CW";
        return 1;
    }
    if (0 == strcmp(name, "XPL") || 0 == strcmp(name, "VXPL"))
    {
        if (group) *group = CONTROL_FF_GROUP_X_FORWARD_LOW;
        if (canon_name) *canon_name = "XPL";
        return 1;
    }
    if (0 == strcmp(name, "XML") || 0 == strcmp(name, "VXML"))
    {
        if (group) *group = CONTROL_FF_GROUP_X_BACKWARD_LOW;
        if (canon_name) *canon_name = "XML";
        return 1;
    }
    return 0;
}

static int parse_ff_param(const char *name,
                          Control_FF_Param_t *param,
                          const char **canon_name)
{
    if (0 == strcmp(name, "KS"))
    {
        if (param) *param = CONTROL_FF_PARAM_KS;
        if (canon_name) *canon_name = "KS";
        return 1;
    }
    if (0 == strcmp(name, "KV"))
    {
        if (param) *param = CONTROL_FF_PARAM_KV;
        if (canon_name) *canon_name = "KV";
        return 1;
    }
    if (0 == strcmp(name, "KA"))
    {
        if (param) *param = CONTROL_FF_PARAM_KA;
        if (canon_name) *canon_name = "KA";
        return 1;
    }
    return 0;
}

static const char *ff_wheel_name(int wheel)
{
    switch (wheel)
    {
        case CONTROL_WHEEL_LF: return "LF";
        case CONTROL_WHEEL_RF: return "RF";
        case CONTROL_WHEEL_LB: return "LB";
        case CONTROL_WHEEL_RB: return "RB";
        default:               return "UNKNOWN";
    }
}

static void reply_get_ff_group(Control_FF_Group_t group, const char *group_name)
{
    char out[112];

    for (int i = 0; i < 4; i++)
    {
        float ks = 0.0f;
        float kv = 0.0f;
        float ka = 0.0f;

        if (!Control_GetFeedForwardParam(group,
                                         (Control_WheelIndex_t)i,
                                         &ks,
                                         &kv,
                                         &ka))
        {
            continue;
        }

        if (group == CONTROL_FF_GROUP_SPD)
        {
            sprintf(out,
                    "OK FF %s %s KS=%.3f KV=%.3f KA=%.3f\r\n",
                    group_name,
                    ff_wheel_name(i),
                    ks,
                    kv,
                    ka);
        }
        else
        {
            sprintf(out,
                    "OK FF %s %s KS=%.3f KV=%.3f\r\n",
                    group_name,
                    ff_wheel_name(i),
                    ks,
                    kv);
        }
        uart_reply_str(out);
    }
}

static void reply_get_all_ff(void)
{
    reply_get_ff_group(CONTROL_FF_GROUP_SPD, "SPD");
    reply_get_ff_group(CONTROL_FF_GROUP_Y_LEFT, "YL");
    reply_get_ff_group(CONTROL_FF_GROUP_Y_RIGHT, "YR");
    reply_get_ff_group(CONTROL_FF_GROUP_W_CCW, "CCW");
    reply_get_ff_group(CONTROL_FF_GROUP_W_CW, "CW");
    reply_get_ff_group(CONTROL_FF_GROUP_X_FORWARD_LOW, "XPL");
    reply_get_ff_group(CONTROL_FF_GROUP_X_BACKWARD_LOW, "XML");
}

static void handle_ff_command(char *args)
{
    char *cursor = args;
    char *group_token = ff_next_token(&cursor);
    char *wheel_token;
    char *param_text;
    char *value_text;
    char *colon;
    int delim_len = 0;
    Control_FF_Group_t group;
    Control_FF_Param_t param;
    const char *group_name = NULL;
    const char *wheel_name = NULL;
    const char *param_name = NULL;
    uint8 mask = 0u;
    float value = 0.0f;

    if (group_token == NULL)
    {
        reply_err("BAD_FORMAT");
        return;
    }

    upper_ascii_inplace(group_token);
    if (0 == strcmp(group_token, "GET"))
    {
        if (ff_next_token(&cursor) != NULL)
        {
            reply_err("BAD_FORMAT");
            return;
        }
        reply_get_all_ff();
        return;
    }

    if (!parse_ff_group(group_token, &group, &group_name))
    {
        reply_err("BAD_GROUP");
        return;
    }

    wheel_token = ff_next_token(&cursor);
    if (wheel_token == NULL)
    {
        reply_err("BAD_FORMAT");
        return;
    }

    upper_ascii_inplace(wheel_token);
    if (0 == strcmp(wheel_token, "GET"))
    {
        if (ff_next_token(&cursor) != NULL)
        {
            reply_err("BAD_FORMAT");
            return;
        }
        reply_get_ff_group(group, group_name);
        return;
    }

    if (!parse_obj_mask(wheel_token, &mask, &wheel_name))
    {
        reply_err("BAD_WHEEL");
        return;
    }

    param_text = ltrim_ascii(cursor);
    colon = find_colon(param_text, &delim_len);
    if (colon == NULL)
    {
        reply_err("BAD_FORMAT");
        return;
    }

    *colon = '\0';
    rtrim_ascii_inplace(param_text);
    upper_ascii_inplace(param_text);
    if (!parse_ff_param(param_text, &param, &param_name))
    {
        reply_err("BAD_PARAM");
        return;
    }

    if (group != CONTROL_FF_GROUP_SPD && param == CONTROL_FF_PARAM_KA)
    {
        reply_err("BAD_PARAM");
        return;
    }

    value_text = ltrim_ascii(colon + delim_len);
    if (!parse_float_strict(value_text, &value))
    {
        reply_err("BAD_FORMAT");
        return;
    }

    if (value < TUNE_FF_MIN || value > TUNE_FF_MAX)
    {
        reply_err("OUT_OF_RANGE");
        return;
    }

    for (int i = 0; i < 4; i++)
    {
        if ((mask & (1u << i)) == 0u) continue;
        if (!Control_SetFeedForwardParam(group,
                                         (Control_WheelIndex_t)i,
                                         param,
                                         value))
        {
            reply_err("BAD_PARAM");
            return;
        }
    }

    {
        char out[96];
        sprintf(out,
                "OK FF %s %s %s=%.3f\r\n",
                group_name,
                wheel_name,
                param_name,
                value);
        uart_reply_str(out);
    }
}

static Speed_PID_t *pid_by_idx(int idx)
{
    switch (idx)
    {
        case 0: return &pid_lf;
        case 1: return &pid_rf;
        case 2: return &pid_lb;
        case 3: return &pid_rb;
        default: return NULL;
    }
}

static Motor_Info_t *info_by_idx(int idx)
{
    switch (idx)
    {
        case 0: return &info_lf;
        case 1: return &info_rf;
        case 2: return &info_lb;
        case 3: return &info_rb;
        default: return NULL;
    }
}

// �� mask ָ��������������ȫ��У�飬��ͳһд�롱����֤ ALL ԭ����
static int apply_param_atomic(uint8 mask, tune_param_t param, float value)
{
    // 1) ��ֵ��ΧУ��
    switch (param)
    {
        case PARAM_KP:
            if (value < TUNE_KP_MIN) return 0;
            break;
        case PARAM_KI:
            if (value < TUNE_KI_MIN) return 0;
            break;
        case PARAM_KD:
            if (value < TUNE_KD_MIN) return 0;
            break;
        case PARAM_SPD:
            if (value < TUNE_SPD_MIN || value > TUNE_SPD_MAX) return 0;
            break;
        case PARAM_MAXPWM:
            if (value < TUNE_MAXPWM_MIN || value > TUNE_MAXPWM_MAX) return 0;
            break;
        case PARAM_DEADPWM:
            if (value < TUNE_DEAD_MIN) return 0;
            break;
        case PARAM_KS:
        case PARAM_KV:
        case PARAM_KA:
            if (isnan(value) || isinf(value) || value < TUNE_FF_MIN || value > TUNE_FF_MAX) return 0;
            break;
        default:
            return 0;
    }

    if (param == PARAM_KS || param == PARAM_KV || param == PARAM_KA)
    {
        Control_SpeedFeedForwardParam_t ff_param = CONTROL_SPEED_FF_PARAM_KS;

        if (param == PARAM_KV) ff_param = CONTROL_SPEED_FF_PARAM_KV;
        else if (param == PARAM_KA) ff_param = CONTROL_SPEED_FF_PARAM_KA;

        for (int i = 0; i < 4; i++)
        {
            if ((mask & (1u << i)) == 0) continue;
            if (!Control_SetSpeedFeedForwardParam((Control_WheelIndex_t)i, ff_param, value)) return 0;
        }
        return 1;
    }

    // 2) ����Լ��У�飺DEADPWM < MAXPWM
    //    - ���� MAXPWM��Ҫ�󡰵�ǰ dead_zone < �� max��
    //    - ���� DEADPWM��Ҫ���� dead < ��ǰ max_output��
    for (int i = 0; i < 4; i++)
    {
        if ((mask & (1u << i)) == 0) continue;
        Speed_PID_t *pid = pid_by_idx(i);
        if (pid == NULL) return 0;

        if (param == PARAM_MAXPWM)
        {
            if (!(pid->dead_zone < value)) return 0;     // dead < new max
        }
        else if (param == PARAM_DEADPWM)
        {
            if (!(value < pid->max_output)) return 0;     // new dead < max
        }
    }

    // 3) ȫ��У��ͨ����ͳһд�루������Ч����һ�� Speed_Loop_Update ����ʹ�ã�
    for (int i = 0; i < 4; i++)
    {
        if ((mask & (1u << i)) == 0) continue;

        Speed_PID_t *pid = pid_by_idx(i);
        Motor_Info_t *info = info_by_idx(i);
        if (pid == NULL || info == NULL) continue;

        switch (param)
        {
            case PARAM_KP:     pid->Kp = value; break;
            case PARAM_KI:     pid->Ki = value; break;
            case PARAM_KD:     pid->Kd = value; break;
            case PARAM_MAXPWM: pid->max_output = value; break;
            case PARAM_DEADPWM:pid->dead_zone  = value; break;
            case PARAM_SPD:    info->target_speed = value; break;
            default: break;
        }
    }
    return 1;
}

// ��ӡָ�����ӣ�mask����ǰ�ɵ�������KP/KI/KD/MAXPWM/DEADPWM/SPD
static void reply_get(uint8 mask)
{
    char out[220];

    for (int i = 0; i < 4; i++)
    {
        if ((mask & (1u << i)) == 0) continue;

        const char *wheel = "UNK";
        Speed_PID_t *pid = pid_by_idx(i);
        Motor_Info_t *info = info_by_idx(i);
        float ff_ks = 0.0f;
        float ff_kv = 0.0f;
        float ff_ka = 0.0f;

        if (pid == NULL || info == NULL) continue;
        if (!Control_GetSpeedFeedForward((Control_WheelIndex_t)i, &ff_ks, &ff_kv, &ff_ka)) continue;

        switch (i)
        {
            case 0: wheel = "LF"; break;
            case 1: wheel = "RF"; break;
            case 2: wheel = "LB"; break;
            case 3: wheel = "RB"; break;
            default: break;
        }

        // һ��һ�У�VOFA+ ��ʾ������
        // ע�⣺MAXPWM/DEADPWM ��Ȼ����ܵ� int �ã�������ͳһ�� float ��� 3 λС��
        sprintf(out,
                "OK %s KP=%.3f KI=%.3f KD=%.3f MAXPWM=%.3f DEADPWM=%.3f SPD=%.3f KS=%.3f KV=%.3f KA=%.3f\r\n",
                wheel,
                pid->Kp, pid->Ki, pid->Kd,
                pid->max_output, pid->dead_zone,
                info->target_speed,
                ff_ks, ff_kv, ff_ka);

        uart_reply_str(out);
    }

        // ����� ALL GET����ԭ�� 4 �����������׷�� 1 �е�����Ϣ�������Ҿ��ֶ�˳��
    if (mask == 0x0F)
    {
        reply_get_chassis_append();
    }

}



// ====================== NAV ָ���С���룺NAV ON/OFF/SPD�� ======================
// ֧�֣�
// 1) NAV ON / NAV:ON / NAV 1 / NAV:1
// 2) NAV OFF / NAV:OFF / NAV 0 / NAV:0
// 3) NAV SPD:20 / NAV:SPD:20 / NAV SPD 20 / NAV SPD:20
// ˵����
// - NAV OFF ������ͣ����Nav_ForceExit -> Chassis_ClearTarget��
// - NAV SPD ��λ cm/s��ֻӰ�쵼������Ӱ���ֶ� VX/VY/SPD





// ====================== �н�����<OBJ> <PARAM>:<VALUE> ======================
static uint8_t handle_visual_judge_args(char *args)
{
    int row = -1;
    int col = -1;
    char extra = '\0';
    size_t len;

    if (args == NULL) return 0U;
    args = ltrim_ascii(args);
    rtrim_ascii_inplace(args);
    len = strlen(args);

    if (sscanf(args, "%d %d %c", &row, &col, &extra) != 2) {
        if (len == 4U &&
            args[0] >= '0' && args[0] <= '9' &&
            args[1] >= '0' && args[1] <= '9' &&
            args[2] >= '0' && args[2] <= '9' &&
            args[3] >= '0' && args[3] <= '9') {
            row = (args[0] - '0') * 10 + (args[1] - '0');
            col = (args[2] - '0') * 10 + (args[3] - '0');
        } else {
            WirelessUart_WriteString(
                "[微调判定] 用法：FA JUDGE 02 05、FA JUDGE 0205 或 判断目标格0205\r\n");
            return 0U;
        }
    }
    return FineAdjust_StartVisionJudge(row, col);
}

static const char *fmove_state_text(FineMove_State_t state)
{
    switch (state)
    {
        case FINE_MOVE_STATE_MOVING:
            return "MOVING";

        case FINE_MOVE_STATE_DONE:
            return "DONE";

        case FINE_MOVE_STATE_FAILED:
            return "FAILED";

        case FINE_MOVE_STATE_IDLE:
        default:
            return "IDLE";
    }
}

static const char *fmove_owner_text(FineMove_Owner_t owner)
{
    switch (owner)
    {
        case FINE_MOVE_OWNER_UART_DEBUG:
            return "UART";

        case FINE_MOVE_OWNER_NAV:
            return "NAV";

        case FINE_MOVE_OWNER_RETURN_HOME:
            return "RETURN_HOME";

        case FINE_MOVE_OWNER_RACE_0205:
            return "RACE_0205";

        case FINE_MOVE_OWNER_NONE:
        default:
            return "NONE";
    }
}

static const char *fmove_fail_text(FineMove_FailReason_t reason)
{
    switch (reason)
    {
        case FINE_MOVE_FAIL_CANCELLED:
            return "CANCELLED";

        case FINE_MOVE_FAIL_TIMEOUT:
            return "TIMEOUT";

        case FINE_MOVE_FAIL_POSITION_INACTIVE:
            return "POSITION_INACTIVE";

        case FINE_MOVE_FAIL_TARGET_OVERRIDDEN:
            return "TARGET_OVERRIDDEN";

        case FINE_MOVE_FAIL_RUNTIME_INVALID:
            return "RUNTIME_INVALID";

        case FINE_MOVE_FAIL_NONE:
        default:
            return "NONE";
    }
}

static const char *fmove_start_text(FineMove_StartResult_t result)
{
    switch (result)
    {
        case FINE_MOVE_START_ACCEPTED:
            return "ACCEPTED";

        case FINE_MOVE_START_BUSY:
            return "BUSY";

        case FINE_MOVE_START_BAD_OWNER:
            return "BAD_OWNER";

        case FINE_MOVE_START_BAD_COMMAND:
            return "BAD_COMMAND";

        case FINE_MOVE_START_BAD_TARGET:
            return "BAD_TARGET";

        case FINE_MOVE_START_BAD_OFFSET:
            return "BAD_OFFSET";

        case FINE_MOVE_START_OFFSET_TOO_LARGE:
            return "OFFSET_TOO_LARGE";

        case FINE_MOVE_START_IMU_NOT_READY:
            return "IMU_NOT_READY";

        case FINE_MOVE_START_REJECTED:
        default:
            return "REJECTED";
    }
}

static void fmove_print_status(void)
{
    FineMove_Snapshot_t snapshot;
    char line[224];

    if (!FineMove_GetSnapshot(&snapshot))
    {
        uart_reply_str("ERR FMOVE SNAPSHOT\r\n");
        return;
    }

    snprintf(line,
             sizeof(line),
             "FMOVE STATUS state=%s owner=%s fail=%s "
             "cell=(%02u,%02u) elapsed=%lums\r\n",
             fmove_state_text(snapshot.state),
             fmove_owner_text(snapshot.owner),
             fmove_fail_text(snapshot.fail_reason),
             (unsigned int)snapshot.target_row,
             (unsigned int)snapshot.target_col,
             (unsigned long)snapshot.elapsed_ms);

    uart_reply_str(line);

    snprintf(line,
             sizeof(line),
             "FMOVE CMD delta=(%+.2f,%+.2f) yaw=%.2fdeg\r\n",
             snapshot.requested_dx_cm,
             snapshot.requested_dy_cm,
             snapshot.locked_yaw_deg);

    uart_reply_str(line);

    snprintf(line,
             sizeof(line),
             "FMOVE ODOM start=(%.2f,%.2f) "
             "target=(%.2f,%.2f) now=(%.2f,%.2f) "
             "remain=%.2fcm\r\n",
             snapshot.start_odom_x_cm,
             snapshot.start_odom_y_cm,
             snapshot.target_odom_x_cm,
             snapshot.target_odom_y_cm,
             snapshot.current_odom_x_cm,
             snapshot.current_odom_y_cm,
             snapshot.remaining_odom_error_cm);

    uart_reply_str(line);
}

static void fmove_print_result(void)
{
    FineMove_Result_t result;
    FineMove_State_t state;
    FineMove_Owner_t owner;
    char line[224];

    state = FineMove_GetState();
    owner = FineMove_GetOwner();

    if (state != FINE_MOVE_STATE_DONE &&
        state != FINE_MOVE_STATE_FAILED)
    {
        snprintf(line,
                 sizeof(line),
                 "ERR FMOVE RESULT_NOT_READY "
                 "state=%s owner=%s\r\n",
                 fmove_state_text(state),
                 fmove_owner_text(owner));

        uart_reply_str(line);
        return;
    }

    /*
     * 串口只能领取串口自己启动的任务结果。
     * 不能领取NAV、返航或比赛流程的结果。
     */
    if (owner != FINE_MOVE_OWNER_UART_DEBUG)
    {
        snprintf(line,
                 sizeof(line),
                 "ERR FMOVE OWNER_MISMATCH owner=%s\r\n",
                 fmove_owner_text(owner));

        uart_reply_str(line);
        return;
    }

    if (!FineMove_TakeResult(
            FINE_MOVE_OWNER_UART_DEBUG,
            &result))
    {
        uart_reply_str("ERR FMOVE TAKE_RESULT\r\n");
        return;
    }

    snprintf(line,
             sizeof(line),
             "FMOVE RESULT success=%u fail=%s "
             "cell=(%02u,%02u) elapsed=%lums\r\n",
             (unsigned int)result.success,
             fmove_fail_text(result.fail_reason),
             (unsigned int)result.target_row,
             (unsigned int)result.target_col,
             (unsigned long)result.elapsed_ms);

    uart_reply_str(line);

    snprintf(line,
             sizeof(line),
             "FMOVE MOVE requested=(%+.2f,%+.2f) "
             "actual=(%+.2f,%+.2f) remain=%.2fcm\r\n",
             result.requested_dx_cm,
             result.requested_dy_cm,
             result.actual_dx_cm,
             result.actual_dy_cm,
             result.remaining_odom_error_cm);

    uart_reply_str(line);

    snprintf(line,
             sizeof(line),
             "FMOVE FINAL start=(%.2f,%.2f) "
             "target=(%.2f,%.2f) final=(%.2f,%.2f) "
             "yaw=%.2fdeg\r\n",
             result.start_odom_x_cm,
             result.start_odom_y_cm,
             result.target_odom_x_cm,
             result.target_odom_y_cm,
             result.final_odom_x_cm,
             result.final_odom_y_cm,
             result.locked_yaw_deg);

    uart_reply_str(line);
}

static void handle_fmove_command(char *args)
{
    char action[16] = {0};
    int used = 0;
    char *tail;
    FineMove_State_t state;

    args = ltrim_ascii(args);
    rtrim_ascii_inplace(args);

    if (sscanf(args, "%15s%n", action, &used) != 1)
    {
        uart_reply_str(
            "ERR FMOVE USAGE: "
            "FMOVE START row col dx dy | "
            "STATUS | RESULT | STOP\r\n");

        return;
    }

    upper_ascii_inplace(action);
    tail = ltrim_ascii(args + used);

    /*
     * FMOVE STATUS
     */
    if (0 == strcmp(action, "STATUS") ||
        0 == strcmp(action, "GET"))
    {
        if (*tail != '\0')
        {
            reply_err("BAD_PARAM");
            return;
        }

        fmove_print_status();
        return;
    }

    /*
     * FMOVE RESULT
     */
    if (0 == strcmp(action, "RESULT"))
    {
        if (*tail != '\0')
        {
            reply_err("BAD_PARAM");
            return;
        }

        fmove_print_result();
        return;
    }

    /*
     * FMOVE STOP
     *
     * 只能停止UART自己启动的控制微调。
     */
    if (0 == strcmp(action, "STOP") ||
        0 == strcmp(action, "OFF"))
    {
        if (*tail != '\0')
        {
            reply_err("BAD_PARAM");
            return;
        }

        state = FineMove_GetState();

        if (FineMove_GetOwner() !=
            FINE_MOVE_OWNER_UART_DEBUG)
        {
            uart_reply_str(
                "ERR FMOVE OWNER_MISMATCH\r\n");

            return;
        }

        if (state != FINE_MOVE_STATE_MOVING)
        {
            uart_reply_str(
                "ERR FMOVE NOT_MOVING\r\n");

            return;
        }

        if (!FineMove_Cancel(
                FINE_MOVE_OWNER_UART_DEBUG))
        {
            uart_reply_str(
                "ERR FMOVE CANCEL\r\n");

            return;
        }

        uart_reply_str(
            "OK FMOVE CANCELLED; "
            "use FMOVE RESULT\r\n");

        return;
    }

    /*
     * FMOVE START <row> <col> <dx_cm> <dy_cm>
     *
     * 示例：
     * FMOVE START 02 05 4.0 -3.0
     */
    if (0 == strcmp(action, "START") ||
        0 == strcmp(action, "GO"))
    {
        int row = -1;
        int col = -1;
        float dx_cm = 0.0f;
        float dy_cm = 0.0f;
        char extra = '\0';

        float distance_cm;

        FineMove_Command_t command;
        FineMove_StartResult_t start_result;

        char line[192];

        /*
         * 末尾%c用于检查是否存在多余参数。
         * 正确情况下sscanf返回4。
         */
        if (sscanf(tail,
                   "%d %d %f %f %c",
                   &row,
                   &col,
                   &dx_cm,
                   &dy_cm,
                   &extra) != 4)
        {
            uart_reply_str(
                "ERR FMOVE USAGE: "
                "FMOVE START row col dx dy\r\n");

            return;
        }

        /*
         * 上一次结果没有被领取，或者当前仍在移动，
         * 都不允许覆盖启动。
         */
        if (FineMove_GetState() !=
            FINE_MOVE_STATE_IDLE)
        {
            snprintf(line,
                     sizeof(line),
                     "ERR FMOVE BUSY state=%s owner=%s\r\n",
                     fmove_state_text(
                         FineMove_GetState()),
                     fmove_owner_text(
                         FineMove_GetOwner()));

            uart_reply_str(line);
            return;
        }

        distance_cm =
            sqrtf(dx_cm * dx_cm +
                  dy_cm * dy_cm);

        /*
         * 必须先校验命令，再执行人工接管。
         * 否则输错命令也会把正在运行的导航停掉。
         */
        if (row < 0 ||
            row >= MAP_ROWS ||
            col < 0 ||
            col >= MAP_COLS ||
            isnan(dx_cm) ||
            isinf(dx_cm) ||
            isnan(dy_cm) ||
            isinf(dy_cm) ||
            isnan(distance_cm) ||
            isinf(distance_cm) ||
            distance_cm <
                FINE_MOVE_MIN_DISTANCE_CM ||
            distance_cm >
                FINE_MOVE_MAX_DISTANCE_CM)
        {
            uart_reply_str(
                "ERR FMOVE BAD_COMMAND\r\n");

            return;
        }

        if (!App_IMU660RA_IsCalibrated())
        {
            uart_reply_str(
                "ERR FMOVE IMU_NOT_READY\r\n");

            return;
        }

        command.target_row = (uint8_t)row;
        command.target_col = (uint8_t)col;
        command.delta_x_cm = dx_cm;
        command.delta_y_cm = dy_cm;

        /*
         * UART调试属于人工接管。
         *
         * 一定要先接管，再FineMove_Start。
         * 如果顺序相反，NAV_MANUAL_TAKEOVER内部的
         * Move_Stop会把刚启动的微调任务停掉。
         */
        NAV_MANUAL_TAKEOVER();

        start_result = FineMove_Start(
            FINE_MOVE_OWNER_UART_DEBUG,
            &command);

        if (start_result !=
            FINE_MOVE_START_ACCEPTED)
        {
            snprintf(line,
                     sizeof(line),
                     "ERR FMOVE START %s\r\n",
                     fmove_start_text(start_result));

            uart_reply_str(line);
            return;
        }

        snprintf(line,
                 sizeof(line),
                 "OK FMOVE START "
                 "cell=(%02d,%02d) "
                 "delta=(%+.2f,%+.2f) "
                 "dist=%.2fcm\r\n",
                 row,
                 col,
                 dx_cm,
                 dy_cm,
                 distance_cm);

        uart_reply_str(line);
        return;
    }

    uart_reply_str(
        "ERR FMOVE USAGE: "
        "FMOVE START row col dx dy | "
        "STATUS | RESULT | STOP\r\n");
}

static void handle_line(char *line)
{
    if (line == NULL) return;

    // 1) ȥ�����˿հ�
    rtrim_ascii_inplace(line);
    char *p = ltrim_ascii(line);
    if (*p == '\0') return;

    {
        char *single_cmd_end = p;
        while (*single_cmd_end && *single_cmd_end != ' ' && *single_cmd_end != '\t') single_cmd_end++;
        if (*single_cmd_end == '\0')
        {
            upper_ascii_inplace(p);
            if (0 == strcmp(p, "FFSTOP"))
            {
                App_Test_FF_Stop();
                return;
            }
            if (0 == strcmp(p, "SPDPID0"))
            {
                Control_ClearSpeedPidGains();
                uart_reply_str("OK SPDPID0\r\n");
                return;
            }
        }
    }


    // 2) ȡ OBJ
    char *obj = p;
    while (*p && *p != ' ' && *p != '\t') p++;
    if (*p != '\0')
    {
        *p = '\0';
        p++;
    }

    upper_ascii_inplace(obj);

    if (0 == strcmp(obj, "判断目标格"))
    {
        (void)handle_visual_judge_args(p);
        return;
    }
    if (0 == strncmp(obj, "判断目标格", strlen("判断目标格")))
    {
        (void)handle_visual_judge_args(obj + strlen("判断目标格"));
        return;
    }

    if (0 == strcmp(obj, "VREQ"))
{
    char *cmd = ltrim_ascii(p);
    char mode[2] = {0};
    int grid_x = 0;
    int grid_y = 0;
    char extra = '\0';
    int parsed;

    /*
     * ȥ��ĩβ�ո�ͳһת�ɴ�д��
     *
     * ֧�֣�
     *   VREQ M
     *   VREQ P
     *   VREQ M 08 01
     *   VREQ P 08 01
     */
    rtrim_ascii_inplace(cmd);
    upper_ascii_inplace(cmd);

    /*
     * �������һ��%c�����ڼ���Ƿ���ڶ��������
     *
     * parsed == 1��
     *   ֻ������M��P������VREQ M��VREQ P��
     *
     * parsed == 3��
     *   ������ģʽ��X��Y������VREQ P 08 01��
     *
     * parsed == 4��
     *   ˵�����滹�ж������ݣ�Ӧ���ܾ���
     */
    parsed = sscanf(cmd,
                    "%1s %d %d %c",
                    mode,
                    &grid_x,
                    &grid_y,
                    &extra);

    /*
     * ����ԭ���Զ������߼���
     * VREQ M / VREQ P��Ȼ��ȡg_odom������ӡ�
     */
    if (parsed == 1)
    {
        if (0 == strcmp(mode, "M"))
        {
            (void)VisionRequest_SendMap();
        }
        else if (0 == strcmp(mode, "P"))
        {
            (void)VisionRequest_SendPosition();
        }
        else
        {
            WirelessUart_WriteString(
                "[视觉请求] 类型非法，请使用 M 或 P\r\n"
            );
        }

        return;
    }

    /*
     * �����ֶ�ָ�����ӣ�
     * VREQ M 08 01
     * VREQ P 08 01
     */
    if (parsed == 3)
    {
        /*
         * �ȷ�ֹ�����򳬹�uint8_t��Χ��ֵ��ǿ��ת��ʱ���ơ�
         *
         * ʵ�ʵ�ͼ��Χ����Vision_Requestģ��ͳһ��飬
         * Driver_Uartֻ�������ʽ�ͻ�����ֵ��ȫ��顣
         */
        if (grid_x < 0 ||
            grid_x > 255 ||
            grid_y < 0 ||
            grid_y > 255)
        {
            WirelessUart_WriteString(
                "[视觉请求] 请求格点数值非法\r\n"
            );
            return;
        }

        if (0 == strcmp(mode, "M"))
        {
            (void)VisionRequest_SendMapAt(
                (uint8_t)grid_x,
                (uint8_t)grid_y
            );
        }
        else if (0 == strcmp(mode, "P"))
        {
            (void)VisionRequest_SendPositionAt(
                (uint8_t)grid_x,
                (uint8_t)grid_y
            );
        }
        else
        {
            WirelessUart_WriteString(
                "[视觉请求] 类型非法，请使用 M 或 P\r\n"
            );
        }

        return;
    }

    WirelessUart_WriteString(
        "[视觉请求] 用法：VREQ M|P 或 VREQ M|P X Y\r\n"
    );
    return;
}

    if (0 == strcmp(obj, "FMOVE"))
    {
        handle_fmove_command(p);
        return;
    }

    if (0 == strcmp(obj, "FA") ||
        0 == strcmp(obj, "FINE") ||
        0 == strcmp(obj, "FADJ"))
    {
        char *cmd = ltrim_ascii(p);
        rtrim_ascii_inplace(cmd);
        upper_ascii_inplace(cmd);

        if ((0 == strncmp(cmd, "JUDGE", 5) &&
             (cmd[5] == ' ' || cmd[5] == '\t')) ||
            (0 == strncmp(cmd, "CHECK", 5) &&
             (cmd[5] == ' ' || cmd[5] == '\t')))
        {
            (void)handle_visual_judge_args(cmd + 5);
        }
        else if (0 == strcmp(cmd, "VIS") ||
            0 == strcmp(cmd, "VISION") ||
            0 == strcmp(cmd, "CHECK"))
        {
            WirelessUart_WriteString(
                "[微调判定] 旧单帧判断打印已禁用，请使用 FA JUDGE 02 05\r\n");
        }
        else if (0 == strcmp(cmd, "GO") ||
                 0 == strcmp(cmd, "START") ||
                 0 == strcmp(cmd, "ON"))
        {
            (void)FineAdjust_StartVisionMove();
        }
        else if (0 == strncmp(cmd, "CELL", 4))
        {
            int row;
            int col;
            char *arg = cmd + 4;

            arg = ltrim_ascii(arg);

            if (sscanf(arg, "%d %d", &row, &col) != 2) {
                WirelessUart_WriteString("[΢������] �÷���FA CELL <row> <col>\r\n");
                return;
            }

            (void)FineAdjust_StartVisionMoveToCell(row, col);
        }
        else if (0 == strncmp(cmd, "GOTO", 4))
        {
            int row;
            int col;
            char *arg = cmd + 4;

            arg = ltrim_ascii(arg);

            if (sscanf(arg, "%d %d", &row, &col) != 2) {
                WirelessUart_WriteString("[΢������] �÷���FA GOTO <row> <col>\r\n");
                return;
            }

            (void)FineAdjust_StartVisionMoveToCell(row, col);
        }
        else if (0 == strcmp(cmd, "STOP") ||
                 0 == strcmp(cmd, "OFF"))
        {
            FineAdjust_Stop();
        }
        else if (0 == strcmp(cmd, "ZERO") ||
                 0 == strcmp(cmd, "ODOMZERO") ||
                 0 == strcmp(cmd, "CLR") ||
                 0 == strcmp(cmd, "RESETODOM"))
        {
            (void)FineAdjust_ResetOdomZero();
        }
        else if (0 == strcmp(cmd, "STATUS") ||
                 0 == strcmp(cmd, "GET"))
        {
            (void)FineAdjust_PrintStatus();
        }
        else
        {
            WirelessUart_WriteString(
    "[微调控制] 命令：FA JUDGE row col / FA GO / FA CELL row col / FA STOP / FA STATUS\r\n");
        }
        return;
    }

    if (0 == strcmp(obj, "YLFSCALE") || 0 == strcmp(obj, "YRFSCALE"))
    {
        Control_FF_Group_t group = (0 == strcmp(obj, "YLFSCALE"))
            ? CONTROL_FF_GROUP_Y_LEFT
            : CONTROL_FF_GROUP_Y_RIGHT;
        char *cursor = p;
        char *wheel_text = ff_next_token(&cursor);
        char *value_text;
        const char *wheel_name = "ALL";
        uint8 mask = 0x0Fu;
        float scale = 0.0f;
        char out[64];

        if (wheel_text == NULL)
        {
            reply_err("BAD_FORMAT");
            return;
        }

        upper_ascii_inplace(wheel_text);
        if (0 == strcmp(wheel_text, "GET"))
        {
            if (ff_next_token(&cursor) != NULL)
            {
                reply_err("BAD_FORMAT");
                return;
            }
            reply_lateral_low_ff_scales(obj, group);
            return;
        }

        if (parse_obj_mask(wheel_text, &mask, &wheel_name))
        {
            value_text = ff_next_token(&cursor);
            if (value_text == NULL || ff_next_token(&cursor) != NULL)
            {
                reply_err("BAD_FORMAT");
                return;
            }
        }
        else
        {
            /* Backward compatible: YLFSCALE <VALUE> means YLFSCALE ALL <VALUE>. */
            value_text = wheel_text;
            if (ff_next_token(&cursor) != NULL)
            {
                reply_err("BAD_FORMAT");
                return;
            }
        }

        if (!parse_float_strict(value_text, &scale))
        {
            reply_err("BAD_VALUE");
            return;
        }

        if (scale < 0.0f || scale > 5.0f)
        {
            reply_err("OUT_OF_RANGE");
            return;
        }

        for (int i = 0; i < 4; i++)
        {
            if ((mask & (1u << i)) == 0u) continue;
            if (!Control_SetLateralLowFeedForwardScale(group,
                                                       (Control_WheelIndex_t)i,
                                                       scale))
            {
                reply_err("OUT_OF_RANGE");
                return;
            }
        }

        sprintf(out, "OK %s %s %.2f\r\n", obj, wheel_name, scale);
        uart_reply_str(out);
        return;
    }

    if (App_DirectPwm_HandleCommand(obj, p))
    {
        return;
    }

    if (0 == strcmp(obj, "FF"))
    {
        handle_ff_command(p);
        return;
    }

    if (0 == strcmp(obj, "ODCMP"))
    {
        char *cmd = ltrim_ascii(p);
        upper_ascii_inplace(cmd);

        if (0 == strcmp(cmd, "ON"))
        {
            Debug_OdometryCompare_SetEnable(1U);
            return;
        }
        if (0 == strcmp(cmd, "OFF"))
        {
            Debug_OdometryCompare_SetEnable(0U);
            return;
        }
        if (0 == strcmp(cmd, "CLR"))
        {
            Debug_OdometryCompare_Clear();
            return;
        }
    }

    if (0 == strcmp(obj, "ENCACC"))
    {
        char *cmd = ltrim_ascii(p);
        upper_ascii_inplace(cmd);

        if (0 == strcmp(cmd, "CLR"))
        {
            Debug_EncoderAcc_ClearAndReply();
            return;
        }
        if (0 == strcmp(cmd, "ON"))
        {
            Debug_EncoderAcc_SetEnableAndReply(1u);
            return;
        }
        if (0 == strcmp(cmd, "OFF"))
        {
            Debug_EncoderAcc_SetEnableAndReply(0u);
            return;
        }
        if (0 == strcmp(cmd, "GET"))
        {
            Debug_EncoderAcc_Print();
            return;
        }
    }

    if (0 == strcmp(obj, "FFSTOP"))
    {
        App_Test_FF_Stop();
        return;
    }

    if (0 == strcmp(obj, "FFTEST"))
    {
        char *p_args = ltrim_ascii(p);
        char wheel_str[8] = {0};
        int used = 0;
        FF_TestWheel_t wheel = FF_TEST_WHEEL_LF;
        char *arg = NULL;
        char *end = NULL;
        long start_pwm = 0;
        long step_pwm = 0;
        long max_pwm = 0;

        if (sscanf(p_args, "%7s%n", wheel_str, &used) != 1)
        {
            uart_reply_str("[FF_TEST] Usage: FFTEST <LF|RF|LB|RB> <start_pwm> <step_pwm> <max_pwm>\r\n");
            return;
        }

        upper_ascii_inplace(wheel_str);
        if (0 == strcmp(wheel_str, "LF")) wheel = FF_TEST_WHEEL_LF;
        else if (0 == strcmp(wheel_str, "RF")) wheel = FF_TEST_WHEEL_RF;
        else if (0 == strcmp(wheel_str, "LB")) wheel = FF_TEST_WHEEL_LB;
        else if (0 == strcmp(wheel_str, "RB")) wheel = FF_TEST_WHEEL_RB;
        else
        {
            uart_reply_str("[FF_TEST] Usage: FFTEST <LF|RF|LB|RB> <start_pwm> <step_pwm> <max_pwm>\r\n");
            return;
        }

        arg = ltrim_ascii(p_args + used);
        start_pwm = strtol(arg, &end, 10);
        if (end == arg)
        {
            uart_reply_str("[FF_TEST] Usage: FFTEST <LF|RF|LB|RB> <start_pwm> <step_pwm> <max_pwm>\r\n");
            return;
        }

        arg = ltrim_ascii(end);
        step_pwm = strtol(arg, &end, 10);
        if (end == arg)
        {
            uart_reply_str("[FF_TEST] Usage: FFTEST <LF|RF|LB|RB> <start_pwm> <step_pwm> <max_pwm>\r\n");
            return;
        }

        arg = ltrim_ascii(end);
        max_pwm = strtol(arg, &end, 10);
        if (end == arg)
        {
            uart_reply_str("[FF_TEST] Usage: FFTEST <LF|RF|LB|RB> <start_pwm> <step_pwm> <max_pwm>\r\n");
            return;
        }

        arg = ltrim_ascii(end);
        if (*arg != '\0' ||
            start_pwm < -2000 || start_pwm > 2000 ||
            step_pwm == 0 || step_pwm < -500 || step_pwm > 500 ||
            max_pwm < -2000 || max_pwm > 2000 ||
            (step_pwm > 0 && start_pwm > max_pwm) ||
            (step_pwm < 0 && start_pwm < max_pwm))
        {
            uart_reply_str("[FF_TEST] Usage: FFTEST <LF|RF|LB|RB> <start_pwm> <step_pwm> <max_pwm>\r\n");
            return;
        }

        App_Test_FF_Start(wheel, (int16_t)start_pwm, (int16_t)step_pwm, (int16_t)max_pwm);
        return;
    }
    if (0 == strcmp(obj, "LOADFF"))
    {
        char *p_args = ltrim_ascii(p);
        char cmd[8] = {0};
        int used = 0;
        char *arg = NULL;
        char *end = NULL;
        long start_pwm = 0;
        long step_pwm = 0;
        float max_speed = 0.0f;

        if (sscanf(p_args, "%7s%n", cmd, &used) != 1)
        {
            reply_err("BAD_PARAM");
            return;
        }

        upper_ascii_inplace(cmd);
        if (0 == strcmp(cmd, "STOP"))
        {
            arg = ltrim_ascii(p_args + used);
            if (*arg != '\0')
            {
                reply_err("BAD_PARAM");
                return;
            }

            App_Test_LoadFF_Stop();
            return;
        }

        arg = p_args;
        start_pwm = strtol(arg, &end, 10);
        if (end == arg)
        {
            reply_err("BAD_PARAM");
            return;
        }

        arg = ltrim_ascii(end);
        step_pwm = strtol(arg, &end, 10);
        if (end == arg)
        {
            reply_err("BAD_PARAM");
            return;
        }

        arg = ltrim_ascii(end);
        max_speed = strtof(arg, &end);
        if (end == arg)
        {
            reply_err("BAD_PARAM");
            return;
        }

        arg = ltrim_ascii(end);
        if (*arg != '\0' ||
            start_pwm <= 0 || start_pwm > 10000 ||
            step_pwm <= 0 || step_pwm > 10000 ||
            max_speed <= 0.0f || max_speed > 500.0f ||
            isnan(max_speed) || isinf(max_speed))
        {
            reply_err("BAD_PARAM");
            return;
        }

        if (App_Test_LatLoadFF_IsRunning())
        {
            App_Test_LatLoadFF_Stop();
        }

        App_Test_LoadFF_Start((int16_t)start_pwm, (int16_t)step_pwm, max_speed);
        return;
    }

    if (0 == strcmp(obj, "LATSPDFIT") ||
        0 == strcmp(obj, "SPDFIT"))
    {
        char *p_args = ltrim_ascii(p);
        char dir[8] = {0};
        int is_spdfit = (0 == strcmp(obj, "SPDFIT"));
        int used = 0;
        char *arg = NULL;
        char *end = NULL;
        float start_vy = 0.0f;
        float step_vy = 0.0f;
        float max_vy = 0.0f;
        LatSpdFit_Dir_t fit_dir = LATSPDFIT_DIR_YL;

        if (sscanf(p_args, "%7s%n", dir, &used) != 1)
        {
            reply_err("BAD_PARAM");
            return;
        }

        upper_ascii_inplace(dir);
        arg = ltrim_ascii(p_args + used);

        if (0 == strcmp(dir, "STOP"))
        {
            if (*arg != '\0')
            {
                reply_err("BAD_PARAM");
                return;
            }

            if (is_spdfit)
            {
                App_Test_SpdFit_Stop();
            }
            else
            {
                App_Test_LatSpdFit_Stop();
            }
            return;
        }

        if (0 == strcmp(dir, "GET"))
        {
            if (*arg != '\0')
            {
                reply_err("BAD_PARAM");
                return;
            }

            if (is_spdfit)
            {
                App_Test_SpdFit_Get();
            }
            else
            {
                App_Test_LatSpdFit_Get();
            }
            return;
        }

        if (0 == strcmp(dir, "YL"))
        {
            fit_dir = LATSPDFIT_DIR_YL;
        }
        else if (0 == strcmp(dir, "YR"))
        {
            fit_dir = LATSPDFIT_DIR_YR;
        }
        else if (is_spdfit && 0 == strcmp(dir, "VX+"))
        {
            fit_dir = SPDFIT_DIR_VX_POS;
        }
        else if (is_spdfit && 0 == strcmp(dir, "VX-"))
        {
            fit_dir = SPDFIT_DIR_VX_NEG;
        }
        else
        {
            reply_err("BAD_DIR");
            return;
        }

        start_vy = strtof(arg, &end);
        if (end == arg)
        {
            reply_err("BAD_PARAM");
            return;
        }

        arg = ltrim_ascii(end);
        step_vy = strtof(arg, &end);
        if (end == arg)
        {
            reply_err("BAD_PARAM");
            return;
        }

        arg = ltrim_ascii(end);
        max_vy = strtof(arg, &end);
        if (end == arg)
        {
            reply_err("BAD_PARAM");
            return;
        }

        arg = ltrim_ascii(end);
        if (*arg != '\0' ||
            start_vy <= 0.0f || start_vy > 500.0f ||
            step_vy <= 0.0f || step_vy > 500.0f ||
            max_vy <= 0.0f || max_vy > 500.0f ||
            start_vy > max_vy ||
            isnan(start_vy) || isinf(start_vy) ||
            isnan(step_vy) || isinf(step_vy) ||
            isnan(max_vy) || isinf(max_vy))
        {
            reply_err("BAD_PARAM");
            return;
        }

        if (is_spdfit)
        {
            App_Test_SpdFit_Start(fit_dir, start_vy, step_vy, max_vy);
        }
        else
        {
            App_Test_LatSpdFit_Start(fit_dir, start_vy, step_vy, max_vy);
        }
        return;
    }

    if (0 == strcmp(obj, "LATLOADFF"))
    {
        char *p_args = ltrim_ascii(p);
        char dir[8] = {0};
        int used = 0;
        char *arg = NULL;
        char *end = NULL;
        long start_pwm = 0;
        long step_pwm = 0;
        float max_speed = 0.0f;

        if (sscanf(p_args, "%7s%n", dir, &used) != 1)
        {
            reply_err("BAD_PARAM");
            return;
        }

        upper_ascii_inplace(dir);
        arg = ltrim_ascii(p_args + used);

        if (0 == strcmp(dir, "STOP"))
        {
            if (*arg != '\0')
            {
                reply_err("BAD_PARAM");
                return;
            }

            App_Test_LatLoadFF_Stop();
            return;
        }

        if (0 != strcmp(dir, "LEFT") && 0 != strcmp(dir, "RIGHT"))
        {
            reply_err("BAD_DIR");
            return;
        }

        start_pwm = strtol(arg, &end, 10);
        if (end == arg)
        {
            reply_err("BAD_PARAM");
            return;
        }

        arg = ltrim_ascii(end);
        step_pwm = strtol(arg, &end, 10);
        if (end == arg)
        {
            reply_err("BAD_PARAM");
            return;
        }

        arg = ltrim_ascii(end);
        max_speed = strtof(arg, &end);
        if (end == arg)
        {
            reply_err("BAD_PARAM");
            return;
        }

        arg = ltrim_ascii(end);
        if (*arg != '\0' ||
            start_pwm <= 0 || start_pwm > 10000 ||
            step_pwm <= 0 || step_pwm > 10000 ||
            max_speed <= 0.0f || max_speed > 500.0f ||
            isnan(max_speed) || isinf(max_speed))
        {
            reply_err("BAD_PARAM");
            return;
        }

        if (0 == strcmp(dir, "LEFT"))
        {
            App_Test_LatLoadFF_StartLeft((int16_t)start_pwm, (int16_t)step_pwm, max_speed);
        }
        else
        {
            App_Test_LatLoadFF_StartRight((int16_t)start_pwm, (int16_t)step_pwm, max_speed);
        }
        return;
    }


    if (0 == strcmp(obj, "SPINFF"))
    {
        char *p_args = ltrim_ascii(p);
        char dir[8] = {0};
        int used = 0;
        char *arg = NULL;
        char *end = NULL;
        long start_pwm = 0;
        long step_pwm = 0;
        float max_speed = 0.0f;

        if (sscanf(p_args, "%7s%n", dir, &used) != 1)
        {
            reply_err("BAD_PARAM");
            return;
        }

        upper_ascii_inplace(dir);
        arg = ltrim_ascii(p_args + used);

        if (0 == strcmp(dir, "STOP"))
        {
            if (*arg != '\0')
            {
                reply_err("BAD_PARAM");
                return;
            }

            App_Test_SpinFF_Stop();
            return;
        }

        if (0 != strcmp(dir, "POS") && 0 != strcmp(dir, "NEG"))
        {
            reply_err("BAD_DIR");
            return;
        }

        start_pwm = strtol(arg, &end, 10);
        if (end == arg)
        {
            reply_err("BAD_PARAM");
            return;
        }

        arg = ltrim_ascii(end);
        step_pwm = strtol(arg, &end, 10);
        if (end == arg)
        {
            reply_err("BAD_PARAM");
            return;
        }

        arg = ltrim_ascii(end);
        max_speed = strtof(arg, &end);
        if (end == arg)
        {
            reply_err("BAD_PARAM");
            return;
        }

        arg = ltrim_ascii(end);
        if (*arg != '\0' ||
            start_pwm <= 0 || start_pwm > 10000 ||
            step_pwm <= 0 || step_pwm > 10000 ||
            max_speed <= 0.0f || max_speed > 500.0f ||
            isnan(max_speed) || isinf(max_speed))
        {
            reply_err("BAD_PARAM");
            return;
        }

        if (0 == strcmp(dir, "POS"))
        {
            App_Test_SpinFF_StartPos((int16_t)start_pwm, (int16_t)step_pwm, max_speed);
        }
        else
        {
            App_Test_SpinFF_StartNeg((int16_t)start_pwm, (int16_t)step_pwm, max_speed);
        }
        return;
    }

    if (0 == strcmp(obj, "DZLOAD"))
    {
        char *p_args = ltrim_ascii(p);
        char dir[8] = {0};
        int used = 0;
        char *arg = NULL;
        char *end = NULL;
        long start_pwm = 0;
        long step_pwm = 0;
        long max_pwm = 0;
        DZLoad_Dir_t dz_dir = DZLOAD_DIR_VX_POS;
        uint8_t dir_ok = 1U;

        if (sscanf(p_args, "%7s%n", dir, &used) != 1)
        {
            reply_err("BAD_PARAM");
            return;
        }

        upper_ascii_inplace(dir);
        arg = ltrim_ascii(p_args + used);

        if (0 == strcmp(dir, "STOP"))
        {
            if (*arg != '\0')
            {
                reply_err("BAD_PARAM");
                return;
            }

            App_Test_DZLoad_Stop();
            return;
        }

        if (0 == strcmp(dir, "VX+"))
        {
            dz_dir = DZLOAD_DIR_VX_POS;
        }
        else if (0 == strcmp(dir, "VX-"))
        {
            dz_dir = DZLOAD_DIR_VX_NEG;
        }
        else if (0 == strcmp(dir, "VY+"))
        {
            dz_dir = DZLOAD_DIR_VY_POS;
        }
        else if (0 == strcmp(dir, "VY-"))
        {
            dz_dir = DZLOAD_DIR_VY_NEG;
        }
        else if (0 == strcmp(dir, "WZ+"))
        {
            dz_dir = DZLOAD_DIR_WZ_POS;
        }
        else if (0 == strcmp(dir, "WZ-"))
        {
            dz_dir = DZLOAD_DIR_WZ_NEG;
        }
        else
        {
            dir_ok = 0U;
        }

        if (!dir_ok)
        {
            reply_err("BAD_DIR");
            return;
        }

        start_pwm = strtol(arg, &end, 10);
        if (end == arg)
        {
            reply_err("BAD_PARAM");
            return;
        }

        arg = ltrim_ascii(end);
        step_pwm = strtol(arg, &end, 10);
        if (end == arg)
        {
            reply_err("BAD_PARAM");
            return;
        }

        arg = ltrim_ascii(end);
        max_pwm = strtol(arg, &end, 10);
        if (end == arg)
        {
            reply_err("BAD_PARAM");
            return;
        }

        arg = ltrim_ascii(end);
        if (*arg != '\0' ||
            start_pwm <= 0 || start_pwm > DRIVER_UART_DZLOAD_CMD_MAX_PWM ||
            step_pwm <= 0 || step_pwm > DRIVER_UART_DZLOAD_CMD_MAX_PWM ||
            max_pwm <= 0 || max_pwm > DRIVER_UART_DZLOAD_CMD_MAX_PWM ||
            start_pwm > max_pwm)
        {
            reply_err("BAD_PARAM");
            return;
        }

        App_Test_DZLoad_Start(dz_dir, (int16_t)start_pwm, (int16_t)step_pwm, (int16_t)max_pwm);
        return;
    }

    if (0 == strcmp(obj, "LCH"))
    {
        char *arg = ltrim_ascii(p);
        char *end = NULL;
        long test_id = 0;
        long pwm = 0;

        test_id = strtol(arg, &end, 10);
        if (end == arg)
        {
            reply_err("BAD_PARAM");
            return;
        }

        arg = ltrim_ascii(end);
        pwm = strtol(arg, &end, 10);
        if (end == arg)
        {
            reply_err("BAD_PARAM");
            return;
        }

        arg = ltrim_ascii(end);
        if (*arg != '\0' ||
            test_id < 0 || test_id > 65535 ||
            pwm <= 0 || pwm > 10000)
        {
            reply_err("BAD_PARAM");
            return;
        }

        LaunchTest_Start((uint16_t)test_id, (int16_t)pwm);
        return;
    }

    if (0 == strcmp(obj, "SPINSPD"))
    {
        char *p_args = ltrim_ascii(p);
        char *colon_spin = NULL;
        int delim_len_spin = 0;
        char *dir_str = NULL;
        char *val_spin = NULL;
        char out[96];

        rtrim_ascii_inplace(p_args);
        if (*p_args == '\0')
        {
            reply_err("BAD_PARAM");
            return;
        }

        upper_ascii_inplace(p_args);

        if (0 == strcmp(p_args, "STOP"))
        {
            g_nav_mode_enabled = 0;
            Nav_ForceReset();
            Control_Suspend_PID(0);
            App_Action_Stop();
            App_Posture_Stop();
            Control_SpinSpd_Stop();
            uart_reply_str("OK SPINSPD STOP\r\n");
            return;
        }

        if (0 == strcmp(p_args, "GET"))
        {
            uint8_t active = 0u;
            uint8_t dir = DRIVER_UART_SPINSPD_DIR_CCW;
            float speed = 0.0f;
            uint8_t using_ff = 0u;
            Control_SpinSpd_Get(&active, &dir, &speed, &using_ff);
            sprintf(out, "OK SPINSPD active=%u dir=%s speed=%.3f using_ff=%u\r\n",
                    (unsigned int)active,
                    (dir == DRIVER_UART_SPINSPD_DIR_CCW) ? "CCW" : "CW",
                    speed,
                    (unsigned int)using_ff);
            uart_reply_str(out);
            return;
        }

        colon_spin = find_colon(p_args, &delim_len_spin);
        if (colon_spin == NULL)
        {
            reply_err("BAD_FORMAT");
            return;
        }

        *colon_spin = '\0';
        dir_str = ltrim_ascii(p_args);
        rtrim_ascii_inplace(dir_str);
        val_spin = ltrim_ascii(colon_spin + delim_len_spin);

        {
            float speed = 0.0f;
            uint8_t spin_dir = DRIVER_UART_SPINSPD_DIR_CCW;
            const char *spin_dir_name = "CCW";

            if (0 == strcmp(dir_str, "CW"))
            {
                spin_dir = DRIVER_UART_SPINSPD_DIR_CW;
                spin_dir_name = "CW";
            }
            else if (0 != strcmp(dir_str, "CCW"))
            {
                reply_err("BAD_DIR");
                return;
            }

            if (!parse_float_strict(val_spin, &speed))
            {
                reply_err("BAD_VALUE");
                return;
            }
            if (speed < 0.0f || speed > 150.0f || isnan(speed) || isinf(speed))
            {
                reply_err("OUT_OF_RANGE");
                return;
            }

            NAV_MANUAL_TAKEOVER();
            Control_SpinSpd_Start(spin_dir, speed);
            sprintf(out, "OK SPINSPD %s=%.3f\r\n", spin_dir_name, speed);
            uart_reply_str(out);
            return;
        }
    }
    {
        int delim_len_edz = 0;
        char *colon_edz_in_obj = find_colon(obj, &delim_len_edz);

        if ((0 == strcmp(obj, "SPINEDZ")) ||
            ((colon_edz_in_obj == obj + 7) && (0 == strncmp(obj, "SPINEDZ", 7))))
        {
            char *p_args = (colon_edz_in_obj == obj + 7) ?
                ltrim_ascii(colon_edz_in_obj + delim_len_edz) : ltrim_ascii(p);
            char out[64];

            if ((colon_edz_in_obj == obj + 7) && (*ltrim_ascii(p) != '\0'))
            {
                reply_err("BAD_PARAM");
                return;
            }

            rtrim_ascii_inplace(p_args);
            if (*p_args == '\0')
            {
                reply_err("BAD_PARAM");
                return;
            }

            upper_ascii_inplace(p_args);
            if (0 == strcmp(p_args, "GET"))
            {
                sprintf(out, "OK SPINEDZ %.3f\r\n", Control_GetSpinSpeedErrDeadband());
                uart_reply_str(out);
                return;
            }

            {
                float deadband = 0.0f;
                if (!parse_float_strict(p_args, &deadband) ||
                    !Control_SetSpinSpeedErrDeadband(deadband))
                {
                    reply_err("BAD_PARAM");
                    return;
                }

                sprintf(out, "OK SPINEDZ %.3f\r\n", deadband);
                uart_reply_str(out);
                return;
            }
        }
    }
    if (0 == strcmp(obj, "FFDBG"))
    {
        char *p_args = ltrim_ascii(p);
        char wheel_str[8] = {0};
        int used = 0;
        uint8_t wheel = CONTROL_WHEEL_LF;
        uint8_t all_mode = 0;
        char *arg = NULL;
        char *end = NULL;
        float scale = 0.0f;

        if (sscanf(p_args, "%7s%n", wheel_str, &used) != 1)
        {
            reply_err("BAD_PARAM");
            return;
        }

        upper_ascii_inplace(wheel_str);
        arg = ltrim_ascii(p_args + used);

        if (0 == strcmp(wheel_str, "OFF") || 0 == strcmp(wheel_str, "STOP"))
        {
            if (*arg != '\0')
            {
                reply_err("BAD_PARAM");
                return;
            }

            Debug_FFDBG_Stop();
            uart_reply_str("OK FFDBG OFF\r\n");
            return;
        }

        if (0 == strcmp(wheel_str, "LF")) {
            wheel = CONTROL_WHEEL_LF;
        } else if (0 == strcmp(wheel_str, "RF")) {
            wheel = CONTROL_WHEEL_RF;
        } else if (0 == strcmp(wheel_str, "LB")) {
            wheel = CONTROL_WHEEL_LB;
        } else if (0 == strcmp(wheel_str, "RB")) {
            wheel = CONTROL_WHEEL_RB;
        } else if (0 == strcmp(wheel_str, "ALL")) {
            all_mode = 1;
        } else {
            reply_err("BAD_PARAM");
            return;
        }

        scale = strtof(arg, &end);
        if (end == arg)
        {
            reply_err("BAD_PARAM");
            return;
        }

        arg = ltrim_ascii(end);
        if (*arg != '\0' ||
            scale < 1.0f || scale > 1000.0f ||
            isnan(scale) || isinf(scale))
        {
            reply_err("BAD_PARAM");
            return;
        }

        if (all_mode) {
            Debug_FFDBG_StartAll(scale);
        } else {
            Debug_FFDBG_Start(wheel, scale);
        }

        {
            char out[64];
            sprintf(out, "OK FFDBG %s scale=%.1f\r\n", wheel_str, scale);
            uart_reply_str(out);
        }
        return;
    }

    if (0 == strcmp(obj, "FFDBG2"))
    {
        char *p_args = ltrim_ascii(p);
        char wheel_str[8] = {0};
        int used = 0;
        uint8_t wheel = CONTROL_WHEEL_LF;
        uint8_t all_mode = 0;
        char *arg = NULL;
        char *end = NULL;
        float scale = 0.0f;

        if (sscanf(p_args, "%7s%n", wheel_str, &used) != 1)
        {
            reply_err("BAD_PARAM");
            return;
        }

        upper_ascii_inplace(wheel_str);
        arg = ltrim_ascii(p_args + used);

        if (0 == strcmp(wheel_str, "OFF") || 0 == strcmp(wheel_str, "STOP"))
        {
            if (*arg != '\0')
            {
                reply_err("BAD_PARAM");
                return;
            }

            Debug_FFDBG2_Stop();
            uart_reply_str("OK FFDBG2 OFF\r\n");
            return;
        }

        if (0 == strcmp(wheel_str, "LF")) {
            wheel = CONTROL_WHEEL_LF;
        } else if (0 == strcmp(wheel_str, "RF")) {
            wheel = CONTROL_WHEEL_RF;
        } else if (0 == strcmp(wheel_str, "LB")) {
            wheel = CONTROL_WHEEL_LB;
        } else if (0 == strcmp(wheel_str, "RB")) {
            wheel = CONTROL_WHEEL_RB;
        } else if (0 == strcmp(wheel_str, "ALL")) {
            all_mode = 1;
        } else {
            reply_err("BAD_PARAM");
            return;
        }

        scale = strtof(arg, &end);
        if (end == arg)
        {
            reply_err("BAD_PARAM");
            return;
        }

        arg = ltrim_ascii(end);
        if (*arg != '\0' ||
            scale < 1.0f || scale > 1000.0f ||
            isnan(scale) || isinf(scale))
        {
            reply_err("BAD_PARAM");
            return;
        }

        if (all_mode) {
            Debug_FFDBG2_StartAll(scale);
        } else {
            Debug_FFDBG2_Start(wheel, scale);
        }

        {
            char out[64];
            sprintf(out, "OK FFDBG2 %s scale=%.1f\r\n", wheel_str, scale);
            uart_reply_str(out);
        }
        return;
    }
    if (0 == strcmp(obj, "FPRE"))
    {
        char *p_args = ltrim_ascii(p);
        int delim_len_fpre = 0;
        char *colon_fpre = NULL;

        if (*p_args == '\0')
        {
            reply_err("BAD_FORMAT");
            return;
        }

        colon_fpre = find_colon(p_args, &delim_len_fpre);
        if (colon_fpre == NULL)
        {
            char *kw = p_args;
            while (*p_args && *p_args != ' ' && *p_args != '\t') p_args++;
            char saved = *p_args;
            *p_args = '\0';

            rtrim_ascii_inplace(kw);
            kw = ltrim_ascii(kw);
            upper_ascii_inplace(kw);

            *p_args = saved;
            p_args = ltrim_ascii(p_args);

            if ((0 == strcmp(kw, "GET")) && (*p_args == '\0'))
            {
                reply_forward_preload_get();
                return;
            }

            reply_err("BAD_FORMAT");
            return;
        }

        char *param_fpre = p_args;
        *colon_fpre = '\0';
        rtrim_ascii_inplace(param_fpre);
        param_fpre = ltrim_ascii(param_fpre);
        upper_ascii_inplace(param_fpre);

        char *val_fpre = ltrim_ascii(colon_fpre + delim_len_fpre);
        if (*param_fpre == '\0') { reply_err("BAD_PARAM"); return; }
        if (*val_fpre == '\0') { reply_err("BAD_VALUE"); return; }

        if (0 == strcmp(param_fpre, "EN"))
        {
            uint8_t enable = 0u;
            float en_val = 0.0f;

            rtrim_ascii_inplace(val_fpre);
            upper_ascii_inplace(val_fpre);

            if (0 == strcmp(val_fpre, "ON"))
            {
                enable = 1u;
            }
            else if (0 == strcmp(val_fpre, "OFF"))
            {
                enable = 0u;
            }
            else
            {
                if (!parse_float_strict(val_fpre, &en_val)) { reply_err("BAD_VALUE"); return; }
                if (en_val == 0.0f) enable = 0u;
                else if (en_val == 1.0f) enable = 1u;
                else { reply_err("OUT_OF_RANGE"); return; }
            }

            Forward_Preload_SetEnable(enable);
            reply_ok("FPRE", "EN", (float)enable);
            return;
        }

        uint8 mask_fpre = 0u;
        const char *wheel_canon_fpre = NULL;
        float pwm_val = 0.0f;
        int16_t pwm_i = 0;

        if (!parse_obj_mask(param_fpre, &mask_fpre, &wheel_canon_fpre))
        {
            reply_err("BAD_PARAM");
            return;
        }

        if (!parse_float_strict(val_fpre, &pwm_val)) { reply_err("BAD_VALUE"); return; }
        if (pwm_val < 0.0f || pwm_val > (float)FORWARD_PRELOAD_PWM_MAX)
        {
            reply_err("OUT_OF_RANGE");
            return;
        }

        pwm_i = (int16_t)pwm_val;
        if (!Forward_Preload_Set(mask_fpre, pwm_i))
        {
            reply_err("OUT_OF_RANGE");
            return;
        }

        reply_ok("FPRE", wheel_canon_fpre, (float)pwm_i);
        return;
    }

    // �̾���滮���� CSV ���ԣ�Ĭ�Ϲرգ�����ʽ�������
    if (0 == strcmp(obj, "SHORTDBG"))
    {
        char *state = ltrim_ascii(p);

        rtrim_ascii_inplace(state);
        upper_ascii_inplace(state);
        if (0 == strcmp(state, "ON")) {
            Debug_Channel_Set(DBG_CH_SHORT_MOVE, 1u);
            uart_reply_str("OK SHORTDBG ON\r\n");
        } else if (0 == strcmp(state, "OFF")) {
            Debug_Channel_Set(DBG_CH_SHORT_MOVE, 0u);
            uart_reply_str("OK SHORTDBG OFF\r\n");
        } else {
            reply_err("BAD_VALUE");
        }
        return;
    }

    if (*p == '\0' && 0 != strcmp(obj, "STOP"))
    {
        reply_err("BAD_FORMAT");
        return;
    }

    // ===================== ȫ��ģʽ�л�ָ�� =====================
    // ��һ��ָ��
    if (0 == strcmp(obj, "NAV") && p != NULL) {
        char *p_args = ltrim_ascii(p);
        if (0 == strncmp(p_args, "ON", 2)) {
            Logic_Set_GameMode(GAME_MODE_STAGE1); // �������
            uart_reply_str("OK NAV ON\r\n");
        } else if (0 == strncmp(p_args, "OFF", 3)) {
            Logic_Set_GameMode(GAME_MODE_IDLE);
            uart_reply_str("OK NAV OFF\r\n");
        }
        return;
    }

    // �ڶ���ָ��
    if (0 == strcmp(obj, "STAGE2") && p != NULL) {
        char *p_args = ltrim_ascii(p);
        if (0 == strncmp(p_args, "ON", 2)) {
            Logic_Set_GameMode(GAME_MODE_STAGE2); // �������
            uart_reply_str("OK STAGE2 ON\r\n");
        } else if (0 == strncmp(p_args, "OFF", 3)) {
            Logic_Set_GameMode(GAME_MODE_IDLE);
            uart_reply_str("OK STAGE2 OFF\r\n");
        }
        return;
    }

    // ===================== OPWM �ֶ�ָ�� =====================
    if (0 == strcmp(obj, "OPWM"))
    {
        NAV_MANUAL_TAKEOVER();
        char *p_args = ltrim_ascii(p);
        
        if (0 == strncmp(p_args, "OFF", 3)) {
            App_Test_Spd1_Clear_OPWM();
            uart_reply_str("OK OPWM OFF\r\n");
            return;
        }

        uint8 mask = 0;
        char wheel_str[10];
        sscanf(p_args, "%s", wheel_str);
        if (!parse_obj_mask(wheel_str, &mask, NULL)) { reply_err("BAD_OBJ"); return; }
        
        char *val_ptr = ltrim_ascii(p_args + strlen(wheel_str));
        float pwm_val = 0;
        if (!parse_float_strict(val_ptr, &pwm_val)) { reply_err("BAD_VALUE"); return; }

        App_Test_Spd1_Set_OPWM(mask, pwm_val);

        char buf[64];
        sprintf(buf, "OK OPWM %s=%.0f\r\n", wheel_str, pwm_val);
        uart_reply_str(buf);
        return;
    }

    // ===================== TEST �ۺϲ���ָ�� =====================
    if (0 == strcmp(obj, "TEST"))
    {
        char *p_args = ltrim_ascii(p);
        
        // 1. ����ר��궨���� (ģ�黯ָ��)
        // ��ʽ: TEST SPD1 LF / TEST SPD1 RF / TEST SPD1 LB / TEST SPD1 RB
        if (0 == strncmp(p_args, "SPD1", 4)) {
            char *wheel_str = ltrim_ascii(p_args + 4); // ���� "SPD1"
            uint8_t wheel_idx = 0;
            
            if (0 == strncmp(wheel_str, "LF", 2)) wheel_idx = 0;
            else if (0 == strncmp(wheel_str, "RF", 2)) wheel_idx = 1;
            else if (0 == strncmp(wheel_str, "LB", 2)) wheel_idx = 2;
            else if (0 == strncmp(wheel_str, "RB", 2)) wheel_idx = 3;
            else {
                reply_err("BAD_WHEEL_NAME");
                return;
            }

            NAV_MANUAL_TAKEOVER();
            App_Test_Spd1_Start_Single(wheel_idx);
            
            char buf[64];
            sprintf(buf, "OK TEST SPD1 %s STARTED\r\n", wheel_str);
            uart_reply_str(buf);
            return;
        }
        
       // ===== [����] ����Ư���Զ�������ָ�� =====
        // ��ʽ: TEST LAT LEFT 10 �� TEST LAT RIGHT (��������Ĭ��15)
        if (0 == strncmp(p_args, "LAT", 3)) {
            char *param_ptr = ltrim_ascii(p_args + 3);
            
            // ��ȡ�����ַ��� (LEFT/RIGHT)
            char dir_str[10] = {0};
            int i = 0;
            while (param_ptr[i] && param_ptr[i] != ' ' && param_ptr[i] != '\t' && i < 9) {
                dir_str[i] = param_ptr[i];
                i++;
            }
            dir_str[i] = '\0';
            upper_ascii_inplace(dir_str);
            
            // ��ȡ��������� (���Դ���)
            char *iters_ptr = ltrim_ascii(param_ptr + i);
            int iters = 15; // Ĭ��ֵ
            if (*iters_ptr != '\0') {
                iters = (int)strtol(iters_ptr, NULL, 10);
            }
            
            if (0 == strcmp(dir_str, "LEFT")) {
                App_Test_Lateral_Start(LAT_DIR_LEFT, iters);
                char buf[64];
                sprintf(buf, "OK TEST LATERAL LEFT %d STARTED\r\n", iters);
                uart_reply_str(buf);
            } else if (0 == strcmp(dir_str, "RIGHT")) {
                App_Test_Lateral_Start(LAT_DIR_RIGHT, iters);
                char buf[64];
                sprintf(buf, "OK TEST LATERAL RIGHT %d STARTED\r\n", iters);
                uart_reply_str(buf);
            } else {
                reply_err("BAD_DIR (USE LEFT OR RIGHT)");
            }
            return;
        }
        // ===== [����] 2. ���Ի��в���ָ�� =====
        // ��ʽ: TEST INERTIA FWD 10 / TEST INERTIA LEFT 15
        if (0 == strncmp(p_args, "INERTIA", 7)) {
            char *param_ptr = ltrim_ascii(p_args + 7);
            
            // ��ȡ�����ַ���
            char dir_str[10] = {0};
            int i = 0;
            while (param_ptr[i] && param_ptr[i] != ' ' && param_ptr[i] != '\t' && i < 9) {
                dir_str[i] = param_ptr[i];
                i++;
            }
            dir_str[i] = '\0';
            upper_ascii_inplace(dir_str); // ��֤��д
            
            // ��ȡ�ٶ�
            char *speed_ptr = ltrim_ascii(param_ptr + i);
            float speed = 0.0f;
            if (!parse_float_strict(speed_ptr, &speed) || speed <= 0.0f) {
                reply_err("BAD_SPEED");
                return;
            }

            // ƥ�䷽��ö��
            Inertia_Dir_t dir = INERTIA_DIR_FORWARD;
            if (0 == strcmp(dir_str, "FWD")) dir = INERTIA_DIR_FORWARD;
            else if (0 == strcmp(dir_str, "BWD")) dir = INERTIA_DIR_BACKWARD;
            else if (0 == strcmp(dir_str, "LEFT")) dir = INERTIA_DIR_LEFT;
            else if (0 == strcmp(dir_str, "RIGHT")) dir = INERTIA_DIR_RIGHT;
            else {
                reply_err("BAD_DIR");
                return;
            }

            NAV_MANUAL_TAKEOVER(); // ��ռ���̿���Ȩ
            App_Test_Inertia_Start(dir, speed);
            return;
        }
        // ======================================

        
        // 2. ԭ�е�ѭ����Ȧ�����߼�
        char *end = NULL;
        int cycles = (int)strtof(p_args, &end);

        if (cycles <= 0)
        {
            // TEST 0 = ֹͣ����
            App_Test_Stop();
            uart_reply_str("OK TEST STOPPED\r\n");
        }
        else
        {
            // TEST N = ����NȦ����
            App_Test_Start((uint8_t)cycles);
            char buf[64];
            sprintf(buf, "OK TEST %d cycles\r\n", cycles);
            uart_reply_str(buf);
        }
        return;
    } // <--- ���޸�2���ղž���ȱ����������ţ��Ұ����� if �ൽ��һ��

    // ===================== [����] DBG ����ͨ������ָ�� =====================
    // ��ʽ: DBG <CHANNEL> <ON/OFF> (����: DBG ODOM ON, DBG ALL OFF)
    if (0 == strcmp(obj, "DBG"))
    {
        char *p_args = ltrim_ascii(p);
        
        // 1. ��� Channel �� State (�Կո�Ϊ��)
        char *space_ptr = p_args;
        while (*space_ptr && *space_ptr != ' ' && *space_ptr != '\t') space_ptr++;
        
        if (*space_ptr == '\0') { 
            reply_err("BAD_FORMAT"); 
            return; 
        }
        
        *space_ptr = '\0'; // �ض��ַ���
        char *channel_str = p_args;
        char *state_str = ltrim_ascii(space_ptr + 1);
        
        upper_ascii_inplace(channel_str);
        upper_ascii_inplace(state_str);

                // ===================== WAVE_SPD ����ѡ����չ =====================
        // ֧�֣�
        //   DBG WAVE_SPD LF
        //   DBG WAVE_SPD RF
        //   DBG WAVE_SPD LB
        //   DBG WAVE_SPD RB
        // ���ã�ѡ�� VOFA �ٶȲ�������ĸ����ӵ� target/current�����Զ��� WAVE_SPD ͨ����
        if (0 == strcmp(channel_str, "WAVE_SPD"))
        {
            uint8_t wave_wheel_valid = 1;
            uint8_t wave_wheel_idx = 0;

            if (0 == strcmp(state_str, "LF")) {
                wave_wheel_idx = 0;
            } else if (0 == strcmp(state_str, "RF")) {
                wave_wheel_idx = 1;
            } else if (0 == strcmp(state_str, "LB")) {
                wave_wheel_idx = 2;
            } else if (0 == strcmp(state_str, "RB")) {
                wave_wheel_idx = 3;
            } else {
                wave_wheel_valid = 0;
            }

            if (wave_wheel_valid)
            {
                Debug_WaveSpeed_SelectWheel(wave_wheel_idx);
                Debug_Channel_Set(DBG_CH_WAVE_SPD, 1);

                char buf[64];
                sprintf(buf, "OK DBG WAVE_SPD=%s ON\r\n", state_str);
                uart_reply_str(buf);
                return;
            }
        }
        
        // ===================== YRSPD yaw-rate + single wheel speed waveform =====================
        // ֧�֣�DBG YRSPD LF/RF/LB/RB [ON]���Լ� DBG YRSPD OFF��
        if (0 == strcmp(channel_str, "YRSPD"))
        {
            char wheel_str[8] = {0};
            char action_str[8] = {0};
            int used = 0;
            int action_used = 0;
            char *tail = NULL;
            uint8_t wheel = CONTROL_WHEEL_LF;
            uint8_t enable = 1;

            if (sscanf(state_str, "%7s%n", wheel_str, &used) != 1)
            {
                reply_err("BAD_PARAM");
                return;
            }

            tail = ltrim_ascii(state_str + used);

            if (0 == strcmp(wheel_str, "OFF") || 0 == strcmp(wheel_str, "0"))
            {
                if (*tail != '\0')
                {
                    reply_err("BAD_PARAM");
                    return;
                }

                Debug_Channel_Set(DBG_CH_YRATE_SPEED, 0);
                uart_reply_str("OK DBG YRSPD OFF\r\n");
                return;
            }

            if (0 == strcmp(wheel_str, "LF")) {
                wheel = CONTROL_WHEEL_LF;
            } else if (0 == strcmp(wheel_str, "RF")) {
                wheel = CONTROL_WHEEL_RF;
            } else if (0 == strcmp(wheel_str, "LB")) {
                wheel = CONTROL_WHEEL_LB;
            } else if (0 == strcmp(wheel_str, "RB")) {
                wheel = CONTROL_WHEEL_RB;
            } else {
                reply_err("BAD_PARAM");
                return;
            }

            if (*tail != '\0')
            {
                if (sscanf(tail, "%7s%n", action_str, &action_used) != 1)
                {
                    reply_err("BAD_VALUE");
                    return;
                }

                if (0 == strcmp(action_str, "ON") || 0 == strcmp(action_str, "1")) {
                    enable = 1;
                } else if (0 == strcmp(action_str, "OFF") || 0 == strcmp(action_str, "0")) {
                    enable = 0;
                } else {
                    reply_err("BAD_VALUE");
                    return;
                }

                tail = ltrim_ascii(tail + action_used);
                if (*tail != '\0')
                {
                    reply_err("BAD_PARAM");
                    return;
                }
            }

            Debug_YRateSpeed_SelectWheel(wheel);
            Debug_Channel_Set(DBG_CH_YRATE_SPEED, enable);

            {
                char buf[64];
                sprintf(buf, "OK DBG YRSPD %s %s\r\n", wheel_str, enable ? "ON" : "OFF");
                uart_reply_str(buf);
            }
            return;
        }

        // 2. ���� State (֧�� ON/1 �� OFF/0)
        // ===================== POSTUNE integrated position-loop waveform =====================
        if (0 == strcmp(channel_str, "POSTUNE"))
        {
            uint8_t wheel = CONTROL_WHEEL_LF;

            if (0 == strcmp(state_str, "ON")) {
                Debug_Channel_Set(DBG_CH_POSTUNE, 1);
                uart_reply_str("OK DBG POSTUNE ON\r\n");
                return;
            }

            if (0 == strcmp(state_str, "OFF")) {
                Debug_Channel_Set(DBG_CH_POSTUNE, 0);
                uart_reply_str("OK DBG POSTUNE OFF\r\n");
                return;
            }

            if (0 == strcmp(state_str, "LF")) {
                wheel = CONTROL_WHEEL_LF;
            } else if (0 == strcmp(state_str, "RF")) {
                wheel = CONTROL_WHEEL_RF;
            } else if (0 == strcmp(state_str, "LB")) {
                wheel = CONTROL_WHEEL_LB;
            } else if (0 == strcmp(state_str, "RB")) {
                wheel = CONTROL_WHEEL_RB;
            } else {
                reply_err("BAD_VALUE");
                return;
            }

            Debug_PosTune_SelectWheel(wheel);

            {
                char buf[64];
                sprintf(buf, "OK DBG POSTUNE %s\r\n", state_str);
                uart_reply_str(buf);
            }
            return;
        }

        uint8_t enable = 0;
        if (0 == strcmp(state_str, "ON") || 0 == strcmp(state_str, "1")) {
            enable = 1;
        } else if (0 == strcmp(state_str, "OFF") || 0 == strcmp(state_str, "0")) {
            enable = 0;
        } else {
            reply_err("BAD_VALUE");
            return;
        }
        
        // 3. ���� Channel ��Ӧ��
        if (0 == strcmp(channel_str, "ALL")) {
            if (enable) g_debug_channels = DBG_CH_ALL; // ȫ��
            else Debug_Channel_ClearAll();             // ����ģʽ
            reply_ok("ALL", "DBG", enable ? 1.0f : 0.0f);
            return;
        }
        
        Debug_Channel_e target_ch = DBG_CH_NONE;
        if (0 == strcmp(channel_str, "MOTOR_RAW")) target_ch = DBG_CH_MOTOR_RAW;
        else if (0 == strcmp(channel_str, "WAVE_SPD")) target_ch = DBG_CH_WAVE_SPD;
        else if (0 == strcmp(channel_str, "WAVE_YAW")) target_ch = DBG_CH_WAVE_YAW;
        else if (0 == strcmp(channel_str, "ODOM"))     target_ch = DBG_CH_ODOM;
        else if (0 == strcmp(channel_str, "FSM"))      target_ch = DBG_CH_FSM;
        else if (0 == strcmp(channel_str, "TRACK"))    target_ch = DBG_CH_TRACK;
        else if (0 == strcmp(channel_str, "MAP"))      target_ch = DBG_CH_MAP;
        else if (0 == strcmp(channel_str, "VISION"))   target_ch = DBG_CH_VISION;
        else if (0 == strcmp(channel_str, "RAW_GZ"))   target_ch = DBG_CH_RAW_GZ; // <--- [��������]
        else if (0 == strcmp(channel_str, "COMP_YAW")) target_ch = DBG_CH_COMP_YAW;
        else if (0 == strcmp(channel_str, "DEADZONE")) target_ch = DBG_CH_DEADZONE; 
        else if (0 == strcmp(channel_str, "MAP_TS"))   target_ch = DBG_CH_MAP_TS;
        else if (0 == strcmp(channel_str, "MAP_HR"))   target_ch = DBG_CH_MAP_HR; // <--- ������������ MAP_HR �ַ���
        else if (0 == strcmp(channel_str, "GO"))       target_ch = DBG_CH_GO; // <--- ��������GO ͨ��
        else if (0 == strcmp(channel_str, "ACCEL") || 0 == strcmp(channel_str, "ACC")) target_ch = DBG_CH_ACCEL;
        else if (0 == strcmp(channel_str, "IMU660RA_CMP") || 0 == strcmp(channel_str, "IMU_CMP")) target_ch = DBG_CH_IMU660RA_CMP;
        else if (0 == strcmp(channel_str, "IMU660RA_UPPER") || 0 == strcmp(channel_str, "IMU_UPPER") || 0 == strcmp(channel_str, "IMU660RA_STATUS")) target_ch = DBG_CH_IMU660RA_UPPER;
        else if (0 == strcmp(channel_str, "IMU660RA_YAW")) target_ch = DBG_CH_IMU660RA_YAW_VOFA;
        else if (0 == strcmp(channel_str, "IMU_YAW_CMP")) target_ch = DBG_CH_IMU_YAW_CMP_VOFA;
        else if (0 == strcmp(channel_str, "YRATE") || 0 == strcmp(channel_str, "WZRATE")) target_ch = DBG_CH_YRATE;
        else if (0 == strcmp(channel_str, "YAWCAS")) target_ch = DBG_CH_YAWCAS;
        else if (0 == strcmp(channel_str, "POS")) target_ch = DBG_CH_POS;
        else if (0 == strcmp(channel_str, "WHEEL_SPD4") || 0 == strcmp(channel_str, "SPD4")) target_ch = DBG_CH_WHEEL_SPD4_ABS;
        else if (0 == strcmp(channel_str, "WHEEL_PWM4") || 0 == strcmp(channel_str, "PWM4")) target_ch = DBG_CH_WHEEL_PWM4_ABS;
        else {
            reply_err("BAD_PARAM");
            return;
        }
        
        // 4. ���õײ��ͨ������ API
        Debug_Channel_Set(target_ch, enable);

        /*
         * DBG MAP ON also requests exactly one map at the fixed debug
         * coordinate 0000.  Write the request frame directly to the vision
         * UART; do not start the generic multi-frame request transaction.
         */
        if (target_ch == DBG_CH_MAP && enable)
        {
            static const uint8_t map_request_frame[7] = {
                '{', 'M', '0', '0', '0', '0', '}'
            };

            if (!VisionUart_Write(map_request_frame,
                                  (uint32_t)sizeof(map_request_frame)))
            {
                Debug_Channel_Set(DBG_CH_MAP, 0U);
                reply_err("MAP_REQUEST_FAILED");
                return;
            }
        }
        
        // �ظ�ȷ�ϣ����� VOFA+ �������
        char buf[64];
        if (target_ch == DBG_CH_POS) {
            sprintf(buf, "OK DBG POS %s\r\n", enable ? "ON" : "OFF");
        } else if (target_ch == DBG_CH_WHEEL_SPD4_ABS) {
            sprintf(buf, "OK DBG WHEEL_SPD4=%s\r\n", enable ? "ON" : "OFF");
        } else if (target_ch == DBG_CH_WHEEL_PWM4_ABS) {
            sprintf(buf, "OK DBG WHEEL_PWM4=%s\r\n", enable ? "ON" : "OFF");
        } else {
            sprintf(buf, "OK DBG %s=%s\r\n", channel_str, enable ? "ON" : "OFF");
        }
        uart_reply_str(buf);
        
        return;
    }


    //// ===================== [����] MOV ָ�� (MOV X Y) =====================
    if (0 == strcmp(obj, "MOV"))
    {
        NAV_MANUAL_TAKEOVER(); // <-- ������ռ
        // ��ʽ: MOV 100 50
        float tx, ty;
        // ʹ��֮ǰ����� parse_vec3 (��Ȼ���ǽ���3�������ǿ�����д����2�����߸���)
        // �������д���� X Y
        char *p_args = ltrim_ascii(p); // ��ʱ p ָ�������
        
        char *end = NULL;
        tx = strtof(p_args, &end);
        if (end == p_args) { reply_err("BAD_VALUE"); return; }
        
        p_args = ltrim_ascii(end);
        ty = strtof(p_args, &end);
        if (end == p_args) { reply_err("BAD_VALUE"); return; }
        
        // ִ��

        Move_To_WithMinSpeed(tx, ty);
        
        char buf[64];
        sprintf(buf, "OK MOV Target=%.1f,%.1f\r\n", tx, ty);
        uart_reply_str(buf);
        return;
    }

    // ===================== [����] GO ָ�� (GO xx xx / GO xx.x xx.x) =====================
    if (0 == strcmp(obj, "GO"))
    {
        NAV_MANUAL_TAKEOVER(); // ��ռ��������̿���Ȩ
        
        char *p_args = ltrim_ascii(p);
        
        // ��ֳ� arg1 �� arg2 �ַ���
        char *space_ptr = p_args;
        while (*space_ptr && *space_ptr != ' ' && *space_ptr != '\t') space_ptr++;
        
        if (*space_ptr == '\0') { 
            reply_err("BAD_FORMAT"); 
            return; 
        }
        
        *space_ptr = '\0'; // �ض��ַ���
        char *arg1 = p_args;
        char *arg2 = ltrim_ascii(space_ptr + 1);
        
        if (*arg2 == '\0') {
            reply_err("BAD_FORMAT");
            return;
        }

        // ��ȡ��ֵ
        float gx = strtof(arg1, NULL);
        float gy = strtof(arg2, NULL);

        // �������߼����ж��ַ������Ƿ����С���㣬���û�У��Զ��� 0.5 �ߵ���������
        if (strchr(arg1, '.') == NULL) gx += 0.5f;
        if (strchr(arg2, '.') == NULL) gy += 0.5f;

        // ��������ת������������ (������� GRID_SIZE_CM��Ĭ��20)
        float tx_cm = gx * GRID_SIZE_CM; 
        float ty_cm = gy * GRID_SIZE_CM;

        // ֱ�Ӵ���λ�ñջ�
        Move_To(tx_cm, ty_cm);
        
        char buf[128];
        sprintf(buf, "OK GO Grid=(%.1f,%.1f) OdomTarget=(%.1f,%.1f)\r\n", gx, gy, tx_cm, ty_cm);
        uart_reply_str(buf);
        return;
    }

    // ===================== [�޸�] APP ս���ֽ�ָ�� =====================
    // ��ʽ��APP <X> <Y> [MODE] [OBS] 
    // ���磺APP 5 5 (Ĭ������ѡ�� + �Զ�ת��) 
    //       APP 5 5 X 0 (ǿ��ͣ��X�ᣬ�Ҳ�ת��)
   if (0 == strcmp(obj, "APP"))
    {
        NAV_MANUAL_TAKEOVER();
        App_Action_Stop();

        char *p_args = ltrim_ascii(p);
        char *end = NULL;
        float tx = strtof(p_args, &end);
        p_args = ltrim_ascii(end);
        float ty = strtof(p_args, &end);

        Action_App_Mode_t mode = APP_MODE_AUTO;
        uint8_t obs_enable = 1; // Ĭ�Ͽ���ת��

        p_args = ltrim_ascii(end);
        if (*p_args != '\0') {
            if (p_args[0] == 'X') mode = APP_MODE_X_AXIS;
            else if (p_args[0] == 'Y') mode = APP_MODE_Y_AXIS;
            
            p_args = ltrim_ascii(p_args + 1);
            if (*p_args != '\0') obs_enable = (strtof(p_args, &end) > 0.5f) ? 1 : 0;
        }

        // ���ؼ��޸��������� 4 �����汾
        App_Action_Start_Approach((int)tx, (int)ty, mode, obs_enable, NULL);
        return;
    }

    // ===================== [����] OBS ������̬�۲�ָ�� =====================
    // ��ʽ��OBS 5 5 (�����ԭ��תͷ�������� 5,5)
   if (0 == strcmp(obj, "OBS"))
    {
        NAV_MANUAL_TAKEOVER();
        App_Posture_Stop();

        char *p_args = ltrim_ascii(p);
        char *end = NULL;
        float tgt_x = strtof(p_args, &end);
        p_args = ltrim_ascii(end);
        float tgt_y = strtof(p_args, &end);

        // �ֶ�����ʱ����ʱ��һ�³���λ��ι����
        int car_r = (int)roundf((g_odom.x_cm - GRID_OFFSET_CM) / GRID_SIZE_CM);
        int car_c = (int)roundf((g_odom.y_cm - GRID_OFFSET_CM) / GRID_SIZE_CM);
        App_Posture_LookAt_Grid(car_r, car_c, (int)tgt_x, (int)tgt_y);
        
        uart_reply_str("OK OBS\r\n");
        return;
    }

    // ===================== [�޸�] VIS ģ���Ӿ�ƫ������ =====================
    if (0 == strcmp(obj, "VIS"))
    {
        char *p_args = ltrim_ascii(p);
        
        // ֧�� VIS OFF �ر�ģ��
        if (0 == strncmp(p_args, "OFF", 3)) {
            g_sim_vis_enable = 0;
            uart_reply_str("OK VIS SIMULATOR OFF\r\n");
            return;
        }

        char *end = NULL;
        float sim_yaw = strtof(p_args, &end);
        if (end == p_args) { reply_err("BAD_VALUE"); return; }

        // ����ģ�Ⲣ��¼�Ƕ�
        g_sim_vis_enable = 1;
        g_sim_vis_angle = (int16_t)sim_yaw;

        char buf[64];
        sprintf(buf, "OK VIS SIMULATOR START: %d DEG\r\n", g_sim_vis_angle);
        uart_reply_str(buf);
        return;
    }
    
    // ===================== [����] ORBIT ����ָ�� =====================
    if (0 == strcmp(obj, "ORBIT"))
    {
        char *p_args = ltrim_ascii(p);
        upper_ascii_inplace(p_args);
 
        // ---- �����ORBIT NEXT ----
        if (0 == strncmp(p_args, "NEXT", 4))
        {
            if (App_Orbit_GetStatus() != ORBIT_WAIT_CMD)
            {
                uart_reply_str("ERR ORBIT NOT_WAITING\r\n");
            }
            else
            {
                App_Orbit_Next();
                uart_reply_str("OK ORBIT NEXT\r\n");
            }
            return;
        }
 
        // ---- �����ORBIT STOP ----
        if (0 == strncmp(p_args, "STOP", 4))
        {
            App_Orbit_Stop();
            uart_reply_str("OK ORBIT STOP\r\n");
            return;
        }
 
        // ---- �����ORBIT GET ----
        if (0 == strncmp(p_args, "GET", 3))
        {
            static const char *status_names[] = {
                "IDLE", "WAIT_CMD", "MOVE_CORNER", "MOVE_FACE",
                "POSTURE", "OBSERVE", "DONE"
            };
            Orbit_Status_t st = App_Orbit_GetStatus();
            char buf[64];
            sprintf(buf, "OK ORBIT STATUS=%s\r\n",
                    (st <= ORBIT_DONE) ? status_names[st] : "UNKNOWN");
            uart_reply_str(buf);
            return;
        }
 
        // ---- �������ORBIT <tx> <ty> <CW|CCW> ----
        NAV_MANUAL_TAKEOVER();
        App_Orbit_Stop();   // ��ֹͣ���ܲ����ľ�����
 
        char *end = NULL;
        float tx = strtof(p_args, &end);
        if (end == p_args) { reply_err("BAD_VALUE"); return; }
 
        p_args = ltrim_ascii(end);
        float ty = strtof(p_args, &end);
        if (end == p_args) { reply_err("BAD_VALUE"); return; }
 
        p_args = ltrim_ascii(end);
        upper_ascii_inplace(p_args);
 
        Orbit_Dir_t dir = ORBIT_DIR_CW;  // Ĭ��˳ʱ��
        if (0 == strncmp(p_args, "CCW", 3))
        {
            dir = ORBIT_DIR_CCW;
        }
        else if (0 == strncmp(p_args, "CW", 2))
        {
            dir = ORBIT_DIR_CW;
        }
        else if (*p_args != '\0')
        {
            reply_err("BAD_VALUE");  // ����������Ϸ�
            return;
        }
 
        App_Orbit_Start((int)tx, (int)ty, dir);
 
        if (App_Orbit_GetStatus() == ORBIT_IDLE)
        {
            // Start ʧ�ܣ�С���������������ϣ�
            uart_reply_str("ERR ORBIT NOT_ON_FACE\r\n");
        }
        else
        {
            char buf[64];
            sprintf(buf, "OK ORBIT tgt=(%d,%d) dir=%s\r\n",
                    (int)tx, (int)ty,
                    (dir == ORBIT_DIR_CW) ? "CW" : "CCW");
            uart_reply_str(buf);
        }
        return;
    }
 

        // ===================== [����] MEAS �궨ָ�� =====================
    // �÷�: MEAS +X 200 / MEAS -X 200 / MEAS +Y 200 / MEAS -Y 200
    // ԭ��: �������� �� Move_To�ջ��ܵ�Ŀ�� �� ��ʾ�����߾��߲���
    // �궨��ʽ: K = ����ʵ��ֵ(cm) / Ŀ�����(cm)
    if (0 == strcmp(obj, "MEAS"))
    {
        NAV_MANUAL_TAKEOVER();

        char *p_args = ltrim_ascii(p);

        // --- ���������ַ��� ---
        char dir_str[4] = {0};
        int i = 0;
        while (p_args[i] && p_args[i] != ' ' && p_args[i] != '\t' && i < 3)
        {
            dir_str[i] = p_args[i];
            i++;
        }
        dir_str[i] = '\0';
        p_args = ltrim_ascii(p_args + i);

        // --- �������� ---
        char *end = NULL;
        float dist = strtof(p_args, &end);
        if (end == p_args || dist <= 0.0f || dist > 500.0f)
        {
            reply_err("MEAS_BAD_DIST");
            return;
        }

        // --- ����ӳ�� �� Move_ToĿ������ ---
        // �Ե�ǰλ��Ϊԭ�����󣬰�����ƫ��
        float tx = 0.0f, ty = 0.0f;
        const char *dir_label = NULL;

        if      (0 == strcmp(dir_str, "+X")) { tx =  dist; ty = 0.0f; dir_label = "+X(FWD)"; }
        else if (0 == strcmp(dir_str, "-X")) { tx = -dist; ty = 0.0f; dir_label = "-X(BWD)"; }
        else if (0 == strcmp(dir_str, "+Y")) { tx = 0.0f; ty =  dist; dir_label = "+Y(LEFT)"; }
        else if (0 == strcmp(dir_str, "-Y")) { tx = 0.0f; ty = -dist; dir_label = "-Y(RIGHT)"; }
        else
        {
            reply_err("MEAS_BAD_DIR");  // ����ֻ���� +X -X +Y -Y
            return;
        }

        // --- ��ǰ������㣬ʹMove_ToĿ��������λ�� ---
        // ��Set_Grid(0,0)��������õ�(10,10)������ֱ�Ӳ���offset���ɾ�
        // �������нӿ�: ��raw odom��offset��������õ�ǰ����(0,0)
        {
            extern Odometry_t g_odom;
            __disable_irq();
            // ֱ�Ӱ�fusion offset������ʹg_odom����
            // (����Odometry_Set_Grid��offset���ƣ���Ŀ����Ϊ(0,0))
            extern float s_odom_raw_x_for_meas; // ���·�˵��
            __enable_irq();
        }
        // ����෽��: ֱ�ӵ������нӿڣ��ѵ�ǰ������Ϊ(0,0)
        // Odometry_Set_Grid���odom.x/yǿ���赽 gx*20+10, gy*20+10
        // ������Ҫ(0,0)��������Move_To��������ɾ�����
        // ��¼����ǰ�ĵ�ǰ���꣬Move_ToĿ�� = ��ǰ���� + ����ƫ��
        float base_x = g_odom.x_cm;
        float base_y = g_odom.y_cm;
        Move_To(base_x + tx, base_y + ty);

        // --- ���ڻظ�����֪�����߱��β������� ---
        char buf[128];
        sprintf(buf,
            "OK MEAS dir=%s dist=%.1fcm target=(%.1f,%.1f)\r\n"
            "  >> ��ͣ�Ⱥ��þ��߲���ʵ��λ�ƣ�����ʽ: K=ʵ��/%.1f\r\n",
            dir_label, dist,
            base_x + tx, base_y + ty,
            dist);
        uart_reply_str(buf);
        return;
    }
    
// ===================== [�޸�] HOME ���ط�����ָ�� =====================
    if (0 == strcmp(obj, "HOME"))
    {
        NAV_MANUAL_TAKEOVER(); // ��ͣ����ǰ����
        
        char *p_args = ltrim_ascii(p);
        
        // 1. ����: HOME GET
        if (0 == strncmp(p_args, "GET", 3)) {
            static const char *rh_state_names[] = {
                "IDLE", "PLANNING", "FOLLOWING", "ARRIVED", "FAILED"
            };
            ReturnHome_State_t st = Return_Home_GetState();
            char buf[64];
            sprintf(buf, "OK HOME STATUS=%s\r\n", rh_state_names[st]);
            uart_reply_str(buf);
            return;
        }

        // 2. ����: HOME SIM (����λ��α���ͼ����)
        if (0 == strncmp(p_args, "SIM", 3)) {
            extern Map_State_t g_map_state;
            g_map_state.is_valid = 1; 
            uart_reply_str("OK HOME SIM (MAP FORCED VALID)\r\n");
            return;
        }

        // 3. �������������� HOME AUTO��ֱ�������Զ��ͽ�����
        if (0 == strncmp(p_args, "AUTO", 4)) {
            Return_Home_Start(RH_ZONE_AUTO);
            uart_reply_str("OK HOME AUTO STARTED\r\n");
            return;
        }

        // 4. �������������: HOME 0, HOME 1 �� HOME 2
        char *end = NULL;
        int zone = (int)strtof(p_args, &end);
        
        if (zone == 0) {
            // �������� 0 ͬ�������Զ�ģʽ
            Return_Home_Start(RH_ZONE_AUTO);
            uart_reply_str("OK HOME AUTO STARTED\r\n");
        } else if (zone == 1) {
            Return_Home_Start(RH_ZONE_1);
            uart_reply_str("OK HOME ZONE_1 STARTED\r\n");
        } else if (zone == 2) {
            Return_Home_Start(RH_ZONE_2);
            uart_reply_str("OK HOME ZONE_2 STARTED\r\n");
        } else {
            reply_err("BAD_ZONE (USE AUTO, 0, 1 OR 2)");
        }
        return;
    }
    
    // ===================== [����] MAP α��յ�ͼָ�� =====================
    // ��ʽ��MAP EMPTY
    if (0 == strcmp(obj, "MAP"))
    {
        char *p_args = ltrim_ascii(p);
        
        if (0 == strncmp(p_args, "EMPTY", 5)) {
            extern Map_State_t g_map_state;
            extern uint8_t g_map_debug_override;
            
            __disable_irq();
            for (int r = 0; r < MAP_ROWS; r++) {
                for (int c = 0; c < MAP_COLS; c++) {
                    g_map_state.grid[r][c] = '.';
                }
            }
            g_map_state.is_valid = 1;
            g_map_debug_override = 1;   // ��ס��Map_Poll ���ٸ���
            __enable_irq();
            
            uart_reply_str("OK MAP EMPTY LOCKED\r\n");
            return;
        }

        // ˳�ּ�һ�� MAP REAL �����������ָ�������λ���Խ�
        if (0 == strncmp(p_args, "REAL", 4)) {
            extern uint8_t g_map_debug_override;
            g_map_debug_override = 0;
            uart_reply_str("OK MAP POLL RESUMED\r\n");
            return;
        }
    }

    // ===================== [����] SET ָ�� (SET 03 05) =====================
    if (0 == strcmp(obj, "SET"))
    {
        NAV_MANUAL_TAKEOVER(); // <-- ������ռ
        float gx_f, gy_f;
        char *p_args = ltrim_ascii(p);
        
        char *end = NULL;
        gx_f = strtof(p_args, &end); // ��ȡ Grid X
        if (end == p_args) { reply_err("BAD_VALUE"); return; }
        
        p_args = ltrim_ascii(end);
        gy_f = strtof(p_args, &end); // ��ȡ Grid Y
        if (end == p_args) { reply_err("BAD_VALUE"); return; }
        
        // ���� App_Control.c ��Ľӿ�
        // ǿ��ת��Ϊ uint8_t ����
        Odometry_Set_Grid((uint8_t)gx_f, (uint8_t)gy_f);
        
        // �ظ�ȷ��
        char buf[64];
        sprintf(buf, "OK SET Grid=(%d,%d) Odom=(%.1f,%.1f)\r\n", 
                (int)gx_f, (int)gy_f, g_odom.x_cm, g_odom.y_cm);
        uart_reply_str(buf);
        return;
    }
    
    // ===================== [����] STOP ָ�� =====================
    if (0 == strcmp(obj, "STOP"))
    {
       NAV_MANUAL_TAKEOVER(); // �����������䡿���������������
        Move_Stop();
        if (App_Test_LoadFF_IsRunning())
        {
            App_Test_LoadFF_Stop();
        }
        if (App_Test_LatLoadFF_IsRunning())
        {
            App_Test_LatLoadFF_Stop();
        }
        if (App_Test_SpinFF_IsRunning())
        {
            App_Test_SpinFF_Stop();
        }
        if (App_Test_LatSpdFit_IsRunning())
        {
            App_Test_LatSpdFit_Stop();
        }
        if (App_Test_DZLoad_IsRunning())
        {
            App_Test_DZLoad_Stop();
        }
        reply_ok("ALL", "STOP", 0);
        return;
    }

  
    //===================����λ�ý���=========================

    // 3) �� PARAM / GET
    p = ltrim_ascii(p);

    int delim_len = 0;
    char *colon = find_colon(p, &delim_len);

    // ---- ��ð�ţ�ֻ���� GET ----
    if (colon == NULL)
    {
        char *kw = p;
        while (*p && *p != ' ' && *p != '\t') p++;
        char saved = *p;
        *p = '\0';

        rtrim_ascii_inplace(kw);
        kw = ltrim_ascii(kw);
        upper_ascii_inplace(kw);

        *p = saved;

        if ((0 == strcmp(obj, "YRATE") || 0 == strcmp(obj, "WZPID")) &&
            0 == strcmp(kw, "GET"))
        {
            reply_get_yrate();
            return;
        }

        if (0 == strcmp(obj, "SPDLOW") && 0 == strcmp(kw, "GET"))
        {
            reply_get_low_speed_pid();
            return;
        }

        if (0 == strcmp(kw, "GET"))
        {
            uint8 mask = 0;
            const char *obj_canon = NULL;
            if (!parse_obj_mask(obj, &mask, &obj_canon))
            {
                reply_err("BAD_OBJ");
                return;
            }

            reply_get(mask);
            return;
        }
        reply_err("BAD_FORMAT");
        return;
    }

    // 4) PARAM
    char *param = p;
    *colon = '\0';
    rtrim_ascii_inplace(param);
    param = ltrim_ascii(param);
    if (*param == '\0') { reply_err("BAD_PARAM"); return; }
    upper_ascii_inplace(param);

    // 5) VALUE
    char *val_str = colon + delim_len;
    val_str = ltrim_ascii(val_str);
    if (*val_str == '\0') { reply_err("BAD_VALUE"); return; }

    // ===================== Shared low-speed wheel PID tuning =====================
    if (0 == strcmp(obj, "SPDLOW"))
    {
        const char *param_canon = NULL;
        float value = 0.0f;
        uint8_t updated = 0u;
        if (0 == strcmp(param, "KP")) param_canon = "KP";
        else if (0 == strcmp(param, "KI")) param_canon = "KI";
        else if (0 == strcmp(param, "KD")) param_canon = "KD";
        else if (0 == strcmp(param, "SEG")) param_canon = "SEG";
        else if (0 == strcmp(param, "MODE"))
        {
            Control_SpeedPidMode_t mode;

            rtrim_ascii_inplace(val_str);
            upper_ascii_inplace(val_str);
            if (0 == strcmp(val_str, "SAFE") ||
                0 == strcmp(val_str, "CONSERVATIVE") ||
                0 == strcmp(val_str, "0"))
            {
                mode = CONTROL_SPEED_PID_MODE_SAFE;
            }
            else if (0 == strcmp(val_str, "AGGR") ||
                     0 == strcmp(val_str, "AGGRESSIVE") ||
                     0 == strcmp(val_str, "1"))
            {
                mode = CONTROL_SPEED_PID_MODE_AGGRESSIVE;
            }
            else
            {
                reply_err("BAD_VALUE");
                return;
            }

            if (!Control_SetSpeedPidMode(mode))
            {
                reply_err("OUT_OF_RANGE");
                return;
            }

            uart_reply_str((mode == CONTROL_SPEED_PID_MODE_AGGRESSIVE) ?
                           "OK SPDLOW MODE=AGGR\r\n" :
                           "OK SPDLOW MODE=SAFE\r\n");
            return;
        }
        else { reply_err("BAD_PARAM"); return; }

        if (!parse_float_strict(val_str, &value))
        {
            reply_err("BAD_VALUE");
            return;
        }

        if (0 == strcmp(param, "KP")) updated = Control_SetLowSpeedPidKp(value);
        else if (0 == strcmp(param, "KI")) updated = Control_SetLowSpeedPidKi(value);
        else if (0 == strcmp(param, "KD")) updated = Control_SetLowSpeedPidKd(value);
        else
        {
            if (value == 0.0f) updated = Control_SetLowSpeedPidSegment(0u);
            else if (value == 1.0f) updated = Control_SetLowSpeedPidSegment(1u);
            else updated = 0u;
        }

        if (!updated)
        {
            reply_err("OUT_OF_RANGE");
            return;
        }

        reply_ok("SPDLOW", param_canon, value);
        return;
    }

    //============================����λ�ñջ�����===================

    // ===================== [����] YAW �ǶȻ��������� (YAW KP:0.2) =====================
    // ===================== YRATE angular-rate loop tuning =====================
    if (0 == strcmp(obj, "YRATE") || 0 == strcmp(obj, "WZPID"))
    {
        const char *param_canon = NULL;
        yrate_tune_param_t yp = parse_yrate_param(param, &param_canon);
        if (yp == YRATE_PARAM_UNKNOWN) { reply_err("BAD_PARAM"); return; }

        float val = 0.0f;
        if (!parse_float_strict(val_str, &val)) { reply_err("BAD_VALUE"); return; }

        Control_YawRatePidParam_t ctrl_param;
        switch (yp)
        {
            case YRATE_PARAM_KP:   ctrl_param = CONTROL_YRATE_PID_PARAM_KP; break;
            case YRATE_PARAM_KI:   ctrl_param = CONTROL_YRATE_PID_PARAM_KI; break;
            case YRATE_PARAM_KD:   ctrl_param = CONTROL_YRATE_PID_PARAM_KD; break;
            case YRATE_PARAM_MAX:  ctrl_param = CONTROL_YRATE_PID_PARAM_MAX; break;
            case YRATE_PARAM_ILIM: ctrl_param = CONTROL_YRATE_PID_PARAM_ILIM; break;
            case YRATE_PARAM_DZ:   ctrl_param = CONTROL_YRATE_PID_PARAM_DZ; break;
            default: reply_err("BAD_PARAM"); return;
        }

        if (!Control_SetYawRatePidParam(ctrl_param, val))
        {
            reply_err("OUT_OF_RANGE");
            return;
        }

        reply_ok("YRATE", param_canon, val);
        return;
    }

    if (0 == strcmp(obj, "YAW"))
    {
        NAV_MANUAL_TAKEOVER(); // ��ռ
        
        const char *param_canon = NULL;
        tune_param_t tp = parse_param(param, &param_canon);
        if (tp == PARAM_UNKNOWN) { reply_err("BAD_PARAM"); return; }
        
        float val = 0.0f;
        if (!parse_float_strict(val_str, &val)) { reply_err("BAD_VALUE"); return; }
        
        // ���þɵ�ö������ pid_yaw �Ĳ���
        switch (tp)
        {
            case PARAM_KP:  pid_yaw.Kp = val; break;
            case PARAM_KI:  pid_yaw.Ki = val; break;
            case PARAM_KD:  pid_yaw.Kd = val; break;
            case PARAM_MAXPWM: pid_yaw.max_output = val; break; // ���� MAXPWM �������ٶ�
            case PARAM_DEADPWM:pid_yaw.dead_zone = val; break;  // ���� DEADPWM ������
            default: reply_err("BAD_PARAM"); return;
        }
        reply_ok("YAW", param_canon, val);
        return;
    }
    // ===================== [����] POS �������� (POS KP:1.5) =====================
    if (0 == strcmp(obj, "POS"))
    {
        pos_tune_param_t pp = parse_pos_param(param);
        if (pp == POS_PARAM_UNKNOWN) { reply_err("BAD_PARAM"); return; }

        // ����ٶ�֧���� MOV/NAV ���й�����ʵʱ���ڣ�����ռ��ǰ������
        if (pp != POS_PARAM_MIN) {
            NAV_MANUAL_TAKEOVER();
        }
        
        float val = 0.0f;
        if (!parse_float_strict(val_str, &val)) { reply_err("BAD_VALUE"); return; }
        
        // Ӧ�ò���
        switch (pp)
        {
            case POS_PARAM_KP:  g_pos_param.kp = val; break;
            case POS_PARAM_KI:  g_pos_param.ki = val; break;
            case POS_PARAM_KD:  g_pos_param.kd = val; break;
            case POS_PARAM_MAX: g_pos_param.max_speed = val; break;
            case POS_PARAM_TOL:
                if (val < 0.1f || val > 10.0f) {
                    reply_err("OUT_OF_RANGE");
                    return;
                }
                g_pos_param.dist_tolerance = val;
                break;
            case POS_PARAM_WAIT:g_pos_param.arrive_wait_ms = val; break; // ��������Ӧ�� WAIT ����
            case POS_PARAM_MIN:
                if (!Control_SetPositionMinSpeed(val)) {
                    reply_err("OUT_OF_RANGE");
                    return;
                }
                break;
            default: break;
        }
        
        reply_ok("POS", param, val);
        return;
    }
        //============================����λ�ñջ�����===================

        // ===================== [����] ODOM �ںϲ������� (ODOM KSTOP:0.8) =====================
    if (0 == strcmp(obj, "ODOM"))
    {
        NAV_MANUAL_TAKEOVER(); // ��ռ
        odom_tune_param_t op = parse_odom_param(param);
        if (op == ODOM_PARAM_UNKNOWN) { reply_err("BAD_PARAM"); return; }
        
        float val = 0.0f;
        if (!parse_float_strict(val_str, &val)) { reply_err("BAD_VALUE"); return; }
        
        // Ӧ�ò���
        switch (op)
        {
            case ODOM_PARAM_KSTOP:  
                if (val < 0.0f || val > 1.0f) { reply_err("OUT_OF_RANGE"); return; }
                g_fusion_k_stop = val; 
                break;
            case ODOM_PARAM_HR:
                uart_reply_str("ERR ODOM_HR_DEPRECATED\r\n");
                return;
            default: break;
        }
        
        reply_ok("ODOM", param, val);
        return;
    }

    // 6) OBJ mask
    uint8 mask = 0;
    const char *obj_canon = NULL;
    if (!parse_obj_mask(obj, &mask, &obj_canon))
    {
        reply_err("BAD_OBJ");
        return;
    }

    // ===================== ���߾ɲ�����KP/KI/KD/MAXPWM/DEADPWM/SPD�� =====================
    const char *param_canon = NULL;
    tune_param_t tp = parse_param(param, &param_canon);
    if (tp != PARAM_UNKNOWN)
    {
        float value = 0.0f;
        if (!parse_float_strict(val_str, &value))
        {
            reply_err("BAD_VALUE");
            return;
        }

        if (tp == PARAM_SPD)
        {
            // SPD is a wheel-level motion command: release every competing
            // motor owner before writing the new wheel target.
            WHEEL_MANUAL_TAKEOVER();
        }
        else
        {
            // Parameter tuning keeps the current control mode unchanged.
            NAV_MANUAL_TAKEOVER();
        }

        // Write after takeover so stop/clear logic cannot erase a new target.
        if (!apply_param_atomic(mask, tp, value))
        {
            reply_err("OUT_OF_RANGE");
            return;
        }

        if (tp == PARAM_SPD)
        {
            Control_SetMode(MODE_WHEEL);
        }

        reply_ok(obj_canon, param_canon, value);
        return;
    }

    // ===================== �������̲�����ֻ���� OBJ=ALL�� =====================
    const char *chs_canon = NULL;
    chs_param_t cp = parse_chassis_param(param, &chs_canon);
    if (cp == CHS_PARAM_UNKNOWN)
    {
        reply_err("BAD_PARAM");
        return;
    }


    // ����A�����̿���ֻ���� ALL ����
    if (mask != 0x0F)
    {
        reply_err("BAD_OBJ");
        return;
    }

    if (cp == CHS_PARAM_YAW)
    {
        rtrim_ascii_inplace(val_str);
        upper_ascii_inplace(val_str);

        if (0 == strcmp(val_str, "FREE"))
        {
            NAV_MANUAL_TAKEOVER();
            Chassis_SetYawFree();
            uart_reply_str("OK ALL YAW=FREE\r\n");
            return;
        }

        if (0 == strcmp(val_str, "LOCK0"))
        {
            NAV_MANUAL_TAKEOVER();
            Chassis_SetYawLock(0.0f);
            uart_reply_str("OK ALL YAW=LOCK0\r\n");
            return;
        }

        if (0 == strcmp(val_str, "LOCKCUR"))
        {
            float target;
            char out[96];

            if (!App_IMU660RA_IsCalibrated())
            {
                reply_err("IMU_NOT_CALIBRATED");
                return;
            }

            target = App_IMU660RA_GetYawDeg();
            NAV_MANUAL_TAKEOVER();
            Chassis_SetYawLock(target);
            sprintf(out, "OK ALL YAW=LOCKCUR target=%.1f\r\n", target);
            uart_reply_str(out);
            return;
        }

        if (0 == strcmp(val_str, "GET"))
        {
            reply_get_yaw_mode();
            return;
        }

        {
            float deg = 0.0f;
            if (!parse_float_strict(val_str, &deg))
            {
                reply_err("BAD_VALUE");
                return;
            }

            NAV_MANUAL_TAKEOVER();
            Chassis_SetYawTarget(deg);
            reply_ok("ALL", "TRN", deg);
            return;
        }
    }

    if (cp == CHS_PARAM_TRN)
    {
        float deg = 0.0f;
        if (!parse_float_strict(val_str, &deg))
        {
            reply_err("BAD_VALUE");
            return;
        }

        NAV_MANUAL_TAKEOVER(); // ��ռ���� (�����)

        // ���øղ�д�Ľӿ�
        Chassis_SetYawTarget(deg);
        
        reply_ok("ALL", "TRN", deg);
        return;
    }

    // һЩ�����Ľ�����Χ���������Ҫ�ſ�/�ս��������Ｔ�ɣ�
    // vx/vy ��λ cm/s��wz ��λ rad/s
    const float VXY_MIN = -500.0f;
    const float VXY_MAX =  500.0f;
    const float WZ_MIN  = -15.0f;
    const float WZ_MAX  =  15.0f;
    const float MAXW_MIN = -500.0f;
    const float MAXW_MAX =  500.0f;

    if (cp == CHS_PARAM_VEC)
    {
        float vx, vy, wz;
        if (!parse_vec3(val_str, &vx, &vy, &wz))
        {
            reply_err("BAD_VALUE");
            return;
        }

        if (vx < VXY_MIN || vx > VXY_MAX || vy < VXY_MIN || vy > VXY_MAX || wz < WZ_MIN || wz > WZ_MAX)
        {
            reply_err("OUT_OF_RANGE");
            return;
        }

        CHASSIS_MANUAL_TAKEOVER();

        if (App_IMU660RA_IsCalibrated())
        {
            Chassis_SetYawLock(App_IMU660RA_GetYawDeg());
        }

        // ͬʱ���������������е� MODE_CHASSIS
        Chassis_SetTarget(vx, vy, wz);

        // �ذ�������Ҫ���ͳһ��ʽ������������ 3 �У��� W ͳһ���� WZ(rad/s)��
        reply_ok("ALL", "VX", vx);
        reply_ok("ALL", "VY", vy);
        reply_ok("ALL", "WZ", wz);
        return;
    }

    if (cp == CHS_PARAM_CHSCLR)
    {
        float v = 0.0f;
        if (!parse_float_strict(val_str, &v))
        {
            reply_err("BAD_VALUE");
            return;
        }

        // ֻ���� 1 ��Ϊ��ִ�����㡱
        if (fabsf(v - 1.0f) > 1e-6f)
        {
            reply_err("BAD_VALUE");
            return;
        }

        NAV_MANUAL_TAKEOVER();

        Chassis_ClearTarget();              // ���㲢���� MODE_CHASSIS
        reply_ok("ALL", "CHSCLR", 1.0f);
        return;
    }

    if (cp == CHS_PARAM_MAXWSPD)
    {
        float v = 0.0f;
        if (!parse_float_strict(val_str, &v))
        {
            reply_err("BAD_VALUE");
            return;
        }
        if (v < MAXW_MIN || v > MAXW_MAX)
        {
            reply_err("OUT_OF_RANGE");
            return;
        }

        // ע�⣺<=0 ��ʾ�رչ�һ���޷������������ʱ�رգ�����������ԣ�
        Chassis_SetMaxWheelSpeed(v);
        reply_ok("ALL", "MAXWSPD", v);
        return;
    }

    if (cp == CHS_PARAM_RAMP)
    {
        uint8_t enable;
        rtrim_ascii_inplace(val_str);
        upper_ascii_inplace(val_str);

        if (0 == strcmp(val_str, "GET"))
        {
            char out[48];
            sprintf(out, "OK ALL RAMP=%u\r\n", Control_GetSpeedRampEnable());
            uart_reply_str(out);
            return;
        }

        if ((0 == strcmp(val_str, "ON")) || (0 == strcmp(val_str, "1")))
        {
            enable = 1u;
        }
        else if ((0 == strcmp(val_str, "OFF")) || (0 == strcmp(val_str, "0")))
        {
            enable = 0u;
        }
        else
        {
            float v = 0.0f;
            if (!parse_float_strict(val_str, &v) ||
                !((fabsf(v - 0.0f) < 1e-6f) || (fabsf(v - 1.0f) < 1e-6f)))
            {
                reply_err("BAD_VALUE");
                return;
            }
            enable = (v > 0.5f) ? 1u : 0u;
        }

        Control_SetSpeedRampEnable(enable);
        reply_ok("ALL", "RAMP", (float)enable);
        return;
    }
    if (cp == CHS_PARAM_VX)
    {
        float v = 0.0f;
        if (!parse_float_strict(val_str, &v)) { reply_err("BAD_VALUE"); return; }
        if (v < VXY_MIN || v > VXY_MAX) { reply_err("OUT_OF_RANGE"); return; }

        CHASSIS_MANUAL_TAKEOVER();

        Chassis_SetYawFree();
        Chassis_SetTarget(v, 0.0f, 0.0f);   // pure VX command
        reply_ok("ALL", "VX", v);
        return;
    }

    if (cp == CHS_PARAM_VY)
    {
        float v = 0.0f;
        if (!parse_float_strict(val_str, &v)) { reply_err("BAD_VALUE"); return; }
        if (v < VXY_MIN || v > VXY_MAX) { reply_err("OUT_OF_RANGE"); return; }

        CHASSIS_MANUAL_TAKEOVER();

        Chassis_SetYawFree();
        Chassis_SetTarget(0.0f, v, 0.0f);   // pure VY command
        reply_ok("ALL", "VY", v);
        return;
    }

    // W / WZ��rad/s��WDEG��deg/s������ͳһ WZ(rad/s)��
    if (cp == CHS_PARAM_WZ || cp == CHS_PARAM_WDEG)
    {
        float v = 0.0f;
        if (!parse_float_strict(val_str, &v)) { reply_err("BAD_VALUE"); return; }

        float wz = v;
        if (cp == CHS_PARAM_WDEG)
        {
            wz = v * MECANUM_DEG2RAD;       // deg/s -> rad/s
        }

        if (wz < WZ_MIN || wz > WZ_MAX) { reply_err("OUT_OF_RANGE"); return; }

        CHASSIS_MANUAL_TAKEOVER();

        Chassis_SetTarget(0.0f, 0.0f, wz);  // pure WZ command
        reply_ok("ALL", "WZ", wz);          // ����ͳһ WZ(rad/s)
        return;
    }

    // �������߲�������
    reply_err("BAD_PARAM");
}


// ====================== ��ѭ����ѯ��ڣ��� FIFO -> ƴ�� -> handle_line ======================
void WirelessTune_Poll(void)
{
    uint8 rx[TUNE_RX_CHUNK];
    uint32 total = 0;

    while (total < TUNE_PROCESS_BUDGET_BYTES)
    {
        // ��������ٶ� debug ring�����Ƕ������Լ��� RX ring
        uint32 n = WirelessUart_RxRead(rx, (uint32)sizeof(rx));
        if (n == 0) break;

        total += n;

        for (uint32 i = 0; i < n; i++)
        {
            uint8 ch = rx[i];

            if (ch == '\r') continue;   // ���� \r\n
            if (ch == 0)   continue;    // ���� NUL

            // ��������ģʽ��ֻ�ȵ� \n �ٸ�λ���ش�
            if (s_discard_mode)
            {
                if (ch == '\n')
                {
                    s_discard_mode = 0;
                    s_line_len = 0;
                    if (s_overflow_pending)
                    {
                        s_overflow_pending = 0;
                        reply_err("LINE_TOO_LONG");
                    }
                }
                continue;
            }

            // �н���������������
            if (ch == '\n')
            {
                if (s_line_len == 0) continue;
                s_line_buf[s_line_len] = '\0';
                handle_line(s_line_buf);
                s_line_len = 0;
                continue;
            }

            // ��ͨ�ַ���д���л���
            if (s_line_len < (TUNE_LINE_BUF_MAX - 1))
            {
                s_line_buf[s_line_len++] = (char)ch;
            }
            else
            {
                s_discard_mode = 1;
                s_overflow_pending = 1;
            }
        }
    }

    // �ؼ���ÿ�� Poll ����һ�� TX��������������Ȼ�ذ����ѹ
    WirelessUart_TxPoll(128);
}
