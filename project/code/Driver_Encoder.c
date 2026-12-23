/**
  * @file    Driver_Encoder.c
  * @brief   Low-level wheel encoder sampling and basic speed conversion.
  */

/*
 * Boundary:
 * Driver_Encoder owns encoder hardware counts, counter clearing, wheel
 * direction normalization, accumulated samples, and pulse-to-speed
 * conversion. It does not own formatting, UART output, odometry,
 * navigation, or action logic.
 */

#include "Driver_Encoder.h"
#include "zf_common_headfile.h"

// Wheel encoder hardware mapping.
#define ENCODER_LF   QTIMER1_ENCODER1  // U2: C0, C1
#define ENCODER_RF   QTIMER1_ENCODER2  // U3: C2, C24
#define ENCODER_LB   QTIMER2_ENCODER1  // U4: C3, C25
#define ENCODER_RB   QTIMER3_ENCODER2  // U5: B18, B19

#define LF_PIN_A     QTIMER1_ENCODER1_CH1_C0
#define LF_PIN_B     QTIMER1_ENCODER1_CH2_C1

#define RF_PIN_A     QTIMER1_ENCODER2_CH1_C2
#define RF_PIN_B     QTIMER1_ENCODER2_CH2_C24

#define LB_PIN_A     QTIMER2_ENCODER1_CH1_C3
#define LB_PIN_B     QTIMER2_ENCODER1_CH2_C25

#define RB_PIN_A     QTIMER3_ENCODER2_CH1_B18
#define RB_PIN_B     QTIMER3_ENCODER2_CH2_B19

static volatile int16_t s_delta_lf = 0;
static volatile int16_t s_delta_rf = 0;
static volatile int16_t s_delta_lb = 0;
static volatile int16_t s_delta_rb = 0;
static volatile uint8_t s_sample_ticks = 1;

static volatile uint8_t s_enc_acc_enable = 0;
static volatile int64_t s_enc_acc_lf = 0;
static volatile int64_t s_enc_acc_rf = 0;
static volatile int64_t s_enc_acc_lb = 0;
static volatile int64_t s_enc_acc_rb = 0;
static volatile uint32_t s_enc_acc_sample_count = 0;
static volatile uint32_t s_enc_acc_total_ticks = 0;

static float Driver_Encoder_PulseToSpeed(int16_t pulses)
{
    uint8_t ticks = s_sample_ticks;
    if (ticks == 0) ticks = 1;
    return (float)pulses * (ENCODER_TO_SPEED_K / (float)ticks);
}

void Driver_Encoder_Init(void)
{
    encoder_quad_init(ENCODER_LF, LF_PIN_A, LF_PIN_B);
    encoder_quad_init(ENCODER_RF, RF_PIN_A, RF_PIN_B);
    encoder_quad_init(ENCODER_LB, LB_PIN_A, LB_PIN_B);
    encoder_quad_init(ENCODER_RB, RB_PIN_A, RB_PIN_B);

    encoder_clear_count(ENCODER_LF);
    encoder_clear_count(ENCODER_RF);
    encoder_clear_count(ENCODER_LB);
    encoder_clear_count(ENCODER_RB);
}

void Driver_Encoder_Update(uint8_t ticks)
{
    int16_t lf = encoder_get_count(ENCODER_LF);
    int16_t rf = encoder_get_count(ENCODER_RF);
    int16_t lb = encoder_get_count(ENCODER_LB);
    int16_t rb = encoder_get_count(ENCODER_RB);

    encoder_clear_count(ENCODER_LF);
    encoder_clear_count(ENCODER_RF);
    encoder_clear_count(ENCODER_LB);
    encoder_clear_count(ENCODER_RB);

    if (ticks == 0) ticks = 1;

    __disable_irq();
    s_sample_ticks = ticks;
    s_delta_lf = (int16_t)(-lf);
    s_delta_rf = rf;
    s_delta_lb = (int16_t)(-lb);
    s_delta_rb = rb;
    if (s_enc_acc_enable == 1u) {
        s_enc_acc_lf += s_delta_lf;
        s_enc_acc_rf += s_delta_rf;
        s_enc_acc_lb += s_delta_lb;
        s_enc_acc_rb += s_delta_rb;
        s_enc_acc_sample_count++;
        s_enc_acc_total_ticks += ticks;
    }
    __enable_irq();
}

Encoder_RawSample_t Driver_Encoder_GetRawSample(void)
{
    Encoder_RawSample_t sample;
    uint8_t ticks;

    __disable_irq();
    sample.delta_lf = s_delta_lf;
    sample.delta_rf = s_delta_rf;
    sample.delta_lb = s_delta_lb;
    sample.delta_rb = s_delta_rb;
    ticks = s_sample_ticks;
    __enable_irq();

    if (ticks == 0) {
        ticks = 1;
    }

    sample.dt_ms = (uint32_t)ticks * 10U;
    return sample;
}

int16_t Driver_Encoder_GetDeltaLF(void) { return s_delta_lf; }
int16_t Driver_Encoder_GetDeltaRF(void) { return s_delta_rf; }
int16_t Driver_Encoder_GetDeltaLB(void) { return s_delta_lb; }
int16_t Driver_Encoder_GetDeltaRB(void) { return s_delta_rb; }

float Driver_Encoder_GetSpeedLF(void) { return Driver_Encoder_PulseToSpeed(s_delta_lf); }
float Driver_Encoder_GetSpeedRF(void) { return Driver_Encoder_PulseToSpeed(s_delta_rf); }
float Driver_Encoder_GetSpeedLB(void) { return Driver_Encoder_PulseToSpeed(s_delta_lb); }
float Driver_Encoder_GetSpeedRB(void) { return Driver_Encoder_PulseToSpeed(s_delta_rb); }

void Driver_Encoder_AccClear(void)
{
    __disable_irq();
    s_enc_acc_lf = 0;
    s_enc_acc_rf = 0;
    s_enc_acc_lb = 0;
    s_enc_acc_rb = 0;
    s_enc_acc_sample_count = 0;
    s_enc_acc_total_ticks = 0;
    __enable_irq();
}

void Driver_Encoder_AccSetEnable(uint8_t enable)
{
    __disable_irq();
    s_enc_acc_enable = enable ? 1u : 0u;
    __enable_irq();
}

uint8_t Driver_Encoder_AccIsEnabled(void)
{
    uint8_t enable;
    __disable_irq();
    enable = s_enc_acc_enable;
    __enable_irq();
    return enable;
}

void Driver_Encoder_AccGet(Encoder_AccSample_t *out)
{
    if (out == NULL) return;

    __disable_irq();
    out->acc_lf = s_enc_acc_lf;
    out->acc_rf = s_enc_acc_rf;
    out->acc_lb = s_enc_acc_lb;
    out->acc_rb = s_enc_acc_rb;
    out->sample_count = s_enc_acc_sample_count;
    out->total_ticks = s_enc_acc_total_ticks;
    out->enabled = s_enc_acc_enable;
    __enable_irq();

    out->total_time_ms = out->total_ticks * 10U;
}
