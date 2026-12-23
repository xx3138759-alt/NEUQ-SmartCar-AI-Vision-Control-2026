#include "WheelSpeed_Estimator.h"

Wheel_Speed_t WheelSpeed_Estimator_FromRawSample(Encoder_RawSample_t raw_sample, float encoder_to_speed_k)
{
    Wheel_Speed_t speed;
    uint32_t ticks = raw_sample.dt_ms / 10U;

    if (ticks == 0U) {
        ticks = 1U;
    }

    speed.lf_cm_s = (float)raw_sample.delta_lf * (encoder_to_speed_k / (float)ticks);
    speed.rf_cm_s = (float)raw_sample.delta_rf * (encoder_to_speed_k / (float)ticks);
    speed.lb_cm_s = (float)raw_sample.delta_lb * (encoder_to_speed_k / (float)ticks);
    speed.rb_cm_s = (float)raw_sample.delta_rb * (encoder_to_speed_k / (float)ticks);

    return speed;
}
