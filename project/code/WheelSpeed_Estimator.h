/*
 * Boundary:
 * This module only converts Encoder_RawSample_t into Wheel_Speed_t.
 * It does not read encoder hardware or clear encoder counters.
 * It does not own PID, PWM, odometry, navigation, or action logic.
 * It is not wired into the existing data flow at this stage.
 */
#ifndef WHEEL_SPEED_ESTIMATOR_H
#define WHEEL_SPEED_ESTIMATOR_H

#include "Sensor_Types.h"

Wheel_Speed_t WheelSpeed_Estimator_FromRawSample(Encoder_RawSample_t raw_sample, float encoder_to_speed_k);

#endif
