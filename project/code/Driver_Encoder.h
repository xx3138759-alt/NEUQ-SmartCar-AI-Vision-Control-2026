#ifndef _DRIVER_ENCODER_H
#define _DRIVER_ENCODER_H

#include <stdint.h>
#include "Sensor_Types.h"

// #define ENCODER_TO_SPEED_K    0.82835f
// #define ENCODER_TO_SPEED_K    0.80170f
#define ENCODER_TO_SPEED_K 0.80680f

void Driver_Encoder_Init(void);
void Driver_Encoder_Update(uint8_t ticks);
Encoder_RawSample_t Driver_Encoder_GetRawSample(void);

int16_t Driver_Encoder_GetDeltaLF(void);
int16_t Driver_Encoder_GetDeltaRF(void);
int16_t Driver_Encoder_GetDeltaLB(void);
int16_t Driver_Encoder_GetDeltaRB(void);

float Driver_Encoder_GetSpeedLF(void);
float Driver_Encoder_GetSpeedRF(void);
float Driver_Encoder_GetSpeedLB(void);
float Driver_Encoder_GetSpeedRB(void);

void Driver_Encoder_AccClear(void);
void Driver_Encoder_AccSetEnable(uint8_t enable);
uint8_t Driver_Encoder_AccIsEnabled(void);
void Driver_Encoder_AccGet(Encoder_AccSample_t *out);

#endif
