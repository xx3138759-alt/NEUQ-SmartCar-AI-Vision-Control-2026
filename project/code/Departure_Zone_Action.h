#ifndef _DEPARTURE_ZONE_ACTION_H_
#define _DEPARTURE_ZONE_ACTION_H_

#include "zf_common_headfile.h"
#include "Map_Perception.h"

typedef enum {
    DZ_ZONE_UNKNOWN = 0,
    DZ_ZONE_1,
    DZ_ZONE_2
} Departure_Zone_Id_t;

typedef struct {
    float x;
    float y;
} Departure_Zone_GridPoint_t;

typedef struct {
    Departure_Zone_Id_t zone;
    Departure_Zone_GridPoint_t anchor;
    Departure_Zone_GridPoint_t exit;
} Departure_Zone_Task_t;

typedef struct {
    uint8_t valid;
    int8_t coarse_row;
    int8_t coarse_col;
    float visual_grid_row;
    float visual_grid_col;
    uint32_t position_frame_count;
    uint32_t position_last_update_ms;
    uint8_t car_cell_count;
} Departure_Zone_VisualPose_t;

const char *Departure_Zone_Action_ZoneName(Departure_Zone_Id_t zone);
uint8_t Departure_Zone_Action_GetTask(Departure_Zone_Id_t zone,
                                      Departure_Zone_Task_t *out_task);
uint8_t Departure_Zone_Action_TryLocate(
    const char map[MAP_ROWS][MAP_COLS],
    Departure_Zone_VisualPose_t *out_pose);
uint8_t Departure_Zone_Action_BuildTask(
    const Departure_Zone_VisualPose_t *pose,
    Departure_Zone_Task_t *out_task);

/* UART line-chain compatibility.  DZ motion tuning is intentionally disabled. */
void Departure_Zone_Action_Tune_RxPushByte(uint8_t ch);

#endif
