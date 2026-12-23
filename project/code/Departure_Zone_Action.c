#include "Departure_Zone_Action.h"

#include "App_IMU.h"
#include "Driver_Uart.h"
#include "Vision_Position.h"

#include <stddef.h>
#include <stdio.h>
#include <string.h>

#define DZ_ZONE1_X_MAX              3.0f
#define DZ_ZONE2_X_MIN             12.0f
#define DZ_ZONE1_ANCHOR_X           0.0f
#define DZ_ZONE1_ANCHOR_Y           5.0f
#define DZ_ZONE1_EXIT_X             2.0f
#define DZ_ZONE1_EXIT_Y             5.0f
#define DZ_ZONE2_ANCHOR_X          15.0f
#define DZ_ZONE2_ANCHOR_Y           5.0f
#define DZ_ZONE2_EXIT_X            13.0f
#define DZ_ZONE2_EXIT_Y             5.0f
#define DZ_POSITION_MAX_AGE_MS    800U
#define DZ_TUNE_LINE_BUF_MAX      128U

static char s_dz_tune_line[DZ_TUNE_LINE_BUF_MAX];
static uint16_t s_dz_tune_len;

extern volatile uint32_t g_sys_ms;

static uint8_t dz_is_empty_home_cell(char cell)
{
    return (cell == '#' || cell == '-' || cell == 'C') ? 1U : 0U;
}

const char *Departure_Zone_Action_ZoneName(Departure_Zone_Id_t zone)
{
    switch (zone) {
    case DZ_ZONE_1: return "ZONE_1";
    case DZ_ZONE_2: return "ZONE_2";
    default:        return "UNKNOWN";
    }
}

uint8_t Departure_Zone_Action_GetTask(Departure_Zone_Id_t zone,
                                      Departure_Zone_Task_t *out_task)
{
    if (out_task == NULL) return 0U;

    memset(out_task, 0, sizeof(*out_task));
    out_task->zone = zone;
    if (zone == DZ_ZONE_1) {
        out_task->anchor.x = DZ_ZONE1_ANCHOR_X;
        out_task->anchor.y = DZ_ZONE1_ANCHOR_Y;
        out_task->exit.x = DZ_ZONE1_EXIT_X;
        out_task->exit.y = DZ_ZONE1_EXIT_Y;
        return 1U;
    }
    if (zone == DZ_ZONE_2) {
        out_task->anchor.x = DZ_ZONE2_ANCHOR_X;
        out_task->anchor.y = DZ_ZONE2_ANCHOR_Y;
        out_task->exit.x = DZ_ZONE2_EXIT_X;
        out_task->exit.y = DZ_ZONE2_EXIT_Y;
        return 1U;
    }
    out_task->zone = DZ_ZONE_UNKNOWN;
    return 0U;
}

uint8_t Departure_Zone_Action_TryLocate(
    const char map[MAP_ROWS][MAP_COLS],
    Departure_Zone_VisualPose_t *out_pose)
{
    VisionPosition_Snapshot_t position;
    uint8_t car_count = 0U;
    uint16_t row;
    uint16_t col;
    int r;
    int c;

    if (map == NULL || out_pose == NULL ||
        !VisionPosition_GetSnapshot(&position) ||
        (uint32_t)(g_sys_ms - position.last_update_ms) >=
            DZ_POSITION_MAX_AGE_MS) {
        return 0U;
    }

    for (r = 0; r < MAP_ROWS; r++) {
        for (c = 0; c < MAP_COLS; c++) {
            if (!dz_is_empty_home_cell(map[r][c])) return 0U;
            if (map[r][c] == 'C' && car_count < 255U) car_count++;
        }
    }
    if (car_count != 1U) return 0U;

    row = position.x_centi_grid / 100U;
    col = position.y_centi_grid / 100U;
    if (row >= MAP_ROWS || col >= MAP_COLS) return 0U;

    memset(out_pose, 0, sizeof(*out_pose));
    out_pose->valid = 1U;
    out_pose->coarse_row = (int8_t)row;
    out_pose->coarse_col = (int8_t)col;
    out_pose->visual_grid_row = (float)position.x_centi_grid / 100.0f;
    out_pose->visual_grid_col = (float)position.y_centi_grid / 100.0f;
    out_pose->position_frame_count = position.valid_frame_count;
    out_pose->position_last_update_ms = position.last_update_ms;
    out_pose->car_cell_count = car_count;
    return 1U;
}

uint8_t Departure_Zone_Action_BuildTask(
    const Departure_Zone_VisualPose_t *pose,
    Departure_Zone_Task_t *out_task)
{
    if (pose == NULL || out_task == NULL || !pose->valid ||
        pose->visual_grid_row < 0.0f ||
        pose->visual_grid_row >= (float)MAP_ROWS ||
        pose->visual_grid_col < 0.0f ||
        pose->visual_grid_col >= (float)MAP_COLS) {
        return 0U;
    }

    if (pose->visual_grid_row < DZ_ZONE1_X_MAX) {
        return Departure_Zone_Action_GetTask(DZ_ZONE_1, out_task);
    }
    if (pose->visual_grid_row > DZ_ZONE2_X_MIN) {
        return Departure_Zone_Action_GetTask(DZ_ZONE_2, out_task);
    }
    return 0U;
}

static void dz_forward_line(const char *line, uint16_t len)
{
    uint16_t i;
    for (i = 0U; i < len; i++) {
        App_IMU_DriftTune_RxPushByte((uint8_t)line[i]);
    }
}

static uint8_t dz_line_is_command(const char *line)
{
    while (*line == ' ' || *line == '\t') line++;
    return ((line[0] == 'D' || line[0] == 'd') &&
            (line[1] == 'Z' || line[1] == 'z') &&
            (line[2] == ' ' || line[2] == '\t' ||
             line[2] == '\r' || line[2] == '\n' || line[2] == '\0')) ? 1U : 0U;
}

void Departure_Zone_Action_Tune_RxPushByte(uint8_t ch)
{
    if (s_dz_tune_len >= (DZ_TUNE_LINE_BUF_MAX - 1U)) {
        dz_forward_line(s_dz_tune_line, s_dz_tune_len);
        App_IMU_DriftTune_RxPushByte(ch);
        s_dz_tune_len = 0U;
        return;
    }

    s_dz_tune_line[s_dz_tune_len++] = (char)ch;
    if (ch != '\n') return;

    s_dz_tune_line[s_dz_tune_len] = '\0';
    if (dz_line_is_command(s_dz_tune_line)) {
        WirelessUart_WriteString(
            "ERR DZ MOTION_DISABLED; fixed-order handoff owns home calibration and exit\r\n");
    } else {
        dz_forward_line(s_dz_tune_line, s_dz_tune_len);
    }
    s_dz_tune_len = 0U;
}
