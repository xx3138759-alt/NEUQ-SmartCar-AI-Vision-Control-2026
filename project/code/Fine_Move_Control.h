#ifndef _FINE_MOVE_CONTROL_H_
#define _FINE_MOVE_CONTROL_H_

#include <stdint.h>

/*
 * FineMove is an independent relative-position motion executor.
 *
 * It does NOT:
 * 1. request vision data;
 * 2. decide whether fine adjustment is needed;
 * 3. modify odometry;
 * 4. advance navigation waypoints;
 * 5. parse UART commands.
 *
 * The caller supplies a map-frame relative displacement (delta_x_cm,
 * delta_y_cm). FineMove converts it to an odometry-relative target and
 * executes it through Move_To_WithMinSpeed().
 */

#define FINE_MOVE_MIN_DISTANCE_CM       (0.05f)
/* A 20 cm grid: from the far corner of a cardinal neighbour to the target
 * centre is just under sqrt(30^2 + 10^2) cm. 32 cm covers that one-cell
 * correction while the vision judge still rejects diagonals/two-cell gaps. */
#define FINE_MOVE_MAX_DISTANCE_CM       (32.0f)
#define FINE_MOVE_TIMEOUT_MS            (3000U)
#define FINE_MOVE_TARGET_MATCH_TOL_CM   (0.05f)

typedef enum {
    FINE_MOVE_OWNER_NONE = 0,
    FINE_MOVE_OWNER_UART_DEBUG,
    FINE_MOVE_OWNER_NAV,
    FINE_MOVE_OWNER_RETURN_HOME,
    FINE_MOVE_OWNER_RACE_0205
} FineMove_Owner_t;

typedef enum {
    FINE_MOVE_START_REJECTED = 0,
    FINE_MOVE_START_ACCEPTED,
    FINE_MOVE_START_BUSY,
    FINE_MOVE_START_BAD_OWNER,
    FINE_MOVE_START_BAD_COMMAND,
    FINE_MOVE_START_BAD_TARGET,
    FINE_MOVE_START_BAD_OFFSET,
    FINE_MOVE_START_OFFSET_TOO_LARGE,
    FINE_MOVE_START_IMU_NOT_READY
} FineMove_StartResult_t;

typedef enum {
    FINE_MOVE_STATE_IDLE = 0,
    FINE_MOVE_STATE_MOVING,
    FINE_MOVE_STATE_DONE,
    FINE_MOVE_STATE_FAILED
} FineMove_State_t;

typedef enum {
    FINE_MOVE_FAIL_NONE = 0,
    FINE_MOVE_FAIL_CANCELLED,
    FINE_MOVE_FAIL_TIMEOUT,
    FINE_MOVE_FAIL_POSITION_INACTIVE,
    FINE_MOVE_FAIL_TARGET_OVERRIDDEN,
    FINE_MOVE_FAIL_RUNTIME_INVALID
} FineMove_FailReason_t;

typedef struct {
    uint8_t target_row;
    uint8_t target_col;

    /*
     * Map-frame relative displacement requested by the caller.
     * Positive X follows map row/X; positive Y follows map col/Y.
     */
    float delta_x_cm;
    float delta_y_cm;
} FineMove_Command_t;

typedef struct {
    uint8_t success;
    FineMove_FailReason_t fail_reason;

    uint8_t target_row;
    uint8_t target_col;

    float requested_dx_cm;
    float requested_dy_cm;

    float start_odom_x_cm;
    float start_odom_y_cm;

    float target_odom_x_cm;
    float target_odom_y_cm;

    float final_odom_x_cm;
    float final_odom_y_cm;

    float actual_dx_cm;
    float actual_dy_cm;
    float remaining_odom_error_cm;

    float locked_yaw_deg;
    uint32_t elapsed_ms;
} FineMove_Result_t;

typedef struct {
    FineMove_State_t state;
    FineMove_Owner_t owner;
    FineMove_FailReason_t fail_reason;

    uint8_t target_row;
    uint8_t target_col;

    float requested_dx_cm;
    float requested_dy_cm;

    float start_odom_x_cm;
    float start_odom_y_cm;

    float target_odom_x_cm;
    float target_odom_y_cm;

    float current_odom_x_cm;
    float current_odom_y_cm;
    float remaining_odom_error_cm;

    float locked_yaw_deg;
    uint32_t elapsed_ms;
} FineMove_Snapshot_t;

void FineMove_Init(void);

FineMove_StartResult_t FineMove_Start(
    FineMove_Owner_t owner,
    const FineMove_Command_t *command);

void FineMove_Update(void);

FineMove_State_t FineMove_GetState(void);
FineMove_Owner_t FineMove_GetOwner(void);
uint8_t FineMove_IsBusy(void);

uint8_t FineMove_GetSnapshot(FineMove_Snapshot_t *out);

uint8_t FineMove_TakeResult(
    FineMove_Owner_t owner,
    FineMove_Result_t *out);

uint8_t FineMove_Cancel(FineMove_Owner_t owner);
uint8_t FineMove_Release(FineMove_Owner_t owner);

#endif
