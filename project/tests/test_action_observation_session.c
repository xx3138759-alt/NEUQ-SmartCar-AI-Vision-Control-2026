#include <assert.h>

/* Include the implementation so this host-only regression can exercise the
 * private observation blacklist without adding firmware-only test hooks. */
#include "../code/Nav_Control.h"
#include "../code/App_Action.c"

static uint32_t s_fake_map_frame;
Odometry_t g_odom;

void Move_Stop(void) {}
void App_Posture_Stop(void) {}
void App_Posture_LookAt_Grid(int car_x, int car_y, int tgt_x, int tgt_y)
{
    (void)car_x;
    (void)car_y;
    (void)tgt_x;
    (void)tgt_y;
}
Posture_Status_t App_Posture_GetStatus(void) { return POSTURE_DONE; }
Game_Mode_t Logic_Get_GameMode(void) { return GAME_MODE_STAGE2; }
void WirelessUart_WriteString(const char *text) { (void)text; }
uint8_t Map_Get_Snapshot(char out_grid[MAP_ROWS][MAP_COLS])
{
    (void)out_grid;
    return 0U;
}
PathResult_t astar_search(uint8_t maze[GRID_ROWS][GRID_COLS], Point_t start,
                          Point_t end, Point_t avoid_pos)
{
    PathResult_t result = {0};
    (void)maze;
    (void)start;
    (void)end;
    (void)avoid_pos;
    return result;
}
PathResult_t extract_optimal_corners(PathResult_t full_path)
{
    return full_path;
}
void Nav_Set_Explicit_Path(void *path_ptr) { (void)path_ptr; }
int Nav_Get_Mission_Status(void) { return 0; }
int Nav_Get_StateCode(void) { return 0; }
Nav_MissionFailReason_t Nav_Get_Mission_FailReason(void)
{
    return NAV_MISSION_FAIL_NONE;
}

uint32_t Map_GetValidFrameCount(void)
{
    return s_fake_map_frame;
}

int main(void)
{
    Point_t left = {6, 5};
    Point_t right = {8, 5};

    App_Action_Init();
    s_fake_map_frame = 146U;
    App_Action_BeginObservationSession(7, 5);
    App_Action_RecordObservationFailure(left);
    assert(s_obs_failed_count == 1U);
    assert(App_Action_ObservationFailed(left));

    /* Navigating to the alternate observation point advances the map frame.
     * The first failure must remain blacklisted for this target session. */
    s_fake_map_frame = 148U;
    App_Action_PrepareObservationFailureScope(7, 5, s_fake_map_frame);
    assert(s_obs_failed_count == 1U);
    assert(App_Action_ObservationFailed(left));
    App_Action_RecordObservationFailure(right);

    s_fake_map_frame = 151U;
    App_Action_PrepareObservationFailureScope(7, 5, s_fake_map_frame);
    assert(s_obs_failed_count == 2U);
    assert(App_Action_ObservationFailed(left));
    assert(App_Action_ObservationFailed(right));

    App_Action_EndObservationSession();
    assert(s_obs_failed_count == 0U);
    assert(!App_Action_ObservationFailed(left));
    assert(!App_Action_ObservationFailed(right));
    return 0;
}
