#ifndef _VISION_POSITION_H_
#define _VISION_POSITION_H_

#include <stdint.h>

#define VISION_POSITION_ADAPTIVE_MIN_SAMPLE_COUNT 2U
#define VISION_POSITION_SAMPLE_COUNT 3U

typedef struct {
    uint16_t x_centi_grid;
    uint16_t y_centi_grid;
    uint32_t last_update_ms;
    uint32_t valid_frame_count;
    uint32_t error_frame_count;
    uint8_t is_valid;
} VisionPosition_Snapshot_t;

typedef enum {
    VISION_POSITION_FEED_CONTINUE = 0,
    VISION_POSITION_FEED_COMPLETE,
    VISION_POSITION_FEED_DISCARD
} VisionPosition_FeedResult_t;

typedef enum {
    VISION_POSITION_FUSION_NONE = 0,
    VISION_POSITION_FUSION_REPEAT,
    VISION_POSITION_FUSION_CLOSE_PAIR,
    VISION_POSITION_FUSION_AVERAGE_THREE,
    VISION_POSITION_FUSION_AVERAGE_TWO
} VisionPosition_FusionMode_t;

typedef struct {
    VisionPosition_Snapshot_t samples[VISION_POSITION_SAMPLE_COUNT];
    uint8_t sample_count;
    VisionPosition_FusionMode_t fusion_mode;
    float final_x_grid;
    float final_y_grid;
    float final_x_cm;
    float final_y_cm;
    uint8_t final_grid_x;
    uint8_t final_grid_y;
    uint8_t request_grid_x;
    uint8_t request_grid_y;
    uint8_t success;
} VisionPosition_ThreeFrameResult_t;

void VisionPosition_Init(void);
void VisionPosition_StartFrame(void);
VisionPosition_FeedResult_t VisionPosition_PushByte(uint8_t ch);
void VisionPosition_AbortFrame(void);
uint8_t VisionPosition_GetSnapshot(VisionPosition_Snapshot_t *out);
void VisionPosition_DebugPoll(void);

/* 2+1 自适应坐标事务：解析层仍只负责单帧合法性。 */
void VisionPosition_ThreeFrameBegin(uint8_t request_grid_x,
                                    uint8_t request_grid_y);
/* Scoped opt-in for a two-cell transaction; normal position requests stay exact-grid. */
uint8_t VisionPosition_ThreeFrameAllowAlternateGrid(
    uint8_t alternate_grid_x, uint8_t alternate_grid_y);
/* Scoped opt-in for fine-adjust judging: accept the request grid and its
 * four cardinal neighbours. Diagonal and two-cell offsets remain invalid. */
uint8_t VisionPosition_ThreeFrameAllowCardinalNeighbors(void);
uint8_t VisionPosition_ThreeFrameAdd(
    const VisionPosition_Snapshot_t *sample);
uint8_t VisionPosition_TryFinalizeAfterTwoFrames(void);
uint8_t VisionPosition_ThreeFrameFinalize(void);
void VisionPosition_ThreeFrameFail(void);
uint8_t VisionPosition_GetThreeFrameResult(
    VisionPosition_ThreeFrameResult_t *out);
const char *VisionPosition_FusionModeText(
    VisionPosition_FusionMode_t mode);

#endif
