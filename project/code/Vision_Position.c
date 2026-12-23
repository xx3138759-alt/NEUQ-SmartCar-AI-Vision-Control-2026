#include "Vision_Position.h"

#include "App_Debug.h"
#include "Driver_Uart.h"
#include "Map_Perception.h"
#include "mecanum_config.h"
#include "zf_common_headfile.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define VISION_POSITION_DIGITS             8U
#define VISION_POSITION_AXIS_DIGITS        4U
#define VISION_POSITION_CENTI_PER_GRID     100U
#define VISION_POSITION_EVENT_QUEUE_SIZE   8U
#define VISION_POSITION_DEBUG_BUF_LEN      256U
#define VISION_POSITION_DEBUG_BUDGET       4U
#define VISION_POSITION_PAIR_CLOSE_CM      2.0f
#define VISION_POSITION_OUTLIER_FAR_CM     5.0f

typedef enum {
    VISION_POSITION_EVENT_NONE = 0,
    VISION_POSITION_EVENT_VALID,
    VISION_POSITION_EVENT_SHORT,
    VISION_POSITION_EVENT_LONG,
    VISION_POSITION_EVENT_NON_DIGIT,
    VISION_POSITION_EVENT_OUT_OF_RANGE,
    VISION_POSITION_EVENT_INTERRUPTED
} VisionPosition_EventType_t;

typedef struct {
    VisionPosition_EventType_t type;
    uint16_t x_centi_grid;
    uint16_t y_centi_grid;
    uint8_t received_digits;
    uint8_t bad_char;
    uint32_t valid_frame_count;
    uint32_t error_frame_count;
    uint8_t suppress_debug;
} VisionPosition_DebugEvent_t;

static VisionPosition_Snapshot_t s_position;
static uint8_t s_frame_digits[VISION_POSITION_DIGITS];
static uint8_t s_frame_digit_count;
static uint8_t s_frame_active;
static VisionPosition_DebugEvent_t s_event_queue[VISION_POSITION_EVENT_QUEUE_SIZE];
static uint8_t s_event_head;
static uint8_t s_event_tail;
static uint32_t s_event_drop_count;
static VisionPosition_ThreeFrameResult_t s_three_frame_result;
static uint8_t s_three_frame_ready;
static uint8_t s_three_frame_collecting;
static uint8_t s_three_frame_alternate_valid;
static uint8_t s_three_frame_alternate_grid_x;
static uint8_t s_three_frame_alternate_grid_y;
static uint8_t s_three_frame_allow_cardinal_neighbors;

extern volatile uint32_t g_sys_ms;

static void VisionPosition_QueueEvent(VisionPosition_EventType_t type,
                                      uint16_t x_centi_grid,
                                      uint16_t y_centi_grid,
                                      uint8_t received_digits,
                                      uint8_t bad_char)
{
    uint8_t next = (uint8_t)((s_event_head + 1U) % VISION_POSITION_EVENT_QUEUE_SIZE);
    VisionPosition_DebugEvent_t *event;

    if (next == s_event_tail) {
        s_event_drop_count++;
        return;
    }

    event = &s_event_queue[s_event_head];
    event->type = type;
    event->x_centi_grid = x_centi_grid;
    event->y_centi_grid = y_centi_grid;
    event->received_digits = received_digits;
    event->bad_char = bad_char;
    event->valid_frame_count = s_position.valid_frame_count;
    event->error_frame_count = s_position.error_frame_count;
    event->suppress_debug =
        (type == VISION_POSITION_EVENT_VALID && s_three_frame_collecting) ?
        1U : 0U;
    s_event_head = next;
}

static void VisionPosition_RecordError(VisionPosition_EventType_t type,
                                       uint8_t bad_char)
{
    s_position.error_frame_count++;
    VisionPosition_QueueEvent(type,
                              0U,
                              0U,
                              s_frame_digit_count,
                              bad_char);
    s_frame_active = 0U;
}

static void VisionPosition_RecordOutOfRange(
    uint16_t x_centi_grid,
    uint16_t y_centi_grid)
{
    s_position.error_frame_count++;

    VisionPosition_QueueEvent(
        VISION_POSITION_EVENT_OUT_OF_RANGE,
        x_centi_grid,
        y_centi_grid,
        s_frame_digit_count,
        0U);

    s_frame_active = 0U;
}


static uint16_t VisionPosition_ParseAxis(uint8_t start)
{
    uint16_t value = 0U;
    uint8_t i;

    for (i = 0U; i < VISION_POSITION_AXIS_DIGITS; i++) {
        value = (uint16_t)(value * 10U + s_frame_digits[start + i]);
    }
    return value;
}

static void VisionPosition_FinishValidFrame(void)
{
    uint16_t x_centi_grid = VisionPosition_ParseAxis(0U);
    uint16_t y_centi_grid = VisionPosition_ParseAxis(VISION_POSITION_AXIS_DIGITS);

    if ((uint32_t)x_centi_grid >=
        ((uint32_t)MAP_ROWS *
         VISION_POSITION_CENTI_PER_GRID) ||
    (uint32_t)y_centi_grid >=
        ((uint32_t)MAP_COLS *
         VISION_POSITION_CENTI_PER_GRID)) {

    VisionPosition_RecordOutOfRange(
        x_centi_grid,
        y_centi_grid);

    return;
}

    __disable_irq();
    s_position.x_centi_grid = x_centi_grid;
    s_position.y_centi_grid = y_centi_grid;
    s_position.last_update_ms = g_sys_ms;
    s_position.valid_frame_count++;
    s_position.is_valid = 1U;
    __enable_irq();

    VisionPosition_QueueEvent(VISION_POSITION_EVENT_VALID,
                              x_centi_grid,
                              y_centi_grid,
                              s_frame_digit_count,
                              0U);
    s_frame_active = 0U;
}

void VisionPosition_Init(void)
{
    memset(&s_position, 0, sizeof(s_position));
    memset(s_frame_digits, 0, sizeof(s_frame_digits));
    memset(s_event_queue, 0, sizeof(s_event_queue));
    s_frame_digit_count = 0U;
    s_frame_active = 0U;
    s_event_head = 0U;
    s_event_tail = 0U;
    s_event_drop_count = 0U;
    memset(&s_three_frame_result, 0, sizeof(s_three_frame_result));
    s_three_frame_ready = 0U;
    s_three_frame_collecting = 0U;
    s_three_frame_alternate_valid = 0U;
    s_three_frame_allow_cardinal_neighbors = 0U;
}

void VisionPosition_StartFrame(void)
{
    if (s_frame_active) {
        VisionPosition_RecordError(VISION_POSITION_EVENT_INTERRUPTED, '<');
    }

    s_frame_digit_count = 0U;
    s_frame_active = 1U;
}

VisionPosition_FeedResult_t VisionPosition_PushByte(uint8_t ch)
{
    if (!s_frame_active) {
        return VISION_POSITION_FEED_DISCARD;
    }

    if (ch == '>') {
        if (s_frame_digit_count != VISION_POSITION_DIGITS) {
            VisionPosition_RecordError(VISION_POSITION_EVENT_SHORT, ch);
        } else {
            VisionPosition_FinishValidFrame();
        }
        return VISION_POSITION_FEED_COMPLETE;
    }

    if (ch < '0' || ch > '9') {
        VisionPosition_RecordError(VISION_POSITION_EVENT_NON_DIGIT, ch);
        return VISION_POSITION_FEED_DISCARD;
    }

    if (s_frame_digit_count >= VISION_POSITION_DIGITS) {
        VisionPosition_RecordError(VISION_POSITION_EVENT_LONG, ch);
        return VISION_POSITION_FEED_DISCARD;
    }

    s_frame_digits[s_frame_digit_count] = (uint8_t)(ch - '0');
    s_frame_digit_count++;
    return VISION_POSITION_FEED_CONTINUE;
}

void VisionPosition_AbortFrame(void)
{
    if (s_frame_active) {
        VisionPosition_RecordError(VISION_POSITION_EVENT_INTERRUPTED, '{');
    }
}

uint8_t VisionPosition_GetSnapshot(VisionPosition_Snapshot_t *out)
{
    if (out == NULL) {
        return 0U;
    }

    __disable_irq();
    *out = s_position;
    __enable_irq();
    return out->is_valid;
}

static uint8_t VisionPosition_SamePoint(
    const VisionPosition_Snapshot_t *a,
    const VisionPosition_Snapshot_t *b)
{
    return (a->x_centi_grid == b->x_centi_grid &&
            a->y_centi_grid == b->y_centi_grid) ? 1U : 0U;
}

static float VisionPosition_DistanceCm(
    const VisionPosition_Snapshot_t *a,
    const VisionPosition_Snapshot_t *b)
{
    float dx_cm = ((float)a->x_centi_grid - (float)b->x_centi_grid) *
                  GRID_SIZE_CM / (float)VISION_POSITION_CENTI_PER_GRID;
    float dy_cm = ((float)a->y_centi_grid - (float)b->y_centi_grid) *
                  GRID_SIZE_CM / (float)VISION_POSITION_CENTI_PER_GRID;
    return sqrtf(dx_cm * dx_cm + dy_cm * dy_cm);
}

static uint8_t VisionPosition_GridMatchesTransaction(uint8_t grid_x,
                                                     uint8_t grid_y)
{
    uint8_t row_gap;
    uint8_t col_gap;

    if (grid_x == s_three_frame_result.request_grid_x &&
        grid_y == s_three_frame_result.request_grid_y) {
        return 1U;
    }

    row_gap = (grid_x > s_three_frame_result.request_grid_x) ?
        (uint8_t)(grid_x - s_three_frame_result.request_grid_x) :
        (uint8_t)(s_three_frame_result.request_grid_x - grid_x);
    col_gap = (grid_y > s_three_frame_result.request_grid_y) ?
        (uint8_t)(grid_y - s_three_frame_result.request_grid_y) :
        (uint8_t)(s_three_frame_result.request_grid_y - grid_y);

    if (s_three_frame_allow_cardinal_neighbors != 0U &&
        (uint16_t)row_gap + (uint16_t)col_gap == 1U) {
        return 1U;
    }

    return (s_three_frame_alternate_valid != 0U &&
            grid_x == s_three_frame_alternate_grid_x &&
            grid_y == s_three_frame_alternate_grid_y) ? 1U : 0U;
}

static uint8_t VisionPosition_SampleMatchesTransaction(
    const VisionPosition_Snapshot_t *sample)
{
    uint8_t sample_grid_x;
    uint8_t sample_grid_y;

    if (sample == NULL || sample->is_valid == 0U ||
        (uint32_t)sample->x_centi_grid >=
            ((uint32_t)MAP_ROWS * VISION_POSITION_CENTI_PER_GRID) ||
        (uint32_t)sample->y_centi_grid >=
            ((uint32_t)MAP_COLS * VISION_POSITION_CENTI_PER_GRID)) {
        return 0U;
    }

    sample_grid_x = (uint8_t)(sample->x_centi_grid /
                              VISION_POSITION_CENTI_PER_GRID);
    sample_grid_y = (uint8_t)(sample->y_centi_grid /
                              VISION_POSITION_CENTI_PER_GRID);
    return VisionPosition_GridMatchesTransaction(sample_grid_x,
                                                 sample_grid_y);
}

static uint8_t VisionPosition_PublishFinal(
    float final_x_centi,
    float final_y_centi,
    VisionPosition_FusionMode_t mode)
{
    float final_x_grid;
    float final_y_grid;
    uint8_t final_grid_x;
    uint8_t final_grid_y;

    if (isnan(final_x_centi) || isinf(final_x_centi) ||
        isnan(final_y_centi) || isinf(final_y_centi) ||
        final_x_centi < 0.0f ||
        final_x_centi >=
            ((float)MAP_ROWS * (float)VISION_POSITION_CENTI_PER_GRID) ||
        final_y_centi < 0.0f ||
        final_y_centi >=
            ((float)MAP_COLS * (float)VISION_POSITION_CENTI_PER_GRID)) {
        return 0U;
    }

    final_x_grid = final_x_centi /
                   (float)VISION_POSITION_CENTI_PER_GRID;
    final_y_grid = final_y_centi /
                   (float)VISION_POSITION_CENTI_PER_GRID;
    if (isnan(final_x_grid) || isinf(final_x_grid) ||
        isnan(final_y_grid) || isinf(final_y_grid) ||
        final_x_grid < 0.0f || final_x_grid >= (float)MAP_ROWS ||
        final_y_grid < 0.0f || final_y_grid >= (float)MAP_COLS) {
        return 0U;
    }

    final_grid_x = (uint8_t)floorf(final_x_grid);
    final_grid_y = (uint8_t)floorf(final_y_grid);
    if (!VisionPosition_GridMatchesTransaction(final_grid_x,
                                               final_grid_y)) {
        return 0U;
    }

    s_three_frame_result.final_x_grid = final_x_grid;
    s_three_frame_result.final_y_grid = final_y_grid;
    s_three_frame_result.final_x_cm = final_x_grid * GRID_SIZE_CM;
    s_three_frame_result.final_y_cm = final_y_grid * GRID_SIZE_CM;
    s_three_frame_result.final_grid_x = final_grid_x;
    s_three_frame_result.final_grid_y = final_grid_y;
    s_three_frame_result.fusion_mode = mode;
    s_three_frame_result.success = 1U;
    s_three_frame_ready = 1U;
    s_three_frame_collecting = 0U;
    return 1U;
}

void VisionPosition_ThreeFrameBegin(uint8_t request_grid_x,
                                    uint8_t request_grid_y)
{
    memset(&s_three_frame_result, 0, sizeof(s_three_frame_result));
    s_three_frame_result.request_grid_x = request_grid_x;
    s_three_frame_result.request_grid_y = request_grid_y;
    s_three_frame_ready = 0U;
    s_three_frame_collecting = 1U;
    s_three_frame_alternate_valid = 0U;
    s_three_frame_allow_cardinal_neighbors = 0U;
}

uint8_t VisionPosition_ThreeFrameAllowAlternateGrid(
    uint8_t alternate_grid_x, uint8_t alternate_grid_y)
{
    if (s_three_frame_collecting == 0U ||
        alternate_grid_x >= MAP_ROWS ||
        alternate_grid_y >= MAP_COLS) {
        return 0U;
    }

    s_three_frame_alternate_grid_x = alternate_grid_x;
    s_three_frame_alternate_grid_y = alternate_grid_y;
    s_three_frame_alternate_valid = 1U;
    return 1U;
}

uint8_t VisionPosition_ThreeFrameAllowCardinalNeighbors(void)
{
    if (s_three_frame_collecting == 0U) {
        return 0U;
    }

    s_three_frame_allow_cardinal_neighbors = 1U;
    return 1U;
}

uint8_t VisionPosition_ThreeFrameAdd(
    const VisionPosition_Snapshot_t *sample)
{
    if (s_three_frame_collecting == 0U ||
        !VisionPosition_SampleMatchesTransaction(sample) ||
        s_three_frame_result.sample_count >= VISION_POSITION_SAMPLE_COUNT ||
        sample == NULL) {
        return 0U;
    }

    s_three_frame_result.samples[s_three_frame_result.sample_count] = *sample;
    s_three_frame_result.sample_count++;
    return 1U;
}

const char *VisionPosition_FusionModeText(
    VisionPosition_FusionMode_t mode)
{
    switch (mode) {
        case VISION_POSITION_FUSION_AVERAGE_TWO:
            return "两帧接近平均";
        case VISION_POSITION_FUSION_REPEAT:
            return "重复优先";
        case VISION_POSITION_FUSION_CLOSE_PAIR:
            return "剔除离群";
        case VISION_POSITION_FUSION_AVERAGE_THREE:
            return "三帧平均";
        case VISION_POSITION_FUSION_NONE:
        default:
            return "未处理";
    }
}

uint8_t VisionPosition_TryFinalizeAfterTwoFrames(void)
{
    const VisionPosition_Snapshot_t *samples = s_three_frame_result.samples;
    float d01;
    float final_x_centi;
    float final_y_centi;
    char line[320];

    if (s_three_frame_collecting == 0U ||
        s_three_frame_result.sample_count !=
            VISION_POSITION_ADAPTIVE_MIN_SAMPLE_COUNT) {
        return 0U;
    }

    if (!VisionPosition_SampleMatchesTransaction(&samples[0]) ||
        !VisionPosition_SampleMatchesTransaction(&samples[1]) ||
        samples[1].valid_frame_count <= samples[0].valid_frame_count) {
        snprintf(line, sizeof(line),
                 "[坐]两帧证据无效，请求第3帧 | 实际帧数=2 帧号=%lu/%lu\r\n",
                 (unsigned long)samples[0].valid_frame_count,
                 (unsigned long)samples[1].valid_frame_count);
        // WirelessUart_WriteString(line);  // 比赛模式：关闭坐标帧证据详情。
        return 0U;
    }

    d01 = VisionPosition_DistanceCm(&samples[0], &samples[1]);
    snprintf(line, sizeof(line),
             "[坐]第2帧接收完成，d01=%.2fcm | 实际帧数=2 "
             "帧号=%lu/%lu 坐标=(%04u,%04u)/(%04u,%04u)\r\n",
             d01,
             (unsigned long)samples[0].valid_frame_count,
             (unsigned long)samples[1].valid_frame_count,
             (unsigned int)samples[0].x_centi_grid,
             (unsigned int)samples[0].y_centi_grid,
             (unsigned int)samples[1].x_centi_grid,
             (unsigned int)samples[1].y_centi_grid);
    // WirelessUart_WriteString(line);  // 比赛模式：关闭两帧坐标差异详情。

    if (d01 > VISION_POSITION_PAIR_CLOSE_CM) {
        // WirelessUart_WriteString(
        //     "[坐]两帧距离大于2cm，请求第3帧\r\n");
        return 0U;
    }

    final_x_centi = ((float)samples[0].x_centi_grid +
                     (float)samples[1].x_centi_grid) / 2.0f;
    final_y_centi = ((float)samples[0].y_centi_grid +
                     (float)samples[1].y_centi_grid) / 2.0f;
    if (!VisionPosition_PublishFinal(
            final_x_centi, final_y_centi,
            VISION_POSITION_FUSION_AVERAGE_TWO)) {
        WirelessUart_WriteString(
            "[坐]两帧平均结果范围或所属格无效，请求第3帧\r\n");
        return 0U;
    }

    snprintf(line, sizeof(line),
             "[坐]两帧距离不大于2cm，平均后提前完成 | "
             "实际采集帧数=2 模式=%s 最终=(%.2f,%.2f)cm\r\n",
             VisionPosition_FusionModeText(
                 s_three_frame_result.fusion_mode),
             s_three_frame_result.final_x_cm,
             s_three_frame_result.final_y_cm);
    // WirelessUart_WriteString(line);  // 比赛模式：关闭两帧坐标融合详情。
    return 1U;
}

uint8_t VisionPosition_ThreeFrameFinalize(void)
{
    const VisionPosition_Snapshot_t *samples = s_three_frame_result.samples;
    float final_x_centi;
    float final_y_centi;
    float d01;
    float d02;
    float d12;
    int pair_a = -1;
    int pair_b = -1;
    char line[384];

    if (s_three_frame_collecting == 0U ||
        s_three_frame_result.sample_count != VISION_POSITION_SAMPLE_COUNT ||
        !VisionPosition_SampleMatchesTransaction(&samples[0]) ||
        !VisionPosition_SampleMatchesTransaction(&samples[1]) ||
        !VisionPosition_SampleMatchesTransaction(&samples[2]) ||
        samples[1].valid_frame_count <= samples[0].valid_frame_count ||
        samples[2].valid_frame_count <= samples[1].valid_frame_count) {
        WirelessUart_WriteString(
            "[坐]三帧融合失败：样本无效、数量不足、异格或帧号未严格递增\r\n");
        VisionPosition_ThreeFrameFail();
        return 0U;
    }

    d01 = VisionPosition_DistanceCm(&samples[0], &samples[1]);
    d02 = VisionPosition_DistanceCm(&samples[0], &samples[2]);
    d12 = VisionPosition_DistanceCm(&samples[1], &samples[2]);
    snprintf(line, sizeof(line),
             "[坐]三帧证据 | 实际帧数=3 帧号=%lu/%lu/%lu "
             "d01=%.2fcm d02=%.2fcm d12=%.2fcm\r\n",
             (unsigned long)samples[0].valid_frame_count,
             (unsigned long)samples[1].valid_frame_count,
             (unsigned long)samples[2].valid_frame_count,
             d01, d02, d12);
    // WirelessUart_WriteString(line);  // 比赛模式：关闭三帧坐标证据详情。

    if (VisionPosition_SamePoint(&samples[0], &samples[1])) {
        pair_a = 0;
        pair_b = 1;
        s_three_frame_result.fusion_mode = VISION_POSITION_FUSION_REPEAT;
    } else if (VisionPosition_SamePoint(&samples[0], &samples[2])) {
        pair_a = 0;
        pair_b = 2;
        s_three_frame_result.fusion_mode = VISION_POSITION_FUSION_REPEAT;
    } else if (VisionPosition_SamePoint(&samples[1], &samples[2])) {
        pair_a = 1;
        pair_b = 2;
        s_three_frame_result.fusion_mode = VISION_POSITION_FUSION_REPEAT;
    } else {
        float nearest = 1000000.0f;

        if (d01 <= VISION_POSITION_PAIR_CLOSE_CM &&
            d02 >= VISION_POSITION_OUTLIER_FAR_CM &&
            d12 >= VISION_POSITION_OUTLIER_FAR_CM) {
            pair_a = 0;
            pair_b = 1;
            nearest = d01;
        }
        if (d02 <= VISION_POSITION_PAIR_CLOSE_CM &&
            d01 >= VISION_POSITION_OUTLIER_FAR_CM &&
            d12 >= VISION_POSITION_OUTLIER_FAR_CM && d02 < nearest) {
            pair_a = 0;
            pair_b = 2;
            nearest = d02;
        }
        if (d12 <= VISION_POSITION_PAIR_CLOSE_CM &&
            d01 >= VISION_POSITION_OUTLIER_FAR_CM &&
            d02 >= VISION_POSITION_OUTLIER_FAR_CM && d12 < nearest) {
            pair_a = 1;
            pair_b = 2;
        }

        s_three_frame_result.fusion_mode =
            (pair_a >= 0) ? VISION_POSITION_FUSION_CLOSE_PAIR :
                            VISION_POSITION_FUSION_AVERAGE_THREE;
    }

    if (pair_a >= 0) {
        final_x_centi = ((float)samples[pair_a].x_centi_grid +
                         (float)samples[pair_b].x_centi_grid) / 2.0f;
        final_y_centi = ((float)samples[pair_a].y_centi_grid +
                         (float)samples[pair_b].y_centi_grid) / 2.0f;
    } else {
        final_x_centi = ((float)samples[0].x_centi_grid +
                         (float)samples[1].x_centi_grid +
                         (float)samples[2].x_centi_grid) / 3.0f;
        final_y_centi = ((float)samples[0].y_centi_grid +
                         (float)samples[1].y_centi_grid +
                         (float)samples[2].y_centi_grid) / 3.0f;
    }

    if (!VisionPosition_PublishFinal(
            final_x_centi, final_y_centi,
            s_three_frame_result.fusion_mode)) {
        WirelessUart_WriteString(
            "[坐]三帧融合失败：最终坐标范围或所属请求格无效\r\n");
        VisionPosition_ThreeFrameFail();
        return 0U;
    }

    if (s_three_frame_result.fusion_mode ==
        VISION_POSITION_FUSION_REPEAT) {
        // WirelessUart_WriteString("[坐]三帧重复点优先\r\n");
    } else if (s_three_frame_result.fusion_mode ==
               VISION_POSITION_FUSION_CLOSE_PAIR) {
        // WirelessUart_WriteString("[坐]三帧接近点对融合\r\n");
    } else {
        // WirelessUart_WriteString("[坐]三帧平均\r\n");
    }

    snprintf(line, sizeof(line),
             "[坐]三帧融合完成 | 实际采集帧数=3 模式=%s "
             "格=(%.3f,%.3f) 坐标=(%.2f,%.2f)cm\r\n",
             VisionPosition_FusionModeText(
                 s_three_frame_result.fusion_mode),
             s_three_frame_result.final_x_grid,
             s_three_frame_result.final_y_grid,
             s_three_frame_result.final_x_cm,
             s_three_frame_result.final_y_cm);
    // WirelessUart_WriteString(line);  // 比赛模式：关闭三帧坐标融合详情。
    return 1U;
}

void VisionPosition_ThreeFrameFail(void)
{
    s_three_frame_result.success = 0U;
    s_three_frame_result.fusion_mode = VISION_POSITION_FUSION_NONE;
    s_three_frame_ready = 1U;
    s_three_frame_collecting = 0U;
}

uint8_t VisionPosition_GetThreeFrameResult(
    VisionPosition_ThreeFrameResult_t *out)
{
    if (out == NULL || s_three_frame_ready == 0U) {
        return 0U;
    }
    *out = s_three_frame_result;
    return 1U;
}

static const char *VisionPosition_ErrorText(VisionPosition_EventType_t type)
{
    switch (type) {
        case VISION_POSITION_EVENT_SHORT:        return "长度不足";
        case VISION_POSITION_EVENT_LONG:         return "长度超出";
        case VISION_POSITION_EVENT_NON_DIGIT:    return "包含非数字字符";
        case VISION_POSITION_EVENT_OUT_OF_RANGE: return "坐标超出地图范围";
        case VISION_POSITION_EVENT_INTERRUPTED:  return "被新的帧头中断";
        default:                                 return "未知错误";
    }
}

void VisionPosition_DebugPoll(void)
{
    uint8_t budget = VISION_POSITION_DEBUG_BUDGET;

    while (budget > 0U && s_event_tail != s_event_head) {
        VisionPosition_DebugEvent_t event = s_event_queue[s_event_tail];
        char line[VISION_POSITION_DEBUG_BUF_LEN];
        int written;

        s_event_tail = (uint8_t)((s_event_tail + 1U) % VISION_POSITION_EVENT_QUEUE_SIZE);
        budget--;

        if (event.suppress_debug) {
            continue;
        }

        if (event.type == VISION_POSITION_EVENT_VALID) {
            float x_grid = (float)event.x_centi_grid / (float)VISION_POSITION_CENTI_PER_GRID;
            float y_grid = (float)event.y_centi_grid / (float)VISION_POSITION_CENTI_PER_GRID;
            float x_cm = ((float)event.x_centi_grid * GRID_SIZE_CM) /
                         (float)VISION_POSITION_CENTI_PER_GRID;
            float y_cm = ((float)event.y_centi_grid * GRID_SIZE_CM) /
                         (float)VISION_POSITION_CENTI_PER_GRID;

            written = snprintf(line,
                               sizeof(line),
                               "[坐]收到坐标 | 原始(%04u,%04u) 格(%.2f,%.2f) 坐标(%.2f,%.2f)#%lu\r\n",
                               (unsigned int)event.x_centi_grid,
                               (unsigned int)event.y_centi_grid,
                               x_grid, y_grid, x_cm, y_cm,
                               (unsigned long)event.valid_frame_count);
       } else if (event.type ==
            VISION_POSITION_EVENT_OUT_OF_RANGE) {

        written = snprintf(
            line,
            sizeof(line),
            "[坐]失败：坐标超出地图范围 | 原始(%04u,%04u) "
            "允许X<%u Y<%u 错误计数%lu\r\n",
            (unsigned int)event.x_centi_grid,
            (unsigned int)event.y_centi_grid,
            (unsigned int)(
                MAP_ROWS *
                VISION_POSITION_CENTI_PER_GRID),
            (unsigned int)(
                MAP_COLS *
                VISION_POSITION_CENTI_PER_GRID),
            (unsigned long)event.error_frame_count);

    } else {
        written = snprintf(
            line,
            sizeof(line),
            "[坐]失败：响应格式错误 | %s 已收数字%u 错误计数%lu\r\n",
            VisionPosition_ErrorText(event.type),
            (unsigned int)event.received_digits,
            (unsigned long)event.error_frame_count);
    }

        if (written > 0 && (uint32_t)written < sizeof(line)) {
            // WirelessUart_WriteString(line);  // 比赛模式：不逐帧打印视觉坐标。
        }
    }

    if (s_event_drop_count != 0U) {
        char line[VISION_POSITION_DEBUG_BUF_LEN];
        uint32_t dropped = s_event_drop_count;
        int written;

        s_event_drop_count = 0U;
        written = snprintf(line,
                           sizeof(line),
                           "[坐]调试事件队列溢出，丢弃%lu条\r\n",
                           (unsigned long)dropped);
        if (written > 0 && (uint32_t)written < sizeof(line)) {
            // WirelessUart_WriteString(line);  // 比赛模式：调试队列只排空，不输出。
        }
    }
}
