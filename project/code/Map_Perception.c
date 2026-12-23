#include "Map_Perception.h"

#include "App_Debug.h"
#include "Driver_Uart.h"
#include "Vision_Position.h"
#include "mecanum_config.h"

Map_State_t g_map_state;

// UART4 owns exactly one RX byte ring. The ISR only pushes into this ring.
#define MAP_RX_SZ 2048U
static uint8_t s_map_buf[MAP_RX_SZ];
static volatile uint16_t s_map_head = 0, s_map_tail = 0;

#define MAP_CELL_COUNT       ((uint16_t)(MAP_ROWS * MAP_COLS))
#define MAP_INFO_LEN_OLD     13U
#define MAP_INFO_LEN_NEW     15U

typedef enum {
    MAP_PARSE_WAIT_HEADER = 0,
    MAP_PARSE_MAP_FRAME,
    MAP_PARSE_POSITION_FRAME,
    MAP_PARSE_DISCARD
} Map_ParseState_t;

static uint8_t s_tmp_map[MAP_CELL_COUNT];
static uint16_t s_tmp_idx;
static Map_ParseState_t s_parse_state;
static char s_three_frame_maps[MAP_THREE_FRAME_COUNT][MAP_ROWS][MAP_COLS];
static Map_ThreeFrameResult_t s_three_frame_result;
static uint8_t s_three_frame_ready;
static uint8_t s_three_frame_collecting;

#if MAP_LEGACY_TAIL_COMPAT_ENABLE
static uint8_t s_legacy_tail[MAP_INFO_LEN_NEW];
static uint8_t s_legacy_tail_idx;
static uint32_t s_legacy_frame_count;
static uint8_t s_legacy_notice_printed;
#endif

extern volatile uint32_t g_sys_ms;

uint8_t g_map_debug_override = 0;

void Map_Init(void)
{
    s_map_head = s_map_tail = 0;
    memset(&g_map_state, 0, sizeof(g_map_state));
    s_tmp_idx = 0U;
    s_parse_state = MAP_PARSE_WAIT_HEADER;
    memset(s_three_frame_maps, 0, sizeof(s_three_frame_maps));
    memset(&s_three_frame_result, 0, sizeof(s_three_frame_result));
    s_three_frame_ready = 0U;
    s_three_frame_collecting = 0U;
#if MAP_LEGACY_TAIL_COMPAT_ENABLE
    s_legacy_tail_idx = 0U;
    s_legacy_frame_count = 0U;
    s_legacy_notice_printed = 0U;
#endif
}

void Map_RxPushByte(uint8_t ch)
{
    uint16_t next = (uint16_t)((s_map_head + 1U) & (MAP_RX_SZ - 1U));
    if (next != s_map_tail) {
        s_map_buf[s_map_head] = ch;
        s_map_head = next;
    }
}

static uint8_t Map_RxReadByte(uint8_t *out)
{
    if (s_map_head == s_map_tail) return 0U;
    *out = s_map_buf[s_map_tail];
    s_map_tail = (uint16_t)((s_map_tail + 1U) & (MAP_RX_SZ - 1U));
    return 1U;
}

static uint8_t Map_IsCellCharacter(uint8_t ch)
{
    return (ch == '#' || ch == '-' || ch == '.' || ch == '$' ||
            ch == 'C' || ch == 't' || ch == '*') ? 1U : 0U;
}

static void Map_StartMapFrame(void)
{
    s_tmp_idx = 0U;
#if MAP_LEGACY_TAIL_COMPAT_ENABLE
    s_legacy_tail_idx = 0U;
#endif
    s_parse_state = MAP_PARSE_MAP_FRAME;
}

static void Map_StartPositionFrame(void)
{
    VisionPosition_StartFrame();
    s_parse_state = MAP_PARSE_POSITION_FRAME;
}

static void Map_CopyGridToPublishedState(void)
{
    uint16_t index;

    for (index = 0U; index < MAP_CELL_COUNT; index++) {
        g_map_state.grid[index / MAP_COLS][index % MAP_COLS] = (char)s_tmp_map[index];
    }
}

static void Map_PublishPureFrame(void)
{
    uint32_t now_ms = g_sys_ms;

    __disable_irq();
    Map_CopyGridToPublishedState();
    g_map_state.car_angle = 0;
    g_map_state.oa_timestamp = 0U;
    g_map_state.mcu_timestamp = now_ms;
    g_map_state.last_update_ms = now_ms;
    g_map_state.is_valid = 1U;
    g_map_state.need_print = 1U;
    g_map_state.valid_frame_count++;
    __enable_irq();
}

#if MAP_LEGACY_TAIL_COMPAT_ENABLE
static uint32_t Map_ParseDecimal(uint8_t start, uint8_t count)
{
    uint32_t value = 0U;
    uint8_t i;

    for (i = 0U; i < count; i++) {
        value = value * 10U + (uint32_t)(s_legacy_tail[start + i] - '0');
    }
    return value;
}

static uint8_t Map_ParseLegacyTail(int16_t *angle,
                                   uint32_t *timestamp)
{
    if (s_legacy_tail_idx == MAP_INFO_LEN_NEW) {
        *angle = (int16_t)Map_ParseDecimal(0U, 3U);
        /* Legacy ext digits [3..6] are accepted for framing only and ignored. */
        *timestamp = Map_ParseDecimal(7U, 8U);
        return 1U;
    }

    if (s_legacy_tail_idx == MAP_INFO_LEN_OLD) {
        *angle = (int16_t)Map_ParseDecimal(0U, 3U);
        /* Legacy ext digits [3..4] are accepted for framing only and ignored. */
        *timestamp = Map_ParseDecimal(5U, 8U);
        return 1U;
    }

    return 0U;
}

static void Map_RunLegacyAngleIntegration(int16_t angle)
{
    extern uint8_t g_sim_vis_enable;

    if (g_sim_vis_enable == 0U) {
        App_IMU_FuseVisualYaw(angle);
    }
}

static void Map_PublishLegacyFrame(int16_t angle,
                                   uint32_t timestamp)
{
    uint32_t now_ms = g_sys_ms;
    extern uint8_t g_sim_vis_enable;

    __disable_irq();
    Map_CopyGridToPublishedState();
    if (g_sim_vis_enable == 0U) {
        g_map_state.car_angle = angle;
    }
    g_map_state.oa_timestamp = timestamp;
    g_map_state.mcu_timestamp = now_ms;
    g_map_state.last_update_ms = now_ms;
    g_map_state.is_valid = 1U;
    g_map_state.need_print = 1U;
    g_map_state.valid_frame_count++;

    __enable_irq();

    Map_RunLegacyAngleIntegration(angle);
    s_legacy_frame_count++;
    if (!s_legacy_notice_printed) {
        s_legacy_notice_printed = 1U;
        WirelessUart_WriteString(
            "[图]已兼容旧版地图尾字段，建议改用纯地图帧\r\n");
    }
}
#endif

static void Map_FinishFrame(void)
{
    if (s_tmp_idx != MAP_CELL_COUNT) {
        s_parse_state = MAP_PARSE_WAIT_HEADER;
        return;
    }

#if MAP_LEGACY_TAIL_COMPAT_ENABLE
    if (s_legacy_tail_idx != 0U) {
        int16_t angle;
        uint32_t timestamp;

        if (Map_ParseLegacyTail(&angle, &timestamp)) {
            Map_PublishLegacyFrame(angle, timestamp);
        }
        s_parse_state = MAP_PARSE_WAIT_HEADER;
        return;
    }
#endif

    Map_PublishPureFrame();
    s_parse_state = MAP_PARSE_WAIT_HEADER;
}

static void Map_ConsumeMapByte(uint8_t ch)
{
    if (ch == '}') {
        Map_FinishFrame();
        return;
    }

    if (s_tmp_idx < MAP_CELL_COUNT) {
        if (!Map_IsCellCharacter(ch)) {
            s_parse_state = MAP_PARSE_DISCARD;
            return;
        }
        s_tmp_map[s_tmp_idx] = ch;
        s_tmp_idx++;
        return;
    }

#if MAP_LEGACY_TAIL_COMPAT_ENABLE
    if (ch >= '0' && ch <= '9') {
        if (s_legacy_tail_idx < MAP_INFO_LEN_NEW) {
            s_legacy_tail[s_legacy_tail_idx] = ch;
            s_legacy_tail_idx++;
        } else {
            s_parse_state = MAP_PARSE_DISCARD;
        }
        return;
    }
#endif

    s_parse_state = MAP_PARSE_DISCARD;
}

void Map_Poll(void)
{
    uint8_t ch;

    if (g_map_debug_override) return;
    while (Map_RxReadByte(&ch)) {

        /* 原始UART4字节回显已禁用，避免与中文三帧事务日志混杂。 */
        if (ch == '\r' || ch == '\n') {
            continue;
        }

        if (ch == '{') {
            if (s_parse_state == MAP_PARSE_POSITION_FRAME) {
                VisionPosition_AbortFrame();
            }
            Map_StartMapFrame();
            continue;
        }

        if (ch == '<') {
            Map_StartPositionFrame();
            continue;
        }

        switch (s_parse_state) {
            case MAP_PARSE_MAP_FRAME:
                Map_ConsumeMapByte(ch);
                break;

            case MAP_PARSE_POSITION_FRAME:
            {
                VisionPosition_FeedResult_t result = VisionPosition_PushByte(ch);
                if (result == VISION_POSITION_FEED_COMPLETE) {
                    s_parse_state = MAP_PARSE_WAIT_HEADER;
                } else if (result == VISION_POSITION_FEED_DISCARD) {
                    s_parse_state = MAP_PARSE_DISCARD;
                }
                break;
            }

            case MAP_PARSE_WAIT_HEADER:
            case MAP_PARSE_DISCARD:
            default:
                break;
        }
    }
}

void Map_Debug_Print(void) {
    char row_str[256];
    VisionPosition_Snapshot_t position;
    uint8_t position_valid;
    uint32_t position_age_ms;
    
    WirelessUart_WriteString("[图]地图解析结果：\r\n");
    
    for (int r = 0; r < MAP_ROWS; r++) {
        for (int c = 0; c < MAP_COLS; c++) {
            row_str[c] = g_map_state.grid[r][c]; 
        }
        row_str[MAP_COLS] = '\r';
        row_str[MAP_COLS + 1] = '\n';
        row_str[MAP_COLS + 2] = '\0';
        
        WirelessUart_WriteString(row_str); 
    }
    
    snprintf(row_str, sizeof(row_str),
            "[图]车辆角度%d 时间戳%u\r\n",
            g_map_state.car_angle,
            (unsigned int)g_map_state.oa_timestamp);
    WirelessUart_WriteString(row_str);

    position_valid = VisionPosition_GetSnapshot(&position);
    position_age_ms = (uint32_t)(g_sys_ms - position.last_update_ms);
    if (position_valid) {
        float x_grid = (float)position.x_centi_grid / 100.0f;
        float y_grid = (float)position.y_centi_grid / 100.0f;
        float x_cm = ((float)position.x_centi_grid * GRID_SIZE_CM) / 100.0f;
        float y_cm = ((float)position.y_centi_grid * GRID_SIZE_CM) / 100.0f;

        snprintf(row_str, sizeof(row_str),
                 "[图]视觉坐标 | 原始(%u,%u) 格(%.2f,%.2f) 坐标(%.2f,%.2f) 帧%u 帧龄%ums\r\n",
                 (unsigned int)position.x_centi_grid,
                 (unsigned int)position.y_centi_grid,
                 x_grid, y_grid, x_cm, y_cm,
                 (unsigned int)position.valid_frame_count,
                 (unsigned int)position_age_ms);
    } else {
        snprintf(row_str, sizeof(row_str),
                 "[图]视觉坐标无效 | 帧%u 帧龄%ums\r\n",
                 (unsigned int)position.valid_frame_count,
                 (unsigned int)position_age_ms);
    }
    WirelessUart_WriteString(row_str);

    WirelessUart_WriteString("[图]地图解析结果结束\r\n");
}

// ===================== 开放给机动层的安全接口 =====================
uint8_t Map_Get_Snapshot(char out_grid[MAP_ROWS][MAP_COLS])
{
    uint8_t valid = 0U;
    int r;
    int c;

    if (out_grid == NULL) return 0U;

    __disable_irq();
    valid = g_map_state.is_valid;
    if (valid) {
        for (r = 0; r < MAP_ROWS; r++) {
            for (c = 0; c < MAP_COLS; c++) {
                out_grid[r][c] = g_map_state.grid[r][c];
            }
        }
    }
    __enable_irq();
    return valid;
}

static uint8_t Map_CopySnapshot(char out_grid[MAP_ROWS][MAP_COLS],
                                Map_SnapshotInfo_t *info,
                                uint8_t require_fresh,
                                uint8_t consume_fresh)
{
    uint8_t available;
    uint32_t frame_count;
    uint32_t last_update_ms;
    int r;
    int c;

    if (out_grid == NULL) return 0U;

    __disable_irq();
    frame_count = g_map_state.valid_frame_count;
    last_update_ms = g_map_state.last_update_ms;
    available = require_fresh ? g_map_state.is_valid :
                                (frame_count > 0U ? 1U : 0U);
    if (available) {
        for (r = 0; r < MAP_ROWS; r++) {
            for (c = 0; c < MAP_COLS; c++) {
                out_grid[r][c] = g_map_state.grid[r][c];
            }
        }
        if (consume_fresh) {
            g_map_state.is_valid = 0U;
            g_map_state.need_print = 0U;
        }
    }
    __enable_irq();

    if (available && info != NULL) {
        info->frame_count = frame_count;
        info->age_ms = (uint32_t)(g_sys_ms - last_update_ms);
    }
    return available;
}

uint8_t Map_TakeFreshSnapshot(char out_grid[MAP_ROWS][MAP_COLS],
                              Map_SnapshotInfo_t *info)
{
    return Map_CopySnapshot(out_grid, info, 1U, 1U);
}

uint8_t Map_GetCachedSnapshot(char out_grid[MAP_ROWS][MAP_COLS],
                              Map_SnapshotInfo_t *info)
{
    return Map_CopySnapshot(out_grid, info, 0U, 0U);
}

void Map_DiscardFreshSnapshot(void)
{
    __disable_irq();
    g_map_state.is_valid = 0U;
    g_map_state.need_print = 0U;
    __enable_irq();
}

uint32_t Map_GetValidFrameCount(void)
{
    uint32_t count;
    __disable_irq();
    count = g_map_state.valid_frame_count;
    __enable_irq();
    return count;
}

uint8_t Map_SummarizeGrid(
    const char grid[MAP_ROWS][MAP_COLS],
    Map_FrameSummary_t *summary)
{
    int r;
    int c;

    memset(summary, 0, sizeof(*summary));
    for (r = 0; r < MAP_ROWS; r++) {
        for (c = 0; c < MAP_COLS; c++) {
            char cell = grid[r][c];
            if (!Map_IsCellCharacter((uint8_t)cell)) return 0U;
            if (cell == 'C') {
                if (summary->car_count < 255U) summary->car_count++;
            } else if (cell == '$') {
                if (summary->box_count < 255U) summary->box_count++;
            } else if (cell == '.') {
                if (summary->target_count < 255U) summary->target_count++;
            } else if (cell == 't' || cell == '*') {
                if (summary->bomb_count < 255U) summary->bomb_count++;
            }
        }
    }

    /*
     * Entity counts are semantic evidence, not framing validity.  In
     * particular, C may be absent/duplicated and one target may be hidden by
     * C.  Navigation and stage logic resolve those ambiguities separately.
     */
    summary->is_valid = 1U;
    return summary->is_valid;
}

static uint8_t Map_MapsEqual(uint8_t first, uint8_t second)
{
    uint8_t row;
    uint8_t col;

    if (first >= MAP_THREE_FRAME_COUNT ||
        second >= MAP_THREE_FRAME_COUNT) {
        return 0U;
    }

    for (row = 0U; row < MAP_ROWS; row++) {
        for (col = 0U; col < MAP_COLS; col++) {
            if (s_three_frame_maps[first][row][col] !=
                s_three_frame_maps[second][row][col]) {
                return 0U;
            }
        }
    }
    return 1U;
}

static uint8_t Map_EntityCountsEqual(const Map_FrameSummary_t *first,
                                     const Map_FrameSummary_t *second)
{
    return (first->car_count == second->car_count &&
            first->box_count == second->box_count &&
            first->target_count == second->target_count &&
            first->bomb_count == second->bomb_count) ? 1U : 0U;
}

static void Map_CopySampleToFinal(uint8_t index)
{
    uint8_t row;
    uint8_t col;

    for (row = 0U; row < MAP_ROWS; row++) {
        for (col = 0U; col < MAP_COLS; col++) {
            s_three_frame_result.final_grid[row][col] =
                s_three_frame_maps[index][row][col];
        }
    }
}

/*
 * Keep the globally cached map aligned with the fused transaction result.
 * This does not increment valid_frame_count: no physical frame is invented.
 */
static void Map_PublishFinalGrid(void)
{
    uint8_t row;
    uint8_t col;

    __disable_irq();
    for (row = 0U; row < MAP_ROWS; row++) {
        for (col = 0U; col < MAP_COLS; col++) {
            g_map_state.grid[row][col] =
                s_three_frame_result.final_grid[row][col];
        }
    }
    g_map_state.is_valid = 1U;
    g_map_state.need_print = 1U;
    __enable_irq();
}

void Map_ThreeFrameBegin(uint8_t request_grid_x, uint8_t request_grid_y)
{
    memset(s_three_frame_maps, 0, sizeof(s_three_frame_maps));
    memset(&s_three_frame_result, 0, sizeof(s_three_frame_result));
    s_three_frame_result.request_grid_x = request_grid_x;
    s_three_frame_result.request_grid_y = request_grid_y;
    s_three_frame_ready = 0U;
    s_three_frame_collecting = 1U;
}

uint8_t Map_ThreeFrameCaptureLatest(void)
{
    uint8_t index = s_three_frame_result.frame_count;
    uint32_t frame_count;
    uint8_t valid;
    int r;
    int c;

    if (s_three_frame_collecting == 0U ||
        index >= MAP_THREE_FRAME_COUNT) return 0U;

    __disable_irq();
    valid = g_map_state.is_valid;
    frame_count = g_map_state.valid_frame_count;
    if (valid) {
        for (r = 0; r < MAP_ROWS; r++) {
            for (c = 0; c < MAP_COLS; c++) {
                s_three_frame_maps[index][r][c] = g_map_state.grid[r][c];
            }
        }
    }
    __enable_irq();

    if (!valid ||
        !Map_SummarizeGrid(s_three_frame_maps[index],
                           &s_three_frame_result.frames[index])) {
        return 0U;
    }

    s_three_frame_result.frames[index].valid_frame_count = frame_count;
    s_three_frame_result.frame_count++;
    return 1U;
}

uint8_t Map_TryFinalizeAfterTwoFrames(void)
{
    const Map_FrameSummary_t *first = &s_three_frame_result.frames[0];
    const Map_FrameSummary_t *second = &s_three_frame_result.frames[1];
    char line[320];

    if (s_three_frame_collecting == 0U ||
        s_three_frame_result.frame_count !=
            MAP_ADAPTIVE_MIN_FRAME_COUNT) {
        return 0U;
    }

    snprintf(line, sizeof(line),
             "[图]两帧证据 | 实际帧数=2 帧号=%lu/%lu "
             "车=%u/%u 箱=%u/%u 目标=%u/%u 炸弹=%u/%u\r\n",
             (unsigned long)first->valid_frame_count,
             (unsigned long)second->valid_frame_count,
             (unsigned int)first->car_count,
             (unsigned int)second->car_count,
             (unsigned int)first->box_count,
             (unsigned int)second->box_count,
             (unsigned int)first->target_count,
             (unsigned int)second->target_count,
             (unsigned int)first->bomb_count,
             (unsigned int)second->bomb_count);
    // WirelessUart_WriteString(line);  // 比赛模式：关闭两帧地图证据详情。

    if (first->is_valid == 0U || second->is_valid == 0U) {
        // WirelessUart_WriteString(
        //     "[图]两帧一致性检查未通过：存在无效地图\r\n");
        return 0U;
    }
    if (second->valid_frame_count <= first->valid_frame_count) {
        // WirelessUart_WriteString(
        //     "[图]两帧一致性检查未通过：帧号未严格递增\r\n");
        return 0U;
    }
    if (!Map_EntityCountsEqual(first, second)) {
        // WirelessUart_WriteString(
        //     "[图]两帧一致性检查未通过：实体数量不同\r\n");
        return 0U;
    }
    if (!Map_MapsEqual(0U, 1U)) {
        // WirelessUart_WriteString(
        //     "[图]两帧一致性检查未通过：16x12地图存在差异\r\n");
        return 0U;
    }

    /* Use the real second frame; do not synthesize a third sample. */
    Map_CopySampleToFinal(1U);
    s_three_frame_result.success = 1U;
    s_three_frame_ready = 1U;
    s_three_frame_collecting = 0U;
    Map_PublishFinalGrid();
    // WirelessUart_WriteString(
    //     "[图]两帧完全一致，提前完成 | 实际采集帧数=2\r\n");
    return 1U;
}

uint8_t Map_ThreeFrameFinalize(void)
{
    const Map_FrameSummary_t *a = &s_three_frame_result.frames[0];
    const Map_FrameSummary_t *b = &s_three_frame_result.frames[1];
    const Map_FrameSummary_t *c = &s_three_frame_result.frames[2];
    Map_FrameSummary_t final_summary;
    const char *arbitration_reason = "逐格多数";
    char line[320];
    uint8_t row;
    uint8_t col;
    uint8_t use_latest_complete_map = 0U;
    uint8_t allow_target_count_fluctuation = 0U;

    if (s_three_frame_collecting == 0U ||
        s_three_frame_result.frame_count != MAP_THREE_FRAME_COUNT ||
        !a->is_valid || !b->is_valid || !c->is_valid ||
        b->valid_frame_count <= a->valid_frame_count ||
        c->valid_frame_count <= b->valid_frame_count) {
        WirelessUart_WriteString(
            "[图]三帧无法形成可靠结果：帧无效、数量不足或帧号未严格递增\r\n");
        Map_ThreeFrameFail();
        return 0U;
    }

    {
        uint8_t min_target = 255U;
        uint8_t max_target = 0U;
        if (a->target_count < min_target) min_target = a->target_count;
        if (a->target_count > max_target) max_target = a->target_count;
        if (b->target_count < min_target) min_target = b->target_count;
        if (c->target_count < min_target) min_target = c->target_count;
        if (b->target_count > max_target) max_target = b->target_count;
        if (c->target_count > max_target) max_target = c->target_count;
        allow_target_count_fluctuation =
            (max_target - min_target == 1U &&
             a->box_count == b->box_count && b->box_count == c->box_count &&
             a->bomb_count == b->bomb_count &&
             b->bomb_count == c->bomb_count) ? 1U : 0U;
    }

    if (Map_MapsEqual(0U, 1U)) {
        Map_CopySampleToFinal(1U);
        arbitration_reason = "完整地图1=2";
    } else if (Map_MapsEqual(0U, 2U)) {
        Map_CopySampleToFinal(2U);
        arbitration_reason = "完整地图1=3";
    } else if (Map_MapsEqual(1U, 2U)) {
        Map_CopySampleToFinal(2U);
        arbitration_reason = "完整地图2=3";
    } else {
        for (row = 0U; row < MAP_ROWS; row++) {
            for (col = 0U; col < MAP_COLS; col++) {
                char grid1 = s_three_frame_maps[0][row][col];
                char grid2 = s_three_frame_maps[1][row][col];
                char grid3 = s_three_frame_maps[2][row][col];

                if (grid1 == grid2 || grid1 == grid3) {
                    s_three_frame_result.final_grid[row][col] = grid1;
                } else if (grid2 == grid3) {
                    s_three_frame_result.final_grid[row][col] = grid2;
                } else {
                    snprintf(line, sizeof(line),
                             "[图]格(%u,%u)三字符均不同 '%c'/'%c'/'%c'，%s\r\n",
                             (unsigned int)row, (unsigned int)col,
                             grid1, grid2, grid3,
                             allow_target_count_fluctuation ?
                                 "目标数量仅±1波动，采用最后一张完整结构合法地图" :
                                 "超出允许的目标数量波动，拒绝本轮融合");
                    WirelessUart_WriteString(line);
                    if (!allow_target_count_fluctuation) {
                        Map_ThreeFrameFail();
                        return 0U;
                    }
                    use_latest_complete_map = 1U;
                    break;
                }
            }
            if (use_latest_complete_map) break;
        }
        if (use_latest_complete_map) {
            Map_CopySampleToFinal(2U);
            arbitration_reason = "语义数量波动，采用最新完整帧";
        }
    }

    if (!Map_SummarizeGrid(s_three_frame_result.final_grid,
                           &final_summary)) {
        WirelessUart_WriteString(
            "[图]三帧无法形成可靠结果：仲裁后的地图不合法\r\n");
        Map_ThreeFrameFail();
        return 0U;
    }

    s_three_frame_result.success = 1U;
    s_three_frame_ready = 1U;
    s_three_frame_collecting = 0U;
    Map_PublishFinalGrid();

    snprintf(line, sizeof(line),
             "[图]三帧仲裁成功 | 实际采集帧数=3 帧号=%lu/%lu/%lu "
             "方式=%s 最终车=%u 箱=%u 目标=%u 炸弹=%u\r\n",
             (unsigned long)a->valid_frame_count,
             (unsigned long)b->valid_frame_count,
             (unsigned long)c->valid_frame_count,
             arbitration_reason,
             (unsigned int)final_summary.car_count,
             (unsigned int)final_summary.box_count,
             (unsigned int)final_summary.target_count,
             (unsigned int)final_summary.bomb_count);
    // WirelessUart_WriteString(line);  // 比赛模式：关闭三帧地图仲裁详情。
    return 1U;
}

void Map_ThreeFrameFail(void)
{
    s_three_frame_result.success = 0U;
    s_three_frame_ready = 1U;
    s_three_frame_collecting = 0U;
}

uint8_t Map_GetThreeFrameResult(Map_ThreeFrameResult_t *out)
{
    if (out == NULL || s_three_frame_ready == 0U) return 0U;
    *out = s_three_frame_result;
    return 1U;
}

uint8_t Map_GetThreeFrameSnapshot(uint8_t index,
                                  char out_grid[MAP_ROWS][MAP_COLS])
{
    int r;
    int c;

    if (out_grid == NULL || index >= s_three_frame_result.frame_count ||
        index >= MAP_THREE_FRAME_COUNT) {
        return 0U;
    }
    for (r = 0; r < MAP_ROWS; r++) {
        for (c = 0; c < MAP_COLS; c++) {
            out_grid[r][c] = s_three_frame_maps[index][r][c];
        }
    }
    return 1U;
}
