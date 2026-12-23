#include "Vision_Request.h"

#include "App_Debug.h"
#include "App_Odometry.h"
#include "Driver_Uart.h"
#include "mecanum_config.h"
#include "zf_common_headfile.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#define VISION_REQUEST_FRAME_LEN          7U
#define VISION_REQUEST_TIMEOUT_MS         1000U
#define VISION_REQUEST_SEND_RETRY_MS      50U
#define VISION_REQUEST_RETRY_MAX          3U
#define VISION_REQUEST_ZERO_EPS_CM        2.1f
#define VISION_REQUEST_DECIMAL_LIMIT      100U
#define VISION_REQUEST_CENTI_PER_GRID     100U
#define VISION_REQUEST_FRAME_CAPACITY      3U

typedef struct {
    VisionRequest_Status_t status;
    VisionRequest_Type_t type;
    VisionRequest_Owner_t owner;
    float odom_x_cm;
    float odom_y_cm;
    uint8_t grid_x;
    uint8_t grid_y;
    uint8_t frame_index;
    uint8_t retry_count;
    uint8_t waiting_response;
    uint32_t response_baseline;
    uint32_t last_send_ms;
    char tx_frame[VISION_REQUEST_FRAME_LEN + 1U];
} VisionRequest_Transaction_t;

typedef enum {
    VISION_REQUEST_CAPTURE_INVALID = 0,
    VISION_REQUEST_CAPTURE_ACCEPTED,
    VISION_REQUEST_CAPTURE_IGNORED
} VisionRequest_CaptureResult_t;

static VisionRequest_Transaction_t s_transaction;

extern volatile uint32_t g_sys_ms;

static const char *VisionRequest_TypeText(VisionRequest_Type_t type)
{
    return (type == VISION_REQUEST_TYPE_POSITION) ? "坐" : "图";
}

static uint8_t VisionRequest_NormalLogEnabled(VisionRequest_Type_t type)
{
    return Debug_Is_Channel_Open(type == VISION_REQUEST_TYPE_POSITION ?
                                 DBG_CH_VISION : DBG_CH_MAP);
}

static void VisionRequest_ReadOdom(float *x_cm, float *y_cm)
{
    __disable_irq();
    *x_cm = g_odom.x_cm;
    *y_cm = g_odom.y_cm;
    __enable_irq();
}

static uint32_t VisionRequest_CurrentFrameCount(void)
{
    VisionPosition_Snapshot_t position;

    if (s_transaction.type == VISION_REQUEST_TYPE_POSITION) {
        (void)VisionPosition_GetSnapshot(&position);
        return position.valid_frame_count;
    }
    return Map_GetValidFrameCount();
}

static void VisionRequest_ResetTransaction(void)
{
    memset(&s_transaction, 0, sizeof(s_transaction));
    s_transaction.status = VISION_REQUEST_IDLE;
}

static void VisionRequest_Fail(const char *reason)
{
    char line[224];

    if (s_transaction.type == VISION_REQUEST_TYPE_POSITION) {
        VisionPosition_ThreeFrameFail();
    } else if (s_transaction.type == VISION_REQUEST_TYPE_MAP) {
        Map_ThreeFrameFail();
    }
    s_transaction.waiting_response = 0U;
    s_transaction.status = VISION_REQUEST_FAILED;
    if (strcmp(reason, "超时") == 0) {
        snprintf(line, sizeof(line),
                 "[%s]失败：第%u帧连续%u次超时 | 格(%02u,%02u)\r\n",
                 VisionRequest_TypeText(s_transaction.type),
                 (unsigned int)(s_transaction.frame_index + 1U),
                 (unsigned int)VISION_REQUEST_RETRY_MAX,
                 (unsigned int)s_transaction.grid_x,
                 (unsigned int)s_transaction.grid_y);
    } else if (strcmp(reason, "无效") == 0) {
        snprintf(line, sizeof(line),
                 "[%s]失败：第%u帧连续%u次无效 | 格(%02u,%02u)\r\n",
                 VisionRequest_TypeText(s_transaction.type),
                 (unsigned int)(s_transaction.frame_index + 1U),
                 (unsigned int)VISION_REQUEST_RETRY_MAX,
                 (unsigned int)s_transaction.grid_x,
                 (unsigned int)s_transaction.grid_y);
    } else {
        snprintf(line, sizeof(line),
                 "[%s]失败：%s | 格(%02u,%02u)\r\n",
                 VisionRequest_TypeText(s_transaction.type), reason,
                 (unsigned int)s_transaction.grid_x,
                 (unsigned int)s_transaction.grid_y);
    }
    WirelessUart_WriteString(line);
}

static uint8_t VisionRequest_GridIsValid(uint8_t grid_x, uint8_t grid_y)
{
    return (grid_x < MAP_ROWS && grid_y < MAP_COLS &&
            grid_x < VISION_REQUEST_DECIMAL_LIMIT &&
            grid_y < VISION_REQUEST_DECIMAL_LIMIT) ? 1U : 0U;
}

static uint8_t VisionRequest_CalculateGrid(float *odom_x_cm,
                                           float *odom_y_cm,
                                           uint8_t *grid_x,
                                           uint8_t *grid_y)
{
    int32_t gx;
    int32_t gy;

    VisionRequest_ReadOdom(odom_x_cm, odom_y_cm);
    if (*odom_x_cm < 0.0f && *odom_x_cm >= -VISION_REQUEST_ZERO_EPS_CM) {
        *odom_x_cm = 0.0f;
    }
    if (*odom_y_cm < 0.0f && *odom_y_cm >= -VISION_REQUEST_ZERO_EPS_CM) {
        *odom_y_cm = 0.0f;
    }
    if (!(*odom_x_cm >= 0.0f) || !(*odom_y_cm >= 0.0f) ||
        !(*odom_x_cm < ((float)MAP_ROWS * GRID_SIZE_CM)) ||
        !(*odom_y_cm < ((float)MAP_COLS * GRID_SIZE_CM))) {
        return 0U;
    }

    gx = (int32_t)floorf(*odom_x_cm / GRID_SIZE_CM);
    gy = (int32_t)floorf(*odom_y_cm / GRID_SIZE_CM);
    if (gx < 0 || gy < 0 || gx >= MAP_ROWS || gy >= MAP_COLS) return 0U;
    *grid_x = (uint8_t)gx;
    *grid_y = (uint8_t)gy;
    return 1U;
}

static void VisionRequest_BuildFrame(void)
{
    char type_char = (s_transaction.type == VISION_REQUEST_TYPE_POSITION) ?
                     'P' : 'M';

    s_transaction.tx_frame[0] = '{';
    s_transaction.tx_frame[1] = type_char;
    s_transaction.tx_frame[2] = (char)('0' + s_transaction.grid_x / 10U);
    s_transaction.tx_frame[3] = (char)('0' + s_transaction.grid_x % 10U);
    s_transaction.tx_frame[4] = (char)('0' + s_transaction.grid_y / 10U);
    s_transaction.tx_frame[5] = (char)('0' + s_transaction.grid_y % 10U);
    s_transaction.tx_frame[6] = '}';
    s_transaction.tx_frame[7] = '\0';
}

static uint8_t VisionRequest_SendCurrent(void)
{
    char line[192];

    s_transaction.response_baseline = VisionRequest_CurrentFrameCount();
    s_transaction.last_send_ms = g_sys_ms;
    if (!VisionUart_Write((const uint8_t *)s_transaction.tx_frame,
                          VISION_REQUEST_FRAME_LEN)) {
        s_transaction.waiting_response = 0U;
        snprintf(line, sizeof(line),
                 "[%s]第%u帧发送失败，等待重试\r\n",
                 VisionRequest_TypeText(s_transaction.type),
                 (unsigned int)(s_transaction.frame_index + 1U));
        WirelessUart_WriteString(line);
        return 0U;
    }

    s_transaction.waiting_response = 1U;
    return 1U;
}

static VisionRequest_StartResult_t VisionRequest_StartAt(
    VisionRequest_Type_t type, VisionRequest_Owner_t owner,
    uint8_t grid_x, uint8_t grid_y, float odom_x_cm, float odom_y_cm)
{
    char line[224];

    if (s_transaction.status != VISION_REQUEST_IDLE) {
        snprintf(line, sizeof(line), "[%s]失败：视觉模块忙，已有视觉事务未领取\r\n",
                 VisionRequest_TypeText(type));
        WirelessUart_WriteString(line);
        return VISION_REQUEST_START_BUSY;
    }
    if (owner == VISION_REQUEST_OWNER_NONE ||
        !VisionRequest_GridIsValid(grid_x, grid_y)) {
        snprintf(line, sizeof(line), "[%s]失败：请求来源或请求格无效\r\n",
                 VisionRequest_TypeText(type));
        WirelessUart_WriteString(line);
        return VISION_REQUEST_START_REJECTED;
    }

    VisionRequest_ResetTransaction();
    s_transaction.status = VISION_REQUEST_COLLECTING;
    s_transaction.type = type;
    s_transaction.owner = owner;
    s_transaction.odom_x_cm = odom_x_cm;
    s_transaction.odom_y_cm = odom_y_cm;
    s_transaction.grid_x = grid_x;
    s_transaction.grid_y = grid_y;
    VisionRequest_BuildFrame();
    if (type == VISION_REQUEST_TYPE_POSITION) {
        VisionPosition_ThreeFrameBegin(grid_x, grid_y);
    } else {
        Map_ThreeFrameBegin(grid_x, grid_y);
    }

    snprintf(line, sizeof(line),
             "[%s]启动2+1自适应事务 | 格(%02u,%02u) "
             "里程(%.2f,%.2f) 报文%s\r\n",
             VisionRequest_TypeText(type),
             (unsigned int)grid_x, (unsigned int)grid_y,
             odom_x_cm, odom_y_cm, s_transaction.tx_frame);
    if (VisionRequest_NormalLogEnabled(type)) {
        WirelessUart_WriteString(line);
    }
    (void)VisionRequest_SendCurrent();
    return VISION_REQUEST_START_ACCEPTED;
}

static VisionRequest_StartResult_t VisionRequest_StartAutomatic(
    VisionRequest_Type_t type, VisionRequest_Owner_t owner)
{
    float odom_x_cm = 0.0f;
    float odom_y_cm = 0.0f;
    uint8_t grid_x;
    uint8_t grid_y;
    char line[160];

    if (s_transaction.status != VISION_REQUEST_IDLE) {
        snprintf(line, sizeof(line), "[%s]失败：视觉模块忙，拒绝重复请求\r\n",
                 VisionRequest_TypeText(type));
        WirelessUart_WriteString(line);
        return VISION_REQUEST_START_BUSY;
    }
    if (!VisionRequest_CalculateGrid(&odom_x_cm, &odom_y_cm,
                                     &grid_x, &grid_y)) {
        snprintf(line, sizeof(line),
                 "[%s]失败：里程计坐标超出地图范围 | 坐标(%.2f,%.2f)\r\n",
                 VisionRequest_TypeText(type), odom_x_cm, odom_y_cm);
        WirelessUart_WriteString(line);
        return VISION_REQUEST_START_REJECTED;
    }
    return VisionRequest_StartAt(type, owner, grid_x, grid_y,
                                 odom_x_cm, odom_y_cm);
}

static void VisionRequest_RetryOrFail(const char *reason)
{
    char line[192];

    if (s_transaction.retry_count >= VISION_REQUEST_RETRY_MAX) {
        VisionRequest_Fail(reason);
        return;
    }
    s_transaction.retry_count++;
    snprintf(line, sizeof(line),
             "[%s]第%u帧%s，重发%u/%u\r\n",
             VisionRequest_TypeText(s_transaction.type),
             (unsigned int)(s_transaction.frame_index + 1U), reason,
             (unsigned int)s_transaction.retry_count,
             (unsigned int)VISION_REQUEST_RETRY_MAX);
    WirelessUart_WriteString(line);
    (void)VisionRequest_SendCurrent();
}

static uint8_t VisionRequest_PositionMatchesRequest(
    const VisionPosition_Snapshot_t *sample)
{
    int32_t sample_grid_x;
    int32_t sample_grid_y;
    int32_t request_grid_x;
    int32_t request_grid_y;
    int32_t diff_x;
    int32_t diff_y;

    if (sample == NULL || sample->is_valid == 0U) {
        return 0U;
    }

    /*
     * 视觉返回的是百分之一格精细坐标。
     * 这里只计算它所属的粗格，用于判断是否位于请求格周围九宫格。
     */
    sample_grid_x =
        (int32_t)(sample->x_centi_grid /
                  VISION_REQUEST_CENTI_PER_GRID);
    sample_grid_y =
        (int32_t)(sample->y_centi_grid /
                  VISION_REQUEST_CENTI_PER_GRID);

    request_grid_x = (int32_t)s_transaction.grid_x;
    request_grid_y = (int32_t)s_transaction.grid_y;

    /* 防止异常坐标进入后续三帧融合。 */
    if (sample_grid_x < 0 || sample_grid_x >= MAP_ROWS ||
        sample_grid_y < 0 || sample_grid_y >= MAP_COLS) {
        return 0U;
    }

    diff_x = sample_grid_x - request_grid_x;
    diff_y = sample_grid_y - request_grid_y;

    /*
     * 不再要求返回粗格与请求粗格完全相同。
     * 返回位置所属格位于请求格周围九宫格内即可接受。
     */
    return (diff_x >= -1 && diff_x <= 1 &&
            diff_y >= -1 && diff_y <= 1) ? 1U : 0U;
}

static VisionRequest_CaptureResult_t VisionRequest_CaptureResponse(void)
{
    char line[224];

    if (s_transaction.type == VISION_REQUEST_TYPE_POSITION) {
        VisionPosition_Snapshot_t sample;
        uint8_t sample_grid_x;
        uint8_t sample_grid_y;

        if (!VisionPosition_GetSnapshot(&sample)) {
            return VISION_REQUEST_CAPTURE_INVALID;
        }

        sample_grid_x = (uint8_t)(sample.x_centi_grid /
                                  VISION_REQUEST_CENTI_PER_GRID);
        sample_grid_y = (uint8_t)(sample.y_centi_grid /
                                  VISION_REQUEST_CENTI_PER_GRID);

        /*
         * P 请求没有事务序号，重发后的旧响应可能晚到并串入下一航点。
         * 因此先校验响应所属格，再允许它进入三帧融合；异格帧只丢弃，
         * 不把一次观测异常升级为整个导航任务失败。
         */
        if (!VisionRequest_PositionMatchesRequest(&sample)) {
        snprintf(line, sizeof(line),
                "[坐]丢弃超出九宫格帧 | 请求(%02u,%02u) 收到(%02u,%02u) "
                "原始(%04u,%04u)#%lu\r\n",
                (unsigned int)s_transaction.grid_x,
                (unsigned int)s_transaction.grid_y,
                (unsigned int)sample_grid_x,
                (unsigned int)sample_grid_y,
                (unsigned int)sample.x_centi_grid,
                (unsigned int)sample.y_centi_grid,
                (unsigned long)sample.valid_frame_count);
        WirelessUart_WriteString(line);
        return VISION_REQUEST_CAPTURE_IGNORED;
    }

        if (!VisionPosition_ThreeFrameAdd(&sample)) {
            return VISION_REQUEST_CAPTURE_INVALID;
        }
    } else {
        if (!Map_ThreeFrameCaptureLatest()) {
            return VISION_REQUEST_CAPTURE_INVALID;
        }
    }
    return VISION_REQUEST_CAPTURE_ACCEPTED;
}

static uint8_t VisionRequest_TryEarlyFinalize(void)
{
    if (s_transaction.frame_index != 2U) {
        return 0U;
    }

    if (s_transaction.type == VISION_REQUEST_TYPE_MAP) {
        return Map_TryFinalizeAfterTwoFrames();
    }

    if (s_transaction.type == VISION_REQUEST_TYPE_POSITION) {
        return VisionPosition_TryFinalizeAfterTwoFrames();
    }

    return 0U;
}

static void VisionRequest_Finalize(void)
{
    uint8_t ok;

    if (s_transaction.frame_index != VISION_REQUEST_FRAME_CAPACITY) {
        VisionRequest_Fail("内部帧状态异常");
        return;
    }

    ok = (s_transaction.type == VISION_REQUEST_TYPE_POSITION) ?
         VisionPosition_ThreeFrameFinalize() : Map_ThreeFrameFinalize();
    s_transaction.waiting_response = 0U;
    s_transaction.status = ok ? VISION_REQUEST_DONE : VISION_REQUEST_FAILED;
    if (!ok) {
        WirelessUart_WriteString(
            s_transaction.type == VISION_REQUEST_TYPE_POSITION ?
            "[坐]失败：三帧坐标处理失败\r\n" :
            "[图]失败：三帧地图处理失败\r\n");
    }
}

void VisionRequest_Init(void)
{
    VisionRequest_ResetTransaction();
}

void VisionRequest_Poll(void)
{
    uint32_t current_count;
    uint32_t delta;

    if ((s_transaction.status == VISION_REQUEST_DONE ||
         s_transaction.status == VISION_REQUEST_FAILED) &&
        s_transaction.owner == VISION_REQUEST_OWNER_UART_DEBUG) {
        VisionRequest_ResetTransaction();
        return;
    }
    if (s_transaction.status != VISION_REQUEST_COLLECTING) return;
    if (s_transaction.frame_index >= VISION_REQUEST_FRAME_CAPACITY) {
        VisionRequest_Fail("内部帧索引超过容量");
        return;
    }
    if (!s_transaction.waiting_response) {
        if ((uint32_t)(g_sys_ms - s_transaction.last_send_ms) >=
            VISION_REQUEST_SEND_RETRY_MS) {
            VisionRequest_RetryOrFail("发送失败");
        }
        return;
    }

    current_count = VisionRequest_CurrentFrameCount();
    delta = (uint32_t)(current_count - s_transaction.response_baseline);
    if (delta != 0U) {
        VisionRequest_CaptureResult_t capture_result;

        /*
         * Retries can make several complete responses arrive together.  Both
         * map and position transactions take the newest complete frame; an
         * accumulated response is not a scene fault and must not invalidate
         * the request merely because more than one frame arrived.
         */
        if (delta > 1U) {
            char line[160];
            snprintf(line, sizeof(line),
                     "[%s]收到%lu张积压帧，仅取最新完整帧\r\n",
                     VisionRequest_TypeText(s_transaction.type),
                     (unsigned long)delta);
            WirelessUart_WriteString(line);
        }

        capture_result = VisionRequest_CaptureResponse();

        /* 当前计数已经观察过，异格帧不会在下一轮被重复处理。 */
        s_transaction.response_baseline = current_count;

        if (capture_result == VISION_REQUEST_CAPTURE_IGNORED) {
            /* 保持本次请求的原始超时时间，继续等待真正属于当前格的响应。 */
            return;
        }

        if (capture_result != VISION_REQUEST_CAPTURE_ACCEPTED) {
            VisionRequest_RetryOrFail("无效");
            return;
        }

        s_transaction.frame_index++;
        s_transaction.retry_count = 0U;
        s_transaction.waiting_response = 0U;

        if (s_transaction.frame_index == 1U) {
            // WirelessUart_WriteString(
            //     s_transaction.type == VISION_REQUEST_TYPE_MAP ?
            //     "[图]第1帧接收完成\r\n" :
            //     "[坐]第1帧接收完成\r\n");
            (void)VisionRequest_SendCurrent();
            return;
        }

        if (s_transaction.frame_index == 2U) {
            if (s_transaction.type == VISION_REQUEST_TYPE_MAP) {
                // WirelessUart_WriteString(
                //     "[图]第2帧接收完成，开始两帧一致性检查\r\n");
            }

            if (VisionRequest_TryEarlyFinalize()) {
                s_transaction.status = VISION_REQUEST_DONE;
                return;
            }

            if (s_transaction.type == VISION_REQUEST_TYPE_MAP) {
                // WirelessUart_WriteString(
                //     "[图]两帧存在差异，请求第3帧\r\n");
            }
            (void)VisionRequest_SendCurrent();
            return;
        }

        if (s_transaction.frame_index == 3U) {
            // WirelessUart_WriteString(
            //     s_transaction.type == VISION_REQUEST_TYPE_MAP ?
            //     "[图]第3帧接收完成，开始三帧仲裁\r\n" :
            //     "[坐]第3帧接收完成，执行三帧融合\r\n");
            VisionRequest_Finalize();
            return;
        }

        VisionRequest_Fail("内部帧索引超过容量");
        return;
    }

    if ((uint32_t)(g_sys_ms - s_transaction.last_send_ms) >=
        VISION_REQUEST_TIMEOUT_MS) {
        VisionRequest_RetryOrFail("超时");
    }
}

VisionRequest_StartResult_t VisionRequest_StartPosition(VisionRequest_Owner_t owner)
{ return VisionRequest_StartAutomatic(VISION_REQUEST_TYPE_POSITION, owner); }

VisionRequest_StartResult_t VisionRequest_StartMap(VisionRequest_Owner_t owner)
{ return VisionRequest_StartAutomatic(VISION_REQUEST_TYPE_MAP, owner); }

VisionRequest_StartResult_t VisionRequest_StartPositionAt(
    VisionRequest_Owner_t owner, uint8_t grid_x, uint8_t grid_y)
{
    float x_cm;
    float y_cm;
    VisionRequest_ReadOdom(&x_cm, &y_cm);
    return VisionRequest_StartAt(VISION_REQUEST_TYPE_POSITION, owner,
                                 grid_x, grid_y, x_cm, y_cm);
}

VisionRequest_StartResult_t VisionRequest_StartMapAt(
    VisionRequest_Owner_t owner, uint8_t grid_x, uint8_t grid_y)
{
    float x_cm;
    float y_cm;
    VisionRequest_ReadOdom(&x_cm, &y_cm);
    return VisionRequest_StartAt(VISION_REQUEST_TYPE_MAP, owner,
                                 grid_x, grid_y, x_cm, y_cm);
}

VisionRequest_Status_t VisionRequest_GetStatus(void) { return s_transaction.status; }
VisionRequest_Type_t VisionRequest_GetType(void) { return s_transaction.type; }
VisionRequest_Owner_t VisionRequest_GetOwner(void) { return s_transaction.owner; }
uint8_t VisionRequest_IsBusy(void)
{ return (s_transaction.status != VISION_REQUEST_IDLE) ? 1U : 0U; }

uint8_t VisionRequest_TakePositionResult(
    VisionRequest_Owner_t owner, VisionPosition_ThreeFrameResult_t *out)
{
    if (owner != s_transaction.owner ||
        s_transaction.type != VISION_REQUEST_TYPE_POSITION ||
        s_transaction.status != VISION_REQUEST_DONE ||
        !VisionPosition_GetThreeFrameResult(out)) return 0U;
    VisionRequest_ResetTransaction();
    return 1U;
}

uint8_t VisionRequest_TakeMapResult(VisionRequest_Owner_t owner,
                                    Map_ThreeFrameResult_t *out)
{
    if (owner != s_transaction.owner ||
        s_transaction.type != VISION_REQUEST_TYPE_MAP ||
        s_transaction.status != VISION_REQUEST_DONE ||
        !Map_GetThreeFrameResult(out)) return 0U;
    VisionRequest_ResetTransaction();
    return 1U;
}

uint8_t VisionRequest_Release(VisionRequest_Owner_t owner)
{
    if (owner != s_transaction.owner ||
        (s_transaction.status != VISION_REQUEST_DONE &&
         s_transaction.status != VISION_REQUEST_FAILED)) return 0U;
    VisionRequest_ResetTransaction();
    return 1U;
}

uint8_t VisionRequest_Cancel(VisionRequest_Owner_t owner)
{
    if (owner != s_transaction.owner ||
        s_transaction.status != VISION_REQUEST_COLLECTING) return 0U;
    if (s_transaction.type == VISION_REQUEST_TYPE_POSITION) {
        VisionPosition_ThreeFrameFail();
    } else if (s_transaction.type == VISION_REQUEST_TYPE_MAP) {
        Map_ThreeFrameFail();
    }
    WirelessUart_WriteString("[视觉]2+1自适应事务已取消并清除采集状态\r\n");
    VisionRequest_ResetTransaction();
    return 1U;
}

uint8_t VisionRequest_SendMap(void)
{ return VisionRequest_StartMap(VISION_REQUEST_OWNER_UART_DEBUG) ==
         VISION_REQUEST_START_ACCEPTED; }

uint8_t VisionRequest_SendPosition(void)
{ return VisionRequest_StartPosition(VISION_REQUEST_OWNER_UART_DEBUG) ==
         VISION_REQUEST_START_ACCEPTED; }

uint8_t VisionRequest_SendMapAt(uint8_t grid_x, uint8_t grid_y)
{ return VisionRequest_StartMapAt(VISION_REQUEST_OWNER_UART_DEBUG,
                                  grid_x, grid_y) ==
         VISION_REQUEST_START_ACCEPTED; }

uint8_t VisionRequest_SendPositionAt(uint8_t grid_x, uint8_t grid_y)
{ return VisionRequest_StartPositionAt(VISION_REQUEST_OWNER_UART_DEBUG,
                                       grid_x, grid_y) ==
         VISION_REQUEST_START_ACCEPTED; }
