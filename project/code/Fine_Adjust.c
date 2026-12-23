#include "Fine_Adjust.h"
#include "App_Control.h"
#include "App_Odometry.h"
#include "Driver_Uart.h"
#include "mecanum_config.h"
#include "App_IMU660RA.h"
#include "Vision_Position.h"
#include "Vision_Request.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

#define FA_CENTER_OK_CM          (1.0f)
#define FA_FINE_ADJUST_CM        (4.0f)
#define FA_CONFLICT_CM          (12.0f)
#define FA_SEVERE_CONFLICT_CM   (20.0f)
#define FA_PRINT_PERIOD_MS       (500U)

#define FA_VIS_CENTER_OK_CM       1.0f
#define FA_VIS_ADJUST_TRIGGER_CM  4.0f
#define FA_VIS_AXIS_DEADBAND_CM   1.0f

#define FA_MOVE_CENTER_OK_CM      0.5f
#define FA_MOVE_TRIGGER_CM        2.0f
#define FA_MOVE_ARRIVE_TOL_CM     0.5f
#define FA_MOVE_MAX_CM            20.0f
#define FA_MOVE_TIMEOUT_MS        3000U
#define FA_MOVE_PRINT_PERIOD_MS   300U
#define FA_VISUAL_MAX_AGE_MS      800U

#define FA_MOVE_MANUAL_MAX_CM     25.0f
#define FA_JUDGE_X_THRESHOLD_CM    3.0f
#define FA_JUDGE_Y_THRESHOLD_CM    4.0f
#define FA_JUDGE_SETTLE_MS         100U


extern volatile uint32_t g_sys_ms;

static uint32_t s_last_print_ms = 0U;
static uint8_t s_print_pending = 1U;

static FineAdjust_CtrlState_t s_fa_state = FA_CTRL_IDLE;
static uint32_t s_fa_start_ms = 0U;
static uint32_t s_fa_last_move_print_ms = 0U;
static float s_fa_target_x_cm = 0.0f;
static float s_fa_target_y_cm = 0.0f;
static float s_fa_start_odom_x_cm = 0.0f;
static float s_fa_start_odom_y_cm = 0.0f;
static float s_fa_visual_x_cm = 0.0f;
static float s_fa_visual_y_cm = 0.0f;
static float s_fa_center_x_cm = 0.0f;
static float s_fa_center_y_cm = 0.0f;
static float s_fa_err_x_cm = 0.0f;
static float s_fa_err_y_cm = 0.0f;
static float s_fa_dist_cm = 0.0f;
static int s_fa_cell_r = -1;
static int s_fa_cell_c = -1;
static const char *s_fa_finish_reason = "idle";
static FineAdjust_JudgeState_t s_judge_state =
    FA_JUDGE_STATE_IDLE;

static FineAdjust_JudgeCaller_t s_judge_caller =
    FA_JUDGE_CALLER_NONE;

static int s_judge_target_row = -1;
static int s_judge_target_col = -1;

static uint32_t s_judge_start_ms = 0U;

/*
 * 下面两个里程计变量仅供 FA JUDGE 串口调试打印使用。
 * 通用判断逻辑本身不使用它们进行判断。
 */
static float s_judge_odom_x_cm = 0.0f;
static float s_judge_odom_y_cm = 0.0f;

static FineAdjust_VisionJudgeResult_t s_last_judge_result;
static uint8_t s_last_judge_valid = 0U;

static int fa_clamp_cell(int cell, int limit)
{
    if (cell < 0) return 0;
    if (cell >= limit) return limit - 1;
    return cell;
}

static void fa_get_direction_text(float visual_offset_x_cm,
                                  float visual_offset_y_cm,
                                  const char **position_text,
                                  const char **suggestion_text)
{
    int x_dir = (visual_offset_x_cm < -FA_VIS_AXIS_DEADBAND_CM) ? -1 :
                ((visual_offset_x_cm > FA_VIS_AXIS_DEADBAND_CM) ? 1 : 0);
    int y_dir = (visual_offset_y_cm < -FA_VIS_AXIS_DEADBAND_CM) ? -1 :
                ((visual_offset_y_cm > FA_VIS_AXIS_DEADBAND_CM) ? 1 : 0);

    if (x_dir < 0) {
        if (y_dir < 0) {
            *position_text = "偏左上";
            *suggestion_text = "向右下";
        } else if (y_dir > 0) {
            *position_text = "偏右上";
            *suggestion_text = "向左下";
        } else {
            *position_text = "偏上";
            *suggestion_text = "向下";
        }
    } else if (x_dir > 0) {
        if (y_dir < 0) {
            *position_text = "偏左下";
            *suggestion_text = "向右上";
        } else if (y_dir > 0) {
            *position_text = "偏右下";
            *suggestion_text = "向左上";
        } else {
            *position_text = "偏下";
            *suggestion_text = "向上";
        }
    } else if (y_dir < 0) {
        *position_text = "偏左";
        *suggestion_text = "向右";
    } else if (y_dir > 0) {
        *position_text = "偏右";
        *suggestion_text = "向左";
    } else {
        *position_text = "中心附近";
        *suggestion_text = "无需方向微调";
    }
}

static const char *fa_ctrl_state_text(FineAdjust_CtrlState_t state)
{
    switch (state) {
        case FA_CTRL_MOVING: return "移动中";
        case FA_CTRL_DONE: return "完成";
        case FA_CTRL_FAILED: return "失败";
        case FA_CTRL_IDLE:
        default: return "空闲";
    }
}

void FineAdjust_Reset(void)
{
    VisionRequest_Status_t request_status;

    /*
     * 如果当前判断模块正在占用视觉请求，先释放事务。
     * 避免仅清本地状态，却让 VisionRequest 永远保持忙碌。
     */
    if (VisionRequest_GetOwner() ==
        VISION_REQUEST_OWNER_FINE_ADJUST) {

        request_status = VisionRequest_GetStatus();

        if (request_status == VISION_REQUEST_COLLECTING) {
            (void)VisionRequest_Cancel(
                VISION_REQUEST_OWNER_FINE_ADJUST);
        } else if (request_status == VISION_REQUEST_DONE ||
                   request_status == VISION_REQUEST_FAILED) {
            (void)VisionRequest_Release(
                VISION_REQUEST_OWNER_FINE_ADJUST);
        }
    }

    s_last_print_ms = 0U;
    s_print_pending = 1U;

    s_judge_state = FA_JUDGE_STATE_IDLE;
    s_judge_caller = FA_JUDGE_CALLER_NONE;

    s_judge_target_row = -1;
    s_judge_target_col = -1;
    s_judge_start_ms = 0U;

    s_judge_odom_x_cm = 0.0f;
    s_judge_odom_y_cm = 0.0f;

    memset(&s_last_judge_result,
           0,
           sizeof(s_last_judge_result));

    s_last_judge_valid = 0U;
}

FineAdjust_JudgeStartResult_t FineAdjust_JudgeStart(
    FineAdjust_JudgeCaller_t caller,
    int row,
    int col)
{
    if (caller == FA_JUDGE_CALLER_NONE) {
        return FA_JUDGE_START_BAD_CALLER;
    }

    if (row < 0 || row >= MAP_ROWS ||
        col < 0 || col >= MAP_COLS) {
        return FA_JUDGE_START_BAD_TARGET;
    }

    /*
     * 判断任务、微调移动任务共用 Fine_Adjust 模块，
     * 两者不允许同时运行。
     */
    if (s_judge_state != FA_JUDGE_STATE_IDLE ||
        s_fa_state == FA_CTRL_MOVING) {
        return FA_JUDGE_START_BUSY;
    }

    if (VisionRequest_IsBusy()) {
        return FA_JUDGE_START_VISION_BUSY;
    }

    s_judge_caller = caller;
    s_judge_target_row = row;
    s_judge_target_col = col;
    s_judge_start_ms = g_sys_ms;

    memset(&s_last_judge_result,
           0,
           sizeof(s_last_judge_result));

    s_last_judge_valid = 0U;

    /*
     * 这里只启动内部静置计时。
     * 不停车、不关闭导航、不写里程计。
     */
    s_judge_state = FA_JUDGE_STATE_SETTLING;

    return FA_JUDGE_START_ACCEPTED;
}

FineAdjust_VisionJudge_t FineAdjust_EvaluateVisionResult(
    int row,
    int col,
    const VisionPosition_ThreeFrameResult_t *vision,
    FineAdjust_VisionJudgeResult_t *out)
{
    FineAdjust_VisionJudgeResult_t result;
    uint8_t row_gap;
    uint8_t col_gap;
    uint8_t same_cell;
    uint8_t cardinal_neighbor;

    memset(&result, 0, sizeof(result));
    result.result = FA_JUDGE_REQUEST_FAILED;
    if (row < 0 || row >= MAP_ROWS || col < 0 || col >= MAP_COLS ||
        vision == NULL || vision->success == 0U ||
        vision->sample_count < VISION_POSITION_ADAPTIVE_MIN_SAMPLE_COUNT ||
        vision->sample_count > VISION_POSITION_SAMPLE_COUNT) {
        if (out != NULL) *out = result;
        return result.result;
    }

    result.target_row = (uint8_t)row;
    result.target_col = (uint8_t)col;
    result.visual_row = vision->final_grid_x;
    result.visual_col = vision->final_grid_y;
    result.target_x_cm = GRID_ROW_TO_X_CM(row);
    result.target_y_cm = GRID_COL_TO_Y_CM(col);
    result.visual_x_cm = vision->final_x_cm;
    result.visual_y_cm = vision->final_y_cm;
    result.error_x_cm = result.target_x_cm - result.visual_x_cm;
    result.error_y_cm = result.target_y_cm - result.visual_y_cm;
    result.distance_cm = sqrtf(result.error_x_cm * result.error_x_cm +
                               result.error_y_cm * result.error_y_cm);
    result.vision_frame_count = vision->sample_count;
    for (uint8_t i = 0U; i < vision->sample_count; i++) {
        result.vision_frame_ids[i] = vision->samples[i].valid_frame_count;
    }

    row_gap = (result.visual_row > result.target_row) ?
        (uint8_t)(result.visual_row - result.target_row) :
        (uint8_t)(result.target_row - result.visual_row);
    col_gap = (result.visual_col > result.target_col) ?
        (uint8_t)(result.visual_col - result.target_col) :
        (uint8_t)(result.target_col - result.visual_col);
    same_cell = (row_gap == 0U && col_gap == 0U) ? 1U : 0U;
    cardinal_neighbor =
        ((uint16_t)row_gap + (uint16_t)col_gap == 1U) ? 1U : 0U;

    if (same_cell == 0U && cardinal_neighbor == 0U) {
        result.result = FA_JUDGE_TARGET_MISMATCH;
    } else if (cardinal_neighbor != 0U ||
           fabsf(result.error_x_cm) > FA_JUDGE_X_THRESHOLD_CM ||
           fabsf(result.error_y_cm) > FA_JUDGE_Y_THRESHOLD_CM) {
        result.result = FA_JUDGE_NEED_ADJUST;
    } else {
        result.result = FA_JUDGE_NO_ADJUST;
    }

    if (out != NULL) *out = result;
    return result.result;
}

static void FineAdjust_PrintJudgeResult(
    const VisionPosition_ThreeFrameResult_t *vision,
    const FineAdjust_VisionJudgeResult_t *result)
{
    char line[256];

    snprintf(line, sizeof(line),
             "[微调判定] 指定目标格=(%02u,%02u)，目标中心=(%.1f,%.1f)cm，请求格点=(%02u,%02u)\r\n",
             (unsigned int)result->target_row,
             (unsigned int)result->target_col,
             result->target_x_cm,
             result->target_y_cm,
             (unsigned int)vision->request_grid_x,
             (unsigned int)vision->request_grid_y);
    WirelessUart_WriteString(line);
    snprintf(line, sizeof(line),
             "[微调判定] 最终视觉格坐标=(%.3f,%.3f)，厘米坐标=(%.1f,%.1f)，所属格=(%02u,%02u)\r\n",
             vision->final_x_grid,
             vision->final_y_grid,
             result->visual_x_cm,
             result->visual_y_cm,
             (unsigned int)result->visual_row,
             (unsigned int)result->visual_col);
    WirelessUart_WriteString(line);
    snprintf(line, sizeof(line),
            "[微调判定] X方向偏差=%+.1fcm，Y方向偏差=%+.1fcm，"
            "X阈值=%.1fcm，Y阈值=%.1fcm，总距离=%.1fcm\r\n",
            result->error_x_cm,
            result->error_y_cm,
            FA_JUDGE_X_THRESHOLD_CM,
            FA_JUDGE_Y_THRESHOLD_CM,
            result->distance_cm);
        WirelessUart_WriteString(line);

        if (result->result == FA_JUDGE_TARGET_MISMATCH) {
            WirelessUart_WriteString(
                "[微调判定] 结果：目标格不匹配，本次禁止进入微调流程\r\n");
        } else if (result->result == FA_JUDGE_NEED_ADJUST) {
            if (result->visual_row != result->target_row ||
                result->visual_col != result->target_col) {
                WirelessUart_WriteString(
                    "[微调判定] 视觉位于目标格四邻域，允许跨一格微调\r\n");
            }
            if (fabsf(result->error_x_cm) > FA_JUDGE_X_THRESHOLD_CM &&
        fabsf(result->error_y_cm) > FA_JUDGE_Y_THRESHOLD_CM) {

        WirelessUart_WriteString(
            "[微调判定] X超过3.0cm且Y超过4.0cm，"
            "结果：需要微调（仅判断，不执行运动）\r\n");

    } else if (fabsf(result->error_x_cm) >
            FA_JUDGE_X_THRESHOLD_CM) {

        WirelessUart_WriteString(
            "[微调判定] X方向超过3.0cm，"
            "结果：需要微调（仅判断，不执行运动）\r\n");

    } else {

        WirelessUart_WriteString(
            "[微调判定] Y方向超过4.0cm，"
            "结果：需要微调（仅判断，不执行运动）\r\n");
    }
    } else {
        WirelessUart_WriteString(
    "[微调判定] X未超过3.0cm且Y未超过4.0cm，"
    "结果：不需要微调\r\n");
    }
}

uint8_t FineAdjust_StartVisionJudge(int row, int col)
{
    FineAdjust_JudgeStartResult_t start_result;
    float saved_yaw_target_deg;
    char line[224];

    /*
     * FA JUDGE 是人工串口调试指令。
     * 保留旧行为：导航运行时拒绝调试指令。
     *
     * 注意：
     * 这个限制只存在于串口包装层，
     * FineAdjust_JudgeStart 通用接口没有这个限制。
     */
    if (g_nav_mode_enabled == 1U) {
        WirelessUart_WriteString(
            "[微调判定] 导航正在运行，请停车并关闭导航后再测试\r\n");
        return 0U;
    }

    start_result = FineAdjust_JudgeStart(
        FA_JUDGE_CALLER_UART,
        row,
        col);

    if (start_result != FA_JUDGE_START_ACCEPTED) {
        switch (start_result) {
        case FA_JUDGE_START_BAD_TARGET:
            WirelessUart_WriteString(
                "[微调判定] 启动失败：指定目标格超出地图范围\r\n");
            break;

        case FA_JUDGE_START_BUSY:
            WirelessUart_WriteString(
                "[微调判定] 当前判断或微调模块忙碌，拒绝重复启动\r\n");
            break;

        case FA_JUDGE_START_VISION_BUSY:
            WirelessUart_WriteString(
                "[微调判定] 通用视觉请求模块忙碌，本次启动失败\r\n");
            break;

        case FA_JUDGE_START_BAD_CALLER:
            WirelessUart_WriteString(
                "[微调判定] 启动失败：调用者非法\r\n");
            break;

        default:
            WirelessUart_WriteString(
                "[微调判定] 启动失败：未知原因\r\n");
            break;
        }

        return 0U;
    }

    /*
     * 串口调试包装层负责停车。
     * 通用 FineAdjust_JudgeStart 本身不停车。
     */
    saved_yaw_target_deg = Chassis_GetYawTarget();
    Move_Stop();

    __disable_irq();
    s_judge_odom_x_cm = g_odom.x_cm;
    s_judge_odom_y_cm = g_odom.y_cm;
    __enable_irq();

    snprintf(
        line,
        sizeof(line),
        "[微调判定] 已记录目标格=(%02d,%02d)，"
        "当前里程计=(%.1f,%.1f)cm，"
        "航向目标保持=%.1fdeg，"
        "停止平移并等待%ums稳定\r\n",
        row,
        col,
        s_judge_odom_x_cm,
        s_judge_odom_y_cm,
        saved_yaw_target_deg,
        (unsigned int)FA_JUDGE_SETTLE_MS);

    WirelessUart_WriteString(line);

    return 1U;
}

uint8_t FineAdjust_GetLastVisionJudge(FineAdjust_VisionJudgeResult_t *out)
{
    if (out == NULL || s_last_judge_valid == 0U) return 0U;
    *out = s_last_judge_result;
    return 1U;
}

uint8_t FineAdjust_PrintVisionCheck(void)
{
    VisionPosition_Snapshot_t visual;
    uint32_t now_ms;
    uint32_t age_ms;
    float visual_r_grid;
    float visual_c_grid;
    float visual_x_cm;
    float visual_y_cm;
    int cell_r;
    int cell_c;
    float center_r_grid;
    float center_c_grid;
    float center_x_cm;
    float center_y_cm;
    float err_x_cm;
    float err_y_cm;
    float dist_cm;
    const char *result_text;
    const char *position_text;
    const char *suggestion_text;
    char buf[256];

    WirelessUart_WriteString(
        "[微调判定] 旧单帧判断打印已禁用，请使用 FA JUDGE 02 05\r\n");
    return 1U;

    (void)VisionPosition_GetSnapshot(&visual);
    now_ms = g_sys_ms;

    if (visual.is_valid == 0U) {
        WirelessUart_WriteString(
            "[微调视觉] 视觉无效：没有可用高精度视觉坐标\r\n");
        return 1U;
    }

    visual_r_grid = (float)visual.x_centi_grid / 100.0f;
    visual_c_grid = (float)visual.y_centi_grid / 100.0f;
    visual_x_cm = ((float)visual.x_centi_grid * GRID_SIZE_CM) / 100.0f;
    visual_y_cm = ((float)visual.y_centi_grid * GRID_SIZE_CM) / 100.0f;

    if (isnan(visual_r_grid) || isinf(visual_r_grid) ||
        isnan(visual_c_grid) || isinf(visual_c_grid) ||
        visual_r_grid < 0.0f || visual_r_grid >= (float)MAP_ROWS ||
        visual_c_grid < 0.0f || visual_c_grid >= (float)MAP_COLS) {
        WirelessUart_WriteString("[微调视觉] 视觉坐标越界\r\n");
        snprintf(buf, sizeof(buf),
                 "[坐标] 视觉格=(%.3f,%.3f) 视觉cm=(%.1f,%.1f)\r\n",
                 visual_r_grid, visual_c_grid,
                 visual_x_cm, visual_y_cm);
        WirelessUart_WriteString(buf);
        return 1U;
    }

    cell_r = fa_clamp_cell((int)floorf(visual_r_grid), MAP_ROWS);
    cell_c = fa_clamp_cell((int)floorf(visual_c_grid), MAP_COLS);
    center_r_grid = (float)cell_r + 0.5f;
    center_c_grid = (float)cell_c + 0.5f;
    center_x_cm = center_r_grid * GRID_SIZE_CM;
    center_y_cm = center_c_grid * GRID_SIZE_CM;

    err_x_cm = center_x_cm - visual_x_cm;
    err_y_cm = center_y_cm - visual_y_cm;
    dist_cm = sqrtf(err_x_cm * err_x_cm + err_y_cm * err_y_cm);

    fa_get_direction_text(visual_x_cm - center_x_cm,
                          visual_y_cm - center_y_cm,
                          &position_text, &suggestion_text);

    if (dist_cm <= FA_VIS_CENTER_OK_CM) {
        result_text = "已居中";
    } else if (dist_cm < FA_VIS_ADJUST_TRIGGER_CM) {
        result_text = "轻微偏移";
    } else {
        result_text = "需要微调";
    }

    age_ms = (uint32_t)(now_ms - visual.last_update_ms);

    snprintf(buf, sizeof(buf),
             "[微调视觉] %s：位置%s，建议%s\r\n",
             result_text, position_text, suggestion_text);
    WirelessUart_WriteString(buf);

    snprintf(buf, sizeof(buf),
             "[原始] centi_grid=(%u,%u) frame=%u valid=%u age=%ums\r\n",
             (unsigned int)visual.x_centi_grid,
             (unsigned int)visual.y_centi_grid,
             (unsigned int)visual.valid_frame_count,
             (unsigned int)visual.is_valid,
             (unsigned int)age_ms);
    WirelessUart_WriteString(buf);

    snprintf(buf, sizeof(buf),
             "[格坐标] 视觉=(%.3f,%.3f) 中心=(%.3f,%.3f) 格子=(%02d,%02d)\r\n",
             visual_r_grid, visual_c_grid,
             center_r_grid, center_c_grid, cell_r, cell_c);
    WirelessUart_WriteString(buf);

    snprintf(buf, sizeof(buf),
             "[厘米] 视觉=(%.1f,%.1f) 中心=(%.1f,%.1f) 偏移=(%+.1f,%+.1f) 距离=%.1fcm\r\n",
             visual_x_cm, visual_y_cm,
             center_x_cm, center_y_cm,
             err_x_cm, err_y_cm, dist_cm);
    WirelessUart_WriteString(buf);

    return 1U;
}

uint8_t FineAdjust_StartVisionMove(void)
{
    VisionPosition_Snapshot_t visual;
    Odometry_t odom_now;
    uint32_t now_ms;
    uint32_t visual_age_ms;
    float visual_r_grid;
    float visual_c_grid;
    float visual_x_cm;
    float visual_y_cm;
    int cell_r;
    int cell_c;
    float center_x_cm;
    float center_y_cm;
    float err_x_cm;
    float err_y_cm;
    float dist_cm;
    float lock_yaw_deg;
    const char *position_text;
    const char *suggestion_text;
    char buf[256];

    if (s_judge_state != FA_JUDGE_STATE_IDLE) {
    WirelessUart_WriteString(
        "[微调控制] 格子中心判断任务正在进行，"
        "拒绝启动微调动作\r\n");
    return 0U;
}

    if (s_fa_state == FA_CTRL_MOVING) {
        WirelessUart_WriteString("[微调控制] 忙碌中，拒绝重复启动\r\n");
        return 0U;
    }

    if (g_nav_mode_enabled == 1U) {
        WirelessUart_WriteString("[微调控制] 导航模式开启，禁止串口微调，请先 NAV OFF\r\n");
        return 0U;
    }

    (void)VisionPosition_GetSnapshot(&visual);
    __disable_irq();
    odom_now = g_odom;
    now_ms = g_sys_ms;
    __enable_irq();

    if (visual.is_valid == 0U) {
        s_fa_state = FA_CTRL_FAILED;
        s_fa_finish_reason = "vision_invalid";
        WirelessUart_WriteString("[微调控制] 视觉无效，无法启动\r\n");
        return 0U;
    }

    visual_age_ms = (uint32_t)(now_ms - visual.last_update_ms);
    if (visual_age_ms >= FA_VISUAL_MAX_AGE_MS) {
        s_fa_state = FA_CTRL_FAILED;
        s_fa_finish_reason = "vision_stale";
        WirelessUart_WriteString("[微调控制] 视觉坐标已超时，无法启动\r\n");
        return 0U;
    }
    visual_r_grid = (float)visual.x_centi_grid / 100.0f;
    visual_c_grid = (float)visual.y_centi_grid / 100.0f;
    visual_x_cm = ((float)visual.x_centi_grid * GRID_SIZE_CM) / 100.0f;
    visual_y_cm = ((float)visual.y_centi_grid * GRID_SIZE_CM) / 100.0f;
    if (isnan(visual_r_grid) || isinf(visual_r_grid) ||
        isnan(visual_c_grid) || isinf(visual_c_grid) ||
        visual_r_grid < 0.0f || visual_r_grid >= (float)MAP_ROWS ||
        visual_c_grid < 0.0f || visual_c_grid >= (float)MAP_COLS) {
        s_fa_state = FA_CTRL_FAILED;
        s_fa_finish_reason = "vision_out_of_bounds";
        WirelessUart_WriteString("[微调控制] 视觉坐标越界，禁止微调\r\n");
        return 0U;
    }

    cell_r = fa_clamp_cell((int)floorf(visual_r_grid), MAP_ROWS);
    cell_c = fa_clamp_cell((int)floorf(visual_c_grid), MAP_COLS);
    center_x_cm = ((float)cell_r + 0.5f) * GRID_SIZE_CM;
    center_y_cm = ((float)cell_c + 0.5f) * GRID_SIZE_CM;
    err_x_cm = center_x_cm - visual_x_cm;
    err_y_cm = center_y_cm - visual_y_cm;
    dist_cm = sqrtf(err_x_cm * err_x_cm + err_y_cm * err_y_cm);

    s_fa_visual_x_cm = visual_x_cm;
    s_fa_visual_y_cm = visual_y_cm;
    s_fa_center_x_cm = center_x_cm;
    s_fa_center_y_cm = center_y_cm;
    s_fa_err_x_cm = err_x_cm;
    s_fa_err_y_cm = err_y_cm;
    s_fa_dist_cm = dist_cm;
    s_fa_cell_r = cell_r;
    s_fa_cell_c = cell_c;

    if (dist_cm <= FA_MOVE_CENTER_OK_CM) {
        s_fa_state = FA_CTRL_IDLE;
        s_fa_finish_reason = "center_ok";
        WirelessUart_WriteString("[微调控制] 已居中，不执行微调\r\n");
        return 0U;
    }

    if (dist_cm < FA_MOVE_TRIGGER_CM) {
        s_fa_state = FA_CTRL_IDLE;
        s_fa_finish_reason = "light_offset";
        WirelessUart_WriteString("[微调控制] 轻微偏移，暂不执行微调\r\n");
        return 0U;
    }

    if (dist_cm > FA_MOVE_MAX_CM) {
        s_fa_state = FA_CTRL_FAILED;
        s_fa_finish_reason = "offset_too_large";
        WirelessUart_WriteString("[微调控制] 偏移过大，禁止微调\r\n");
        return 0U;
    }

    if (!App_IMU660RA_IsCalibrated()) {
    s_fa_state = FA_CTRL_FAILED;
    s_fa_finish_reason = "imu_not_calibrated";
    WirelessUart_WriteString("[微调控制] IMU未校准，禁止微调，无法可靠闭角度环\r\n");
    return 0U;
}

        if (Chassis_GetYawMode() == CHASSIS_YAW_LOCK) {
            lock_yaw_deg = Chassis_GetYawTarget();
        } else {
            lock_yaw_deg = App_IMU660RA_GetYawDeg();
            Chassis_SetYawLock(lock_yaw_deg);
        }

        s_fa_start_ms = now_ms;
        s_fa_last_move_print_ms = now_ms;
        s_fa_start_odom_x_cm = odom_now.x_cm;
        s_fa_start_odom_y_cm = odom_now.y_cm;
        s_fa_target_x_cm = odom_now.x_cm + err_x_cm;
        s_fa_target_y_cm = odom_now.y_cm + err_y_cm;
        s_fa_state = FA_CTRL_MOVING;
        s_fa_finish_reason = "moving";

        /* Preserve an existing absolute yaw target; initialize from measured yaw only when unlocked. */
        Move_To(s_fa_target_x_cm, s_fa_target_y_cm);

    fa_get_direction_text(visual_x_cm - center_x_cm,
                          visual_y_cm - center_y_cm,
                          &position_text, &suggestion_text);
    snprintf(buf, sizeof(buf),
         "[微调控制] 启动：需要微调，位置%s，建议%s，航向锁=%.1fdeg\r\n",
            position_text, suggestion_text, lock_yaw_deg);
    WirelessUart_WriteString(buf);

    snprintf(buf, sizeof(buf),
             "[视觉] 当前=(%.1f,%.1f) 最近中心=(%.1f,%.1f) 偏移=(%+.1f,%+.1f) 距离=%.1fcm 格子=(%02d,%02d) frame=%u age=%ums\r\n",
             visual_x_cm, visual_y_cm,
             center_x_cm, center_y_cm,
             err_x_cm, err_y_cm, dist_cm, cell_r, cell_c,
             (unsigned int)visual.valid_frame_count,
             (unsigned int)visual_age_ms);
    WirelessUart_WriteString(buf);

    snprintf(buf, sizeof(buf),
             "[目标] odom_now=(%.1f,%.1f) move_target=(%+.1f,%+.1f)\r\n",
             odom_now.x_cm, odom_now.y_cm,
             s_fa_target_x_cm, s_fa_target_y_cm);
    WirelessUart_WriteString(buf);
    return 1U;
}

uint8_t FineAdjust_StartVisionMoveToCell(int row, int col)
{
    VisionPosition_Snapshot_t visual;
    Odometry_t odom_now;
    uint32_t now_ms;
    uint32_t visual_age_ms;
    float visual_r_grid;
    float visual_c_grid;
    float visual_x_cm;
    float visual_y_cm;
    float center_x_cm;
    float center_y_cm;
    float err_x_cm;
    float err_y_cm;
    float dist_cm;
    const char *position_text;
    const char *suggestion_text;
    char buf[256];

    if (s_judge_state != FA_JUDGE_STATE_IDLE) {
    WirelessUart_WriteString(
        "[微调控制] 格子中心判断任务正在进行，"
        "拒绝启动微调动作\r\n");
    return 0U;
}

    if (s_fa_state == FA_CTRL_MOVING) {
        WirelessUart_WriteString("[微调控制] 忙碌中，拒绝重复启动\r\n");
        return 0U;
    }

    if (g_nav_mode_enabled == 1U) {
        WirelessUart_WriteString("[微调控制] 导航模式开启，禁止串口微调，请先 NAV OFF\r\n");
        return 0U;
    }

    if (row < 0 || row >= MAP_ROWS || col < 0 || col >= MAP_COLS) {
        snprintf(buf, sizeof(buf),
                 "[微调控制] 指定格子越界：cell=(%d,%d)，row范围0~%d col范围0~%d\r\n",
                 row, col, MAP_ROWS - 1, MAP_COLS - 1);
        WirelessUart_WriteString(buf);
        return 0U;
    }

    (void)VisionPosition_GetSnapshot(&visual);
    __disable_irq();
    odom_now = g_odom;
    now_ms = g_sys_ms;
    __enable_irq();

    if (visual.is_valid == 0U) {
        s_fa_state = FA_CTRL_FAILED;
        s_fa_finish_reason = "vision_invalid";
        WirelessUart_WriteString("[微调控制] 视觉无效，无法启动指定格子微调\r\n");
        return 0U;
    }

    visual_age_ms = (uint32_t)(now_ms - visual.last_update_ms);
    if (visual_age_ms >= FA_VISUAL_MAX_AGE_MS) {
        s_fa_state = FA_CTRL_FAILED;
        s_fa_finish_reason = "vision_stale";
        WirelessUart_WriteString("[微调控制] 视觉坐标已超时，禁止指定格子微调\r\n");
        return 0U;
    }
    visual_r_grid = (float)visual.x_centi_grid / 100.0f;
    visual_c_grid = (float)visual.y_centi_grid / 100.0f;
    visual_x_cm = ((float)visual.x_centi_grid * GRID_SIZE_CM) / 100.0f;
    visual_y_cm = ((float)visual.y_centi_grid * GRID_SIZE_CM) / 100.0f;

    if (isnan(visual_r_grid) || isinf(visual_r_grid) ||
        isnan(visual_c_grid) || isinf(visual_c_grid) ||
        visual_r_grid < 0.0f || visual_r_grid >= (float)MAP_ROWS ||
        visual_c_grid < 0.0f || visual_c_grid >= (float)MAP_COLS) {
        s_fa_state = FA_CTRL_FAILED;
        s_fa_finish_reason = "vision_out_of_bounds";
        WirelessUart_WriteString("[微调控制] 视觉坐标越界，禁止指定格子微调\r\n");
        return 0U;
    }

    /*
     * 手动指定目标格子中心：
     * row 对应 x / 上下方向
     * col 对应 y / 左右方向
     */
    center_x_cm = ((float)row + 0.5f) * GRID_SIZE_CM;
    center_y_cm = ((float)col + 0.5f) * GRID_SIZE_CM;

    err_x_cm = center_x_cm - visual_x_cm;
    err_y_cm = center_y_cm - visual_y_cm;
    dist_cm = sqrtf(err_x_cm * err_x_cm + err_y_cm * err_y_cm);

    s_fa_visual_x_cm = visual_x_cm;
    s_fa_visual_y_cm = visual_y_cm;
    s_fa_center_x_cm = center_x_cm;
    s_fa_center_y_cm = center_y_cm;
    s_fa_err_x_cm = err_x_cm;
    s_fa_err_y_cm = err_y_cm;
    s_fa_dist_cm = dist_cm;
    s_fa_cell_r = row;
    s_fa_cell_c = col;

    if (dist_cm <= FA_MOVE_CENTER_OK_CM) {
        s_fa_state = FA_CTRL_IDLE;
        s_fa_finish_reason = "manual_center_ok";
        WirelessUart_WriteString("[微调控制] 指定格子已居中，不执行微调\r\n");
        return 0U;
    }

    // if (dist_cm > FA_MOVE_MANUAL_MAX_CM) {
    //     s_fa_state = FA_CTRL_FAILED;
    //     s_fa_finish_reason = "manual_offset_too_large";
    //     snprintf(buf, sizeof(buf),
    //              "[微调控制] 指定格子偏移过大，禁止微调：dist=%.1fcm max=%.1fcm\r\n",
    //              dist_cm, FA_MOVE_MANUAL_MAX_CM);
    //     WirelessUart_WriteString(buf);
    //     return 0U;
    // }

    s_fa_start_ms = now_ms;
    s_fa_last_move_print_ms = now_ms;
    s_fa_start_odom_x_cm = odom_now.x_cm;
    s_fa_start_odom_y_cm = odom_now.y_cm;
    s_fa_target_x_cm = odom_now.x_cm + err_x_cm;
    s_fa_target_y_cm = odom_now.y_cm + err_y_cm;
    s_fa_state = FA_CTRL_MOVING;
    s_fa_finish_reason = "manual_moving";

    if (!App_IMU660RA_IsCalibrated()) {
        s_fa_state = FA_CTRL_FAILED;
        s_fa_finish_reason = "imu_not_calibrated";
        WirelessUart_WriteString("[微调控制] IMU未校准，禁止微调，无法可靠闭角度环\r\n");
        return 0U;
    }

    if (Chassis_GetYawMode() != CHASSIS_YAW_LOCK) {
        Chassis_SetYawLock(App_IMU660RA_GetYawDeg());
    }
    
    Move_To(s_fa_target_x_cm, s_fa_target_y_cm);

    fa_get_direction_text(visual_x_cm - center_x_cm,
                          visual_y_cm - center_y_cm,
                          &position_text, &suggestion_text);

    snprintf(buf, sizeof(buf),
             "[微调控制] 手动指定格子启动：cell=(%02d,%02d)，位置%s，建议%s\r\n",
             row, col, position_text, suggestion_text);
    WirelessUart_WriteString(buf);

    snprintf(buf, sizeof(buf),
             "[视觉] 当前=(%.1f,%.1f) 指定中心=(%.1f,%.1f) 偏移=(%+.1f,%+.1f) 距离=%.1fcm frame=%u age=%ums\r\n",
             visual_x_cm, visual_y_cm,
             center_x_cm, center_y_cm,
             err_x_cm, err_y_cm, dist_cm,
             (unsigned int)visual.valid_frame_count,
             (unsigned int)visual_age_ms);
    WirelessUart_WriteString(buf);

    snprintf(buf, sizeof(buf),
             "[目标] odom_now=(%.1f,%.1f) move_target=(%+.1f,%+.1f)\r\n",
             odom_now.x_cm, odom_now.y_cm,
             s_fa_target_x_cm, s_fa_target_y_cm);
    WirelessUart_WriteString(buf);

    return 1U;
}

static void FineAdjust_UpdateVisionJudge(void)
{
    VisionRequest_Status_t status;

    /*
     * 第一阶段：停车稳定等待。
     *
     * 注意：
     * 是否真正停车由调用者负责。
     * 本模块这里只负责等待 FA_JUDGE_SETTLE_MS。
     */
    if (s_judge_state == FA_JUDGE_STATE_SETTLING) {

        if ((uint32_t)(g_sys_ms - s_judge_start_ms) <
            FA_JUDGE_SETTLE_MS) {
            return;
        }

        /*
         * 明确使用目标格发出视觉请求。
         *
         * 不再使用 VisionRequest_StartPosition()，
         * 避免请求格被当前里程计位置隐式决定。
         */
        if (VisionRequest_StartPositionAt(
                VISION_REQUEST_OWNER_FINE_ADJUST,
                (uint8_t)s_judge_target_row,
                (uint8_t)s_judge_target_col) !=
            VISION_REQUEST_START_ACCEPTED) {

            memset(&s_last_judge_result,
                   0,
                   sizeof(s_last_judge_result));

            s_last_judge_result.result =
                FA_JUDGE_REQUEST_FAILED;

            s_last_judge_valid = 1U;
            s_judge_state = FA_JUDGE_STATE_FAILED;

            if (s_judge_caller == FA_JUDGE_CALLER_UART) {
                WirelessUart_WriteString(
                    "[微调判定] 结果：视觉请求启动失败，"
                    "未执行运动或里程计修改\r\n");

                /*
                 * 串口调试无需上层领取结果，
                 * 打印后自动恢复空闲。
                 */
                s_judge_state = FA_JUDGE_STATE_IDLE;
                s_judge_caller = FA_JUDGE_CALLER_NONE;
                s_judge_target_row = -1;
                s_judge_target_col = -1;
            }

            return;
        }

        /* This opt-in belongs only to the just-started fine-adjust position
         * transaction. The next transaction resets to exact-grid matching. */
        if (!VisionPosition_ThreeFrameAllowCardinalNeighbors()) {
            (void)VisionRequest_Cancel(
                VISION_REQUEST_OWNER_FINE_ADJUST);
            memset(&s_last_judge_result, 0,
                   sizeof(s_last_judge_result));
            s_last_judge_result.result = FA_JUDGE_REQUEST_FAILED;
            s_last_judge_valid = 1U;
            s_judge_state = FA_JUDGE_STATE_FAILED;
            if (s_judge_caller == FA_JUDGE_CALLER_UART) {
                WirelessUart_WriteString(
                    "[微调判定] 四邻域坐标接收模式启动失败\r\n");
                s_judge_state = FA_JUDGE_STATE_IDLE;
                s_judge_caller = FA_JUDGE_CALLER_NONE;
                s_judge_target_row = -1;
                s_judge_target_col = -1;
            }
            return;
        }

        s_judge_state =
            FA_JUDGE_STATE_WAITING_RESULT;

        return;
    }

    /*
     * 第二阶段：等待三帧结果。
     */
    if (s_judge_state !=
        FA_JUDGE_STATE_WAITING_RESULT) {
        return;
    }

    /*
     * 请求所有权异常。
     */
    if (VisionRequest_GetOwner() !=
        VISION_REQUEST_OWNER_FINE_ADJUST) {

        memset(&s_last_judge_result,
               0,
               sizeof(s_last_judge_result));

        s_last_judge_result.result =
            FA_JUDGE_REQUEST_FAILED;

        s_last_judge_valid = 1U;
        s_judge_state = FA_JUDGE_STATE_FAILED;

        if (s_judge_caller == FA_JUDGE_CALLER_UART) {
            WirelessUart_WriteString(
                "[微调判定] 结果：视觉请求归属异常，"
                "本次判定失败\r\n");

            s_judge_state = FA_JUDGE_STATE_IDLE;
            s_judge_caller = FA_JUDGE_CALLER_NONE;
            s_judge_target_row = -1;
            s_judge_target_col = -1;
        }

        return;
    }

    status = VisionRequest_GetStatus();

    /*
     * 三帧事务完成。
     */
    if (status == VISION_REQUEST_DONE) {
        VisionPosition_ThreeFrameResult_t vision;
        FineAdjust_VisionJudge_t judge_result;

        if (VisionRequest_TakePositionResult(
                VISION_REQUEST_OWNER_FINE_ADJUST,
                &vision)) {

            judge_result =
                FineAdjust_EvaluateVisionResult(
                    s_judge_target_row,
                    s_judge_target_col,
                    &vision,
                    &s_last_judge_result);

            s_last_judge_valid = 1U;

            if (judge_result ==
                FA_JUDGE_REQUEST_FAILED) {
                s_judge_state =
                    FA_JUDGE_STATE_FAILED;
            } else {
                s_judge_state =
                    FA_JUDGE_STATE_DONE;
            }

            /*
             * 只有串口调试调用才自动打印。
             * NAV、返航、比赛流程只领取结构化结果。
             */
            if (s_judge_caller ==
                FA_JUDGE_CALLER_UART) {

                if (judge_result ==
                    FA_JUDGE_REQUEST_FAILED) {
                    WirelessUart_WriteString(
                        "[微调判定] 结果：自适应视觉数据无效，"
                        "无法完成判断\r\n");
                } else {
                    FineAdjust_PrintJudgeResult(
                        &vision,
                        &s_last_judge_result);
                }

                /*
                 * 串口调用打印后自动回到空闲。
                 * 最后结果仍保存在 s_last_judge_result，
                 * 可由 FA STATUS 或旧调试接口查看。
                 */
                s_judge_state =
                    FA_JUDGE_STATE_IDLE;

                s_judge_caller =
                    FA_JUDGE_CALLER_NONE;

                s_judge_target_row = -1;
                s_judge_target_col = -1;
            }

        } else {
            memset(&s_last_judge_result,
                   0,
                   sizeof(s_last_judge_result));

            s_last_judge_result.result =
                FA_JUDGE_REQUEST_FAILED;

            s_last_judge_valid = 1U;
            s_judge_state =
                FA_JUDGE_STATE_FAILED;

            if (s_judge_caller ==
                FA_JUDGE_CALLER_UART) {
                WirelessUart_WriteString(
                    "[微调判定] 结果：最终视觉结果领取失败\r\n");

                s_judge_state =
                    FA_JUDGE_STATE_IDLE;

                s_judge_caller =
                    FA_JUDGE_CALLER_NONE;

                s_judge_target_row = -1;
                s_judge_target_col = -1;
            }
        }

        return;
    }

    /*
     * VisionRequest 自身执行失败。
     */
    if (status == VISION_REQUEST_FAILED) {

        (void)VisionRequest_Release(
            VISION_REQUEST_OWNER_FINE_ADJUST);

        memset(&s_last_judge_result,
               0,
               sizeof(s_last_judge_result));

        s_last_judge_result.result =
            FA_JUDGE_REQUEST_FAILED;

        s_last_judge_valid = 1U;
        s_judge_state =
            FA_JUDGE_STATE_FAILED;

        if (s_judge_caller ==
            FA_JUDGE_CALLER_UART) {

            WirelessUart_WriteString(
                "[微调判定] 结果：视觉请求失败，"
                "车辆保持停车，里程计保持原值\r\n");

            s_judge_state =
                FA_JUDGE_STATE_IDLE;

            s_judge_caller =
                FA_JUDGE_CALLER_NONE;

            s_judge_target_row = -1;
            s_judge_target_col = -1;
        }
    }
}

void FineAdjust_Update(void)
{
    float target_x_cm;
    float target_y_cm;
    float odom_x_cm;
    float odom_y_cm;
    float err_x_cm;
    float err_y_cm;
    float dist_cm;
    uint8_t active;
    uint32_t now_ms;
    char buf[192];

   FineAdjust_UpdateVisionJudge();

    /*
    * 判断任务没有被调用者领取结果前，
    * 不允许同时启动 Fine_Adjust 的移动任务。
    */
    if (s_judge_state != FA_JUDGE_STATE_IDLE) {
        return;
    }

    if (s_fa_state != FA_CTRL_MOVING) {
        return;
    }

    Control_GetPositionDebug(&target_x_cm, &target_y_cm,
                             &odom_x_cm, &odom_y_cm,
                             &err_x_cm, &err_y_cm,
                             &dist_cm, &active);
    now_ms = g_sys_ms;

    if (dist_cm <= FA_MOVE_ARRIVE_TOL_CM) {
        Move_Stop();
        s_fa_state = FA_CTRL_DONE;
        s_fa_finish_reason = "done";
        WirelessUart_WriteString(
            "[微调控制] 完成：位置环已到达，请发送 FA VIS 复查视觉是否居中\r\n");
        return;
    }

    if ((uint32_t)(now_ms - s_fa_start_ms) > FA_MOVE_TIMEOUT_MS) {
        Move_Stop();
        s_fa_state = FA_CTRL_FAILED;
        s_fa_finish_reason = "timeout";
        WirelessUart_WriteString("[微调控制] 失败：移动超时，已停止\r\n");
        return;
    }

    if (active == 0U) {
        Move_Stop();
        s_fa_state = FA_CTRL_FAILED;
        s_fa_finish_reason = "position_inactive";
        WirelessUart_WriteString("[微调控制] 失败：位置环提前退出\r\n");
        return;
    }

    if ((uint32_t)(now_ms - s_fa_last_move_print_ms) >=
        FA_MOVE_PRINT_PERIOD_MS) {
        s_fa_last_move_print_ms = now_ms;
        snprintf(buf, sizeof(buf),
                 "[微调控制] 移动中 dist=%.1fcm active=%u odom=(%.1f,%.1f) target=(%.1f,%.1f)\r\n",
                 dist_cm, (unsigned int)active,
                 odom_x_cm, odom_y_cm, target_x_cm, target_y_cm);
        // WirelessUart_WriteString(buf);  // 比赛模式：不周期打印微调移动详情。
    }
}

void FineAdjust_Stop(void)
{
    /*
     * 优先取消正在进行或等待领取的中心判断任务。
     */
    if (s_judge_state != FA_JUDGE_STATE_IDLE) {
        FineAdjust_JudgeCaller_t caller = s_judge_caller;

        if (caller != FA_JUDGE_CALLER_NONE) {
            (void)FineAdjust_JudgeCancel(caller);
        } else {
            /*
             * 异常兜底：
             * 状态不是 IDLE，但没有合法调用者。
             */
            s_judge_state = FA_JUDGE_STATE_IDLE;
            s_judge_caller = FA_JUDGE_CALLER_NONE;
            s_judge_target_row = -1;
            s_judge_target_col = -1;
            s_judge_start_ms = 0U;

            memset(&s_last_judge_result,
                   0,
                   sizeof(s_last_judge_result));

            s_last_judge_valid = 0U;
        }

        WirelessUart_WriteString(
            "[微调判定] 当前格子中心判断任务已取消\r\n");

        return;
    }

    /*
     * 没有判断任务时，再停止旧微调移动。
     */
    if (s_fa_state == FA_CTRL_MOVING) {
        Move_Stop();

        s_fa_state = FA_CTRL_IDLE;
        s_fa_finish_reason = "stopped";

        WirelessUart_WriteString(
            "[微调控制] STOP：已停止当前微调\r\n");

        return;
    }

    WirelessUart_WriteString(
        "[微调控制] 当前空闲，无需停止\r\n");
}

uint8_t FineAdjust_IsBusy(void)
{
    return (s_fa_state == FA_CTRL_MOVING ||
            s_judge_state != FA_JUDGE_STATE_IDLE)
           ? 1U
           : 0U;
}

FineAdjust_CtrlState_t FineAdjust_GetCtrlState(void)
{
    return s_fa_state;
}

uint8_t FineAdjust_ResetOdomZero(void)
{
    if (s_fa_state == FA_CTRL_MOVING) {
        WirelessUart_WriteString("[微调控制] 正在移动，禁止清零，请先 FA STOP\r\n");
        return 0U;
    }

    if (g_nav_mode_enabled == 1U) {
        WirelessUart_WriteString("[微调控制] 导航模式开启，禁止清零，请先 NAV OFF\r\n");
        return 0U;
    }

    Move_Stop();
    Odometry_Set_CM(0.0f, 0.0f);
    WirelessUart_WriteString("[ODOM MANUAL] FA odometry reset target cm=(0.0,0.0)\r\n");

    s_fa_state = FA_CTRL_IDLE;
    s_fa_start_ms = 0U;
    s_fa_last_move_print_ms = 0U;
    s_fa_target_x_cm = 0.0f;
    s_fa_target_y_cm = 0.0f;
    s_fa_start_odom_x_cm = 0.0f;
    s_fa_start_odom_y_cm = 0.0f;
    s_fa_visual_x_cm = 0.0f;
    s_fa_visual_y_cm = 0.0f;
    s_fa_center_x_cm = 0.0f;
    s_fa_center_y_cm = 0.0f;
    s_fa_err_x_cm = 0.0f;
    s_fa_err_y_cm = 0.0f;
    s_fa_dist_cm = 0.0f;
    s_fa_cell_r = -1;
    s_fa_cell_c = -1;
    s_fa_finish_reason = "odom_zero";

    WirelessUart_WriteString(
        "[微调控制] 里程计已清零：g_odom=(0.0,0.0)，现在可发送 FA VIS / FA GO\r\n");
    return 1U;
}

uint8_t FineAdjust_PrintStatus(void)
{
    Odometry_t odom_now;
    char buf[256];

    __disable_irq();
    odom_now = g_odom;
    __enable_irq();

    snprintf(buf, sizeof(buf),
             "[微调控制] state=%s finish=%s\r\n",
             fa_ctrl_state_text(s_fa_state), s_fa_finish_reason);
    WirelessUart_WriteString(buf);

    snprintf(buf, sizeof(buf),
             "[目标] last_visual=(%.1f,%.1f) center=(%.1f,%.1f) offset=(%+.1f,%+.1f) move_target=(%.1f,%.1f) last_dist=%.1fcm cell=(%02d,%02d)\r\n",
             s_fa_visual_x_cm, s_fa_visual_y_cm,
             s_fa_center_x_cm, s_fa_center_y_cm,
             s_fa_err_x_cm, s_fa_err_y_cm,
             s_fa_target_x_cm, s_fa_target_y_cm,
             s_fa_dist_cm, s_fa_cell_r, s_fa_cell_c);
    WirelessUart_WriteString(buf);

    snprintf(buf, sizeof(buf),
             "[里程计] current=(%.1f,%.1f) start=(%.1f,%.1f)\r\n",
             odom_now.x_cm, odom_now.y_cm,
             s_fa_start_odom_x_cm, s_fa_start_odom_y_cm);
    WirelessUart_WriteString(buf);
    return 1U;
}

FineAdjust_Result_t FineAdjust_DebugCheck(int row, int col)
{
    VisionPosition_Snapshot_t visual;
    float center_x;
    float center_y;
    float vis_x;
    float vis_y;
    float odom_x;
    float odom_y;
    float vis_err_x;
    float vis_err_y;
    float odom_err_x;
    float odom_err_y;
    float diff_x;
    float diff_y;
    float vis_err_dist;
    float odom_err_dist;
    float diff_dist;
    FineAdjust_Result_t result;
    const char *result_text;
    char buf[224];

    if (!s_print_pending &&
        (uint32_t)(g_sys_ms - s_last_print_ms) < FA_PRINT_PERIOD_MS) {
        return FA_WAIT_STABLE;
    }

    s_print_pending = 0U;
    s_last_print_ms = g_sys_ms;

    center_x = GRID_ROW_TO_X_CM(row);
    center_y = GRID_COL_TO_Y_CM(col);
    odom_x = g_odom.x_cm;
    odom_y = g_odom.y_cm;

    (void)VisionPosition_GetSnapshot(&visual);
    if (visual.is_valid == 0U ||
        (uint32_t)(g_sys_ms - visual.last_update_ms) >= FA_VISUAL_MAX_AGE_MS) {
#if 0   /* 旧微调判断打印已禁用，保留旧判断逻辑供既有流程使用。 */
        snprintf(buf, sizeof(buf),
                 "微调判断：视觉无效或超时 目标=(%.1f,%.1f) 里程计=(%.1f,%.1f)\r\n",
                 center_x, center_y, odom_x, odom_y);
        WirelessUart_WriteString(buf);
#endif
        return FA_VISION_INVALID;
    }

    vis_x = ((float)visual.x_centi_grid * GRID_SIZE_CM) / 100.0f;
    vis_y = ((float)visual.y_centi_grid * GRID_SIZE_CM) / 100.0f;

    vis_err_x = center_x - vis_x;
    vis_err_y = center_y - vis_y;
    vis_err_dist = sqrtf(vis_err_x * vis_err_x + vis_err_y * vis_err_y);

    odom_err_x = center_x - odom_x;
    odom_err_y = center_y - odom_y;
    odom_err_dist = sqrtf(odom_err_x * odom_err_x + odom_err_y * odom_err_y);

    diff_x = vis_x - odom_x;
    diff_y = vis_y - odom_y;
    diff_dist = sqrtf(diff_x * diff_x + diff_y * diff_y);

    if (diff_dist > FA_SEVERE_CONFLICT_CM) {
        result = FA_CONFLICT;
        result_text = "坐标严重冲突";
    } else if (diff_dist > FA_CONFLICT_CM) {
        result = FA_CONFLICT;
        result_text = "坐标冲突";
    } else if (vis_err_dist <= FA_CENTER_OK_CM &&
               odom_err_dist <= FA_FINE_ADJUST_CM) {
        result = FA_CENTER_OK;
        result_text = "已居中";
    } else if (vis_err_dist <= FA_CENTER_OK_CM &&
               odom_err_dist > FA_FINE_ADJUST_CM) {
        result = FA_NEED_CALIB_ONLY;
        result_text = "只需校准";
    } else if (vis_err_dist >= FA_FINE_ADJUST_CM &&
               diff_dist <= FA_CONFLICT_CM) {
        result = FA_NEED_FINE_ADJUST;
        result_text = "需要微调";
    } else {
        result = FA_WAIT_STABLE;
        result_text = "等待稳定";
    }

#if 0   /* 新阶段只输出通用三帧纯视觉判定日志。 */
    snprintf(buf, sizeof(buf),
             "微调判断：%s 目标=(%.1f,%.1f) 视觉=(%.1f,%.1f) "
             "里程计=(%.1f,%.1f) 偏移=%.1fcm 差值=%.1fcm\r\n",
             result_text,
             center_x, center_y,
             vis_x, vis_y,
             odom_x, odom_y,
             vis_err_dist, diff_dist);
    WirelessUart_WriteString(buf);
#endif

    return result;
}
FineAdjust_JudgeState_t FineAdjust_JudgeGetState(void)
{
    return s_judge_state;
}

uint8_t FineAdjust_JudgeTakeResult(
    FineAdjust_JudgeCaller_t caller,
    FineAdjust_VisionJudgeResult_t *out)
{
    if (out == NULL) {
        return 0U;
    }

    if (caller == FA_JUDGE_CALLER_NONE ||
        caller != s_judge_caller) {
        return 0U;
    }

    if (s_judge_state != FA_JUDGE_STATE_DONE &&
        s_judge_state != FA_JUDGE_STATE_FAILED) {
        return 0U;
    }

    if (s_last_judge_valid == 0U) {
        return 0U;
    }

    *out = s_last_judge_result;

    /*
     * 采用消费式领取：
     * 一个结果只能被正确调用者领取一次。
     */
    s_last_judge_valid = 0U;

    s_judge_state = FA_JUDGE_STATE_IDLE;
    s_judge_caller = FA_JUDGE_CALLER_NONE;
    s_judge_target_row = -1;
    s_judge_target_col = -1;
    s_judge_start_ms = 0U;

    return 1U;
}

uint8_t FineAdjust_JudgeCancel(
    FineAdjust_JudgeCaller_t caller)
{
    VisionRequest_Status_t request_status;

    if (caller == FA_JUDGE_CALLER_NONE ||
        caller != s_judge_caller ||
        s_judge_state == FA_JUDGE_STATE_IDLE) {
        return 0U;
    }

    if (VisionRequest_GetOwner() ==
        VISION_REQUEST_OWNER_FINE_ADJUST) {

        request_status = VisionRequest_GetStatus();

        if (request_status == VISION_REQUEST_COLLECTING) {
            (void)VisionRequest_Cancel(
                VISION_REQUEST_OWNER_FINE_ADJUST);
        } else if (request_status == VISION_REQUEST_DONE ||
                   request_status == VISION_REQUEST_FAILED) {
            (void)VisionRequest_Release(
                VISION_REQUEST_OWNER_FINE_ADJUST);
        }
    }

    s_judge_state = FA_JUDGE_STATE_IDLE;
    s_judge_caller = FA_JUDGE_CALLER_NONE;
    s_judge_target_row = -1;
    s_judge_target_col = -1;
    s_judge_start_ms = 0U;

    memset(&s_last_judge_result,
           0,
           sizeof(s_last_judge_result));

    s_last_judge_valid = 0U;

    return 1U;
}
