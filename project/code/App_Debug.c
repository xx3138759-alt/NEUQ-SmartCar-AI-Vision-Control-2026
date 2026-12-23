#include "App_Debug.h"
#include "App_Control.h"
#include "App_Odometry.h"
#include "Driver_Encoder.h"
#include "Driver_Motor.h"
#include "Driver_Uart.h"
#include "Map_Perception.h" // 仅在 .c 中引入，避免污染全局
#include "Vision_Calib.h"
#include "Vision_Position.h"
#include "App_IMU.h"
#include "App_IMU660RA.h"
#include <stdio.h>
#include <math.h>

// 编码器换算系数 (保持与你 main.c 中一致)
#define ENCODER_K   0.82835f 
#define APP_DEBUG_RAD2DEG   57.29577951308232f
#define APP_DEBUG_GRAVITY   9.80665f
#define APP_DEBUG_IMU660RA_CMP_PERIOD_MS   500U
#define APP_DEBUG_IMU660RA_UPPER_PERIOD_MS 500U
#define APP_DEBUG_IMU660RA_YAW_VOFA_PERIOD_MS 20U
#define APP_DEBUG_IMU_YAW_CMP_VOFA_PERIOD_MS 20U
#define APP_DEBUG_ENCODER_STREAM_PERIOD_MS 100U
#define APP_DEBUG_ENCODER_VOFA_PERIOD_MS 10U
#define APP_DEBUG_ODCMP_PERIOD_MS 100U
#define APP_DEBUG_WHEEL_SPD4_ABS_PERIOD_MS 20U
#define APP_DEBUG_WHEEL_PWM4_ABS_PERIOD_MS 20U

// 全局通道控制器，默认静默模式 (全闭)
volatile uint32_t g_debug_channels = DBG_CH_NONE;
static volatile uint8_t s_encoder_stream_enable = 0;
static volatile uint32_t s_encoder_stream_last_ms = 0;
static volatile uint8_t s_encoder_vofa_enable = 0;
static volatile uint32_t s_encoder_vofa_last_ms = 0;
static volatile uint8_t s_odcmp_enable = 0;
static volatile uint32_t s_odcmp_last_ms = 0;

extern volatile uint32_t g_sys_ms;
extern uint8_t g_nav_mode_enabled;
extern void Nav_ForceReset(void);
extern void Control_GetWheelDebugData2(uint8_t wheel,
                                       float *raw_target_speed,
                                       float *pid_target_speed,
                                       float *ff_target_speed,
                                       float *current_speed,
                                       float *ff_pwm,
                                       float *pid_pwm,
                                       float *final_pwm);
extern void Control_GetSpinStartupBoostDebug(float *wz_boost_rad_s,
                                             float *wz_cmd_rad_s);
void Debug_FFDBG2_Stop(void);

// ================= 开机第一关自动起步：按实测 MOV 坐标执行 =================
// 实测确认：MOV 指令使用地图坐标，开机预动作应等价于：
//   MOV 00 -12
//   MOV 40 -12
// 预动作结束后保持当前积分里程计，不再自动写成 0205。
// 之后先清掉旧地图，等待包含任务实体的新地图，再打开 g_nav_mode_enabled。
#define DBG_BOOT_ENABLE_DEFAULT          1U
#define DBG_BOOT_DOWN_TARGET_X_CM        0.0f
#define DBG_BOOT_DOWN_TARGET_Y_CM        (-12.0f)
#define DBG_BOOT_RIGHT_TARGET_X_CM       40.0f
#define DBG_BOOT_RIGHT_TARGET_Y_CM       (-12.0f)
#define DBG_BOOT_MOVE_TOLERANCE_CM       3.0f
#define DBG_BOOT_MOVE_STABLE_COUNT       2U
#define DBG_BOOT_DOWN_MAX_TIME_MS        2200U
#define DBG_BOOT_RIGHT_MAX_TIME_MS       3500U
#define DBG_BOOT_WAIT_MAP_PRINT_MS       500U

typedef enum {
    DBG_BOOT_WAIT_IMU = 0,
    DBG_BOOT_DOWN_MOVING,
    DBG_BOOT_RIGHT_MOVING,
    DBG_BOOT_WAIT_MAP,
    DBG_BOOT_NAV_STARTED,
    DBG_BOOT_DONE
} Debug_BootState_t;

static float dbg_boot_absf(float x)
{
    return (x >= 0.0f) ? x : -x;
}

static uint8_t dbg_boot_arrived(float tx, float ty)
{
    return (dbg_boot_absf(g_odom.x_cm - tx) <= DBG_BOOT_MOVE_TOLERANCE_CM &&
            dbg_boot_absf(g_odom.y_cm - ty) <= DBG_BOOT_MOVE_TOLERANCE_CM) ? 1 : 0;
}

static uint8_t dbg_boot_map_has_mission(uint8_t *box_count,
                                        uint8_t *target_count,
                                        uint8_t *bomb_count,
                                        uint8_t *car_count)
{
    char map[MAP_ROWS][MAP_COLS];
    uint8_t boxes = 0;
    uint8_t targets = 0;
    uint8_t bombs = 0;
    uint8_t cars = 0;

    if (box_count != NULL) *box_count = 0;
    if (target_count != NULL) *target_count = 0;
    if (bomb_count != NULL) *bomb_count = 0;
    if (car_count != NULL) *car_count = 0;

    __disable_irq();
    if (!g_map_state.is_valid) {
        __enable_irq();
        return 0;
    }
    for (int r = 0; r < MAP_ROWS; r++) {
        for (int c = 0; c < MAP_COLS; c++) {
            map[r][c] = g_map_state.grid[r][c];
        }
    }
    __enable_irq();

    for (int r = 0; r < MAP_ROWS; r++) {
        for (int c = 0; c < MAP_COLS; c++) {
            char cell = map[r][c];
            if (cell == '$') {
                if (boxes < 255) boxes++;
            } else if (cell == '.') {
                if (targets < 255) targets++;
            } else if (cell == 't' || cell == '*') {
                if (bombs < 255) bombs++;
            } else if (cell == 'C') {
                if (cars < 255) cars++;
            }
        }
    }

    if (box_count != NULL) *box_count = boxes;
    if (target_count != NULL) *target_count = targets;
    if (bomb_count != NULL) *bomb_count = bombs;
    if (car_count != NULL) *car_count = cars;

    // 第一关导航不能吃“只有发车区/只有车/空地图”的图。
    // 至少要看到任务实体，才允许开启 NAV，让 Map_Nav_Link 进入规划。
    return (boxes > 0 || targets > 0 || bombs > 0) ? 1 : 0;
}

static const char *dbg_boot_state_name(Debug_BootState_t state)
{
    switch (state) {
    case DBG_BOOT_WAIT_IMU:      return "WAIT_IMU";
    case DBG_BOOT_DOWN_MOVING:   return "MOV_00_-12";
    case DBG_BOOT_RIGHT_MOVING:  return "MOV_40_-12";
    case DBG_BOOT_WAIT_MAP:      return "WAIT_VALID_MISSION_MAP";
    case DBG_BOOT_NAV_STARTED:   return "NAV_STARTED";
    case DBG_BOOT_DONE:          return "DONE";
    default:                     return "UNKNOWN";
    }
}

static void Debug_BootFirstLevelTask(void)
{
#if DBG_BOOT_ENABLE_DEFAULT
    static Debug_BootState_t s_boot_state = DBG_BOOT_WAIT_IMU;
    static uint8_t s_wait_printed = 0;
    static uint8_t s_arrive_count = 0;
    static uint32_t s_state_ts = 0;
    static uint32_t s_last_wait_map_print_ms = 0;
    char buf[260];

    if (s_boot_state == DBG_BOOT_DONE) {
        return;
    }

    if (s_boot_state == DBG_BOOT_WAIT_IMU) {
        if (!s_wait_printed) {
            s_wait_printed = 1;
            WirelessUart_WriteString("[DZ_BOOT] WAIT_IMU_CALIB_AND_START, use current odometry -> MOV 00 -12 -> MOV 40 -12 -> WAIT_VALID_MISSION_MAP -> NAV_ON\r\n");
        }

        if (!App_IMU660RA_IsCalibrated() || !App_IMU_IsStartRequested()) {
            return;
        }

        g_nav_mode_enabled = 0;
        Move_Stop();
        Chassis_ClearTarget();

        sprintf(buf,
                "[DZ_BOOT] USE_CURRENT_ODOM cm=(%.1f,%.1f) next=MOV(%.0f,%.0f) no_odom_overwrite=1 wait_valid_mission_map_before_nav=1\r\n",
                g_odom.x_cm,
                g_odom.y_cm,
                DBG_BOOT_DOWN_TARGET_X_CM,
                DBG_BOOT_DOWN_TARGET_Y_CM);
        WirelessUart_WriteString(buf);

        Move_To(DBG_BOOT_DOWN_TARGET_X_CM, DBG_BOOT_DOWN_TARGET_Y_CM);
        s_boot_state = DBG_BOOT_DOWN_MOVING;
        s_arrive_count = 0;
        s_state_ts = g_sys_ms;
        return;
    }

    if (s_boot_state == DBG_BOOT_DOWN_MOVING) {
        g_nav_mode_enabled = 0;
        if (dbg_boot_arrived(DBG_BOOT_DOWN_TARGET_X_CM, DBG_BOOT_DOWN_TARGET_Y_CM)) {
            if (s_arrive_count < 250) s_arrive_count++;
        } else {
            s_arrive_count = 0;
        }

        if (s_arrive_count >= DBG_BOOT_MOVE_STABLE_COUNT ||
            (g_sys_ms - s_state_ts) >= DBG_BOOT_DOWN_MAX_TIME_MS) {
            sprintf(buf,
                    "[DZ_BOOT] MOV_00_-12_DONE state=%s odom=(%.1f,%.1f) target=(%.1f,%.1f) t=%ums next=MOV(%.0f,%.0f)\r\n",
                    dbg_boot_state_name(s_boot_state),
                    g_odom.x_cm, g_odom.y_cm,
                    DBG_BOOT_DOWN_TARGET_X_CM, DBG_BOOT_DOWN_TARGET_Y_CM,
                    (unsigned int)(g_sys_ms - s_state_ts),
                    DBG_BOOT_RIGHT_TARGET_X_CM, DBG_BOOT_RIGHT_TARGET_Y_CM);
            WirelessUart_WriteString(buf);

            Move_To(DBG_BOOT_RIGHT_TARGET_X_CM, DBG_BOOT_RIGHT_TARGET_Y_CM);
            s_boot_state = DBG_BOOT_RIGHT_MOVING;
            s_arrive_count = 0;
            s_state_ts = g_sys_ms;
        }
        return;
    }

    if (s_boot_state == DBG_BOOT_RIGHT_MOVING) {
        g_nav_mode_enabled = 0;
        if (dbg_boot_arrived(DBG_BOOT_RIGHT_TARGET_X_CM, DBG_BOOT_RIGHT_TARGET_Y_CM)) {
            if (s_arrive_count < 250) s_arrive_count++;
        } else {
            s_arrive_count = 0;
        }

        if (s_arrive_count >= DBG_BOOT_MOVE_STABLE_COUNT ||
            (g_sys_ms - s_state_ts) >= DBG_BOOT_RIGHT_MAX_TIME_MS) {
            float pre_x = g_odom.x_cm;
            float pre_y = g_odom.y_cm;
            uint32_t elapsed = g_sys_ms - s_state_ts;

            Move_Stop();
            Chassis_ClearTarget();

            Nav_ForceReset();

            // 学习出发车区开启导航逻辑：先清旧图，等待下一帧“有效任务地图”，再开启 NAV。
            // 如果只看到发车区空图，不能交给 Nav_Control，否则会被判定为全场清理完毕并触发返航。
            __disable_irq();
            g_map_state.is_valid = 0;
            g_map_state.need_print = 0;
            __enable_irq();

            g_nav_mode_enabled = 0;
            s_boot_state = DBG_BOOT_WAIT_MAP;
            s_state_ts = g_sys_ms;
            s_last_wait_map_print_ms = 0;

            sprintf(buf,
                    "[DZ_BOOT] MOV_40_-12_DONE odom=(%.1f,%.1f) target=(%.1f,%.1f) t=%ums no_odom_overwrite=1 WAIT_VALID_MISSION_MAP_BEFORE_NAV stale_map_cleared\r\n",
                    pre_x, pre_y,
                    DBG_BOOT_RIGHT_TARGET_X_CM, DBG_BOOT_RIGHT_TARGET_Y_CM,
                    (unsigned int)elapsed);
            WirelessUart_WriteString(buf);
        }
        return;
    }

    if (s_boot_state == DBG_BOOT_WAIT_MAP) {
        uint8_t boxes = 0;
        uint8_t targets = 0;
        uint8_t bombs = 0;
        uint8_t cars = 0;

        g_nav_mode_enabled = 0;
        Chassis_ClearTarget();

        if (g_map_state.is_valid) {
            if (dbg_boot_map_has_mission(&boxes, &targets, &bombs, &cars)) {
                Nav_ForceReset();
                g_nav_mode_enabled = 1;
                s_boot_state = DBG_BOOT_NAV_STARTED;

                sprintf(buf,
                        "[DZ_BOOT] VALID_MISSION_MAP_RECEIVED t=%ums car=%u box=%u target=%u bomb=%u FIRST_NAV_ON g_nav_mode_enabled=1 map_valid=%d need_print=%d\r\n",
                        (unsigned int)(g_sys_ms - s_state_ts),
                        cars,
                        boxes,
                        targets,
                        bombs,
                        g_map_state.is_valid,
                        g_map_state.need_print);
                WirelessUart_WriteString(buf);
                return;
            }

            // 收到地图但没有任务实体：这是发车区图/空图/脏图，丢弃，继续等下一张。
            __disable_irq();
            g_map_state.is_valid = 0;
            g_map_state.need_print = 0;
            __enable_irq();

            sprintf(buf,
                    "[DZ_BOOT] REJECT_MAP_NO_MISSION t=%ums car=%u box=%u target=%u bomb=%u keep_waiting\r\n",
                    (unsigned int)(g_sys_ms - s_state_ts),
                    cars,
                    boxes,
                    targets,
                    bombs);
            WirelessUart_WriteString(buf);
            return;
        }

        if (s_last_wait_map_print_ms == 0 ||
            (g_sys_ms - s_last_wait_map_print_ms) >= DBG_BOOT_WAIT_MAP_PRINT_MS) {
            s_last_wait_map_print_ms = g_sys_ms;
            sprintf(buf,
                    "[DZ_BOOT] WAIT_VALID_MISSION_MAP t=%ums odom=(%.1f,%.1f) nav_locked=1\r\n",
                    (unsigned int)(g_sys_ms - s_state_ts),
                    g_odom.x_cm,
                    g_odom.y_cm);
            // WirelessUart_WriteString(buf);  // 比赛模式：不周期打印等待地图心跳。
        }
        return;
    }

    if (s_boot_state == DBG_BOOT_NAV_STARTED) {
        s_boot_state = DBG_BOOT_DONE;
        return;
    }
#else
    (void)g_sys_ms;
#endif
}

// ================= 通道控制实现 =================
void Debug_Channel_Set(Debug_Channel_e ch, uint8_t enable) {
    if (enable) {
        g_debug_channels |= ch;  // 开启对应位
    } else {
        g_debug_channels &= ~ch; // 关闭对应位
    }
}

uint8_t Debug_Is_Channel_Open(Debug_Channel_e ch) {
    // 检查对应位是否为 1
    return (g_debug_channels & ch) ? 1 : 0;
}

void Debug_Channel_ClearAll(void) {
    g_debug_channels = DBG_CH_NONE;
    Debug_FFDBG_Stop();
    Debug_FFDBG2_Stop();
}
// ================= 大脑层探针实现 =================

// 3. 实体解析探针
void Debug_Nav_Parsed_Entities(int car_r, int car_c, int box_r, int box_c, int tgt_r, int tgt_c)
{
    char dbg_buf[256];
    sprintf(dbg_buf, 
            "\r\n====== [NAV-DBG] 实体坐标映射 (网格 -> 物理) ======\r\n"
            "  [车]   : 网格(%2d, %2d) -> 物理(X:%5.1f cm, Y:%5.1f cm)\r\n"
            "  [箱子] : 网格(%2d, %2d) -> 物理(X:%5.1f cm, Y:%5.1f cm)\r\n"
            "  [终点] : 网格(%2d, %2d) -> 物理(X:%5.1f cm, Y:%5.1f cm)\r\n"
            "=======================================================\r\n",
            car_r, car_c, (car_r * GRID_SIZE_CM + GRID_OFFSET_CM), (car_c * GRID_SIZE_CM + GRID_OFFSET_CM),
            box_r, box_c, (box_r * GRID_SIZE_CM + GRID_OFFSET_CM), (box_c * GRID_SIZE_CM + GRID_OFFSET_CM),
            tgt_r, tgt_c, (tgt_r * GRID_SIZE_CM + GRID_OFFSET_CM), (tgt_c * GRID_SIZE_CM + GRID_OFFSET_CM));
    WirelessUart_WriteString(dbg_buf); 
}

// [修改] 轻量级地图时间戳与帧间隔探针
void Debug_Map_Timestamp(void)
{
    if (!Debug_Is_Channel_Open(DBG_CH_MAP_TS)) return;

    static uint32_t s_last_oa_ts = 0;
    static uint32_t s_last_mcu_ts = 0;

    int32_t delta_oa  = (int32_t)(g_map_state.oa_timestamp - s_last_oa_ts);
    int32_t delta_mcu = (int32_t)(g_map_state.mcu_timestamp - s_last_mcu_ts);

    if (s_last_oa_ts == 0) delta_oa = 0;
    if (s_last_mcu_ts == 0) delta_mcu = 0;

    char buf[128];
    sprintf(buf, "[MAP_TS] OA: %08u ms (Dt:%4d) | MCU: %08u ms (Dt:%4d)\r\n", 
            g_map_state.oa_timestamp,
            delta_oa, 
            g_map_state.mcu_timestamp,
            delta_mcu);
            
    WirelessUart_WriteString(buf);

    s_last_oa_ts  = g_map_state.oa_timestamp;
    s_last_mcu_ts = g_map_state.mcu_timestamp;
}

// [新增] 专门用于打印实时 GO 坐标的探针 (纯里程计反推)
void Debug_Show_GO_Position(void)
{
    if (!Debug_Is_Channel_Open(DBG_CH_GO)) return;

    extern Odometry_t g_odom;
    float odom_x = g_odom.x_cm;
    float odom_y = g_odom.y_cm;

    float dec_x = odom_x / GRID_SIZE_CM;
    float dec_y = odom_y / GRID_SIZE_CM;

    int int_x = (int)dec_x;
    int int_y = (int)dec_y;

    char buf[128];
    sprintf(buf, "(%02d,%02d)(%04.1f,%04.1f)|(%.0f,%.0f)\r\n", 
            int_x, int_y, 
            dec_x, dec_y, 
            odom_x, odom_y);
    
    WirelessUart_WriteString(buf);
}

// [修改] 高低精度视觉对比 + 原始里程计探针
void Debug_Map_Compare_HR(void)
{
    VisionPosition_Snapshot_t position;
    float x_grid;
    float y_grid;
    float x_cm;
    float y_cm;
    uint32_t age_ms;
    char buf[220];

    if (!Debug_Is_Channel_Open(DBG_CH_MAP_HR)) return;

    (void)VisionPosition_GetSnapshot(&position);
    age_ms = (uint32_t)(g_sys_ms - position.last_update_ms);
    if (position.is_valid == 0U) {
        snprintf(buf, sizeof(buf),
                 "[HR-CMP] valid=0 frame=%u age=%ums odom_local=(%.1f,%.1f)\r\n",
                 (unsigned int)position.valid_frame_count,
                 (unsigned int)age_ms,
                 g_odom_local.x_cm,
                 g_odom_local.y_cm);
        WirelessUart_WriteString(buf);
        return;
    }

    x_grid = (float)position.x_centi_grid / 100.0f;
    y_grid = (float)position.y_centi_grid / 100.0f;
    x_cm = ((float)position.x_centi_grid * GRID_SIZE_CM) / 100.0f;
    y_cm = ((float)position.y_centi_grid * GRID_SIZE_CM) / 100.0f;

    snprintf(buf, sizeof(buf),
             "[HR-CMP] centi_grid=(%u,%u) grid=(%.2f,%.2f) cm=(%.1f,%.1f) frame=%u age=%ums odom_local=(%.1f,%.1f)\r\n",
             (unsigned int)position.x_centi_grid,
             (unsigned int)position.y_centi_grid,
             x_grid,
             y_grid,
             x_cm,
             y_cm,
             (unsigned int)position.valid_frame_count,
             (unsigned int)age_ms,
             g_odom_local.x_cm,
             g_odom_local.y_cm);
            
    WirelessUart_WriteString(buf);
}


void Debug_Nav_Message(const char *msg)
{
    WirelessUart_WriteString((char *)msg);
}

// ================= 底层控制探针实现 =================

// ================= VOFA 速度波形输出轮子选择 =================
// 0=LF, 1=RF, 2=LB, 3=RB
static uint8_t s_wave_spd_wheel = 0;
static uint8_t s_yrspd_wheel = CONTROL_WHEEL_LF;
static uint8_t s_postune_wheel = CONTROL_WHEEL_LF;

static uint8_t s_ffdbg_enabled = 0;
static uint8_t s_ffdbg_all = 0;
static uint8_t s_ffdbg_wheel = 0;
static float s_ffdbg_scale = 50.0f;
static uint32_t s_ffdbg_last_ms = 0;

static uint8_t s_ffdbg2_enabled = 0;
static uint8_t s_ffdbg2_all = 0;
static uint8_t s_ffdbg2_wheel = 0;
static float s_ffdbg2_scale = 50.0f;
static uint32_t s_ffdbg2_last_ms = 0;

void Debug_WaveSpeed_SelectWheel(uint8_t wheel_idx)
{
    if (wheel_idx > 3) {
        wheel_idx = 0;
    }

    s_wave_spd_wheel = wheel_idx;
}

void Debug_YRateSpeed_SelectWheel(uint8_t wheel)
{
    if (wheel > CONTROL_WHEEL_RB) {
        wheel = CONTROL_WHEEL_LF;
    }

    s_yrspd_wheel = wheel;
}

void Debug_PosTune_SelectWheel(uint8_t wheel)
{
    if (wheel > CONTROL_WHEEL_RB) {
        wheel = CONTROL_WHEEL_LF;
    }

    s_postune_wheel = wheel;
}

void Debug_FFDBG_Start(uint8_t wheel, float scale)
{
    if (wheel > CONTROL_WHEEL_RB) {
        wheel = CONTROL_WHEEL_LF;
    }

    if (scale <= 0.0f) {
        scale = 50.0f;
    }

    s_ffdbg_wheel = wheel;
    s_ffdbg_scale = scale;
    s_ffdbg_last_ms = 0;
    s_ffdbg_all = 0;
    s_ffdbg_enabled = 1;
}

void Debug_FFDBG_StartAll(float scale)
{
    if (scale <= 0.0f) {
        scale = 50.0f;
    }

    s_ffdbg_scale = scale;
    s_ffdbg_last_ms = 0;
    s_ffdbg_all = 1;
    s_ffdbg_enabled = 1;
}

void Debug_FFDBG_Stop(void)
{
    s_ffdbg_enabled = 0;
    s_ffdbg_all = 0;
}

void Debug_FFDBG2_Start(uint8_t wheel, float scale)
{
    if (wheel > CONTROL_WHEEL_RB) {
        wheel = CONTROL_WHEEL_LF;
    }

    if (scale <= 0.0f) {
        scale = 50.0f;
    }

    s_ffdbg2_wheel = wheel;
    s_ffdbg2_scale = scale;
    s_ffdbg2_last_ms = 0;
    s_ffdbg2_all = 0;
    s_ffdbg2_enabled = 1;
}

void Debug_FFDBG2_StartAll(float scale)
{
    if (scale <= 0.0f) {
        scale = 50.0f;
    }

    s_ffdbg2_scale = scale;
    s_ffdbg2_last_ms = 0;
    s_ffdbg2_all = 1;
    s_ffdbg2_enabled = 1;
}

void Debug_FFDBG2_Stop(void)
{
    s_ffdbg2_enabled = 0;
    s_ffdbg2_all = 0;
}

void Debug_FFDBG2_Update(void)
{
    char buf[512];
    uint32_t now;
    float raw[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    float pid_target[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    float ff_target[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    float current[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    float ff_pwm[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    float pid_pwm[4] = {0.0f, 0.0f, 0.0f, 0.0f};
    float final_pwm[4] = {0.0f, 0.0f, 0.0f, 0.0f};

    if (!s_ffdbg2_enabled) {
        return;
    }

    now = g_sys_ms;
    if ((uint32_t)(now - s_ffdbg2_last_ms) < 20U) {
        return;
    }
    s_ffdbg2_last_ms = now;

    if (s_ffdbg2_all) {
        for (uint8_t wheel = CONTROL_WHEEL_LF; wheel <= CONTROL_WHEEL_RB; wheel++) {
            Control_GetWheelDebugData2(wheel,
                                       &raw[wheel],
                                       &pid_target[wheel],
                                       &ff_target[wheel],
                                       &current[wheel],
                                       &ff_pwm[wheel],
                                       &pid_pwm[wheel],
                                       &final_pwm[wheel]);
        }

        sprintf(buf,
                "DATA:%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
                "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
                "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,"
                "%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\r\n",
                raw[0], pid_target[0], ff_target[0], current[0],
                ff_pwm[0] / s_ffdbg2_scale,
                pid_pwm[0] / s_ffdbg2_scale,
                final_pwm[0] / s_ffdbg2_scale,
                raw[1], pid_target[1], ff_target[1], current[1],
                ff_pwm[1] / s_ffdbg2_scale,
                pid_pwm[1] / s_ffdbg2_scale,
                final_pwm[1] / s_ffdbg2_scale,
                raw[2], pid_target[2], ff_target[2], current[2],
                ff_pwm[2] / s_ffdbg2_scale,
                pid_pwm[2] / s_ffdbg2_scale,
                final_pwm[2] / s_ffdbg2_scale,
                raw[3], pid_target[3], ff_target[3], current[3],
                ff_pwm[3] / s_ffdbg2_scale,
                pid_pwm[3] / s_ffdbg2_scale,
                final_pwm[3] / s_ffdbg2_scale);
        WirelessUart_WriteString(buf);
        return;
    }

    Control_GetWheelDebugData2(s_ffdbg2_wheel,
                               &raw[0],
                               &pid_target[0],
                               &ff_target[0],
                               &current[0],
                               &ff_pwm[0],
                               &pid_pwm[0],
                               &final_pwm[0]);

    sprintf(buf, "DATA:%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\r\n",
            raw[0],
            pid_target[0],
            ff_target[0],
            current[0],
            ff_pwm[0] / s_ffdbg2_scale,
            pid_pwm[0] / s_ffdbg2_scale,
            final_pwm[0] / s_ffdbg2_scale);
    WirelessUart_WriteString(buf);
}

void Debug_FFDBG_Update(void)
{
    char buf[256];
    uint32_t now;
    float target = 0.0f;
    float current = 0.0f;
    float ff_pwm = 0.0f;
    float ff_scaled = 0.0f;
    float lf_target = 0.0f;
    float lf_current = 0.0f;
    float lf_ff_pwm = 0.0f;
    float rf_target = 0.0f;
    float rf_current = 0.0f;
    float rf_ff_pwm = 0.0f;
    float lb_target = 0.0f;
    float lb_current = 0.0f;
    float lb_ff_pwm = 0.0f;
    float rb_target = 0.0f;
    float rb_current = 0.0f;
    float rb_ff_pwm = 0.0f;

    Debug_FFDBG2_Update();

    if (!s_ffdbg_enabled) {
        return;
    }

    now = g_sys_ms;
    if ((uint32_t)(now - s_ffdbg_last_ms) < 20U) {
        return;
    }
    s_ffdbg_last_ms = now;

    if (s_ffdbg_all) {
        Control_GetWheelDebugData(CONTROL_WHEEL_LF, &lf_target, &lf_current, &lf_ff_pwm);
        Control_GetWheelDebugData(CONTROL_WHEEL_RF, &rf_target, &rf_current, &rf_ff_pwm);
        Control_GetWheelDebugData(CONTROL_WHEEL_LB, &lb_target, &lb_current, &lb_ff_pwm);
        Control_GetWheelDebugData(CONTROL_WHEEL_RB, &rb_target, &rb_current, &rb_ff_pwm);

        sprintf(buf,
                "FFDBG4,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\r\n",
                lf_target, lf_current, lf_ff_pwm / s_ffdbg_scale,
                rf_target, rf_current, rf_ff_pwm / s_ffdbg_scale,
                lb_target, lb_current, lb_ff_pwm / s_ffdbg_scale,
                rb_target, rb_current, rb_ff_pwm / s_ffdbg_scale);
        WirelessUart_WriteString(buf);
        return;
    }

    Control_GetWheelDebugData(s_ffdbg_wheel, &target, &current, &ff_pwm);
    ff_scaled = ff_pwm / s_ffdbg_scale;

    sprintf(buf, "DATA:%.3f,%.3f,%.3f\r\n",
            target,
            current,
            ff_scaled);
    WirelessUart_WriteString(buf);
}

static void Debug_WaveSpeed_GetSelected(float *target, float *current, float *output)
{
    if (target == NULL || current == NULL || output == NULL) {
        return;
    }

    switch (s_wave_spd_wheel)
    {
        case 0:     // LF
            *target  = info_lf.target_speed;
            *current = info_lf.current_speed;
            *output  = info_lf.current_pwm;
            break;

        case 1:     // RF
            *target  = info_rf.target_speed;
            *current = info_rf.current_speed;
            *output  = info_rf.current_pwm;
            break;

        case 2:     // LB
            *target  = info_lb.target_speed;
            *current = info_lb.current_speed;
            *output  = info_lb.current_pwm;
            break;

        case 3:     // RB
            *target  = info_rb.target_speed;
            *current = info_rb.current_speed;
            *output  = info_rb.current_pwm;
            break;

        default:
            *target  = info_lf.target_speed;
            *current = info_lf.current_speed;
            *output  = info_lf.current_pwm;
            break;
    }
}

void Debug_For_VOFA_Speed(void)
{
    char buf[128];
    float target = 0.0f;
    float current = 0.0f;
    float output = 0.0f;

    Debug_WaveSpeed_GetSelected(&target, &current, &output);

    // VOFA FireWater 格式：四列数据
    // 第1列：目标速度 target_speed，单位 cm/s
    // 第2列：当前速度 current_speed，单位 cm/s
    // 第3列：总 PWM 缩放值 current_pwm / 50，用于和速度曲线同屏观察
    // 第4列：总 PWM 原始值 current_pwm，用于查看真实送入电机的 PWM
    sprintf(buf, "DATA:%.2f,%.2f,%.2f,%.2f\r\n",
            target,
            current,
            output / 50.0f,
            output);

    WirelessUart_WriteString(buf);
}


void Debug_WheelSpeed4Abs_For_VOFA(void)
{
    static uint32_t s_last_ms = 0;
    uint32_t now;
    char buf[128];

    if (!Debug_Is_Channel_Open(DBG_CH_WHEEL_SPD4_ABS)) {
        return;
    }

    now = g_sys_ms;
    if ((uint32_t)(now - s_last_ms) < APP_DEBUG_WHEEL_SPD4_ABS_PERIOD_MS) {
        return;
    }
    s_last_ms = now;

    sprintf(buf, "DATA:%.2f,%.2f,%.2f,%.2f\r\n",
            fabsf(info_lf.current_speed),
            fabsf(info_rf.current_speed),
            fabsf(info_lb.current_speed),
            fabsf(info_rb.current_speed));
    WirelessUart_WriteString(buf);
}

void Debug_WheelPwm4Abs_For_VOFA(void)
{
    static uint32_t s_last_ms = 0;
    uint32_t now;
    char buf[128];

    if (!Debug_Is_Channel_Open(DBG_CH_WHEEL_PWM4_ABS)) {
        return;
    }

    now = g_sys_ms;
    if ((uint32_t)(now - s_last_ms) < APP_DEBUG_WHEEL_PWM4_ABS_PERIOD_MS) {
        return;
    }
    s_last_ms = now;

    sprintf(buf, "DATA:%.2f,%.2f,%.2f,%.2f\r\n",
            fabsf(info_lf.current_pwm),
            fabsf(info_rf.current_pwm),
            fabsf(info_lb.current_pwm),
            fabsf(info_rb.current_pwm));
    WirelessUart_WriteString(buf);
}

void Debug_Show_Car_Accel(void)
{
    static uint8_t s_inited = 0;
    static uint32_t s_last_ms = 0;
    static float s_last_vx = 0.0f;
    static float s_last_vy = 0.0f;
    static float s_last_wheel_speed = 0.0f;

    float vx = 0.0f;
    float vy = 0.0f;
    float ax = 0.0f;
    float ay = 0.0f;
    float wheel_accel = 0.0f;
    float target_speed = 0.0f;
    float current_speed = 0.0f;
    float unused_ff_pwm = 0.0f;
    uint32_t now;
    char buf[160];

    if (!Debug_Is_Channel_Open(DBG_CH_ACCEL)) {
        s_inited = 0;
        return;
    }

    now = g_sys_ms;
    Chassis_SolveForward(info_lf.current_speed,
                         info_rf.current_speed,
                         info_lb.current_speed,
                         info_rb.current_speed,
                         &vx, &vy, NULL);
    Control_GetWheelDebugData(s_ffdbg_wheel, &target_speed, &current_speed, &unused_ff_pwm);

    if (s_inited) {
        uint32_t dt_ms = now - s_last_ms;
        if (dt_ms > 0U && dt_ms < 500U) {
            float dt_s = (float)dt_ms / 1000.0f;
            ax = (vx - s_last_vx) / dt_s;
            ay = (vy - s_last_vy) / dt_s;
            wheel_accel = (current_speed - s_last_wheel_speed) / dt_s;
        }
    }

    s_inited = 1;
    s_last_ms = now;
    s_last_vx = vx;
    s_last_vy = vy;
    s_last_wheel_speed = current_speed;

    sprintf(buf, "DATA:%.2f,%.2f,%.2f,%.2f,%.2f\r\n",
            target_speed,
            current_speed,
            wheel_accel,
            ax,
            ay);
    WirelessUart_WriteString(buf);
}

void Debug_Odom_Position(void)
{
    int grid_r = (int)roundf((g_odom.x_cm - GRID_OFFSET_CM) / GRID_SIZE_CM);
    int grid_c = (int)roundf((g_odom.y_cm - GRID_OFFSET_CM) / GRID_SIZE_CM);

    char buf[128];
    sprintf(buf, "[ODOM] 原始网格(%2d, %2d) | 物理坐标(X:%6.1f cm, Y:%6.1f cm, YAW:%5.1f°)\r\n", 
            grid_r, grid_c, g_odom.x_cm, g_odom.y_cm, g_odom.yaw_rad * 57.29578f);
    WirelessUart_WriteString(buf);
}

void Debug_Show_Real_Speed(void)
{
    char buf[128];
    sprintf(buf, "LF:[Spd:%5.1f Out:%5.0f] RF:[Spd:%5.1f Out:%5.0f] LB:[Spd:%5.1f Out:%5.0f] RB:[Spd:%5.1f Out:%5.0f]\r\n",
           info_lf.current_speed, info_lf.current_pwm,
           info_rf.current_speed, info_rf.current_pwm,
           info_lb.current_speed, info_lb.current_pwm,
           info_rb.current_speed, info_rb.current_pwm);
    WirelessUart_WriteString(buf);
}

void Debug_Show_Raw_Pulses(void)
{
    char buf[128];
    int16_t raw_lf = (int16_t)(info_lf.current_speed / ENCODER_K);
    int16_t raw_rf = (int16_t)(info_rf.current_speed / ENCODER_K);
    int16_t raw_lb = (int16_t)(info_lb.current_speed / ENCODER_K);
    int16_t raw_rb = (int16_t)(info_rb.current_speed / ENCODER_K);
    
    sprintf(buf, "Raw(Pulses) -> LF:%5d  RF:%5d  LB:%5d  RB:%5d\r\n", 
           raw_lf, raw_rf, raw_lb, raw_rb);
    WirelessUart_WriteString(buf);
}

void Debug_Encoder_ReplySnapshot(void)
{
    Encoder_RawSample_t sample = Driver_Encoder_GetRawSample();
    char out[128];

    sprintf(out,
            "OK ENC dt=%lu LF=%ld RF=%ld LB=%ld RB=%ld DBG=%u\r\n",
            (unsigned long)sample.dt_ms,
            (long)sample.delta_lf,
            (long)sample.delta_rf,
            (long)sample.delta_lb,
            (long)sample.delta_rb,
            (unsigned int)s_encoder_stream_enable);
    WirelessUart_WriteString(out);
}

void Debug_Encoder_StreamSetEnable(uint8_t enable)
{
    s_encoder_stream_enable = enable ? 1u : 0u;
    s_encoder_stream_last_ms = 0;
    WirelessUart_WriteString(enable ? "OK ENC ON\r\n" : "OK ENC OFF\r\n");
}

void Debug_Encoder_StreamTask(void)
{
    Encoder_RawSample_t sample;
    char out[160];

    if (!s_encoder_stream_enable) return;
    if ((uint32_t)(g_sys_ms - s_encoder_stream_last_ms) < APP_DEBUG_ENCODER_STREAM_PERIOD_MS) {
        return;
    }
    s_encoder_stream_last_ms = g_sys_ms;

    sample = Driver_Encoder_GetRawSample();
    sprintf(out,
            "ENC dt=%lu d=%ld,%ld,%ld,%ld v=%.1f,%.1f,%.1f,%.1f\r\n",
            (unsigned long)sample.dt_ms,
            (long)sample.delta_lf,
            (long)sample.delta_rf,
            (long)sample.delta_lb,
            (long)sample.delta_rb,
            Driver_Encoder_GetSpeedLF(),
            Driver_Encoder_GetSpeedRF(),
            Driver_Encoder_GetSpeedLB(),
            Driver_Encoder_GetSpeedRB());
    WirelessUart_WriteString(out);
}

void Debug_EncoderVofa_SetEnable(uint8_t enable)
{
    s_encoder_vofa_enable = enable ? 1u : 0u;
    s_encoder_vofa_last_ms = g_sys_ms;
    WirelessUart_WriteString(enable ? "OK ENCVOFA ON\r\n" : "OK ENCVOFA OFF\r\n");
}

void Debug_EncoderVofa_Task(void)
{
    Encoder_RawSample_t sample;
    char buf[80];

    if (!s_encoder_vofa_enable) {
        return;
    }
    if ((uint32_t)(g_sys_ms - s_encoder_vofa_last_ms) < APP_DEBUG_ENCODER_VOFA_PERIOD_MS) {
        return;
    }
    s_encoder_vofa_last_ms = g_sys_ms;

    sample = Driver_Encoder_GetRawSample();
    sprintf(buf, "DATA:%ld,%ld,%ld,%ld\r\n",
            (long)sample.delta_lf,
            (long)sample.delta_rf,
            (long)sample.delta_lb,
            (long)sample.delta_rb);
    WirelessUart_WriteString(buf);
}

void Debug_EncoderAcc_ClearAndReply(void)
{
    Driver_Encoder_AccClear();
    WirelessUart_WriteString("OK ENCACC CLR\r\n");
}

void Debug_EncoderAcc_SetEnableAndReply(uint8_t enable)
{
    Driver_Encoder_AccSetEnable(enable);
    WirelessUart_WriteString(enable ? "OK ENCACC ON\r\n" : "OK ENCACC OFF\r\n");
}

void Debug_EncoderAcc_Print(void)
{
    Encoder_AccSample_t sample;
    char out[192];

    Driver_Encoder_AccGet(&sample);
    sprintf(out,
            "OK ENCACC EN=%u T=%lums N=%lu LF=%lld RF=%lld LB=%lld RB=%lld\r\n",
            (unsigned int)sample.enabled,
            (unsigned long)sample.total_time_ms,
            (unsigned long)sample.sample_count,
            (long long)sample.acc_lf,
            (long long)sample.acc_rf,
            (long long)sample.acc_lb,
            (long long)sample.acc_rb);
    WirelessUart_WriteString(out);
}

void Debug_OdometryCompare_SetEnable(uint8_t enable)
{
    s_odcmp_enable = enable ? 1U : 0U;
    s_odcmp_last_ms = g_sys_ms;
    WirelessUart_WriteString(enable ? "OK ODCMP ON\r\n" : "OK ODCMP OFF\r\n");
}

void Debug_OdometryCompare_Clear(void)
{
    Odometry_Reset();
    Odometry_RawDelta_Reset();
    WirelessUart_WriteString("[ODOM MANUAL] ODCMP CLR: odometry and raw delta reset to zero\r\n");
    WirelessUart_WriteString("OK ODCMP CLR\r\n");
}

void Debug_OdometryCompare_Task(void)
{
    Odom_Local_t raw_odom;
    float old_x;
    float old_y;
    char out[160];
    uint32_t now;

    if (!s_odcmp_enable) {
        return;
    }

    now = g_sys_ms;
    if ((uint32_t)(now - s_odcmp_last_ms) < APP_DEBUG_ODCMP_PERIOD_MS) {
        return;
    }
    s_odcmp_last_ms = now;

    __disable_irq();
    old_x = g_odom_local.x_cm;
    old_y = g_odom_local.y_cm;
    __enable_irq();
    Odometry_RawDelta_Get(&raw_odom);

    sprintf(out, "ODCMP,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\r\n",
            old_x,
            old_y,
            raw_odom.x_cm,
            raw_odom.y_cm,
            raw_odom.x_cm - old_x,
            raw_odom.y_cm - old_y);
    WirelessUart_WriteString(out);
}

// ================= 导航 FSM 探针实现 =================
void Debug_FSM_State(const char *state_str, const char *msg)
{
    if (!Debug_Is_Channel_Open(DBG_CH_FSM)) return;

    char buf[320];

    snprintf(buf, sizeof(buf),
             "[导][%s] %s\r\n",
             (state_str != NULL) ? state_str : "UNKNOWN",
             (msg != NULL) ? msg : "-");

    WirelessUart_WriteString(buf);
}

void Debug_FSM_Track(int waypoint_index, int waypoint_count,
                     float cur_x, float cur_y, float tgt_x, float tgt_y)
{
    if (!Debug_Is_Channel_Open(DBG_CH_TRACK)) return;

    char buf[128];
    snprintf(buf, sizeof(buf),
             "[跟]%d/%d 实(%.2f,%.2f) 差(%.2f,%.2f)\r\n",
             waypoint_index, waypoint_count, cur_x, cur_y,
             tgt_x - cur_x, tgt_y - cur_y);
    // WirelessUart_WriteString(buf);  // 比赛模式：关闭航点跟踪周期输出。
}

// ================= 视觉感知层探针实现 =================
void Debug_Vision2_Value(uint8_t value)
{
    if (!Debug_Is_Channel_Open(DBG_CH_VISION)) return;
    char dbg_buf[64];
    sprintf(dbg_buf, "\r\n[VIS2-DBG] Parsed Value: %02d\r\n", value);
    WirelessUart_WriteString(dbg_buf); 
}

void Debug_YAW_Waveform(float target, float current, float output)
{
    if (!Debug_Is_Channel_Open(DBG_CH_WAVE_YAW)) return;
    static uint32_t s_vofa_cnt = 0;
    
    if (++s_vofa_cnt >= 3) 
    {
        s_vofa_cnt = 0;
        char vofa_buf[64];
        sprintf(vofa_buf, "%.2f,%.2f,%.2f\r\n", target, current, output * 10.0f);
        WirelessUart_WriteString(vofa_buf);
    }
}

void Debug_YawCascade_Waveform(void)
{
    if (!Debug_Is_Channel_Open(DBG_CH_YAWCAS)) return;

    float yaw_target_deg = Chassis_GetYawTarget();
    float yaw_current_deg = App_IMU660RA_GetYawDeg();
    float wz_target_rad_s = g_control_wz_target_rad_s;
    float wz_feedback_rad_s = g_control_wz_feedback_rad_s;
    char buf[96];

    sprintf(buf, "DATA:%.2f,%.2f,%.6f,%.6f\r\n",
            yaw_target_deg,
            yaw_current_deg,
            wz_target_rad_s,
            wz_feedback_rad_s);
    WirelessUart_WriteString(buf);
}

void Debug_YRate_Waveform(void)
{
    if (!Debug_Is_Channel_Open(DBG_CH_YRATE)) return;

    float wz_target;
    float wz_feedback;
    float wz_final;
    float wz_boost;
    float wz_cmd;
    float error;
    Control_GetYawRateDebug(&wz_target, &wz_feedback, &wz_final, &error);
    Control_GetSpinStartupBoostDebug(&wz_boost, &wz_cmd);

    char buf[160];
    sprintf(buf, "DATA:%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\r\n",
            wz_target,
            wz_feedback,
            wz_final,
            wz_boost,
            wz_cmd,
            error);
    WirelessUart_WriteString(buf);
}

void Debug_YRateSpeed_Waveform(void)
{
    if (!Debug_Is_Channel_Open(DBG_CH_YRATE_SPEED)) return;

    float wz_target = 0.0f;
    float wz_feedback = 0.0f;
    float wz_final = 0.0f;
    float error = 0.0f;
    float raw_target = 0.0f;
    float pid_target = 0.0f;
    float ff_target = 0.0f;
    float current = 0.0f;
    float ff_pwm = 0.0f;
    float pid_pwm = 0.0f;
    float final_pwm = 0.0f;

    Control_GetYawRateDebug(&wz_target, &wz_feedback, &wz_final, &error);
    Control_GetWheelDebugData2(s_yrspd_wheel,
                               &raw_target,
                               &pid_target,
                               &ff_target,
                               &current,
                               &ff_pwm,
                               &pid_pwm,
                               &final_pwm);

    char buf[128];
    sprintf(buf, "DATA:%.6f,%.6f,%.3f,%.3f\r\n",
            wz_target,
            wz_feedback,
            pid_target,
            current);
    WirelessUart_WriteString(buf);
}

void Debug_PosError_Waveform(void)
{
    if (!Debug_Is_Channel_Open(DBG_CH_POS)) return;

    float target_x;
    float target_y;
    float odom_x;
    float odom_y;
    float err_x;
    float err_y;
    float dist;
    uint8_t active;
    char buf[128];

    Control_GetPositionDebug(&target_x,
                             &target_y,
                             &odom_x,
                             &odom_y,
                             &err_x,
                             &err_y,
                             &dist,
                             &active);

    sprintf(buf, "DATA:%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%u\r\n",
            target_x,
            odom_x,
            target_y,
            odom_y,
            err_x,
            err_y,
            dist,
            (unsigned int)active);
    WirelessUart_WriteString(buf);
}

void Debug_PosTune_Waveform(void)
{
    float target_x = 0.0f;
    float target_y = 0.0f;
    float odom_x = 0.0f;
    float odom_y = 0.0f;
    float err_x = 0.0f;
    float err_y = 0.0f;
    float dist = 0.0f;
    uint8_t active = 0U;
    float raw_target_speed = 0.0f;
    float pid_target_speed = 0.0f;
    float ff_target_speed = 0.0f;
    float current_speed = 0.0f;
    float ff_pwm = 0.0f;
    float pid_pwm = 0.0f;
    float final_pwm = 0.0f;
    char buf[220];

    if (!Debug_Is_Channel_Open(DBG_CH_POSTUNE)) return;

    Control_GetPositionDebug(&target_x,
                             &target_y,
                             &odom_x,
                             &odom_y,
                             &err_x,
                             &err_y,
                             &dist,
                             &active);
    Control_GetWheelDebugData2(s_postune_wheel,
                               &raw_target_speed,
                               &pid_target_speed,
                               &ff_target_speed,
                               &current_speed,
                               &ff_pwm,
                               &pid_pwm,
                               &final_pwm);

    sprintf(buf,
            "DATA:%.2f,%.2f,%.2f,%.2f,%.3f,%.3f\r\n",
            target_x,
            odom_x,
            target_y,
            odom_y,
            pid_target_speed,
            current_speed);
    WirelessUart_WriteString(buf);
}

void App_Debug_Event_Task(void)
{
    static uint32_t s_last_processed_position_frame_count = 0U;
    VisionPosition_Snapshot_t position;

    (void)VisionPosition_GetSnapshot(&position);
    if (position.is_valid &&
        position.valid_frame_count != s_last_processed_position_frame_count) {
        s_last_processed_position_frame_count = position.valid_frame_count;
        (void)Vision_Calib_UpdateReturnHomeLearn();

        if (Debug_Is_Channel_Open(DBG_CH_MAP_HR)) {
            Debug_Map_Compare_HR();
        }
    }

    if (g_map_state.is_valid && g_map_state.need_print) 
    {
        if (Debug_Is_Channel_Open(DBG_CH_MAP)) {
            Map_Debug_Print();          
        }
        
        if (Debug_Is_Channel_Open(DBG_CH_MAP_TS)) {
            Debug_Map_Timestamp();
        }

        g_map_state.need_print = 0;
    }

    if (g_vision2_state.is_valid) 
    {
        __disable_irq();
        uint8_t val = g_vision2_state.value;
        g_vision2_state.is_valid = 0;
        __enable_irq();
        Debug_Vision2_Value(val);
    }
}

void App_Debug_PostuneRuntime_Task(void)
{
    static uint8_t s_postune_cnt = 0U;

    if (!Debug_Is_Channel_Open(DBG_CH_POSTUNE)) {
        s_postune_cnt = 0U;
        return;
    }

    if (++s_postune_cnt >= 3U)
    {
        s_postune_cnt = 0U;
        // Debug_PosTune_Waveform();  // 比赛模式：关闭高频位置调参波形。
    }
}

void App_Debug_Periodic_Task(void)
{
    // Debug_EncoderVofa_Task();          // 比赛模式：关闭高频编码器波形。
    // Debug_WheelSpeed4Abs_For_VOFA();   // 比赛模式：关闭高频轮速波形。
    // Debug_WheelPwm4Abs_For_VOFA();     // 比赛模式：关闭高频 PWM 波形。
    // 旧调试开机任务不再拥有里程计写权限；它只执行原运动和状态切换。
    Debug_BootFirstLevelTask();

    static int s_sim_feed_cnt = 0;
    if (++s_sim_feed_cnt >= 10)
    {
        s_sim_feed_cnt = 0;
        extern uint8_t g_sim_vis_enable;
        extern int16_t g_sim_vis_angle;
        
        if (g_sim_vis_enable) {
            App_IMU_FuseVisualYaw(g_sim_vis_angle);
            extern Map_State_t g_map_state;
            g_map_state.car_angle = g_sim_vis_angle; 
        }
    }
    
    static int print_counter = 0;
    print_counter++;
    
    if (print_counter > 2)
    { 
        if (Debug_Is_Channel_Open(DBG_CH_ODOM)) {
            // Debug_Odom_Position();
        }

        if (Debug_Is_Channel_Open(DBG_CH_MOTOR_RAW)) {
            // Debug_Show_Real_Speed();
        }

        if (Debug_Is_Channel_Open(DBG_CH_RAW_GZ)) {
            // Debug_Show_Raw_GyroZ();
        }

        if (Debug_Is_Channel_Open(DBG_CH_GO)) {
            // Debug_Show_GO_Position();
        }

        // Debug_Show_Car_Accel();

        print_counter = 0;
    }
    
    static int wave_counter = 0;
    if (++wave_counter >= 3)
    {
        wave_counter = 0;
        if (Debug_Is_Channel_Open(DBG_CH_WAVE_SPD)) {
            // Debug_For_VOFA_Speed();
        }
        if (Debug_Is_Channel_Open(DBG_CH_COMP_YAW)) {
            // Debug_Show_Compare_Yaw();
        }
        if (Debug_Is_Channel_Open(DBG_CH_DEADZONE)) {
            // Debug_Show_DeadZone();
        }
        if (Debug_Is_Channel_Open(DBG_CH_YRATE)) {
            // Debug_YRate_Waveform();
        }
        if (Debug_Is_Channel_Open(DBG_CH_YRATE_SPEED)) {
            // Debug_YRateSpeed_Waveform();
        }
        if (Debug_Is_Channel_Open(DBG_CH_YAWCAS)) {
            // Debug_YawCascade_Waveform();
        }
        if (Debug_Is_Channel_Open(DBG_CH_POS)) {
            // Debug_PosError_Waveform();
        }
        if (Debug_Is_Channel_Open(DBG_CH_POSTUNE)) {
            // Debug_PosTune_Waveform();
        }
    }

    static uint32_t s_imu660ra_upper_last_ms = 0;
    if (Debug_Is_Channel_Open(DBG_CH_IMU660RA_UPPER))
    {
        uint32_t now = g_sys_ms;
        if (App_IMU660RA_IsCalibrated() ||
            (uint32_t)(now - s_imu660ra_upper_last_ms) >= APP_DEBUG_IMU660RA_UPPER_PERIOD_MS)
        {
            s_imu660ra_upper_last_ms = now;
            // App_Debug_IMU660RA_UpperStatus();
        }
    }

    static uint32_t s_imu660ra_cmp_last_ms = 0;
    if (Debug_Is_Channel_Open(DBG_CH_IMU660RA_CMP))
    {
        uint32_t now = g_sys_ms;
        if ((uint32_t)(now - s_imu660ra_cmp_last_ms) >= APP_DEBUG_IMU660RA_CMP_PERIOD_MS)
        {
            s_imu660ra_cmp_last_ms = now;
            // App_Debug_IMU660RA_BridgeCompare();
        }
    }
    static uint32_t s_imu660ra_yaw_vofa_last_ms = 0;
    if (Debug_Is_Channel_Open(DBG_CH_IMU660RA_YAW_VOFA))
    {
        uint32_t now = g_sys_ms;
        if ((uint32_t)(now - s_imu660ra_yaw_vofa_last_ms) >= APP_DEBUG_IMU660RA_YAW_VOFA_PERIOD_MS)
        {
            s_imu660ra_yaw_vofa_last_ms = now;
            // App_Debug_IMU660RA_YawTotal_VOFA();
        }
    }

    static uint32_t s_imu_yaw_cmp_vofa_last_ms = 0;
    if (Debug_Is_Channel_Open(DBG_CH_IMU_YAW_CMP_VOFA))
    {
        uint32_t now = g_sys_ms;
        if ((uint32_t)(now - s_imu_yaw_cmp_vofa_last_ms) >= APP_DEBUG_IMU_YAW_CMP_VOFA_PERIOD_MS)
        {
            s_imu_yaw_cmp_vofa_last_ms = now;
            // App_Debug_IMU_YawCompare_VOFA();
        }
    }
}

void App_Debug_IMU660RA_YawTotal_VOFA(void)
{
    char buf[64];

    if (!App_IMU660RA_IsCalibrated())
    {
        return;
    }

    sprintf(buf, "%.6f\r\n", App_IMU660RA_GetYawTotalDeg());
    WirelessUart_WriteString(buf);
}

void App_Debug_IMU_YawCompare_VOFA(void)
{
    char buf[80];

    if (!App_IMU660RA_IsCalibrated())
    {
        return;
    }

    float new_yaw = App_IMU660RA_GetYawTotalDeg();
    float old_yaw = App_IMU_GetYawTotal();

    if (old_yaw > 180.0f)
    {
        old_yaw -= 360.0f;
    }

    sprintf(buf, "%.6f,%.6f\r\n", new_yaw, old_yaw);
    WirelessUart_WriteString(buf);
}

void App_Debug_IMU660RA_BridgeCompare(void)
{
    const App_IMU660RA_Data_t *imu = App_IMU660RA_GetData();
    char buf[256];

    if (!imu->initialized)
    {
        WirelessUart_WriteString("[IMU CMP] ERR: App_IMU660RA not initialized\r\n");
        return;
    }

    App_IMU660RA_BridgeRead();
    imu = App_IMU660RA_GetData();

    int old_raw_gyro[3];
    old_raw_gyro[0] = (int)imu660ra_gyro_x;
    old_raw_gyro[1] = (int)imu660ra_gyro_y;
    old_raw_gyro[2] = (int)imu660ra_gyro_z;

    float new_gyro_dps[3];
    float old_gyro_dps[3];
    float diff_gyro_dps[3];
    float old_acc_mps2[3];
    float diff_acc_mps2[3];

    for (int i = 0; i < 3; i++)
    {
        new_gyro_dps[i] = imu->Gyro[i] * APP_DEBUG_RAD2DEG;
        old_gyro_dps[i] = (float)imu->RawGyro[i] / imu660ra_transition_factor[1];
        diff_gyro_dps[i] = new_gyro_dps[i] - old_gyro_dps[i];

        old_acc_mps2[i] = ((float)imu->RawAccel[i] / imu660ra_transition_factor[0]) * APP_DEBUG_GRAVITY;
        diff_acc_mps2[i] = imu->Accel[i] - old_acc_mps2[i];
    }

    float new_gz_rad_s = imu->Gyro[2];
    float new_gz_dps = new_gyro_dps[2];
    float old_equiv_gz_dps = old_gyro_dps[2];
    float diff_gz_dps = new_gz_dps - old_equiv_gz_dps;

    float debug_gnorm = sqrtf(imu->Accel[0] * imu->Accel[0]
                            + imu->Accel[1] * imu->Accel[1]
                            + imu->Accel[2] * imu->Accel[2]);
    float diff_gnorm = imu->gNorm - debug_gnorm;

    sprintf(buf,
            "[IMU CMP] RAW_G old=(%d,%d,%d) new=(%d,%d,%d)\r\n",
            old_raw_gyro[0], old_raw_gyro[1], old_raw_gyro[2],
            (int)imu->RawGyro[0], (int)imu->RawGyro[1], (int)imu->RawGyro[2]);
    WirelessUart_WriteString(buf);

    sprintf(buf,
            "[IMU CMP] GZ rad=%.6f new_dps=%.6f old_dps=%.6f diff=%.6f\r\n",
            new_gz_rad_s,
            new_gz_dps,
            old_equiv_gz_dps,
            diff_gz_dps);
    WirelessUart_WriteString(buf);

    sprintf(buf,
            "[IMU CMP] GYR_DPS old=(%.6f,%.6f,%.6f) new=(%.6f,%.6f,%.6f)\r\n",
            old_gyro_dps[0], old_gyro_dps[1], old_gyro_dps[2],
            new_gyro_dps[0], new_gyro_dps[1], new_gyro_dps[2]);
    WirelessUart_WriteString(buf);

    sprintf(buf,
            "[IMU CMP] GYR_DPS diff=(%.6f,%.6f,%.6f)\r\n",
            diff_gyro_dps[0],
            diff_gyro_dps[1],
            diff_gyro_dps[2]);
    WirelessUart_WriteString(buf);

    sprintf(buf,
            "[IMU CMP] ACC_MPS2 old=(%.6f,%.6f,%.6f) new=(%.6f,%.6f,%.6f)\r\n",
            old_acc_mps2[0], old_acc_mps2[1], old_acc_mps2[2],
            imu->Accel[0], imu->Accel[1], imu->Accel[2]);
    WirelessUart_WriteString(buf);

    sprintf(buf,
            "[IMU CMP] ACC_MPS2 diff=(%.6f,%.6f,%.6f)\r\n",
            diff_acc_mps2[0],
            diff_acc_mps2[1],
            diff_acc_mps2[2]);
    WirelessUart_WriteString(buf);

    sprintf(buf,
            "[IMU CMP] GNorm bridge=%.6f debug=%.6f diff=%.6f Temp=%.2f\r\n",
            imu->gNorm,
            debug_gnorm,
            diff_gnorm,
            imu->Temperature);
    WirelessUart_WriteString(buf);
}

void App_Debug_IMU660RA_UpperStatus(void)
{
    const App_IMU660RA_Data_t *imu = App_IMU660RA_GetData();
    char buf[256];

    sprintf(buf,
            "[IMU U] state cal=%u ing=%u cnt=%u retry=%u ready=%u\r\n",
            (unsigned int)imu->calibrated,
            (unsigned int)imu->calibrating,
            (unsigned int)imu->calib_sample_count,
            (unsigned int)imu->calib_retry_count,
            (unsigned int)imu->data_ready);
    WirelessUart_WriteString(buf);

    sprintf(buf,
            "[IMU U] gyro=(%.6f,%.6f,%.6f) rad/s\r\n",
            imu->Gyro[0],
            imu->Gyro[1],
            imu->Gyro[2]);
    WirelessUart_WriteString(buf);

    sprintf(buf,
            "[IMU U] off=(%.6f,%.6f,%.6f) rad/s\r\n",
            imu->GyroOffset[0],
            imu->GyroOffset[1],
            imu->GyroOffset[2]);
    WirelessUart_WriteString(buf);

    sprintf(buf,
            "[IMU U] corr=(%.6f,%.6f,%.6f) rad/s\r\n",
            imu->CorrectedGyro[0],
            imu->CorrectedGyro[1],
            imu->CorrectedGyro[2]);
    WirelessUart_WriteString(buf);

    sprintf(buf,
            "[IMU U] wz=%.6f rad/s %.6f deg/s yaw=%.3f total=%.3f\r\n",
            imu->wz_rad_s,
            imu->wz_deg_s,
            imu->yaw_deg,
            imu->yaw_total_deg);
    WirelessUart_WriteString(buf);

    sprintf(buf,
            "[IMU U] g=%.6f Temp=%.2f TempCali=%.2f AccScale=%.6f\r\n",
            imu->gNorm,
            imu->Temperature,
            imu->TempWhenCali,
            imu->AccelScale);
    WirelessUart_WriteString(buf);

    if (App_IMU660RA_IsCalibrated() ||
        (imu->calibrated && !imu->calibrating))
    {
        WirelessUart_WriteString("[IMU U] auto stop: calibration done\r\n");
        Debug_Channel_Set(DBG_CH_IMU660RA_UPPER, 0U);
    }
}

void Debug_Show_Compare_Yaw(void)
{
    if (!Debug_Is_Channel_Open(DBG_CH_COMP_YAW)) return;

    static uint8_t  s_inited = 0;
    static uint32_t s_last_ms = 0;
    static float    s_last_raw_yaw = 0.0f;
    static float    s_raw_comp_yaw = 0.0f;

    uint32_t now = g_sys_ms;
    float raw_yaw = g_imu_data.test_yaw_raw;
    float drift_deg_s = App_IMU_GetYawDriftCompDegS();
    float control_yaw = App_IMU660RA_GetYawDeg();

    if (!s_inited)
    {
        s_inited = 1;
        s_last_ms = now;
        s_last_raw_yaw = raw_yaw;
        s_raw_comp_yaw = raw_yaw;
    }
    else
    {
        uint32_t dt_ms = now - s_last_ms;
        if (dt_ms > 500U)
        {
            s_last_ms = now;
            s_last_raw_yaw = raw_yaw;
            s_raw_comp_yaw = raw_yaw;
        }
        else
        {
            float dt_s = (float)dt_ms / 1000.0f;
            float raw_delta = raw_yaw - s_last_raw_yaw;
            s_raw_comp_yaw += raw_delta - drift_deg_s * dt_s;
            s_last_ms = now;
            s_last_raw_yaw = raw_yaw;
        }
    }

    char buf[128];
    sprintf(buf, "%.3f, %.3f, %.5f, %.3f\r\n",
            raw_yaw,
            s_raw_comp_yaw,
            drift_deg_s,
            control_yaw);

    WirelessUart_WriteString(buf);
}

void Debug_Show_Raw_GyroZ(void)
{
    if (!Debug_Is_Channel_Open(DBG_CH_RAW_GZ)) return;

    int raw_z = imu660ra_gyro_z;
    char buf[64];
    sprintf(buf, "%d, %.2f\r\n", raw_z, g_imu_data.bias_gz); 
    WirelessUart_WriteString(buf);
}

void Debug_Show_DeadZone(void)
{
    if (!Debug_Is_Channel_Open(DBG_CH_DEADZONE)) return;

    char buf[128];
    sprintf(buf, "%.0f, %.2f, %.2f, %.2f, %.2f\r\n", 
            info_lf.current_pwm, 
            info_lf.current_speed * 10.0f,
            info_rf.current_speed * 10.0f,
            info_lb.current_speed * 10.0f,
            info_rb.current_speed * 10.0f);
    
    WirelessUart_WriteString(buf);
}
