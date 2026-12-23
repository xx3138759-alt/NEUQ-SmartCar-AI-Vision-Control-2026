#include "zf_common_headfile.h"
#include "Driver_Key.h"
#include "App_IMU.h"

// ===================================================================
// 【完美物理映射】(左1=C28, 左2=C29, 右2=C30, 右1=C31)
// ===================================================================
#define KEY_BACK_PIN    (C28)  // SW7 (最左侧)
#define KEY_DOWN_PIN    (C29)  // SW8 (左中侧)
#define KEY_UP_PIN      (C30)  // SW9 (右中侧)
#define KEY_ENTER_PIN   (C31)  // SW10 (最右侧)

#define KEY_ACTIVE_LEVEL  (0)

// 上电启动按键 START：任意键持续按下 0.5s，等价于发送无线串口 START。
#define KEY_START_HOLD_MS       (500u)
#define KEY_START_SAFE_DELAY_MS (1000u)

extern volatile uint32_t g_sys_ms;

static uint8_t  s_key_start_delay_active = 0;
static uint32_t s_key_start_delay_begin_ms = 0;

void Driver_Key_Init(void)
{
    gpio_init(KEY_BACK_PIN,  GPI, 1, GPI_PULL_UP);
    gpio_init(KEY_DOWN_PIN,  GPI, 1, GPI_PULL_UP);
    gpio_init(KEY_UP_PIN,    GPI, 1, GPI_PULL_UP);
    gpio_init(KEY_ENTER_PIN, GPI, 1, GPI_PULL_UP);
}

static uint8_t Driver_Key_IsAnyPressedRaw(void)
{
    return (gpio_get_level(KEY_BACK_PIN)  == KEY_ACTIVE_LEVEL) ||
           (gpio_get_level(KEY_DOWN_PIN)  == KEY_ACTIVE_LEVEL) ||
           (gpio_get_level(KEY_UP_PIN)    == KEY_ACTIVE_LEVEL) ||
           (gpio_get_level(KEY_ENTER_PIN) == KEY_ACTIVE_LEVEL);
}

// [新增参数 auto_repeat]：允许上/下键长按时自动连发，调参极爽！
static uint8_t Scan_Single_Key(gpio_pin_enum pin, uint8_t *state, uint32_t *last_time, uint8_t auto_repeat)
{
    uint8_t is_pressed = (gpio_get_level(pin) == KEY_ACTIVE_LEVEL);

    switch (*state) {
        case 0: // 空闲
            if (is_pressed) { *state = 1; *last_time = g_sys_ms; }
            break;
        case 1: // 消抖确认
            if (is_pressed) {
                if (g_sys_ms - *last_time >= 10) {
                    *state = 2;
                    *last_time = g_sys_ms; // 记录生效时刻
                    return 1;              // 首次触发
                }
            } else *state = 0;
            break;
        case 2: // 等待松手 或 准备连发
            if (is_pressed) {
                if (auto_repeat && (g_sys_ms - *last_time >= 400)) { // 按住400ms后进入连发态
                    *state = 3; *last_time = g_sys_ms; return 1;
                }
            } else *state = 0;
            break;
        case 3: // 极速连发态 (每 50ms 触发一次)
            if (is_pressed) {
                if (g_sys_ms - *last_time >= 50) {
                    *last_time = g_sys_ms; return 1;
                }
            } else *state = 0;
            break;
    }
    return 0;
}

Key_t Driver_Key_Get_Event(void)
{
    static uint8_t s[4] = {0};
    static uint32_t t[4] = {0};

    // UP和DOWN允许连发(1)，ENTER和BACK不连发(0)
    if (Scan_Single_Key(KEY_BACK_PIN,  &s[0], &t[0], 0)) return KEY_BACK;
    if (Scan_Single_Key(KEY_DOWN_PIN,  &s[1], &t[1], 1)) return KEY_DOWN;
    if (Scan_Single_Key(KEY_UP_PIN,    &s[2], &t[2], 1)) return KEY_UP;
    if (Scan_Single_Key(KEY_ENTER_PIN, &s[3], &t[3], 0)) return KEY_ENTER;

    return KEY_NONE;
}

// 任意键长按 0.5s：只在一次连续按下过程中触发一次。
// App_KeyStart_Update 会把这个事件转成 App_IMU_DriftTune_RxPushByte("START\n")，复用串口 START 原始链路。
uint8_t Driver_Key_Check_StartHold500ms(void)
{
    static uint32_t press_start_ms = 0;
    static uint8_t fired = 0;

    uint8_t is_pressed = Driver_Key_IsAnyPressedRaw();

    if (is_pressed) {
        if (press_start_ms == 0) {
            press_start_ms = g_sys_ms;
        } else if (!fired && (g_sys_ms - press_start_ms >= KEY_START_HOLD_MS)) {
            fired = 1;
            return 1;
        }
    } else {
        press_start_ms = 0;
        fired = 0;
    }

    return 0;
}

// 【新增】独立监控返回键是否被长按 1 秒
uint8_t Driver_Key_Check_EStop(void)
{
    static uint32_t press_start = 0;
    if (gpio_get_level(KEY_BACK_PIN) == KEY_ACTIVE_LEVEL) {
        if (press_start == 0) press_start = g_sys_ms;
        else if (g_sys_ms - press_start > 1000) return 1; // 按下超过 1000ms
    } else {
        press_start = 0;
    }
    return 0;
}

static void App_KeyStart_InjectStartCommand(void)
{
    static const char start_cmd[] = "START\n";

    WirelessUart_WriteString("[KEY] SAFE_DELAY_DONE -> START\r\n");

    for (uint32_t i = 0; i < (sizeof(start_cmd) - 1); i++) {
        App_IMU_DriftTune_RxPushByte((uint8_t)start_cmd[i]);
    }
}

static void App_KeyStart_ArmDelayedStart(void)
{
    if (s_key_start_delay_active) {
        return;
    }

    s_key_start_delay_active = 1;
    s_key_start_delay_begin_ms = g_sys_ms;

    WirelessUart_WriteString("[KEY] HOLD_500MS -> START after 1s safe delay.\r\n");
}

void App_KeyStart_Init(void)
{
    Driver_Key_Init();
    s_key_start_delay_active = 0;
    s_key_start_delay_begin_ms = 0;
}

void App_KeyStart_Update(void)
{
    if (!App_IMU_IsStartRequested() && Driver_Key_Check_StartHold500ms()) {
        App_KeyStart_ArmDelayedStart();
    }

    if (!s_key_start_delay_active) {
        return;
    }

    if ((uint32_t)(g_sys_ms - s_key_start_delay_begin_ms) >= KEY_START_SAFE_DELAY_MS) {
        s_key_start_delay_active = 0;

        if (!App_IMU_IsStartRequested()) {
            App_KeyStart_InjectStartCommand();
        } else {
            WirelessUart_WriteString("[KEY] SAFE_DELAY_DONE, but START already released.\r\n");
        }
    }
}
