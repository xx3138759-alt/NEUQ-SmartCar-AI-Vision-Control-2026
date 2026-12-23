#include "zf_common_headfile.h"
#include "App_AutoMode.h"
#include "Return_Home.h"
#include "Build_Info.h"
#include "App_IMU.h"
#include "Vision_Calib.h"
#include "Fine_Adjust.h"
#include "Driver_Key.h"
#include "Driver_Encoder.h"
#include "RaceFlow.h"
#include "Logic_RaceOrder.h"
#include "Vision_Position.h"
#include "Vision_Request.h"



void SysInit(void)
{
    clock_init(SYSTEM_CLOCK_600M);
    debug_init();

    Map_Init();
    VisionPosition_Init();
    VisionRequest_Init();
    MyUART_init();
    App_IMU660RA_Init();
    FineMove_Init();
    Driver_Encoder_Init();
    Driver_Motor_Init();
    App_Control_Init();
    pit_ms_init(PIT_CH0, 10);

    App_KeyStart_Init();
    Menu_Init();
    App_Log_Init();
    App_Test_Init();
    Vision2_Init();
    App_Orbit_Init();
    Vision_Calib_Init();
    Return_Home_Init();
    Race_Flow_Init();
    Logic_RaceOrder_Init();
    // 返航默认视觉校准点：Return_Home_Init 之后再写入，避免旧默认值覆盖。
    Vision_Calib_SetReturnHomeTarget(2.51f, 5.52f);
    App_Monitor_Init();

    printf(" * System Booting... \r\n");
    printf("[BUILD] %s\r\n", SMARTCAR_BUILD_TAG);
    WirelessUart_WriteString("[BUILD] " SMARTCAR_BUILD_TAG "\r\n");
}

int main(void)
{

    
    SysInit();

    while(1)
    {
        // --- 1. 通信与感知层 ---
        WirelessTune_Poll();
        Map_Poll();
        VisionRequest_Poll();
        VisionPosition_DebugPoll();
        Vision2_Poll();
        FineAdjust_Update();
        FineMove_Update();

        // 上电后 START 闸门：任意物理按键持续按下 0.5s，延时1s后等价于无线串口发送 START。
        // 第一版禁用蜂鸣 GPIO，避免再次占用电机方向引脚。
        App_KeyStart_Update();

        Race_Flow_Mode_t race_flow_mode = Race_GetFlowMode();
        uint8_t race_fixed_order = (race_flow_mode == RACE_FLOW_FIXED_ORDER) ? 1u : 0u;

        if (race_fixed_order) {
            Logic_RaceOrder_Update();

            if (!Logic_RaceOrder_IsActive() &&
                Return_Home_GetState() == RH_IDLE &&
                Vision_Calib_IsBusy()) {
                Vision_Calib_Update();
            }
        }

        // ================== 【宏观逻辑控制层】 ==================
        if (!race_fixed_order && !Logic_AutoMode_IsActive()) {
            Logic_Global_Update();

            // 串口调试视觉校准是独立模块：Return_Home 不运行时，由 main 轮询。
            // 返航流程内部启动的 VCAL 仍由 Return_Home_Update() 统一托管，避免两个 owner 同时抢底盘。
            if (Return_Home_GetState() == RH_IDLE && Vision_Calib_IsBusy()) {
                Vision_Calib_Update();
            }
        }

        // ReturnHome 完成“VCAL返航校准->回家停1s->出0205”后，在这里重新启动 AUTO 仲裁。
        if (!race_fixed_order && Return_Home_ConsumeAutoRestartRequest()) {
            App_AutoMode_RestartFrom0205();
        }

        // ================== 【自动模式仲裁层】 ==================
        if (!race_fixed_order) {
            Logic_AutoMode_Update();
        }
        uint8_t auto_active = race_fixed_order ? 0u : Logic_AutoMode_IsActive();
        uint8_t auto_motion_owner = race_fixed_order ? 0u : Logic_AutoMode_IsMotionOwner();
        uint8_t auto_boot_handoff_done = race_fixed_order ? 1u : Logic_AutoMode_BootHandoffDone();
        uint8_t race_order_active = (race_fixed_order && Logic_RaceOrder_IsActive()) ? 1u : 0u;

        // ===== 战术动作独立轮询 =====
        App_Action_Update();
        App_Posture_Update();

        // AUTO 活跃期间只允许抵近识别相关动作运行，返航/监视器/绕障暂时不参与。
        // Return_Home_Update 已经由 Logic_Global_Update() 在返航态统一调度，main 不再重复调用。
        if (!auto_active && !race_order_active) {
            App_Orbit_Update();
            App_Monitor_Update();
        }

        // --- 2. 感知-导航连接 ---
        // 普通 Stage1/Stage2 的 Map_Nav_Link 已经由 Logic_Global_Update() 统一调度。
        // main 这里只给 AUTO 抵近阶段额外放行，因为 AUTO 的 App_Action 需要底层 Nav FSM 执行强灌路径。
        if (auto_motion_owner) {
            Map_Nav_Link();
        }

        // --- 3. 异步调试层 ---
        if (!auto_active && !race_order_active) {
            App_Debug_Event_Task();
        }

        // ===== 自动测试状态机更新 =====
        App_Test_Update();
        App_Test_FF_Update();
        App_Test_Spd1_Update();
        App_Test_Inertia_Update();
        App_Test_Lateral_Update();
        App_Test_LoadFF_Update();
        App_Test_LatLoadFF_Update();
        App_Test_SpinFF_Update();
        App_Test_LatSpdFit_Update();
        App_Test_DZLoad_Update();

        // --- 4. 核心 10ms 闭环控制层 ---
        if (speed_tick)
        {
            uint8_t ticks;
            __disable_irq();
            ticks = speed_tick;
            speed_tick = 0;
            __enable_irq();

            App_IMU660RA_Update();
            Speed_Loop_Update(ticks);
            Odometry_RawDelta_Update(ticks);
            // Debug_OdometryCompare_Task();  // 比赛模式：关闭高频里程计对比流。
            // Debug_Encoder_StreamTask();    // 比赛模式：关闭高频编码器数据流。

            // 旧 DZ_BOOT 只允许在 AUTO 交棒前运行。
            // 一旦 0205 后交给 AUTO，就永久禁止 WAIT_VALID_MISSION_MAP -> FIRST_NAV_ON 恢复抢车。
            if (!auto_boot_handoff_done) {
                App_Debug_Periodic_Task();
            } else {
                // App_Debug_PostuneRuntime_Task();  // 比赛模式：关闭位置环调参波形。
            }
        }

        // --- 6. UI与外设 ---
        // Debug_FFDBG_Update();  // 比赛模式：关闭前馈调试波形。

        Menu_Task();

        // --- 7. 发送数据泵 ---
        WirelessUart_TxPoll(64);
    }
}
