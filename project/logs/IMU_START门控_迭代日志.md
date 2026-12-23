# IMU START 门控迭代日志

## 2026-06-08：拆分 IMU calibrated 与 START 自动起步门控

### 发现的问题
实际测试中，不发送 `START` 时直接发送 `ALL VY:-20`，手动扭动车头后底盘没有回到 0 度，航向闭环输出始终为 0。

### 原因分析
`App_IMU_Update()` 中 `s_imu_calib_ready` 虽然已经完成静态校准，但 `s_start_requested` 仍为 0，导致 `g_imu_data.calibrated` 一直保持 0。函数每次进入未校准分支后直接 `return`，后面的 `test_yaw_raw` 梯形积分没有执行。

因此 `App_IMU_GetYawTotal()` 读到的反馈角长期冻结在 0.0f。手动平移时航向目标为 0.0f，当前角也为 0.0f，`PID_Calc_Heading()` 的误差始终为 0，`wz_correction` 不会产生纠偏量。

### 改进方法
1. IMU 静态校准完成后立即置 `g_imu_data.calibrated = 1`，让 yaw 积分始终运行。
2. `START` 不再写入 `g_imu_data.calibrated`，只记录自动模式释放请求。
3. 新增 `App_IMU_IsStartRequested()`，让自动出发流程和物理按键继续使用 START 作为自动模式门控。
4. 自动出发相关等待条件改为同时满足 IMU 已校准和 START 已请求，避免未 START 自动起步。

### 预期效果
不发送 `START` 也可以通过 `ALL VY:-20` 做手动横移闭环测试；IMU yaw 会持续积分，航向 PID 能看到手动干扰产生的角度误差并输出纠偏。
