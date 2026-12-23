# Stage2 箱子优先与首箱预载迭代日志

## 本次实验现象

AUTO 仲裁已经能够稳定完成：

- 出发到 0205；
- 等有效地图；
- 找最近箱子；
- 抵近识别；
- `21` 能进入第一关 NAV；
- `10~19` 能进入 Stage2。

但第二关模式下出现两个问题：

1. AUTO 释放控制权后，旧 `DZ_BOOT` 周期任务恢复，继续打印 `WAIT_VALID_MISSION_MAP`，随后触发 `FIRST_NAV_ON`，导致普通第一关 NAV 重新抢车。
2. Stage2 仍然沿用旧逻辑：先扫目的地 `Phase=DEST`，再扫箱子 `Phase=BOX`，没有使用 AUTO 已经识别出的首个箱子。

## 本次修改目标

把第二关接成用户要求的流程：

```text
AUTO 识别首个数字箱子
  ↓
预载首箱 Box(row,col)=10~19
  ↓
Stage2 启动
  ↓
先扫描所有箱子 '$'
  ↓
再扫描所有目的地 '.'
  ↓
20/21 作为合法空值，但不参与配对
  ↓
完成配对后调用 Nav_Control 推箱
```

## 修改内容

### 1. Stage2 增加首箱预载接口

新增接口：

```c
void Logic_Stage2_Set_Preload_Box(int row, int col, int number);
```

AUTO 识别到 `10~19` 后，先调用该接口，再切入 Stage2。

Stage2 启动时会打印：

```text
[STAGE2] PRELOAD_BOX: Box(r,c)=[xx], skip repeated box vision.
```

这表示首个箱子已经被记住，不会再重复抵近识别。

### 2. Stage2 改为箱子优先

启动日志改为：

```text
[STAGE2] Started BOX-FIRST! Waiting for fresh map...
```

后续应优先出现：

```text
[STAGE2] Phase=BOX, Found ... targets.
```

而不是旧版：

```text
[STAGE2] Phase=DEST, Found ... targets.
```

### 3. 20/21 识别语义

识别合法性改成：

```text
箱子阶段：10~19、21 合法
目的地阶段：0~9、20 合法
```

但配对只使用：

```text
有效箱子：10~19
有效目的地：0~9
```

所以：

- `21 = 空箱子`：记录但不参与配对；
- `20 = 空目的地`：记录但不参与配对。

### 4. 彻底屏蔽旧 DZ_BOOT 恢复

主循环原来只在 AUTO 活跃时跳过 `App_Debug_Periodic_Task()`。

现在改成：只要 AUTO 已经完成 0205 交棒，就永久跳过旧 `DZ_BOOT` 周期任务，避免 AUTO 释放到 Stage2 后旧逻辑恢复并触发：

```text
[DZ_BOOT] VALID_MISSION_MAP_RECEIVED ... FIRST_NAV_ON
```

## 下一次测试重点

第二关模式下，期望日志顺序是：

```text
[AUTO] VISION_LOCK [15/17/18] ... OPEN_MODE=STAGE2_MATCH
[STAGE2] PRELOAD_BOX: Box(...)=...
[STAGE2] Started BOX-FIRST! Waiting for fresh map...
[SYSTEM] Switched to STAGE 2.
[AUTO] HANDOFF_STAGE2: 首箱 ... 已预载，Stage2 将先扫箱子再扫目的地。
[STAGE2] Phase=BOX, Found ... targets.
...
[STAGE2] BOX phase done, switching to DEST phase...
[STAGE2] Phase=DEST, Found ... targets.
...
[STAGE2] Paired ... box-dest matches:
[STAGE2] PUSH TASK: ...
```

不应该再出现：

```text
[DZ_BOOT] WAIT_VALID_MISSION_MAP ...
[DZ_BOOT] VALID_MISSION_MAP_RECEIVED ... FIRST_NAV_ON
[STAGE2] Phase=DEST ...   // 如果这是 Stage2 启动后的第一个阶段，说明箱子优先失败
```
