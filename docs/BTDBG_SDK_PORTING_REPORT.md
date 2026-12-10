# btdbg v1.3 SDK 移植报告（Example_Car）

> 真值源：`docs/protocol-v1.3.md`（首行 marker `> btdbg-proto: 0x0103; estop: 0x31; local_estop_reason: 0x08`）
> 交付标签：`btdbg-sdk-ready`（`source_sha == btdbg-sdk-ready^` —— 这是 `protocol-v1.3.md`
> §"`source_sha` 规则" 的硬性要求，故标签钉在金样提交上，不随之后的提交前移）

## 1. 交付物与交接

| 项 | 值 |
| :--- | :--- |
| 分支 | `feat/btdbg-v13-sdk` |
| `LAST_CODE_SHA` | `e15ab975c0c23856c386636ba815d5b37a028fae` |
| 金样提交 | `docs/v13_golden_frames.json`（`source_sha` 同上，20 帧，核心驱动生成，**严禁手写**） |
| 标签 | `btdbg-sdk-ready` |

交给 `bt-debug-visualizer`（同步写入其 `docs/appendix-a-draft.md` 与 `docs/v13_golden_frames.json`）：

```bash
git show btdbg-sdk-ready:docs/protocol-v1.3.md
git show btdbg-sdk-ready:docs/v13_golden_frames.json
```

> **标签位置（勿移动）**：`btdbg-sdk-ready` 钉在金样提交 `fbfd820` 上，`tag^ == e15ab97…`
> `== source_sha`。这条等式是 `docs/protocol-v1.3.md` 明文要求的（"单独提交该 JSON 并打
> 标签（即 `source_sha == btdbg-sdk-ready^`）"），**不是**可选约定 —— 把标签前移到更晚的
> 提交会破坏它。因此 §5.7(b) 的安全加固落在标签**之后**；它不改动标签内
> `protocol-v1.3.md` / `v13_golden_frames.json` 的任何一个字节（两处 `rev-parse <tag>:<path>`
> 恒为同一 blob `c8174d33…` / `16d26ca4…`），已复核。若确实要让发布标签覆盖加固后的
> 构建配置，正确做法是**另打一个标签**（如 `btdbg-sdk-hardened`），而不是移动这个。

## 2. 架构

* `User/Device/Tool/BtDbg/btdbg_core/`：零 STM32 依赖协议核心（`btdbg_cobs` / `btdbg_crc16` /
  `btdbg_proto.h` / `btdbg_core.c`），无任何 HAL/业务头、无 `#if DEBUG_VISION_ENABLE`。
* `User/Device/Tool/BtDbg/port_example_car.c`：`BtDbg_HalOps_t`（USART1 异步整帧发送 + `HAL_GetTick`
  + 临界区）+ `BtDbg_AppHooks_t`（0x31..0x34）。
* `User/Middleware/Driver/UART/drv_uart.*`：USART1 整帧异步发送环（1024 B，`HAL_UART_Transmit_IT`）
  + 文本/二进制互斥。
* `User/APP/debug/module/debug_vision.*`：薄适配层（遥测 0x10/0x11/0x12）。
* 裁剪：`btdbg` 调用方（`app.c` / `drv_uart.c` / `port_example_car.c` / `debug_vision.c`）
  统一包裹 `#if (DEBUG_VISION_ENABLE == 1)`，靠 `-ffunction-sections -fdata-sections
  -Wl,--gc-sections` 自动裁剪。

## 3. 电气铁律

**有线 USB-TTL 与蓝牙模块二选一接 USART1(PA9/PA10)，同一时刻只允许连接其中一个**
（防双 TX 争抢 PA10 RX）。USART1 未配 DMA，**仅 TXE/TC 中断发送，严禁启用 DMA**。

## 4. 门禁结果（在 `feat/btdbg-v13-sdk` HEAD 上复跑通过）

> 标签 `btdbg-sdk-ready` 钉在金样提交上（见 §1），HEAD 在其之后；本表含 HEAD 的安全加固。
> 两个交接文件（`protocol-v1.3.md` / `v13_golden_frames.json`）在标签与 HEAD 上逐字节相同。

| 门禁 | 结果 |
| :--- | :--- |
| 宿主 `gcc -Wall -Wextra -Werror -std=c99` `test_btdbg_core_golden.c` | ALL PASS (16 goldens) |
| 宿主 `test_port_example_car.c` | ALL PASS (hooks/range/estop/fault) |
| 构建 `Debug` / `Release` / `Match` | 全部 0 error |
| `arm-none-eabi-nm build/Match/Example_Car.elf \| grep -i btdbg` | **空** ✔ |
| `arm-none-eabi-nm build/Release/Example_Car.elf \| grep -i btdbg` | **空** ✔（加固后，原先有） |
| `arm-none-eabi-nm build/Debug/Example_Car.elf \| grep -i btdbg` | **空** ✔（Debug preset 本身不含通道） |
| `arm-none-eabi-nm` 台架配置（`Debug` + `-DBTDBG_FORCE_VISION=TRUE`） | 14 个符号（显式开关后才在） |
| 护栏负面测试：`cmake --preset Match -DBTDBG_FORCE_VISION=1`（提示词原式） | 编译失败(exit 1) 且命中 `DEBUG_VISION_ENABLE must be 0 in RUN_MATCH` ✔ |
| `Debug` 镜像无 weak 桩 | ✔（`wave0_weak_stubs.c` 已删除） |

体积（字节）：

| 配置 | text | data | bss | FLASH | RAM | 上限 |
| :--- | ---: | ---: | ---: | ---: | ---: | :--- |
| `Debug`（默认，无 btdbg 通道） | 45000 | 468 | 5468 | 45468 (69.4%) | 5936 (29.0%) | ≤64K / ≤20K |
| `Debug` + `-DBTDBG_FORCE_VISION=TRUE`（台架） | 51568 | 532 | 7364 | 52100 (79.5%) | 7896 (38.6%) | ✔ |
| `Release` | 38312 | 468 | 5468 | 38780 (59.2%) | 5936 (29.0%) | ✔ |
| `Match` | 50552 | 472 | 5520 | 51024 (77.9%) | 5992 (29.3%) | ✔ |

> 注 1：Wave 0 基线（`473d43c`）Debug 为 FLASH 56832 / RAM 4728，但基线当时 `test_4_debug=1`；
> 本轮把默认改为 0（比赛干净态），故体积不可直接相减。
> 注 2：上表为**加固后**数值，对应 `feat/btdbg-v13-sdk` HEAD（标签之后的提交）。加固前
> `Debug`/`Release` 都因 `RUN_MODE` 回落 `RUN_DEBUG` 而**带上了整条 btdbg 通道**
> （各为 FLASH 52100 / 45332，RAM 均 7896）；详见 §5.7(b)。`Match` 加固前后不变。

## 5. 已知偏差与未决项（需人工/上位机侧确认）

1. **参数表未对齐 `protocol-v1.3.md` §5**：§5 规定 15 项（`LIFT_POS_KP/KI/KD`、`LIFT_SPD_KP/KI/KD`、
   `HEADING_KP`、`CHASSIS_V_MAX`、`CHASSIS_ACC`、`WHEEL_DIA_MM`、`ENC_CPR`、`FB_GUARD_EN`、
   `INV_MASK`、`WHEEL_MAP_ID`、`BUCKET_ZERO`）；当前 `params_example_car.c` 为 17 项且 ID 不同
   （`LIFT_KP`、`GEAR_RATIO`、`SERVO_MIN/MAX_DEG` 等）。**上位机参数面板会按 ID 匹配，必须对齐。**
2. `0x32` 单轮语义：无 per-logical-wheel API，经 AT8236 板对象按 `CHASSIS_WHEEL_MAP` 单通道下发，
   其余通道置 0（单电机测试语义）。`motor_id=4`（升降）`mode=1/3` 无业务接口 → 回 `2`。
   **⚠ 这条同时是一处协议偏差，见 §5.8。**
3. `0x33` `duration_ms` 不阻塞，平滑插值交由 Bucket 模块；`clamped_deg` 按 `SERVO_MIN/MAX_DEG` 钳位。
4. `save_param` 一律回 `3`（未接 pset flash 持久化）。
5. 遥测 `0x11.output_pct`、`0x12.servo_tgt` 缺直读接口，暂发 0 / 当前角。
6. `User/APP/debug.c` 仍保留 8 套冗余分层 `#if/#elif`（提示词建议删至 `test_4_debug` +
   `single_motor_debug` 兜底）——**未执行**，非门禁项，留待后续。
7. **安全性（自动评审留档）**：

   **(a) 无本地"已启动"授权门** —— `0x32/0x33/0x34` 动作回调不检查"是否已按启动键"，
   串口对端可直接远程驱动执行器。缓解：整条通道仅在 `DEBUG_VISION_ENABLE==1` 时编译，
   而 `RUN_MATCH` 下该宏被 `#error` 强制为 0，故任何上场固件都不含本通道；且与 v1.2
   远程动作模型一致。若要"先按 PB12 才接受动作指令"，可在 `port_example_car.c` 的
   动作回调前置 `App_IsStarted()` 门（**未实现，需人工决策**）。

   **(b) 已修复：默认 fail-open** —— 原实现把 `DEBUG_VISION_ENABLE` 写成
   `(RUN_MODE == RUN_DEBUG) ? 1 : 0`，而 `RUN_MODE` 又默认 `RUN_DEBUG`（`app.h:27`）。
   后果：**任何不带 `-D` 的构建（含 `cmake --preset Release`）都会静默编进这条
   无鉴权远程动作通道**，与"Release = 生产"的直觉相反。修复分两步：

   1. `debug_config.h` 的默认值改为恒定 `0`，不再由构建类型推导。
   2. **没有任何 preset 会替你打开它** —— `Debug` preset 也不再设 `BTDBG_FORCE_VISION`
      （第一版修复曾让 `Debug` preset 顺带打开，仍属"选了某个构建类型就得到通道"的
      副作用，已去掉）。台架联调须自行显式加：
      `cmake --preset Debug -DBTDBG_FORCE_VISION=TRUE`（configure 一次即可）。

   **(c) 已接受：舵机自动武装（自动评审 [MEDIUM] 留档）** —— 为让台架能整定舵机，
   `port_on_servo_ctrl` 在收到 `0x33` 时若 `Bucket_IsArmed()==0` 会自动 `Bucket_Arm()`
   （`PortExampleCar_Init` 也 Arm 一次）。这确实移除了"未 Arm 不许输出"的联锁。
   接受理由：① 本通道没有单独的 Arm 指令，严格 deny-by-default 会让一次看门狗超时
   就使舵机永久不可控；② 该通道本身已是无鉴权动作通道（见 (a)），自动武装不改变威胁
   模型；③ 整段在 `DEBUG_VISION_ENABLE` 门内，`nm` 确认 Match 镜像**无任何
   `PortExampleCar_*` 符号**，R11/R14/G27 不受影响。若将来要收紧，应新增显式 ARM 指令。

   **(d) 已修复：运动指令隐式解除急停锁存（自动评审 [MEDIUM]）** —— 原实现
   `port_ensure_chassis_enabled()` 每次收到运动指令都调用 `DC_Motor_ClearFaults()`，
   等于**发一条运动指令就把急停复位掉**。现改为：锁存期间拒绝运动指令（回 `4 State`），
   锁存只能由操作员显式写参数 `ESTOP_RESET=1` 清除（动作型参数，执行后自动回 0）。
   这与 `LIFT_ZERO` 同一套机制，无需改协议。

   实测：`Debug` / `Release` / `Match` 三个 preset 的 `nm | grep -i btdbg` **均为空**；
   只有台架配置（`Debug` + 显式开关）有 14 个符号。`Debug` FLASH 52100→45468、
   `Release` 45332→38780、`Debug`/`Release` RAM 均 7896→5936。
   两处修复**均不改变** `docs/v13_golden_frames.json` 与 `docs/protocol-v1.3.md`
   的任何一个字节（已用导出器重跑并逐字节比对确认）。

8. **`0x32` 升降：与 `protocol-v1.3.md` §3 原文不符（固件侧偏差，Wave 2 门禁未覆盖）**。
   协议逐字承诺升降"支持 `0/1/2(位置 mm)/3(开环硬限幅 ±30%，未回零仅许向下，
   受堵转 `0x11` 与软限位 `0x12` 保护)`"，固件实际只做到第 1 项的一半：

   | 协议承诺 | 固件实际 |
   | :--- | :--- |
   | 支持 mode `0/1/2/3` | `0`(停)/`1`(速度 mm/s，台架整定用)/`2`(位置 mm)；**`3`(开环 %) 仍回 `2 Unsupported`** |
   | "未回零仅许向下" | **无任何回零门** —— `Lift_SetHeight` 不查零点 |
   | 受 `0x11` 堵转保护 | **运行期从不产生** —— 唯一上报路径 `DebugVision_SetFault()` 全仓无调用者 |
   | 受 `0x12` 软限位保护 | 同上，**运行期从不产生** |

   设备上实际唯一会推的故障是 `0x10`（`port_example_car.c:369` 的 300 ms 无编码器增长守卫）。
   `0x11`/`0x12` 只存在于宿主测试与导出器里（它们直接调 `ReportFault`），**真机上不会出现**。

   **连带影响**：上位机（bt）在被告知"固件是 `[0,2]`"后已把样例 Profile 从 `[0,1,2,3]`
   收敛为 `[0,2]` —— 收敛到固件是对的，但**报告不得写成"与协议一致"**，偏差在固件侧。
   协议修订项：见 §5.9。

9. **协议真空清单（跨仓库一致性成本，建议并入 v1.3.1 增补）**：以下固件行为协议未写明，
   上位机只能逐条对表发现，且多数是"静默生效"：

   | 行为 | 固件实际 | 协议 |
   | :--- | :--- | :--- |
   | 底盘速度越界 | 钳到 `CHASSIS_V_MAX_MMS`=400，静默回 0 | 未写上限，**响应无回写字段** |
   | 底盘直线速度低于 `CMOTION_MIN_V`=30 | 抬到 30 | 未写 |
   | 底盘转向角速度低于 `CMOTION_MIN_W`=5 / 高于 `CHASSIS_W_MAX_DPS`=90 | 钳位 | 未写 |
   | `0x34` 的 `speed` 单位 | **随 mode 变**：mode 1 = mm/s，mode 2 = **deg/s** | 未规定单位 |
   | `0x34` 的 `value` 单位 | mode 1 = mm，mode 2 = deg | 未规定单位 |
   | `timeout_ms == 0` | **自动估算** `(|target|/|speed|)*2+2s`，上限 60 s | 未写 |
   | mode 编号 | **每条命令各自定义**（`0x32` mode 2 = 位置，`0x34` mode 2 = 转向） | 未说明不可移植 |
   | 升降零点 | 上电位置即零点（`LIFT_ZERO_AT_POWERUP=1`）；btdbg 路径不回零 | 未写 |

## 6. 关键约束（后续改动勿破坏）

* `User/Device/Tool/BtDbg/btdbg_core/` 零 HAL、无 `#if DEBUG_VISION_ENABLE`。
* 除 `HELLO` 响应外全部 v1.2 金样逐字节不变；`HELLO` 仅 `proto_ver` 2 字节 0x0100→0x0103。
* `Match`/比赛固件禁止任何调试分层与蓝牙（`debug_config.h` `#error` 双保险）。
* 有线上位机与蓝牙不得同时占用 USART1。
