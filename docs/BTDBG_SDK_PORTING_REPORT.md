# btdbg v1.3 SDK 移植报告（Example_Car）

> 真值源：`docs/protocol-v1.3.md`（首行 marker `> btdbg-proto: 0x0103; estop: 0x31; local_estop_reason: 0x08`）
> 交付标签：`btdbg-sdk-ready`（`source_sha == btdbg-sdk-ready^`）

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

## 2. 架构

* `User/Tool/btdbg_core/`：零 STM32 依赖协议核心（`btdbg_cobs` / `btdbg_crc16` /
  `btdbg_proto.h` / `btdbg_core.c`），无任何 HAL/业务头、无 `#if DEBUG_VISION_ENABLE`。
* `User/Tool/port_example_car.c`：`BtDbg_HalOps_t`（USART1 异步整帧发送 + `HAL_GetTick`
  + 临界区）+ `BtDbg_AppHooks_t`（0x31..0x34）。
* `User/Middleware/Driver/UART/drv_uart.*`：USART1 整帧异步发送环（1024 B，`HAL_UART_Transmit_IT`）
  + 文本/二进制互斥。
* `User/APP/debug_vision.*`：薄适配层（遥测 0x10/0x11/0x12）。
* 裁剪：`btdbg` 调用方（`app.c` / `drv_uart.c` / `port_example_car.c` / `debug_vision.c`）
  统一包裹 `#if (DEBUG_VISION_ENABLE == 1)`，靠 `-ffunction-sections -fdata-sections
  -Wl,--gc-sections` 自动裁剪。

## 3. 电气铁律

**有线 USB-TTL 与蓝牙模块二选一接 USART1(PA9/PA10)，同一时刻只允许连接其中一个**
（防双 TX 争抢 PA10 RX）。USART1 未配 DMA，**仅 TXE/TC 中断发送，严禁启用 DMA**。

## 4. 门禁结果（已在 `btdbg-sdk-ready` 树上复跑通过）

| 门禁 | 结果 |
| :--- | :--- |
| 宿主 `gcc -Wall -Wextra -Werror -std=c99` `test_btdbg_core_golden.c` | ALL PASS (16 goldens) |
| 宿主 `test_port_example_car.c` | ALL PASS (hooks/range/estop/fault) |
| 构建 `Debug` / `Release` / `Match` | 全部 0 error |
| `arm-none-eabi-nm build/Match/Example_Car.elf \| grep -i btdbg` | **空** ✔ |
| 护栏负面测试：`Match` + `-DBTDBG_FORCE_VISION=1` | 编译失败且命中 `DEBUG_VISION_ENABLE must be 0 in RUN_MATCH` ✔ |
| `Debug` 镜像无 weak 桩 | ✔（`wave0_weak_stubs.c` 已删除） |

体积（字节）：

| Preset | text | data | bss | FLASH | RAM | 上限 |
| :--- | ---: | ---: | ---: | ---: | ---: | :--- |
| Debug | 51568 | 532 | 7364 | 52100 (79.5%) | 7896 (38.6%) | ≤64K / ≤20K |
| Release | 44800 | 532 | 7364 | 45332 (69.2%) | 7896 (38.6%) | ✔ |
| Match | 50552 | 472 | 5520 | 51024 (77.9%) | 5992 (29.3%) | ✔ |

> 注：Wave 0 基线（`473d43c`）Debug 为 FLASH 56832 / RAM 4728，但基线当时 `test_4_debug=1`；
> 本轮把默认改为 0（比赛干净态），故体积不可直接相减。

## 5. 已知偏差与未决项（需人工/上位机侧确认）

1. **参数表未对齐 `protocol-v1.3.md` §5**：§5 规定 15 项（`LIFT_POS_KP/KI/KD`、`LIFT_SPD_KP/KI/KD`、
   `HEADING_KP`、`CHASSIS_V_MAX`、`CHASSIS_ACC`、`WHEEL_DIA_MM`、`ENC_CPR`、`FB_GUARD_EN`、
   `INV_MASK`、`WHEEL_MAP_ID`、`BUCKET_ZERO`）；当前 `params_example_car.c` 为 17 项且 ID 不同
   （`LIFT_KP`、`GEAR_RATIO`、`SERVO_MIN/MAX_DEG` 等）。**上位机参数面板会按 ID 匹配，必须对齐。**
2. `0x32` 单轮语义：无 per-logical-wheel API，经 AT8236 板对象按 `CHASSIS_WHEEL_MAP` 单通道下发，
   其余通道置 0（单电机测试语义）。`motor_id=4`（升降）`mode=1/3` 无业务接口 → 回 `2`。
3. `0x33` `duration_ms` 不阻塞，平滑插值交由 Bucket 模块；`clamped_deg` 按 `SERVO_MIN/MAX_DEG` 钳位。
4. `save_param` 一律回 `3`（未接 pset flash 持久化）。
5. 遥测 `0x11.output_pct`、`0x12.servo_tgt` 缺直读接口，暂发 0 / 当前角。
6. `User/APP/debug.c` 仍保留 8 套冗余分层 `#if/#elif`（提示词建议删至 `test_4_debug` +
   `single_motor_debug` 兜底）——**未执行**，非门禁项，留待后续。
7. **安全性（自动评审留档）**：`0x32/0x33/0x34` 动作回调**无本地"已启动"授权门**，
   PC 端可远程驱动执行器。缓解：整条通道仅在 `DEBUG_VISION_ENABLE==1` 编译，而 `RUN_MATCH`
   下该宏被 `#error` 强制为 0，故任何上场固件都不含本通道；且与 v1.2 远程动作模型一致。
   若需"先按 PB12 启动才接受动作指令"，可在 `port_example_car.c` 的动作回调前置
   `App_IsStarted()` 门（**未实现，需人工决策**）。

## 6. 关键约束（后续改动勿破坏）

* `User/Tool/btdbg_core/` 零 HAL、无 `#if DEBUG_VISION_ENABLE`。
* 除 `HELLO` 响应外全部 v1.2 金样逐字节不变；`HELLO` 仅 `proto_ver` 2 字节 0x0100→0x0103。
* `Match`/比赛固件禁止任何调试分层与蓝牙（`debug_config.h` `#error` 双保险）。
* 有线上位机与蓝牙不得同时占用 USART1。
