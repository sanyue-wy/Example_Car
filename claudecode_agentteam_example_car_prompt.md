# Example_Car 仓库独立执行提示词（Claude Code Agent Team · 终版）

> **放置位置**：直接放入 [`sanyue-wy/Example_Car`](https://github.com/sanyue-wy/Example_Car)（基线 `473d43c`）仓库根目录，投喂给本仓库的 Claude Code **Team Lead（主代理）**。**不要求与上位机仓库在同一父目录下。**
>
> **工作区隔离铁律**：Wave 1 每位 Teammate 必须运行在 `/tmp` 下的独立 `git worktree`（`git worktree add /tmp/wt-example-car-<role> -b wave1/<role>`，不污染仓库父目录），提交时只允许 `git add <自己独占路径>`（严禁 `git add -A` 或 `git add .`）；Wave 2 必须按 **`git merge --no-ff` → 全量门禁通过 → 再 `git worktree remove`** 顺序执行。
>
> **前置强制校验**：Lead 第 1 步必须校验本仓库 `docs/protocol-v1.3.md` 存在且首行精确匹配 `> btdbg-proto: 0x0103; estop: 0x31; local_estop_reason: 0x08`；**不满足立即报错终止，严禁编造协议或向人工提问。**

## 1. Team Lead 编排指令与全局红线

你是 `Example_Car` 的 **Team Lead**，负责 Wave 0 准备、Wave 1 并行派发 3 名 Teammate、Wave 2 合并集成与全量门禁，并在完成后输出给 `bt-debug-visualizer` 工作区的跨仓库交接命令。

### 全局红线（透传给所有 Teammate）
* **硬件串口与电气规则**：有线 USB-TTL 与蓝牙模块**二选一接 USART1（PA9/PA10），同一时刻只允许连接其中一个**（防双 TX 争抢 PA10 RX，同步写入 `README_PORTING.md` 与交付报告）；USART1 未配 DMA，**仅使用 TXE/TC 中断发送，严禁启用 DMA**；旧的 USART2 蓝牙实现（`bt_vision_debug.*`）由 Lead 在 Wave 2 删除。
* **核心库零业务头 + 链接器自动裁剪**：
  * `User/Tool/btdbg_core/` 严禁 `#include` 任何 STM32 HAL、`main.h`、`usart.h` 或业务头，**也严禁在 `btdbg_core/` 内包裹 `#if DEBUG_VISION_ENABLE`**；
  * 仅在 `port_example_car.c`、`debug_vision.c` 及调用方包裹 `#if (DEBUG_VISION_ENABLE == 1)`，依靠工具链已开启的 `-ffunction-sections -fdata-sections -Wl,--gc-sections` 自动裁剪；Wave 2 门禁必须使用 `Match` preset 构建并验证 **`arm-none-eabi-nm <Match>.elf | grep -i btdbg` 输出为空**（严禁 grep `.map`）。
* **重用而非重写（v1.2 金样兼容口径）**：先 `git mv` 现有零 HAL 的 `btdbg.c/.h` 到 `User/Tool/btdbg_core/` 再增量扩展：
  * **除 `HELLO` 响应外的全部 v1.2 金样逐字节不变**；
  * **`HELLO` 响应**：前 22 字节中除 `proto_ver`（2 字节，`0x0100 -> 0x0103`）外逐字节一致，且按 v1.2 解码规则（忽略尾部）解出完全相同的字段。
* **PB12 零冲突规则**：`app.c` 已持有 PB12 启动键及去抖（`START_KEY_DEBOUNCE_MS`），**严禁在 `port_example_car.c` 中重复读 PB12 GPIO**；`app.c:804` 启动后短路求值会跳过按键读取，因此在 `RUN_DEBUG` 下必须在 `app.c` 拆出纯边沿去抖函数并新增独立分支：当 `s_app.start_consumed != 0U || BtDbg_IsWatchdogArmed()` 时按下 PB12 触发 `PortExampleCar_LocalEstop()`（推 `reason=0x08`）；待启动状态仍是启动键；`RUN_MATCH` 下保持为比赛启动键。
* **非阻塞与资源红线**：所有 `on_*` 回调严禁 `HAL_Delay`；严禁删 [CMakeLists.txt](https://www.google.com/search?q=https://github.com/sanyue-wy/Example_Car/blob/master/CMakeLists.txt) 中 Debug `-Os` 覆盖；`at8236.c` 的 `stats` 保持 `volatile`；`Debug`/`Release`/`Match` 均不超 64 KB Flash / 20 KB RAM。

## 2. 互斥文件所有权矩阵（严禁越界写文件）

| 角色 | 独立 Worktree 路径与分支 | 独占可写文件/目录 | 轮次预算 |
| :--- | :--- | :--- | :--- |
| **Lead（Wave 0 & Wave 2）** | 本仓库主工作区 (`feat/btdbg-v13-sdk`) | `git mv` 迁移、`User/Tool/btdbg_core/btdbg_core.h`（契约）、过渡头 `btdbg.h`、`User/Tool/wave0_weak_stubs.c`（Wave 2 删除）、空占位文件、`CMakeLists.txt`、`CMakePresets.json`、`User/APP/app.h`、`User/APP/app.c`、`User/APP/debug.c`、`User/APP/debug_config.h`、`at8236_debug.h`、`chassis_debug.h`、`tests/host/fixtures_v12/*`、Wave 2 清理旧 `bt_vision_debug.*`/`params_car.*`、`docs/v13_golden_frames.json`（终版重导）、`docs/BTDBG_SDK_PORTING_REPORT.md` | ≤ 30 轮 |
| **Teammate-1：`sdk-core`** | `/tmp/wt-example-car-sdk-core` (`wave1/sdk-core`) | `User/Tool/btdbg_core/*`（除 Lead 锁定的契约签名外）、`tests/host/test_btdbg_core_golden.c` | ≤ 45 轮 |
| **Teammate-2：`uart-async`** | `/tmp/wt-example-car-uart-async` (`wave1/uart-async`) | `User/Middleware/Driver/UART/drv_uart.*`、`User/APP/app_log.*`、`Core/Src/usart.c`（仅 `USER CODE` 区） | ≤ 35 轮 |
| **Teammate-3：`car-port-params`** | `/tmp/wt-example-car-car-port` (`wave1/car-port`) | `User/Tool/port_example_car.*`、`User/Tool/params_example_car.*`、`User/APP/debug_vision.*`、`User/Tool/btdbg_core/README_PORTING.md`、`tests/host/stubs/*`、`tests/host/test_port_example_car.c`（仅停用旧文件，**不删除**） | ≤ 45 轮 |

## 3. 分波次执行计划

### Wave 0（Lead 串行准备，≤ 14 轮）
1. 执行前置强制校验；`git checkout -b feat/btdbg-v13-sdk`；
2. 记录基线 `Debug` 与 `Release` 的 `arm-none-eabi-size`（`.text` / `.data` / `.bss`，特别记录 20 KB RAM 余量）；
3. **在 `git mv` 之前就绪 v1.2 金样（不依赖相对父目录）**：
   * 若 `tests/host/fixtures_v12/v12_golden.json` 已由 `bt-debug-visualizer` 会话交接放入（含 `{name, fields, l2_hex, wire_hex}` 及可选 `golden_*.bin`），直接复用并核验非空；
   * 若尚未放入，**在 `git mv` 之前**从当前 `btdbg.c` 录制基线 v1.2 金样至 `tests/host/fixtures_v12/v12_golden.json`，并在最终报告中标注「未与上位机交叉验证」；
4. 单独提交 `git mv User/Device/Tool/bt_vision/btdbg.c User/Tool/btdbg_core/btdbg_core.c` 与 `btdbg.h -> btdbg_core.h`；
5. **锁定契约 + 独立文件 Weak 桩 + 占位文件**：
   * 在 `User/Tool/btdbg_core/` 留过渡头 `btdbg.h`：保留旧 `btdbg_cfg_t` 结构体与旧函数声明，仅用于保证旧调用方在 Wave 1 期间可编译（Wave 2 统一清理）；
   * 在 `CMakeLists.txt` 更新第 85–86、109 行路径，并预先列出全部计划新增 `.c` 文件名（先提交空占位文件）；
   * 在 `btdbg_core.h`、`drv_uart.h`、`port_example_car.h` 锁定公共契约，并将所有跨 worktree 调用的 **`__attribute__((weak))` 桩统一写入独立文件 `User/Tool/wave0_weak_stubs.c`**（绝不与强实现放同一编译单元）后提交：
     * `BtDbg_HalOps_t`（4 函数：`write_frame_async(frame, len, is_priority)`、`get_tick_ms()`、`enter_critical()`[可 NULL]、`exit_critical(state)`[可 NULL]）；
     * `BtDbg_AppHooks_t`（`device_model`、`caps_mask`、`on_estop`、`on_motor_ctrl`、`on_servo_ctrl`、`on_chassis_move`）；
     * `BtDbg_NotifyMotionDone(void)`、`BtDbg_GetTxDrops(void)`、`BtDbg_IsSessionActive(void)`、`BtDbg_IsWatchdogArmed(void)`；
     * `bool DrvUart1_WriteFrameAsync(const uint8_t *frame, uint16_t len, bool is_priority);`；
     * `void PortExampleCar_LocalEstop(void);`；
6. 创建 3 个独立 worktree：
   * `git worktree add /tmp/wt-example-car-sdk-core -b wave1/sdk-core`
   * `git worktree add /tmp/wt-example-car-uart-async -b wave1/uart-async`
   * `git worktree add /tmp/wt-example-car-car-port -b wave1/car-port`

### Wave 1（Lead 同时并行拉起 3 名 Teammate，各自仅在自己的 `/tmp` worktree 工作）

* **Teammate-1（`sdk-core`，目录 `/tmp/wt-example-car-sdk-core`）**：
  * 拆分 `btdbg_cobs.h/.c`、`btdbg_crc16.h/.c`、`btdbg_proto.h`、`btdbg_core.c`（零 STM32 依赖、不加 `#if DEBUG_VISION_ENABLE`）；
  * 对照 `docs/protocol-v1.3.md` 实现：`HELLO` 尾部追加 `caps(u32 BE) | model_len(u8) | device_model`（握手后置位 `BtDbg_IsSessionActive() == true`）；`caps` 裁剪（`bit0..2` 由回调推导、`bit3..6` 由 `caps_mask` 决定，注册 `on_chassis_move` 须 `bit3|bit4` 至少置一）；完整支持 v1.2 全部结果码（`0..9`，未注册回调回 `8`、越界回 `1`、不可持久化参数 `SAVE` 回 `3`）；
  * 实现看门狗状态机：**仅当 `0x32..0x34` 成功且产生运动（`mode != 0`）** 才置位 `wdg_armed`；任意合法入站帧喂狗；`ESTOP`、`mode == 0` 或 `BtDbg_NotifyMotionDone()` 解除 `wdg_armed`；1500 ms 超时调 `on_estop()` 推 `STATE(IDLE, 0x07)`；`write_frame_async` 返回 `false` 时累加 `tx_drops`；保持 `btdbg_poll()` `while` 排空 512 B 接收环；
  * 编写并运行 `tests/host/test_btdbg_core_golden.c`（宿主 `gcc -Wall -Wextra -Werror -std=c99`）：断言除 `HELLO` 响应外的全部 v1.2 金样逐字节不变；断言 `HELLO` 响应前 22 字节除 `proto_ver`（2 字节）外逐字节一致且按 v1.2 规则（忽略尾部）解出相同字段；实现满足 `docs/protocol-v1.3.md`「金样 Schema 与最低帧集要求」的导出模式（含 `FAULT` `0x10/0x11/0x12`）。

* **Teammate-2（`uart-async`，目录 `/tmp/wt-example-car-uart-async`）**：
  * 基于现有 `drv_uart.c` 的 `UART_Port` 与 **`HAL_UART_Transmit_IT`（仅 TXE/TC 中断，严禁启用 DMA）** 扩展 USART1 统一异步发送环（≥ `512 B`，整帧拷贝入队，关中断临界区保护：主循环写、TXE/TC 中断读）；为 `is_priority == true`（`ACK` / `CMD_STATE`）预留 **`128 B` 专用余量**，普通遥测空间 `< len + 128` 时返回 `false` 丢弃新遥测帧；
  * 改造 `drv_uart.c` 第 289 行 `100 ms` 阻塞 `printf`（`app_log.c` 走此路径）：全仓 USART1 输出收敛到同一发送环；**`BtDbg_IsSessionActive() == false` 时允许文本输出（保证 `test_4_debug` 打印），建立 `HELLO` 会话后自动禁用纯文本 `printf`**。

* **Teammate-3（`car-port-params`，目录 `/tmp/wt-example-car-car-port`）**：
  * 重构 `User/APP/debug_vision.c/.h`（整体包 `#if (DEBUG_VISION_ENABLE == 1)`，将 `DebugVision_Write` 切至 `DrvUart1_WriteFrameAsync()`）；停止引用旧 `bt_vision_debug.*` 与 `params_car.*`（**暂不删除，留给 Lead Wave 2 清理**）；
  * 实现 `User/Tool/port_example_car.c/.h`（整体包 `#if (DEBUG_VISION_ENABLE == 1)`）：注册 `device_model = "example_car_warman39"`、`caps_mask = 0x0000004F`；
    * `on_estop` 非阻塞实现：`Chassis_Hold()` + 定时状态机在 `100 ms / 200 ms` 由 `Chassis_Task` 补发 2 次 `$spd:0,0,0,0#` + 停升降 + 舵机 Hold + 推 `STATE(IDLE, 0x02)`；
    * `PortExampleCar_LocalEstop()`：复用同一非阻塞停机逻辑，推送 **`STATE(IDLE, reason=0x08)`**（不在本文件读 PB12 GPIO）；
    * `on_motor_ctrl`（逻辑轮 `0..3` 仅支持 `0/1/3`，`mode=2` 回 `1`；升降 `id=4` 支持 `0/1/2/3`，开环限幅 ±30% 且未回零仅许向下，堵转推 `FAULT 0x11`、软限位推 `FAULT 0x12`）；`on_servo_ctrl`（`id=0` 钳位）；`on_chassis_move`（差速 `mode=3` 回 `1`，`FB_GUARD_EN==1` 且 300 ms 无反馈急停推 `FAULT 0x10`）；所有遥测大计数值按模 `2^24` 上报，上报频率按 `CMD_REPORT_RATE (0x20)` 换算；动作到期或完成调 `BtDbg_NotifyMotionDone()`；
  * `params_example_car.c` 严格按 `docs/protocol-v1.3.md`「参数表」注册 **15 项**全 `mm / mm/s / mm/s²` 参数（无 `REPORT_HZ`）；**修改 `LIFT_POS_KI` / `LIFT_SPD_KI` 时自动清零对应 PID 积分项**；`INV_MASK`、`BUCKET_ZERO`、`WHEEL_MAP_ID` 为 `BTDBG_W_IDLE`，且 `WHEEL_MAP_ID` **不可持久化（`SAVE` 回 `3`）、切换后强制 `Chassis_Hold()`**；
  * 编写 `User/Tool/btdbg_core/README_PORTING.md`（写清 4 函数 `HalOps` 移植法与 USART1 二选一电气规则）与 `tests/host/stubs/*` + `tests/host/test_port_example_car.c`（只桩模块接口、不链接真实外设）。

### Wave 2（Lead 合并、集成、门禁、重导金样与跨工作区交接，≤ 20 轮）
1. 依次 `git merge --no-ff wave1/sdk-core`、`wave1/uart-async`、`wave1/car-port`（**暂不删除 worktree**）；
2. 统一集成与清理：
   * 删除 `User/Tool/wave0_weak_stubs.c` 与过渡头 `btdbg.h` 并从 `CMakeLists.txt` 移除；
   * **通过 CMake 缓存变量实现 `Match` preset 与护栏注入**：
     * 在 `CMakePresets.json` 新增 `Match` preset（继承 `Release`，设置 `cacheVariables: { "BTDBG_RUN_MODE": "RUN_MATCH" }`）；
     * 在 `CMakeLists.txt` 中增加：
       * `if(DEFINED BTDBG_RUN_MODE)` → `target_compile_definitions(... PRIVATE RUN_MODE=${BTDBG_RUN_MODE})`；
       * `if(BTDBG_FORCE_VISION)` → `target_compile_definitions(... PRIVATE DEBUG_VISION_ENABLE=1)`；
   * `User/APP/app.h` 给 `RUN_MODE` 加 `#ifndef ... #define ... #endif`；
   * `User/APP/debug_config.h`：保持 `#ifndef DEBUG_VISION_ENABLE`（`#if (RUN_MODE == RUN_DEBUG)` 默认 `1`，否则默认 `0`），并**显式新增 `#error` 护栏**：`#if (RUN_MODE == RUN_MATCH) && (DEBUG_VISION_ENABLE == 1)` → `#error "DEBUG_VISION_ENABLE must be 0 in RUN_MATCH"`；
   * `User/APP/app.c` 拆出 PB12 纯边沿去抖检测函数供两处共用：保留待启动态启动分支，同时在 `RUN_DEBUG` 下新增独立分支——当 `s_app.start_consumed != 0U || BtDbg_IsWatchdogArmed()` 且检测到 PB12 按下时调用 `PortExampleCar_LocalEstop()`；
   * `User/APP/debug.c` 保留 `test_4_debug` 与 `single_motor_debug` 作 1 号车兜底，删除其余 8 套冗余 `#if/#elif`；
   * 删除旧 USART2 蓝牙 `bt_vision_debug.*` 与旧 `params_car.*`，清除 `at8236_debug.h`、`chassis_debug.h` 中的互斥 `#error`，更新 `CMakeLists.txt`；
3. **全量自动门禁（失败最多派对应 worktree 的 Teammate 修复 2 次）**：
   * 宿主 `gcc -Wall -Wextra -Werror -std=c99` 跑通 `test_btdbg_core_golden.c` 与 `test_port_example_car.c`；
   * 分别编译 `Debug`、`Release` 与新增的 **`Match`** preset，全部 0 error 无新增 warning；
   * 用 `arm-none-eabi-nm` 确认 `Debug` 镜像中无任何 weak 桩生效；
   * 执行 **`arm-none-eabi-nm <Match>.elf | grep -i btdbg` 输出必须为空**；
   * **护栏负面测试（期望编译失败，失败即通过）**：用 `Match` preset 额外传入 `-DBTDBG_FORCE_VISION=1` 配置编译，断言编译返回非 0 且报错命中 `DEBUG_VISION_ENABLE must be 0 in RUN_MATCH`；
   * 核对 Flash ≤ 64 KB、RAM ≤ 20 KB 并与 Wave 0 基线做精确字节增量对比；
4. **门禁全绿后清理 worktree、重导金样、打标并输出跨工作区交接命令**：
   * 执行 `git worktree remove` 清理 `/tmp/wt-example-car-*` 全部 3 个临时 worktree；
   * 提交全部代码改动，记录其 40 位 SHA 为 `<LAST_CODE_SHA>`；
   * **在 `<LAST_CODE_SHA>` 上重新编译并运行导出器生成 `docs/v13_golden_frames.json`**（填入 `source_tag = "btdbg-sdk-ready"`、`source_sha = <LAST_CODE_SHA>`，严禁仅改 SHA）；
   * 输出 `docs/BTDBG_SDK_PORTING_REPORT.md`（含 Flash/RAM 增量、USART1 二选一提醒、1 号车人工实车验收步骤，以及「上位机需同步清单」：`reason 0x08/0x10/0x11/0x12` 与 `0x10..0x12` 遥测通道）；
   * 单独提交 `docs/v13_golden_frames.json` 与报告，在该提交上打标签 **`btdbg-sdk-ready`**，并在终端最后输出相对路径及供人工复制的导出命令：`git show btdbg-sdk-ready:docs/protocol-v1.3.md` 与 `git show btdbg-sdk-ready:docs/v13_golden_frames.json`。
