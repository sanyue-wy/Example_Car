# btdbg v1.3 移植指南 (Example_Car) — README_PORTING

本文件说明如何把 `btdbg_core` (协议 0x0103, 唯一字节真相源 `docs/protocol-v1.3.md`)
接到一块新板子上。Example_Car 的参考实现见 `User/Device/Tool/BtDbg/port_example_car.{h,c}`。

---

## 0. 电气铁律 (必读, 违反必炸)

> **USART1 (PA9 = TX, PA10 = RX) 同一时刻只允许接一个对端:**
> **要么有线 USB-TTL, 要么蓝牙模块 (HC-05/BT24 等) —— 不可同时接。**

原因: 有线 USB-TTL 的 TX 与蓝牙模块的 TX 都会接到 MCU 的 PA10(RX)。
两个 TX 同时驱动同一根线, 会出现电平争抢 (一个推高、一个拉低), 轻则丢帧,
重则长期对灌电流损坏 IO/模块。

- 蓝牙与有线**二选一**; 切换方式: 拔掉其中一个, 插上另一个 (整机上电后再连)。
- 使用 ble 前先确认模块波特率 = MCU 的 `UART_DEBUG_BAUD` (见 `usart.c`); DX-BT24
  出厂 9600, 必须先用 AT 指令改到 115200 (AT 模式需断电重启且未被连接)。
- USART1 与"文本打印"共用: `DEBUG_VISION_ENABLE==1` 时全工程关闭文本打印,
  该口只跑 btdbg 的 COBS 二进制帧; 关闭可视化后才用串口助手看文本。
- 比赛 (`RUN_MODE==RUN_MATCH`) 时必须拔掉蓝牙模块 (`debug_config.h` 会 `#error` 兜底)。

---

## 1. 接入三步

### 1.1 提供 `BtDbg_HalOps_t` (运行环境)
后端必须提供 3 个函数指针:

| 字段 | 语义 | Example_Car |
| :-- | :-- | :-- |
| `write_frame_async(frame,len,is_priority)` | 整帧异步入队 (ISR 安全), 返回 false = 队列满/丢弃 (核心累加 tx_drops); `is_priority=true` = ACK/CMD_STATE | `DrvUart1_WriteFrameAsync` (Teammate-2) |
| `get_tick_ms()` | 单调递增毫秒 | `HAL_GetTick` |
| `enter_critical()` / `exit_critical(state)` | 可选临界区, **可为 NULL** | `NULL` |

> 关键: `write_frame_async` 必须**非阻塞**。禁止在回调里 `HAL_Delay` / 忙等发送。

### 1.2 提供 `BtDbg_AppHooks_t` (业务动作)
| 回调 | 命令 | 说明 |
| :-- | :-- | :-- |
| `on_estop()` | 0x31 | 幂等急停: hold 底盘 + 停升降 + 舵机 hold + 解除 wdg_armed |
| `on_motor_ctrl(id,mode,target,timeout_ms)` | 0x32 | 越界回 1, 未支持模式回 2 |
| `on_servo_ctrl(id,deg,dur,*clamped)` | 0x33 | 钳位后回填 `*clamped_deg` |
| `on_chassis_move(mode,value,speed,timeout_ms)` | 0x34 | 差速底盘接到 `mode=3(横移)` 回 1 |

`device_model` (≤32 ASCII) 与 `caps_mask` (只声明 bit3..6) 一并填入;
bit0..2 (`CAP_ESTOP/MOTOR/SERVO`) 由核心按回调是否非 NULL **自动推导**。

### 1.3 提供参数表并初始化
```c
btdbg_param_t table[] = { BTDBG_PARAM("ID", var, BTDBG_F32, BTDBG_RAM, BTDBG_W_ANY, min, max), ... };

BtDbg_Config_t cfg = {0};
cfg.hal = &hal; cfg.app = &hooks;
cfg.params = table; cfg.param_count = N;
cfg.save_param = my_save;      /* 可选; 不可持久化项须回 3 (NotPersistable) */
cfg.watchdog_ms = 1500;
BtDbg_Init(&cfg);
```

### 1.4 挂串口
- **接收**: USART1 空闲中断里逐字节 `BtDbg_RxByte(b)` (单生产者无锁, ISR 安全)。
  Example_Car 由 `PortExampleCar_Init()` 把 `uart1_port.on_rx` 指向 `PortExampleCar_RxBytes`。
- **发送**: 只经 `hal.write_frame_async`, 不要自己碰 USART1 TX 寄存器。
- **主循环**: 每圈调 `BtDbg_Poll()`; 需遥测时 `if (BtDbg_TelemetryDue(ch)) BtDbg_SendTelemetry(...)`。

---

## 2. 裁剪与编译开关

- `btdbg_core/` **零 STM32 依赖**, 严禁 `#include` HAL / main.h, 严禁在其中包
  `#if DEBUG_VISION_ENABLE`。裁剪由调用方在 `port_example_car.c` / `debug_vision.c`
  侧包裹, 配合 `-ffunction-sections -fdata-sections -Wl,--gc-sections` 自动丢弃。
- Example_Car: 核心接入整体包在 `#if (DEBUG_VISION_ENABLE == 1)` 内;
  本地急停 / 故障上报 / `NotifyMotionDone` **始终编译** (强符号覆盖 `wave0_weak_stubs.c`),
  且核心未初始化时只做硬件停机, 不触碰协议栈 —— 保证 `RUN_DEBUG` 下物理急停永远有效。
- 弱桩 (`User/Device/Tool/BtDbg/wave0_weak_stubs.c`) 由 Lead 在 Wave2 门禁通过后删除。

---

## 3. 上线前自检清单

1. `cmake --preset Debug && cmake --build --preset Debug` 零警告零错误。
2. 上位机 HELLO: 收 `proto_ver=0x0103`、`caps=0x4F` (Example_Car, 无陀螺仪)、
   `device_model="example_car_warman39"`。
3. `PING` (0x02) RTT 正常; `GET/LIST` 能列出参数表 (≥15 项)。
4. `SAVE` (0x13) 命中 `WHEEL_MAP_ID` 回 3 (NotPersistable)。
5. 动作: 0x31 急停推 `STATE(IDLE, 0x02)`; 本地 PB12 急停推 `STATE(IDLE, 0x08)`;
   故障 `ReportFault(0x10/0x11/0x12)` 推 `STATE(FAULT, reason)`。
6. 断链 1500ms: 看门狗自动 `on_estop()` 并推 `STATE(IDLE, 0x07)`。
7. 遥测三通道 0x10/0x11/0x12 按 `CMD_REPORT_RATE` 频率上报, 大计数取模 2^24。
