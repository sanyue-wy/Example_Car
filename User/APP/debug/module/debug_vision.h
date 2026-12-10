/**
 * @file    debug_vision.h
 * @brief   蓝牙可视化调试服务 (btdbg v1.3 核心, 串口 USART1, 115200 8N1)
 *
 * @note    【本层职责 (Wave1 起)】debug_vision.c 只是"薄适配层":
 *            - 把旧的 USART2 / bt_vision_debug 接入替换为 USART1 + port_example_car;
 *            - DebugVision_* 转发到 PortExampleCar_* (移植层, 见 User/Device/Tool/BtDbg/);
 *            - 采集业务快照并上报 v1.3 遥测 (0x10/0x11/0x12).
 *          协议核心 (btdbg_core) 由 port_example_car.c 接入, 本层不直接调 btdbg.
 *
 * @note    【电气铁律】USART1 (PA9/PA10) 同一时刻只能接 **有线 USB-TTL** 或
 *          **蓝牙模块** 之一 —— 两者都往 PA10(TX->RX 方向) 推数据会互相争抢.
 *          详见 User/Device/Tool/BtDbg/btdbg_core/README_PORTING.md.
 *
 * @note    【比赛禁止】RUN_MODE==RUN_MATCH 且 DEBUG_VISION_ENABLE==1 会在
 *          debug_config.h 直接 #error; 比赛时物理上要拔掉蓝牙模块.
 */

#ifndef __DEBUG_VISION_H__
#define __DEBUG_VISION_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "debug_config.h"

#if (DEBUG_VISION_ENABLE == 1)

#include <stdint.h>

/**
 * @brief  故障原因码(供 App 安全监控调用 DebugVision_SetFault)
 */
#define DV_FAULT_NONE        0U
#define DV_FAULT_STALL       1U
#define DV_FAULT_LIFT_RANGE  2U
#define DV_FAULT_GEOFENCE    3U
#define DV_FAULT_NO_FEEDBACK 4U

/**
 * @brief  初始化(在 debug_init 末尾调用, USART1 已由 App_InitDrivers 打开)
 * @note   内部等价 PortExampleCar_Init(): 组 btdbg 配置 + BtDbg_Init + 挂 USART1 on_rx
 */
void DebugVision_Init(void);

/**
 * @brief  主循环每圈调用(非阻塞): 转发 PortExampleCar_Run
 */
void DebugVision_Loop(void);

/**
 * @brief  控制环(5ms 中断)里写遥测快照
 * @note   只写 volatile 字段, 不调用任何 btdbg 函数
 */
void DebugVision_Snapshot(void);

/**
 * @brief  上报故障(供 App 安全监控调用, 主循环上下文)
 * @param  reason  DV_FAULT_* -> 映射为 btdbg reason 0x10/0x11/0x12
 */
void DebugVision_SetFault(uint8_t reason);

#endif /* DEBUG_VISION_ENABLE == 1 */

#ifdef __cplusplus
}
#endif

#endif /* __DEBUG_VISION_H__ */
