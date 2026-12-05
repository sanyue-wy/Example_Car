/*
 * port_example_car.h - Example_Car 对 btdbg v1.3 核心的移植层契约
 *
 * 只暴露业务层调用的稳定接口; 内部 HalOps/AppHooks 实现细节不外泄.
 * 本头文件是 Lead 在 Wave 0 锁定的公共契约, Teammate-3 负责实现 .c.
 * 零 STM32 HAL 依赖 (实现文件才 include HAL).
 */
#ifndef PORT_EXAMPLE_CAR_H
#define PORT_EXAMPLE_CAR_H

#include <stdint.h>
#include <stdbool.h>
#include "btdbg_core.h"

#ifdef __cplusplus
extern "C" {
#endif

/** 初始化: 必须在 USART1 (MX_USART1_UART_Init) 之后调用. */
void PortExampleCar_Init(void);

/** 主循环周期调用: 排空核心环 / 上报遥测 / 跑业务看门狗. */
void PortExampleCar_Run(uint32_t now);

/** 本地物理急停 (PB12, 调试态运行中): 由 app.c 边沿去抖触发, 推 STATE(IDLE, 0x08). */
void PortExampleCar_LocalEstop(void);

/** 业务层告知: 运动结束 -> 解除看门狗武装 (等价 BtDbg_NotifyMotionDone). */
void PortExampleCar_NotifyMotionDone(void);

/** 故障上报入口 (FAULT 0x10/0x11/0x12). */
void PortExampleCar_ReportFault(uint8_t reason);

/** 最近一次 0x32 的目标电机/模式/目标值 (0x11 波形通道跟随它).
 *  id 返回 0xFF 表示还没收到过 0x32. 任一指针可传 NULL. */
void PortExampleCar_GetLastMotorCmd(uint8_t *id, uint8_t *mode, float *target);

/** 0x32 单轮测试进行中? Chassis_Task 必须继续运行, 仅外控门控抑制普通输出。 */
bool PortExampleCar_SingleWheelActive(void);

#ifdef __cplusplus
}
#endif

#endif /* PORT_EXAMPLE_CAR_H */
