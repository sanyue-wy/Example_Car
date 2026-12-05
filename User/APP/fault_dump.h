/**
 * @file    fault_dump.h
 * @brief   HardFault 现场导出 + 复位原因打印(台架定位"卡死"用)
 *
 * @note    Default_Handler 是 `b .` 死循环, 卡死后 PC13 心跳灯固定在
 *          "常亮"或"常灭", 终端也没有任何输出 —— 这正是现场看到的症状。
 *          本模块把 HardFault 的寄存器现场用 **USART1 轮询直写** 打出来,
 *          不依赖 HAL、发送环和中断(中断此时已不可靠)。
 */

#ifndef __FAULT_DUMP_H__
#define __FAULT_DUMP_H__

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief  打印本次上电的复位原因(上电/引脚/看门狗/软件复位), 并清标志
 * @note   必须在 USART1 初始化之后调用; 只读 RCC->CSR, 不改其它状态
 */
void Fault_ReportResetCause(void);

#ifdef __cplusplus
}
#endif

#endif /* __FAULT_DUMP_H__ */
