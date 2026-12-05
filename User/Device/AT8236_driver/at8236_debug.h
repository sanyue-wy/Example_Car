#ifndef __AT8236_DEBUG_H__
#define __AT8236_DEBUG_H__

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>
#include "debug_config.h"

/**
 * AT8236 四路电机驱动板自检(电机会转! 先架空车轮)
 *
 * 启用方法(二选一):
 *   1. 在 User/APP/debug_config.h 中加入
 *        #define at8236_debug 1
 *      并在 User/APP/debug.c 的 debug_init/debug_run 中分别调用
 *        AT8236_Debug_Init();
 *        AT8236_Debug_Run(now);
 *   2. 编译选项里加 -Dat8236_debug=1, 同样需要自行调用上面两个函数。
 *
 * 与 bt_vision_debug 互斥: 两者都占用 USART2。
 * 本工程 USART2(PA2/PA3) 必须先在 CubeMX 中打开 USART2_RX DMA(DMA1 Ch6);
 * TX 走中断发送, 不需要 TX DMA。缺 RX DMA 时 drv_uart 退回中断接收,
 * 帧边界在高负载下更容易粘连, 自检会在第一步提示。
 */
#ifndef at8236_debug
#define at8236_debug 0
#endif

#if at8236_debug == 1
void AT8236_Debug_Init(void);
void AT8236_Debug_Run(uint32_t now);
#else
static inline void AT8236_Debug_Init(void) {}
static inline void AT8236_Debug_Run(uint32_t now) { (void)now; }
#endif

#ifdef __cplusplus
}
#endif

#endif /* __AT8236_DEBUG_H__ */
