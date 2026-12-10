/**
 * @file    debug_serial_gate.h
 * @brief   台架调试用的串口启动/中止门控(USART1 单字节命令)
 *
 * @note    台架车没有实体启动键, 只能用调试串口代替"人工确认"。这里把
 *          "中断收字节"和"主循环判定"分开, 判定逻辑是纯函数式的, 便于宿主回归:
 *              "GO" = 启动(只在调用方允许时才有效), 两字节必须连续
 *              R    = 重新武装(只在终态时有效)
 *              其它可打印字节 = 立即中止
 *          CR/LF/空格/NUL 一律忽略, 因为串口助手常自动追加行结束符。
 *
 * @warning 两字节令牌只降低"杂散字节/单键连发"误触发的概率, **不是身份认证**。
 *          任何接在这条串口上的设备仍然可以主动发送 GO。真正的防护是保持
 *          USART1 为台架专用链路(拔掉蓝牙等外部发送端)并保证可立即断电。
 */

#ifndef __DEBUG_SERIAL_GATE_H__
#define __DEBUG_SERIAL_GATE_H__

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SG_CAPACITY   16U
#define SG_MASK       (SG_CAPACITY - 1U)

#define SG_EVENT_START  0x01U
#define SG_EVENT_ABORT  0x02U
#define SG_EVENT_REARM  0x04U

typedef struct
{
    volatile uint8_t data[SG_CAPACITY];
    volatile uint8_t head;
    volatile uint8_t tail;
    volatile uint8_t overflow;
    volatile uint8_t abort_latched;
    uint8_t          token_seen;   /* 已收到 'G', 正在等 'O' */
} SerialGate;

void SerialGate_Reset(SerialGate *gate);

/**
  * @brief  中断上下文: 把本次收到的字节压入环形缓冲
  * @note   缓冲满时只置 overflow, 不覆盖旧数据; 溢出会在 Poll 里变成中止
  */
void SerialGate_Push(SerialGate *gate, const uint8_t *data, uint16_t size);

/** @brief 中断上下文: 串口错误(噪声/溢出)也按中止处理 */
void SerialGate_SetAbort(SerialGate *gate);

/**
  * @brief  主循环: 取出字节并翻译成事件
  * @param  allow_start 非 0 表示此刻 'G' 有意义(已武装)
  * @param  allow_rearm 非 0 表示此刻 'R' 有意义(已进终态)
  * @retval SG_EVENT_* 位或, 取走后清空
  */
uint8_t SerialGate_Poll(SerialGate *gate, uint8_t allow_start, uint8_t allow_rearm);

/** @brief 中止是否已被锁存(供 estop 回调查询) */
uint8_t SerialGate_Aborted(const SerialGate *gate);

#ifdef __cplusplus
}
#endif

#endif /* __DEBUG_SERIAL_GATE_H__ */
