/**
 * @file    fault_dump.c
 * @brief   HardFault 现场导出 + 复位原因打印
 *
 * @note    1. HardFault 发生时中断/发送环/DMA 都可能已经不可用, 因此这里
 *             直接轮询 USART1->SR 的 TXE 再写 DR, 只做"尽力而为"输出,
 *             每字节都有超时上限, 不会因为串口没接而永久卡在等待里。
 *          2. 不在这里喂/启动看门狗。台架探针期间 MCU 复位会打断
 *             "$pwm:0 停车帧" 的发送, 驱动板会继续执行最后一条速度指令,
 *             物理断电仍然是唯一的兜底手段。
 */

#include "fault_dump.h"
#include "main.h"
#include "app_log.h"

#include <stdint.h>

/* 单字节最多等这么多次 TXE 轮询; 串口未接/TXE 不来时直接放弃该字节 */
#define FAULT_TX_GUARD   200000U

static void Fault_PutC(char c)
{
    uint32_t guard = FAULT_TX_GUARD;

    while (((USART1->SR & USART_SR_TXE) == 0U) && (guard != 0U))
    {
        guard--;
    }
    if (guard != 0U)
    {
        USART1->DR = (uint16_t)(uint8_t)c;
    }
}

static void Fault_Puts(const char *s)
{
    while ((s != NULL) && (*s != '\0'))
    {
        Fault_PutC(*s);
        s++;
    }
}

static void Fault_PutHex32(uint32_t value)
{
    static const char hex[] = "0123456789ABCDEF";
    Fault_Puts("0x");
    for (int8_t shift = 28; shift >= 0; shift -= 4)
    {
        Fault_PutC(hex[(value >> (uint32_t)shift) & 0x0FU]);
    }
}

/**
  * @brief  HardFault C 层现场报告, 由下面的 naked 入口把栈帧传进来
  * @param  frame      异常压栈的 8 个字: R0 R1 R2 R3 R12 LR PC xPSR
  * @param  exc_return 进入异常时的 EXC_RETURN(LR), bit2 区分 MSP/PSP
  */
__attribute__((used)) void Fault_Report(uint32_t *frame, uint32_t exc_return)
{
    uint32_t cfsr  = SCB->CFSR;
    uint32_t hfsr  = SCB->HFSR;
    uint32_t mmfar = SCB->MMFAR;
    uint32_t bfar  = SCB->BFAR;

    Fault_Puts("\r\n!!! HARDFAULT !!!\r\n");
    Fault_Puts("EXC_RETURN=");
    Fault_PutHex32(exc_return);
    Fault_Puts((exc_return & 0x4U) != 0U ? " (PSP)\r\n" : " (MSP)\r\n");

    if (frame != NULL)
    {
        Fault_Puts("R0=");
        Fault_PutHex32(frame[0]);
        Fault_Puts(" R1=");
        Fault_PutHex32(frame[1]);
        Fault_Puts(" R2=");
        Fault_PutHex32(frame[2]);
        Fault_Puts(" R3=");
        Fault_PutHex32(frame[3]);
        Fault_Puts("\r\nR12=");
        Fault_PutHex32(frame[4]);
        Fault_Puts(" LR=");
        Fault_PutHex32(frame[5]);
        Fault_Puts(" PC=");
        Fault_PutHex32(frame[6]);
        Fault_Puts(" xPSR=");
        Fault_PutHex32(frame[7]);
        Fault_Puts("\r\n");
    }

    Fault_Puts("CFSR=");
    Fault_PutHex32(cfsr);
    Fault_Puts(" HFSR=");
    Fault_PutHex32(hfsr);
    Fault_Puts("\r\nMMFAR=");
    Fault_PutHex32(mmfar);
    Fault_Puts(" BFAR=");
    Fault_PutHex32(bfar);
    Fault_Puts("\r\n");

    /* 常见原因速查: bit1 精确总线错误 -> 访问了非法/未对齐地址;
       bit0 取指错误 -> PC 跑飞; bit25 除零; bit24 非对齐访问。
       栈溢出通常表现为 CFSR/MMFAR 指向 RAM 低地址或 LR/PC 落在数据区。 */
    Fault_Puts("HALT: motor power off, then read PC/LR above\r\n");

    while (1)
    {
        /* 停住并保持现场; PC13 心跳随之停止, 现场据此判断固件已死 */
    }
}

/**
  * @brief  HardFault 入口: 取 MSP/PSP 上的异常栈帧后转交 C 层
  */
__attribute__((naked)) void HardFault_Handler(void)
{
    __asm volatile
    (
        "tst   lr, #4              \n"
        "ite eq                    \n"
        "mrseq r0, msp             \n"
        "mrsne r0, psp             \n"
        "mov   r1, lr              \n"
        "b     Fault_Report        \n"
    );
}

void Fault_ReportResetCause(void)
{
    uint32_t csr = RCC->CSR;

    AppLog_Printf("[boot] reset: pin=%u por=%u sft=%u iwdg=%u wwdg=%u lpwr=%u\r\n",
                  (unsigned)((csr & RCC_CSR_PINRSTF) != 0U),
                  (unsigned)((csr & RCC_CSR_PORRSTF) != 0U),
                  (unsigned)((csr & RCC_CSR_SFTRSTF) != 0U),
                  (unsigned)((csr & RCC_CSR_IWDGRSTF) != 0U),
                  (unsigned)((csr & RCC_CSR_WWDGRSTF) != 0U),
                  (unsigned)((csr & RCC_CSR_LPWRRSTF) != 0U));

    RCC->CSR |= RCC_CSR_RMVF;
}
