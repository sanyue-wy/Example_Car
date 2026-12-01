/*
 * wave0_weak_stubs.c - Wave 0 跨 worktree 调用的 __attribute__((weak)) 桩
 *
 * 目的: 在 Wave 1 三名 Teammate 各自只实现自己那份文件期间, 保证仓库仍可链接.
 * 每名 Teammate 在自己的 worktree 内提供同名"强"实现, 链接时强符号覆盖本文件.
 * 本文件在 Wave 2 门禁通过后由 Lead 删除.
 *
 * 规则: 本文件绝不与任何强实现放在同一编译单元.
 */
#include "btdbg_core.h"
#include "port_example_car.h"

#if defined(__GNUC__)
#define BTDBG_WEAK  __attribute__((weak))
#else
#define BTDBG_WEAK
#endif

/* ---- 核心库对外查询接口 (Teammate-1 提供强实现) ---- */
BTDBG_WEAK bool     BtDbg_IsSessionActive(void)   { return false; }
BTDBG_WEAK bool     BtDbg_IsWatchdogArmed(void)   { return false; }
BTDBG_WEAK uint32_t BtDbg_GetTxDrops(void)        { return 0u; }
BTDBG_WEAK void     BtDbg_NotifyMotionDone(void)  { }

/* ---- USART1 整帧异步入队 (Teammate-2 提供强实现) ---- */
BTDBG_WEAK bool DrvUart1_WriteFrameAsync(const uint8_t *frame, uint16_t len, bool is_priority)
{
    (void)frame; (void)len; (void)is_priority;
    return false;
}

/* ---- 本地物理急停 (Teammate-3 提供强实现) ---- */
BTDBG_WEAK void PortExampleCar_LocalEstop(void) { }
