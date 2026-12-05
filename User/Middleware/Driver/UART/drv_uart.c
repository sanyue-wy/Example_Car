/**
 * @file    drv_uart.c
 * @brief   面向对象风格的 UART 驱动(实现层)
 *          参考 SCUT-Robotlab 与 USTC-RoboWalker 两份开源 UART 驱动改写
 * @version 1.0
 * @date    2026-09-25
 */

/* Includes ------------------------------------------------------------------*/
#include "drv_uart.h"
#include "debug_config.h"   /* DEBUG_VISION_ENABLE: 会话门控 & 符号裁剪 */
#include <stdio.h>
#include <stdarg.h>
#include <stdbool.h>

/* Private macros ------------------------------------------------------------*/

#define UART_PORT_MAX 4U /* 按实际用到的串口数增删(本工程 F103 只有 USART1/2/3) */

/* USART1 统一异步发送环(整帧入队, TXE/TC 中断出队, 严禁 DMA) */
#define UART1_TX_RING_SIZE   (DRV_UART_TX_RING_SIZE)
#define UART1_TX_RING_MASK   (UART1_TX_RING_SIZE - 1U)
#define UART1_TX_HDR         2U      /* 每帧 2B 小端长度头, 供中断切帧 */
#define UART1_TX_RESERVE     (DRV_UART_TX_RESERVE)
#define UART1_TX_MAX_FRAME   256U    /* 单帧上限(1 帧 <= 256B, 入环前校验) */

/* 会话门控: 仅在可视化通道打开时引用 btdbg 核心; 关闭时恒为"无会话".
   btdbg 调用方必须包裹 #if (DEBUG_VISION_ENABLE == 1), 否则会无条件拉入
   核心符号, 使 --gc-sections 无法裁剪 (见全局红线: Match 构建 nm 必须无 btdbg). */
#if (DEBUG_VISION_ENABLE == 1)
extern bool BtDbg_IsSessionActive(void);
static bool uart1_session_active(void) { return BtDbg_IsSessionActive(); }
#else
static bool uart1_session_active(void) { return false; }
#endif

/* Private types -------------------------------------------------------------*/

/**
  * @brief  USART1 异步发送环
  * @note   head 仅主循环在关中断临界区内推进(生产), tail 仅 TXE/TC 中断推进
  *         (消费); 每帧 = [len_lo][len_hi][payload...], 整帧拷贝入队。
  *         stage 为 HAL 中断发送的暂存缓冲, 借用它把环形缓冲里(可能回绕)
  *         的整帧线性化后再交给 HAL_UART_Transmit_IT。
  */
typedef struct
{
  uint8_t           buf[UART1_TX_RING_SIZE];
  volatile uint16_t head;    /* 生产指针(主循环写) */
  volatile uint16_t tail;    /* 消费指针(中断写) */
  volatile uint8_t  active;  /* 1: 有一帧正由 HAL 中断发送 */
  volatile uint8_t  ready;   /* 1: 环与 huart1 已就绪 */
  uint8_t           stage[UART1_TX_MAX_FRAME];
} UART1_TxRing_t;

/* Private variables ---------------------------------------------------------*/

/* USART1 发送环实例(静态分配, 无堆操作) */
static UART1_TxRing_t s_uart1_tx;


/**
  ******************************************************************************
  * 综合两份参考实现并做了如下取舍:
  * 1. 一个串口封装为一个 UART_PortObject 对象; 中断分发按"句柄 -> 对象 -> 回调",
  *    不再像参考实现那样写 8 段 if (Instance == USARTx) 分支链;
  * 2. 参考实现一用 realloc 动态扩展回调数组(堆 + 中断路径竞态),
  *    这里改为静态对象 + 固定容量注册表, 且"先登记、后启动接收";
  * 3. 接收回调修正了参考实现二的缺陷 —— 传给业务层的是本次实际收到的
  *    Size, 而不是缓冲区总长度; 参考实现一的 vsprintf 换成有界 vsnprintf;
  * 4. 增加错误回调: 串口噪声/溢出导致接收中断后自动清理并重新武装,
  *    两份参考在一次帧错误后接收就永久停摆;
  * 5. 参考实现二的 TIM 周期发送泛化为 SetPeriodicTx + UART_Port_Tick,
  *    与 drv_can 的 CAN_Bus_Tick 共用同一个定时器节拍即可。
  ******************************************************************************
  */

/* 对象注册表(静态分配, 无堆操作) */
static UART_PortObject *s_port_registry[UART_PORT_MAX];
static uint8_t s_port_count = 0;

/* 打印用共享缓冲: UART_Port_Printf 为阻塞发送, 不可在中断里调用。
   用 PRIMASK 保护的忙标志替代 RTOS 互斥量, 裸机/RTOS 工程都能编译 */
static char s_print_buf[128];
static volatile uint8_t s_print_busy = 0U;

/* USART1 对象实例 */
static uint8_t UART1_RxBuffer[128]; /* 按协议帧长调整 */

UART_PortObject uart1_port;

/* Private function declarations ---------------------------------------------*/

static UART_PortObject *UART_Port_FindByHandle(UART_HandleTypeDef *huart);
static HAL_StatusTypeDef UART_Port_StartReceive(UART_PortObject *port);
static uint8_t UART_PrintLock(void);
static void UART_PrintUnlock(void);
static void UART1_TxStartNext(void);
static bool UART1_TxRingPush(const uint8_t *frame, uint16_t len, bool is_priority);

/* Private functions ----------------------------------------------------------*/

/**
  * @brief  从发送环取出下一帧并启动 HAL 中断发送
  * @note   必须在关中断或中断上下文中调用; 环空时清 active 标志
  */
static void UART1_TxStartNext(void)
{
  uint16_t tail = s_uart1_tx.tail;
  uint16_t head = s_uart1_tx.head;
  uint16_t len;
  uint16_t p;
  uint16_t i;

  if (tail == head)
  {
    s_uart1_tx.active = 0U;     /* 环空: 传输空闲 */
    return;
  }

  len  = (uint16_t)s_uart1_tx.buf[tail];
  len |= (uint16_t)((uint16_t)s_uart1_tx.buf[(tail + 1U) & UART1_TX_RING_MASK] << 8);
  p    = (uint16_t)((tail + UART1_TX_HDR) & UART1_TX_RING_MASK);

  /* 把可能回绕的整帧线性化到 stage */
  for (i = 0U; i < len; i++)
  {
    s_uart1_tx.stage[i] = s_uart1_tx.buf[(p + i) & UART1_TX_RING_MASK];
  }
  s_uart1_tx.tail = (uint16_t)((p + len) & UART1_TX_RING_MASK);

  if (HAL_UART_Transmit_IT(&huart1, s_uart1_tx.stage, len) != HAL_OK)
  {
    s_uart1_tx.active = 0U;     /* 启动失败: 丢弃该帧, 不阻塞等待 */
    return;
  }
  s_uart1_tx.active = 1U;
}

/**
  * @brief  整帧入队(主循环生产; 关中断临界区保护 head/active)
  * @param  frame       帧首地址
  * @param  len         帧长
  * @param  is_priority priority 帧可占用 128B 专用余量
  * @retval true 已入队; false 参数非法或空间不足
  */
static bool UART1_TxRingPush(const uint8_t *frame, uint16_t len, bool is_priority)
{
  uint16_t need;
  uint32_t primask;
  uint16_t head;
  uint16_t tail;
  uint16_t used;
  uint16_t free_bytes;
  bool     ok = false;
  uint16_t i;

  if ((frame == NULL) || (len == 0U) || (len > UART1_TX_MAX_FRAME))
  {
    return false;
  }
  if (s_uart1_tx.ready == 0U)
  {
    return false;               /* 未就绪(USART1 未初始化) */
  }

  need = (uint16_t)(len + UART1_TX_HDR);

  primask = __get_PRIMASK();
  __disable_irq();              /* 临界区: 主循环写 / 中断读 head/tail */

  head       = s_uart1_tx.head;
  tail       = s_uart1_tx.tail;
  used       = (uint16_t)((head - tail) & UART1_TX_RING_MASK);
  free_bytes = (uint16_t)((UART1_TX_RING_SIZE - 1U) - used);

  /* 普通帧必须为 priority 预留 128B; priority 帧可占用预留区 */
  if (is_priority ? (free_bytes >= need)
                  : (free_bytes >= (uint16_t)(need + UART1_TX_RESERVE)))
  {
    s_uart1_tx.buf[head] = (uint8_t)(len & 0xFFU);
    s_uart1_tx.buf[(head + 1U) & UART1_TX_RING_MASK] = (uint8_t)(len >> 8);
    for (i = 0U; i < len; i++)
    {
      s_uart1_tx.buf[(head + UART1_TX_HDR + i) & UART1_TX_RING_MASK] = frame[i];
    }
    s_uart1_tx.head = (uint16_t)((head + need) & UART1_TX_RING_MASK);

    if (s_uart1_tx.active == 0U)
    {
      UART1_TxStartNext();      /* 空闲则立即启动; IRQ 仍关闭 */
    }
    ok = true;
  }

  __set_PRIMASK(primask);
  return ok;
}

/**
  * @brief  打印忙标志加锁(中断安全, 不依赖 RTOS)
  * @retval 1 获取成功; 0 已有其它上下文在打印
  */
static uint8_t UART_PrintLock(void)
{
  uint32_t primask = __get_PRIMASK();
  uint8_t locked = 0U;

  __disable_irq();
  if (s_print_busy == 0U)
  {
    s_print_busy = 1U;
    locked = 1U;
  }
  __set_PRIMASK(primask);
  return locked;
}

/**
  * @brief  释放打印忙标志
  */
static void UART_PrintUnlock(void)
{
  uint32_t primask = __get_PRIMASK();

  __disable_irq();
  s_print_busy = 0U;
  __set_PRIMASK(primask);
}

/**
  * @brief  按 HAL 句柄查找端口对象(中断分发用)
  * @retval 对象指针, 未登记返回 NULL
  */
static UART_PortObject *UART_Port_FindByHandle(UART_HandleTypeDef *huart)
{
  for (uint8_t i = 0; i < s_port_count; i++)
  {
    if (s_port_registry[i]->huart == huart)
    {
      return s_port_registry[i];
    }
  }
  return NULL;
}

/**
  * @brief  重新武装接收
  * @param  port 端口对象
  * @retval HAL 状态
  * @note   有 RX DMA 句柄就走 DMA(USART2 驱动板), 否则退回中断接收(USART1 未配 DMA);
  *         两种模式都由 HAL_UARTEx_RxEventCallback 回调, 上层无感。
  *         DMA 必须是 NORMAL 模式: 每次空闲/收满后由回调重新武装, 缓冲不会被改写
  */
static HAL_StatusTypeDef UART_Port_StartReceive(UART_PortObject *port)
{
  if (port->huart->hdmarx != NULL)
  {
    return HAL_UARTEx_ReceiveToIdle_DMA(port->huart, port->rx_buffer, port->rx_buffer_size);
  }
  return HAL_UARTEx_ReceiveToIdle_IT(port->huart, port->rx_buffer, port->rx_buffer_size);
}

/* Exported functions ---------------------------------------------------------*/

/**
  * @brief  UART1 驱动接入入口: 绑定 huart1 与 uart1_port 并启动空闲中断接收
  * @note   必须在 MX_USART1_UART_Init 之后调用
  * @retval 无(失败进入 Error_Handler)
  */
void Driver_UART1_Init(void)
{
  if (UART_Port_Init(&uart1_port, &huart1, "USART1", NULL, NULL,
                     UART1_RxBuffer, (uint16_t)sizeof(UART1_RxBuffer)) != 0)
  {
    Error_Handler();
  }

  /* 发送环就绪: huart1 已 MX_xxx_Init, 此后文本/二进制统一走该环 */
  s_uart1_tx.head   = 0U;
  s_uart1_tx.tail   = 0U;
  s_uart1_tx.active = 0U;
  s_uart1_tx.ready  = 1U;
}

/**
  * @brief  整帧异步入队(契约符号: 弱定义在 wave0_weak_stubs.c, 此处强实现)
  * @note   见 drv_uart.h; 主循环上下文调用
  */
bool DrvUart1_WriteFrameAsync(const uint8_t *frame, uint16_t len, bool is_priority)
{
  return UART1_TxRingPush(frame, len, is_priority);
}

/**
  * @brief  文本整段入队(带"会话互斥"门控)
  * @note   建立 HELLO 会话后禁用纯文本, 保证 USART1 只发 btdbg 二进制帧
  */
bool DrvUart1_WriteTextAsync(const uint8_t *text, uint16_t len)
{
  if (uart1_session_active())
  {
    return false;               /* 会话已建立: 文本输出关闭 */
  }
  return UART1_TxRingPush(text, len, false);
}

/**
  * @brief  初始化并接入一个 UART 端口
  * @param  port           端口对象实例, 由调用方静态分配
  * @param  huart          底层 HAL 句柄, 需已完成 MX_xxx_Init
  * @param  name           调试用名字
  * @param  on_rx          接收回调, 可为 NULL(收到数据只计数)
  * @param  rx_buffer      接收缓冲区, 由调用方持有
  * @param  rx_buffer_size 接收缓冲区长度
  * @retval 0 成功; 1 参数错误; 2 注册表已满; 3 启动接收失败
  * @note   启动接收放在登记之后, 中断一旦触发回调就能拿到完整对象
  */
uint8_t UART_Port_Init(UART_PortObject *port, UART_HandleTypeDef *huart, const char *name,
                       UART_RxCallback_t on_rx, UART_ErrorCallback_t on_error,
                       uint8_t *rx_buffer, uint16_t rx_buffer_size)
{
  uint8_t i;

  if (port == NULL || huart == NULL || rx_buffer == NULL || rx_buffer_size == 0U)
  {
    return 1;
  }

  /* 填充对象 */
  port->name = name;
  port->huart = huart;
  port->on_rx = on_rx;
  port->on_error = on_error;
  port->rx_buffer = rx_buffer;
  port->rx_buffer_size = rx_buffer_size;
  port->periodic_tx_data = NULL;
  port->periodic_tx_len = 0;
  port->stats.rx_count = 0;
  port->stats.rx_error = 0;
  port->stats.tx_count = 0;
  port->stats.tx_error = 0;
  port->stats.err_count = 0;

  /* 登记: 重复 Init 则原位更新, 否则追加 */
  for (i = 0; i < s_port_count; i++)
  {
    if (s_port_registry[i] == port)
    {
      break;
    }
  }
  if (i == s_port_count)
  {
    if (s_port_count >= UART_PORT_MAX)
    {
      return 2;
    }
    s_port_registry[s_port_count] = port;
    s_port_count++;
  }

  /* 启动接收: 配了 RX DMA 用 DMA, 否则用中断 + 空闲线检测 */
  if (UART_Port_StartReceive(port) != HAL_OK)
  {
    return 3;
  }

  return 0;
}

/**
  * @brief  异步发送一帧数据(USART1 走统一发送环; 其余端口用 TXE/TC 中断发送)
  * @note   USART2 只配了 RX DMA, TX 保持中断发送; 发送缓冲在 TC 前不可覆盖
  * @param  port   端口对象
  * @param  data   数据指针(USART1 入环即拷贝, 返回后可释放)
  * @param  length 长度
  * @retval 0 成功; 1 参数错误; 2 发送失败(环空间不足/上一帧未发完/外设异常)
  */
uint8_t UART_Port_Send(UART_PortObject *port, uint8_t *data, uint16_t length)
{
  HAL_StatusTypeDef status;
  uint32_t primask;

  if (port == NULL || port->huart == NULL || data == NULL || length == 0U)
  {
    return 1;
  }

  /* USART1 统一走发送环: 整帧拷贝, 非阻塞, 严禁 DMA */
  if (port == &uart1_port)
  {
    if (!DrvUart1_WriteFrameAsync(data, length, false))
    {
      port->stats.tx_error++;
      return 2;
    }
    port->stats.tx_count++;
    return 0;
  }

  /* 其余端口(USART2 驱动板): 检查与启动不可被另一发送者打断。
     缓冲须在 TC 完成前有效; 调用者负责保护自己的共享发送缓冲。 */
  primask = __get_PRIMASK();
  __disable_irq();
  if (port->huart->gState != HAL_UART_STATE_READY)
  {
    status = HAL_BUSY;
  }
  else
  {
    status = HAL_UART_Transmit_IT(port->huart, data, length);
  }
  __set_PRIMASK(primask);

  if (status != HAL_OK)
  {
    port->stats.tx_error++;
    return 2;
  }

  port->stats.tx_count++;
  return 0;
}

/**
  * @brief  查询上一次异步发送是否尚未完成
  * @param  port 端口对象
  * @retval 1 上一帧仍在发送(DMA/中断/移位中); 0 空闲或参数错误
  * @note   发送完成由 HAL 在 TC 中断里把 gState 恢复 READY, 判断可靠;
  *         用于"发帧前先确认缓冲区没有在途读取"的场景(如 vofa 组帧缓冲)
  */
uint8_t UART_Port_TxBusy(UART_PortObject *port)
{
  if (port == NULL || port->huart == NULL)
  {
    return 0;
  }
  if (port == &uart1_port)
  {
    return (port->huart->gState == HAL_UART_STATE_BUSY_TX) ? 1U : 0U;
  }
  return (port->huart->gState != HAL_UART_STATE_READY) ? 1U : 0U;
}

/**
  * @brief  阻塞格式化打印(仿照参考实现一的 UART_Print)
  * @param  port 端口对象(替代参考实现里的 PRINT_UART 全局宏)
  * @param  fmt  格式串, 换行需自行加 "\r\n"
  * @retval 已发送字符数; 参数错误、并发冲突或发送失败返回负值
  * @note   阻塞发送, 只能在主循环/线程上下文调用, 不要在中断里调用;
  *         静态缓冲不可重入, 忙标志基于 PRIMASK, 不依赖 RTOS;
  *         另一路正在打印时本路直接返回 -1(不排队、不阻塞)
  */
int UART_Port_Printf(UART_PortObject *port, const char *fmt, ...)
{
  va_list ap;
  int ret;

  if (port == NULL || port->huart == NULL || fmt == NULL)
  {
    return -1;
  }

  if (UART_PrintLock() == 0U)
  {
    return -1;
  }

  va_start(ap, fmt);
  ret = vsnprintf(s_print_buf, sizeof(s_print_buf), fmt, ap);
  va_end(ap);

  if (ret >= 0)
  {
    if ((size_t)ret >= sizeof(s_print_buf))
    {
      ret = (int)sizeof(s_print_buf) - 1; /* 超长截断 */
    }

    if (port == &uart1_port)
    {
      /* USART1: 整段文本整帧入发送环(非阻塞); HELLO 会话后自动禁用文本 */
      if (DrvUart1_WriteTextAsync((const uint8_t *)s_print_buf, (uint16_t)ret))
      {
        port->stats.tx_count++;
      }
      else
      {
        port->stats.tx_error++;
        ret = -1;
      }
    }
    else if (HAL_UART_Transmit(port->huart, (uint8_t *)s_print_buf, (uint16_t)ret, 100U) != HAL_OK)
    {
      port->stats.tx_error++;
      ret = -1;
    }
    else
    {
      port->stats.tx_count++;
    }
  }

  UART_PrintUnlock();

  return ret;
}

/**
  * @brief  配置端口的周期发送缓冲(仿照参考实现二的串口绘图帧)
  * @param  port   端口对象
  * @param  data   数据缓冲(调用方持有, 每个节拍都会被发送)
  * @param  length 长度; data 传 NULL 表示清除
  * @retval 无
  * @note   配合 UART_Port_Tick 使用; 上一帧 DMA 未发完时本拍跳过(计 tx_error)
  */
void UART_Port_SetPeriodicTx(UART_PortObject *port, uint8_t *data, uint16_t length)
{
  if (port == NULL)
  {
    return;
  }

  if (data == NULL || length == 0U)
  {
    port->periodic_tx_data = NULL;
    port->periodic_tx_len = 0;
    return;
  }

  port->periodic_tx_data = data;
  port->periodic_tx_len = length;
}

/**
  * @brief  UART 周期发送节拍, 与 CAN_Bus_Tick 共用同一个定时器中断调用
  * @note   遍历所有已登记端口, 配置了周期缓冲的端口每拍发送一次
  */
void UART_Port_Tick(void)
{
  for (uint8_t i = 0; i < s_port_count; i++)
  {
    UART_PortObject *port = s_port_registry[i];

    if (port->periodic_tx_data != NULL && port->periodic_tx_len != 0U)
    {
      UART_Port_Send(port, port->periodic_tx_data, port->periodic_tx_len);
    }
  }
}

/**
  * @brief  HAL 库 UART 空闲/DMA 接收事件回调(覆盖 HAL 弱定义)
  * @note   驱动在业务回调返回后重新武装接收, 保证缓冲区在回调期间不被覆写。
  *
  *         DMA(NORMAL)下 HAL 还会在缓冲区半满时以 HT 事件回调一次, 此时接收
  *         仍在进行(RxState 仍为 BUSY_RX): 若在这里重新武装会直接 HAL_BUSY,
  *         而随后的 TC/空闲事件又会从缓冲区起始处把同一段数据再报一遍。
  *         因此 HT 只计数、不消费、不重新武装, 统一由 IDLE/TC 整段消费。
  */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  UART_PortObject *port = UART_Port_FindByHandle(huart);

  if (port == NULL)
  {
    return;
  }

  port->stats.rx_count++;

  /* 半满事件: 数据留在缓冲前半段, 等 IDLE/TC 从头整段上报 */
  if (HAL_UARTEx_GetRxEventType(huart) == HAL_UART_RXEVENT_HT)
  {
    return;
  }

  if (port->on_rx != NULL)
  {
    /*传实际收到的 Size, 修正参考实现二误传缓冲区总长度的缺陷 */
    port->on_rx(port, port->rx_buffer, Size);
  }

  if (UART_Port_StartReceive(port) != HAL_OK)
  {
    port->stats.rx_error++;
  }
}

/**
  * @brief  HAL 库 UART 错误回调(覆盖 HAL 弱定义)
  * @note   噪声/溢出等错误会中止进行中的接收, 这里清理现场后重新武装,
  *          否则一次帧错误后该串口就永久收不到数据
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  UART_PortObject *port = UART_Port_FindByHandle(huart);

  if (port == NULL)
  {
    return;
  }

  port->stats.err_count++;
  if (port->on_error != NULL)
  {
    /* Tell protocol parsers to discard any partial frame before RX is re-armed. */
    port->on_error(port);
  }
  HAL_UART_AbortReceive(huart);
  if (UART_Port_StartReceive(port) != HAL_OK)
  {
    port->stats.rx_error++;
  }
}

/**
  * @brief  HAL 库 UART 发送完成回调(TC 中断, 驱动发送环出队)
  * @note   USART1 每发完一环内一帧, 立即从句柄对应的发送环取出下一帧,
  *         直到环空为止; USART2/3 由各自的 HAL 使用方式处理, 这里不干预
  */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart == &huart1)
  {
    UART1_TxStartNext();   /* 中断上下文, 继续出队 */
  }
}

