/* Minimal HAL seam for real AT8236 / drv_uart / chassis host tests. */
#ifndef HOST_DRIVER_USART_H
#define HOST_DRIVER_USART_H

#include <stddef.h>
#include <stdint.h>

typedef enum { HAL_OK = 0, HAL_ERROR = 1, HAL_BUSY = 2, HAL_TIMEOUT = 3 } HAL_StatusTypeDef;
typedef enum
{
    HAL_UART_STATE_RESET = 0x00,
    HAL_UART_STATE_READY = 0x20,
    HAL_UART_STATE_BUSY = 0x24,
    HAL_UART_STATE_BUSY_TX = 0x21,
    HAL_UART_STATE_BUSY_TX_RX = 0x23,
    HAL_UART_STATE_TIMEOUT = 0xA0,
    HAL_UART_STATE_ERROR = 0xE0
} HAL_UART_StateTypeDef;

typedef uint32_t HAL_UART_RxEventTypeTypeDef;
#define HAL_UART_RXEVENT_TC    (0x00000000U)
#define HAL_UART_RXEVENT_HT    (0x00000001U)
#define HAL_UART_RXEVENT_IDLE  (0x00000002U)

typedef struct
{
    volatile HAL_UART_StateTypeDef gState;
    void *hdmarx;
    uint8_t *pTxBuffPtr;
    uint16_t TxXferSize;
    HAL_UART_RxEventTypeTypeDef RxEventType;
} UART_HandleTypeDef;

extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
uint32_t __get_PRIMASK(void);
void __disable_irq(void);
void __enable_irq(void);
void __set_PRIMASK(uint32_t value);
uint32_t HAL_GetTick(void);
void Error_Handler(void);
HAL_StatusTypeDef HAL_UART_Transmit_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len);
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len, uint32_t timeout);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_DMA(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len);
HAL_StatusTypeDef HAL_UARTEx_ReceiveToIdle_IT(UART_HandleTypeDef *uart, uint8_t *data, uint16_t len);
HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *uart);
HAL_UART_RxEventTypeTypeDef HAL_UARTEx_GetRxEventType(UART_HandleTypeDef *uart);
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart);
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t len);

#endif
