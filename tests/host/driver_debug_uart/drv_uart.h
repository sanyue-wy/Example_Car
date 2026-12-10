#ifndef HOST_DRV_UART_H
#define HOST_DRV_UART_H
#include <stdint.h>
typedef struct UART_PortObject UART_PortObject;
typedef void (*UART_RxCallback_t)(UART_PortObject *, uint8_t *, uint16_t);
struct UART_PortObject { UART_RxCallback_t on_rx; };
uint8_t UART_Port_Send(UART_PortObject *port, uint8_t *data, uint16_t length);
uint8_t UART_Port_TxBusy(UART_PortObject *port);
#endif
