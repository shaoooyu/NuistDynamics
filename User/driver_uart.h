#ifndef DRIVER_UART_H
#define DRIVER_UART_H

#include <stdbool.h>
#include <stdint.h>

typedef struct __UART_HandleTypeDef UART_HandleTypeDef;

#define DRIVER_UART_TX_CAPACITY 1024U
#define DRIVER_UART_RX_CAPACITY 512U

typedef struct {
    uint32_t rx_dropped_bytes; /* Buffer full: newest bytes discarded. */
    uint32_t uart_errors;
    uint32_t tx_aborts; /* DMA error: current transfer may be partially sent. */
    uint16_t rx_available;
    bool tx_busy;
    bool rx_running;
} driver_uart_stats_t;

/* Application calls: main loop only, interrupts enabled, valid pointers.
 * APP_DEBUG_UART in config.h selects USART3 (wireless) or USART1 (DAPLink).
 * Initialize CubeMX UART/DMA, then call init before using other APIs.
 * RX runs in the background. Errors trigger one automatic restart; if it
 * fails (rx_running == false), call init again. Buffered data is preserved.
 * USART3 RTS 配置为上拉输入，低电平表示允许发送。
 * 当前 driver_uart 尚未在发送前检查 RTS；确认无线模块协议后再接入。
 * UART3_CMD 已删除，当前只保留基础 DMA 收发。 */
bool driver_uart_init(void);
/* Service a pending DMA start after a transient HAL rejection. Main loop only. */
void driver_uart_process(void);
/* Room for one packet (two owned slots: one on wire, one prepared ahead).
 * tx_busy in stats remains true until ALL accepted packets finish. */
bool driver_uart_can_write(void);
/* Nonblocking send, up to DRIVER_UART_TX_CAPACITY bytes per call.
 * Copies data internally; caller may reuse it immediately. True means accepted
 * into the two-slot queue, not delivery confirmed. False on full/oversize.
 * A failed DMA start is retried by process; an aborted on-wire packet is NOT
 * retransmitted. Zero size sends no bytes.
 * Do not use HAL transmit/receive/abort directly on the selected UART. */
bool driver_uart_write(const uint8_t *data, uint16_t size);
/* Send as-is; append "\r\n" in the caller. printf supports 255 formatted bytes. */
bool driver_uart_puts(const char *text);
bool driver_uart_printf(const char *format, ...);
/* Nonblocking raw-byte read: no framing or trailing NUL. */
uint16_t driver_uart_read(uint8_t *data, uint16_t capacity);
/* Main-loop parser recovery after lost/corrupted input; drops buffered bytes. */
void driver_uart_discard_rx(void);
/* Diagnostic values sampled individually, not an atomic snapshot. */
void driver_uart_get_stats(driver_uart_stats_t *stats);

/* Called only by hal_callbacks.c from the global HAL UART callbacks. */
void driver_uart_rx_event(UART_HandleTypeDef *uart, uint16_t size);
void driver_uart_tx_complete(UART_HandleTypeDef *uart);
void driver_uart_abort_receive_complete(UART_HandleTypeDef *uart);
void driver_uart_abort_transmit_complete(UART_HandleTypeDef *uart);
void driver_uart_error(UART_HandleTypeDef *uart);

#endif
