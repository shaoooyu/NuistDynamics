#ifndef APP_DEBUG_H
#define APP_DEBUG_H

#include <stdbool.h>
#include <stdint.h>

typedef struct __UART_HandleTypeDef UART_HandleTypeDef;

#define APP_DEBUG_TX_CAPACITY 512U
#define APP_DEBUG_RX_CAPACITY 512U

typedef struct {
    uint32_t rx_dropped_bytes; /* Buffer full: newest bytes discarded. */
    uint32_t uart_errors;
    uint32_t tx_aborts; /* DMA error: current transfer may be partially sent. */
    uint16_t rx_available;
    bool tx_busy;
    bool rx_running;
} app_debug_stats_t;

/* Application calls: main loop only, interrupts enabled, valid pointers.
 * APP_DEBUG_UART in config.h selects USART3 (wireless) or USART1 (DAPLink).
 * Initialize CubeMX UART/DMA, then call init before using other APIs.
 * RX runs in the background. Errors trigger one automatic restart; if it
 * fails (rx_running == false), call init again. Buffered data is preserved.
 * USART3 RTS 配置为上拉输入，低电平表示允许发送。
 * 当前 app_debug 尚未在发送前检查 RTS；确认无线模块协议后再接入。
 * UART3_CMD 已删除，当前只保留基础 DMA 收发。 */
bool app_debug_init(void);
/* Nonblocking DMA send, up to APP_DEBUG_TX_CAPACITY bytes per call.
 * Copies data internally; caller may reuse it immediately. True means DMA
 * started, not delivery confirmed. False on busy/oversize/HAL start error;
 * no TX queue or automatic retransmission. Zero size sends no bytes.
 * Do not use HAL transmit/receive/abort directly on the selected UART. */
bool app_debug_write(const uint8_t *data, uint16_t size);
/* Send as-is; append "\r\n" in the caller. printf supports 255 formatted bytes. */
bool app_debug_puts(const char *text);
bool app_debug_printf(const char *format, ...);
/* Nonblocking raw-byte read: no framing or trailing NUL. */
uint16_t app_debug_read(uint8_t *data, uint16_t capacity);
/* Diagnostic values sampled individually, not an atomic snapshot. */
void app_debug_get_stats(app_debug_stats_t *stats);

/* Called only by hal_callbacks.c from the global HAL UART callbacks. */
void app_debug_uart_rx_event(UART_HandleTypeDef *uart, uint16_t size);
void app_debug_uart_tx_complete(UART_HandleTypeDef *uart);
void app_debug_uart_abort_receive_complete(UART_HandleTypeDef *uart);
void app_debug_uart_abort_transmit_complete(UART_HandleTypeDef *uart);
void app_debug_uart_error(UART_HandleTypeDef *uart);

#endif
