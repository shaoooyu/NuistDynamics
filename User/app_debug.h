#ifndef APP_DEBUG_H
#define APP_DEBUG_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    APP_DEBUG_DAPLINK = 0, /* USART1 */
    APP_DEBUG_WIRELESS    /* USART3 */
} app_debug_port_t;

/* USART1/USART3 output wrapper. Call after CubeMX UART initialization.
 * Main loop only, with interrupts enabled. Wireless RTS/CMD configuration
 * remains at CubeMX defaults until the module protocol is confirmed. */
bool app_debug_init(void);
/* Main-loop hook for future asynchronous I/O; currently empty. */
void app_debug_process(void);
/* Blocking output, 100 ms timeout per call. False means failure and may
 * include a partially transmitted message. No internal TX buffer. */
bool app_debug_write(app_debug_port_t port, const uint8_t *data, uint16_t size);
/* Send a string as-is; append "\r\n" in the caller when needed. */
bool app_debug_puts(app_debug_port_t port, const char *text);
bool app_debug_printf(app_debug_port_t port, const char *format, ...);
/* Reserved for future reception; currently returns zero. */
uint16_t app_debug_read(app_debug_port_t port, uint8_t *data, uint16_t capacity);

#endif
