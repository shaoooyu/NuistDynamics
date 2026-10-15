#include "app_debug.h"
#include "usart.h"

#include <stddef.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define DEBUG_TX_TIMEOUT_MS 100U

static bool debug_ready;

void app_debug_process(void)
{
    /* Future asynchronous TX/RX processing will run here. */
}

uint16_t app_debug_read(app_debug_port_t port, uint8_t *data, uint16_t capacity)
{
    (void)port;
    (void)data;
    (void)capacity;
    return 0U;
}

bool app_debug_init(void)
{
    debug_ready = (huart1.gState == HAL_UART_STATE_READY &&
                   huart3.gState == HAL_UART_STATE_READY);
    return debug_ready;
}

bool app_debug_write(app_debug_port_t port, const uint8_t *data, uint16_t size)
{
    UART_HandleTypeDef *uart;

    if (!debug_ready || data == NULL) {
        return false;
    }

    switch (port) {
    case APP_DEBUG_DAPLINK:
        uart = &huart1;
        break;
    case APP_DEBUG_WIRELESS:
        uart = &huart3;
        break;
    default:
        return false;
    }

    if (size == 0U) {
        return true;
    }

    return HAL_UART_Transmit(uart, data, size, DEBUG_TX_TIMEOUT_MS) == HAL_OK;
}

bool app_debug_puts(app_debug_port_t port, const char *text)
{
    if (text == NULL) {
        return false;
    }

    size_t length = strlen(text);
    if (length > UINT16_MAX) {
        return false;
    }

    return app_debug_write(port, (const uint8_t *)text, (uint16_t)length);
}

bool app_debug_printf(app_debug_port_t port, const char *format, ...)
{
    char buffer[256];
    va_list args;

    if (format == NULL) {
        return false;
    }

    va_start(args, format);
    int length = vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    if (length < 0 || (size_t)length >= sizeof(buffer)) {
        return false;
    }

    return app_debug_write(port, (const uint8_t *)buffer, (uint16_t)length);
}
