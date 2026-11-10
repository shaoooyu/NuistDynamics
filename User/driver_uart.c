#include "driver_uart.h"
#include "config.h"
#include "usart.h"

#include <stddef.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#define DEBUG_RX_DMA_SIZE 256U
#define DEBUG_TX_SLOTS 2U

typedef struct {
    UART_HandleTypeDef *uart;
    uint8_t tx[DEBUG_TX_SLOTS][DRIVER_UART_TX_CAPACITY];
    uint16_t tx_size[DEBUG_TX_SLOTS];
    volatile uint32_t tx_head, tx_tail;
    uint8_t rx[DRIVER_UART_RX_CAPACITY];
    uint8_t rx_dma[DEBUG_RX_DMA_SIZE];
    /* One writer per counter: callback produces, main loop consumes. */
    volatile uint32_t rx_head;
    volatile uint32_t rx_tail;
    uint16_t rx_dma_pos;
    volatile bool tx_busy;
    volatile bool rx_running;
    volatile uint32_t rx_dropped_bytes;
    volatile uint32_t uart_errors;
    volatile uint32_t tx_aborts;
} debug_state_t;

#if APP_DEBUG_UART == 3U
static debug_state_t debug = {.uart = &huart3};
#elif APP_DEBUG_UART == 1U
static debug_state_t debug = {.uart = &huart1};
#else
#error "APP_DEBUG_UART must be 1 (DAPLink) or 3 (wireless)"
#endif

bool driver_uart_init(void)
{
    /* Serialize HAL setup with RX/error callbacks. No waiting in this section. */
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    if (!debug.rx_running) {
        debug.rx_dma_pos = 0U;
        __HAL_UART_CLEAR_FLAG(debug.uart, UART_CLEAR_OREF | UART_CLEAR_NEF |
                             UART_CLEAR_PEF | UART_CLEAR_FEF | UART_CLEAR_IDLEF);
        __HAL_UART_SEND_REQ(debug.uart, UART_RXDATA_FLUSH_REQUEST);
        debug.rx_running = HAL_UARTEx_ReceiveToIdle_DMA(
            debug.uart, debug.rx_dma, DEBUG_RX_DMA_SIZE) == HAL_OK;
    }
    bool running = debug.rx_running;
    __set_PRIMASK(mask);
    return running;
}

uint16_t driver_uart_read(uint8_t *data, uint16_t capacity)
{
    uint32_t tail = debug.rx_tail;
    uint32_t count = debug.rx_head - tail;
    __DMB();
    if (count > capacity) {
        count = capacity;
    }
    uint32_t offset = tail % DRIVER_UART_RX_CAPACITY;
    uint32_t first = DRIVER_UART_RX_CAPACITY - offset;
    if (first > count) {
        first = count;
    }
    memcpy(data, &debug.rx[offset], first);
    memcpy(&data[first], debug.rx, count - first);
    __DMB(); /* Producer may reuse the bytes only after the copy is complete. */
    debug.rx_tail = tail + count;
    return (uint16_t)count;
}

void driver_uart_discard_rx(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    debug.rx_tail = debug.rx_head;
    __set_PRIMASK(mask);
}

/* Called with interrupts masked, or from equal-priority UART/DMA callbacks.
 * The main loop publishes a slot only after its copy is complete. */
static void tx_start(void)
{
    if (debug.tx_busy || debug.tx_head == debug.tx_tail) return;
    unsigned slot = debug.tx_tail % DEBUG_TX_SLOTS;
    __DMB();
    debug.tx_busy = true;
    if (HAL_UART_Transmit_DMA(debug.uart, debug.tx[slot], debug.tx_size[slot]) != HAL_OK)
        debug.tx_busy = false; /* Slot stays owned; main loop retries. */
}

void driver_uart_process(void)
{
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    tx_start();
    __set_PRIMASK(mask);
}

bool driver_uart_can_write(void)
{
    return debug.tx_head - debug.tx_tail < DEBUG_TX_SLOTS;
}

bool driver_uart_write(const uint8_t *data, uint16_t size)
{
    if (size == 0U) {
        return true;
    }
    if (!driver_uart_can_write() || size > DRIVER_UART_TX_CAPACITY) {
        return false;
    }
    unsigned slot = debug.tx_head % DEBUG_TX_SLOTS;
    memcpy(debug.tx[slot], data, size);
    debug.tx_size[slot] = size;
    __DMB();
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    ++debug.tx_head;
    tx_start();
    __set_PRIMASK(mask);
    return true;
}

bool driver_uart_puts(const char *text)
{
    size_t length = strlen(text);
    if (length > DRIVER_UART_TX_CAPACITY) {
        return false;
    }

    return driver_uart_write((const uint8_t *)text, (uint16_t)length);
}

bool driver_uart_printf(const char *format, ...)
{
    char buffer[256];
    va_list args;

    va_start(args, format);
    int length = vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    if (length < 0 || (size_t)length >= sizeof(buffer)) {
        return false;
    }

    return driver_uart_write((const uint8_t *)buffer, (uint16_t)length);
}

void driver_uart_get_stats(driver_uart_stats_t *stats)
{
    /* Diagnostic values are sampled individually; no atomic snapshot needed. */
    stats->rx_dropped_bytes = debug.rx_dropped_bytes;
    stats->uart_errors = debug.uart_errors;
    stats->tx_aborts = debug.tx_aborts;
    stats->rx_available = (uint16_t)(debug.rx_head - debug.rx_tail);
    stats->tx_busy = debug.tx_head != debug.tx_tail;
    stats->rx_running = debug.rx_running;
}

/* UART and DMA IRQs share priority 6, so callbacks cannot nest for a port.
 * Keep HT/TC enabled for continuous RX. Service RX IRQs within half a DMA
 * buffer (~11 ms at 115200 8N1). IDLE does not define a packet boundary. */
void driver_uart_rx_event(UART_HandleTypeDef *uart, uint16_t size)
{
    (void)size;
    if (uart != debug.uart) {
        return;
    }
    /* Use the live position to avoid duplicate bytes from delayed HT/TC
     * notifications following IDLE. Equal positions are a no-op. */
    uint16_t pos = (uint16_t)(DEBUG_RX_DMA_SIZE - __HAL_DMA_GET_COUNTER(uart->hdmarx));
    pos %= DEBUG_RX_DMA_SIZE;
    uint32_t head = debug.rx_head;
    uint32_t free_bytes = DRIVER_UART_RX_CAPACITY - (head - debug.rx_tail);
    __DMB();
    while (debug.rx_dma_pos != pos) {
        uint8_t byte = debug.rx_dma[debug.rx_dma_pos];
        debug.rx_dma_pos = (uint16_t)((debug.rx_dma_pos + 1U) % DEBUG_RX_DMA_SIZE);
        if (free_bytes != 0U) {
            debug.rx[head % DRIVER_UART_RX_CAPACITY] = byte;
            ++head;
            --free_bytes;
        } else {
            ++debug.rx_dropped_bytes;
        }
    }
    __DMB();
    debug.rx_head = head;
}

void driver_uart_tx_complete(UART_HandleTypeDef *uart)
{
    if (uart == debug.uart) {
        if (!debug.tx_busy) return;
        ++debug.tx_tail;
        debug.tx_busy = false;
        tx_start();
    }
}

void driver_uart_abort_receive_complete(UART_HandleTypeDef *uart)
{
    if (uart == debug.uart) {
        debug.rx_running = false;
        /* HAL has restored RX to READY. Attempt one nonblocking restart. */
        (void)driver_uart_init();
    }
}

void driver_uart_abort_transmit_complete(UART_HandleTypeDef *uart)
{
    if (uart == debug.uart) {
        if (debug.tx_busy) {
            ++debug.tx_aborts;
            ++debug.tx_tail; /* Possibly partial packet: never retransmit. */
        }
        debug.tx_busy = false;
        tx_start();
    }
}

void driver_uart_error(UART_HandleTypeDef *uart)
{
    if (uart != debug.uart) {
        return;
    }
    ++debug.uart_errors;
    /* A DMA error can stop both directions; stop DMA before reusing buffers.
     * Ordinary RX errors leave the ongoing transmission alone. */
    if ((uart->ErrorCode & HAL_UART_ERROR_DMA) != 0U) {
        (void)HAL_UART_AbortTransmit_IT(uart);
    }
    (void)HAL_UART_AbortReceive_IT(uart);
}
