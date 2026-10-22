#include "app_control.h"
#include "app_debug.h"
#include "driver_uart.h"
#include "driver_imu.h"
#include "driver_tft.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"

/* HAL provides one global callback symbol for each event type.  Keep the
 * overrides in this file and dispatch to the owner of each peripheral.  The
 * generated IRQ handlers in stm32g4xx_it.c remain responsible only for
 * entering HAL_xxx_IRQHandler(). */

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *uart, uint16_t size)
{
    if (uart == &huart2) {
        driver_imu_rx_event(size);
    } else {
        driver_uart_rx_event(uart, size);
    }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *uart)
{
    driver_uart_tx_complete(uart);
}

void HAL_UART_AbortReceiveCpltCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart2) {
        driver_imu_rx_abort_complete();
    } else {
        driver_uart_abort_receive_complete(uart);
    }
}

void HAL_UART_AbortTransmitCpltCallback(UART_HandleTypeDef *uart)
{
    driver_uart_abort_transmit_complete(uart);
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *uart)
{
    if (uart == &huart2) {
        driver_imu_rx_error();
    } else {
        driver_uart_error(uart);
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *tim)
{
    if (tim == &htim7) {
        app_debug_control_begin();
        app_control_tick();
        app_debug_control_end();
    }
}

void HAL_SPI_TxCpltCallback(SPI_HandleTypeDef *spi)
{
    if (spi == &hspi3) {
        driver_tft_tx_complete();
    }
}

void HAL_SPI_ErrorCallback(SPI_HandleTypeDef *spi)
{
    if (spi == &hspi3) {
        driver_tft_tx_error();
    }
}
