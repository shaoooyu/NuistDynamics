#include "app_control.h"
#include "app_capture.h"
#include "app_foc_test.h"
#include "config.h"
#if APP_CONTROL_PHASE_SYNC
#include "control_phase.h"
#endif
#include "driver_motor.h"
#include "fdcan.h"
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
#if APP_FOC_CURRENT_TEST
#if APP_DEBUG_UART == 3U
        if (uart == &huart3) app_foc_test_uart_error();
#else
        if (uart == &huart1) app_foc_test_uart_error();
#endif
#endif
    }
}

void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *tim)
{
    if (tim == &htim7) {
#if APP_FOC_CURRENT_TEST
        app_foc_test_tick();
#else
#if APP_BALANCE_LATENCY
        driver_motor_latency_tick_begin();
#endif
#if APP_CONTROL_PHASE_SYNC
        static control_phase_t phase;
        /* TIM7 outranks the IMU publisher. ARR is live (ARPE=0), so update
         * only near the start of this interval, well before either reload. */
        uint16_t period = control_phase_period(&phase, driver_imu_data.valid, driver_imu_data.sequence,
                                               DWT->CYCCNT, driver_imu_data.publish_cycles);
        if (TIM7->CNT < 1000U) TIM7->ARR = period - 1U;
#endif
        app_capture_control_begin();
        app_control_tick();
        driver_motor_tick();
        app_capture_control_end();
#endif
    }
}

#if APP_FOC_CURRENT_TEST
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *can, uint32_t flags)
{
    if (can == &hfdcan1) app_foc_test_rx(flags);
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *can, uint32_t flags)
{
    if (can == &hfdcan1) app_foc_test_error(flags);
}

void HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef *can)
{
    if (can == &hfdcan1) app_foc_test_error(0U);
}
#else
void HAL_FDCAN_RxFifo0Callback(FDCAN_HandleTypeDef *can, uint32_t flags)
{
    if (can == &hfdcan1) driver_motor_rx(flags);
}

void HAL_FDCAN_ErrorStatusCallback(FDCAN_HandleTypeDef *can, uint32_t flags)
{
    if (can == &hfdcan1) driver_motor_can_error(flags);
}

void HAL_FDCAN_ErrorCallback(FDCAN_HandleTypeDef *can)
{
    if (can == &hfdcan1) driver_motor_can_error(0U);
}
#endif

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
