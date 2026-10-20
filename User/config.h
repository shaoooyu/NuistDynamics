#ifndef BIKE_CONFIG_H
#define BIKE_CONFIG_H

/* Timing matches the current CubeMX setup. Hardware/protocol values are filled
 * after the actual motor, CH040 and wireless specifications are confirmed. */
/* Match this value to the TIM7 period when changing the timer setup. */
#define CONTROL_PERIOD_MS       1U
#define UI_PERIOD_MS           20U
#define IMU_TIMEOUT_MS         20U
#define MOTOR_TIMEOUT_MS       50U
#define COMMAND_TIMEOUT_MS    200U

/* Five-way key test; takes priority over the IMU and graphics demos. */
#ifndef APP_UI_KEY_TEST
#define APP_UI_KEY_TEST          1U
#endif

/* Live CH040 screen test; takes priority over the graphics demo below. */
#ifndef APP_UI_IMU_TEST
#define APP_UI_IMU_TEST          1U
#endif

/* Temporary screen demo: ASCII, colors, shapes and a changing counter. */
#ifndef APP_UI_DISPLAY_TEST
#define APP_UI_DISPLAY_TEST      1U
#endif

/* Display bring-up comparison: 0 = polling SPI, 1 = DMA pixels. */
#ifndef TFT_USE_DMA
#define TFT_USE_DMA              1U
#endif

/* Enable the application skeleton. Drivers and algorithms still contain stubs. */
#ifndef APP_CONTROL_ENABLE
#define APP_CONTROL_ENABLE      1U
#endif

/* Debug byte transport: 3 = wireless (default), 1 = wired DAPLink.
 * Only the selected UART starts debug DMA reception. Rebuild to switch. */
#ifndef APP_DEBUG_UART
#define APP_DEBUG_UART          3U
#endif

/* Standalone USART3 bring-up test.  The firmware periodically sends a text
 * banner and echoes received bytes, without starting the application stack. */
#ifndef APP_UART_TEST
#define APP_UART_TEST            1U
#endif

/* Conversion used only when passing reaction-wheel feedback to the balance
 * algorithm, whose internal angular-speed unit is rad/s. */
#define RAD_S_PER_RPM            0.1047197551f

#endif
