#ifndef KEY_TEST_MAIN_H
#define KEY_TEST_MAIN_H
#include <stdint.h>
typedef enum { GPIO_PIN_RESET, GPIO_PIN_SET } GPIO_PinState;
#define GPIOB 1U
#define GPIOD 2U
#define GPIO_PIN_8  (1U << 8)
#define GPIO_PIN_12 (1U << 12)
#define GPIO_PIN_13 (1U << 13)
#define GPIO_PIN_14 (1U << 14)
#define GPIO_PIN_15 (1U << 15)
uint32_t HAL_GetTick(void);
GPIO_PinState HAL_GPIO_ReadPin(unsigned int port, uint16_t pin);
#endif
