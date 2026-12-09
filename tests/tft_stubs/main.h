#ifndef TFT_TEST_MAIN_H
#define TFT_TEST_MAIN_H
#include <stdint.h>
typedef enum { HAL_OK, HAL_ERROR } HAL_StatusTypeDef;
typedef enum { HAL_SPI_STATE_RESET, HAL_SPI_STATE_READY, HAL_SPI_STATE_BUSY_TX } HAL_SPI_StateTypeDef;
typedef struct {
    struct { uint32_t BaudRatePrescaler, NSSPMode, Direction; } Init;
    HAL_SPI_StateTypeDef State;
} SPI_HandleTypeDef;
#define SPI3_CS_GPIO_Port 0U
#define SPI3_CS_Pin 0U
#define SPI3_DC_GPIO_Port 1U
#define SPI3_DC_Pin 1U
#define SPI3_RST_GPIO_Port 2U
#define SPI3_RST_Pin 2U
#define GPIO_PIN_SET 1U
#define GPIO_PIN_RESET 0U
#define SPI_BAUDRATEPRESCALER_4 4U
#define SPI_BAUDRATEPRESCALER_8 8U
#define SPI_NSS_PULSE_DISABLE 0U
#define SPI_DIRECTION_2LINES 0U
#define __DMB() ((void)0)
uint32_t HAL_GetTick(void);
void HAL_Delay(uint32_t delay);
void HAL_GPIO_WritePin(unsigned int port, unsigned int pin, unsigned int value);
HAL_StatusTypeDef HAL_SPI_Abort(SPI_HandleTypeDef *spi);
HAL_StatusTypeDef HAL_SPI_DeInit(SPI_HandleTypeDef *spi);
HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef *spi);
HAL_SPI_StateTypeDef HAL_SPI_GetState(const SPI_HandleTypeDef *spi);
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *spi, const uint8_t *data, uint16_t size, uint32_t timeout);
HAL_StatusTypeDef HAL_SPI_Transmit_DMA(SPI_HandleTypeDef *spi, uint8_t *data, uint16_t size);
#endif
