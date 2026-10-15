#include "driver_tft.h"

#include "main.h"
#include "spi.h"

/* Portrait RGB, full 240x320 RAM area. Some modules require BGR (0x08)
 * or inversion off; adjust these two values if the panel colors differ. */
#define TFT_MADCTL       0x00U
#define TFT_INVERSION    0x21U
#define TFT_SPI_TIMEOUT  100U

static bool initialized;

static bool write_command(uint8_t command, const uint8_t *data, uint16_t size)
{
    HAL_GPIO_WritePin(SPI3_CS_GPIO_Port, SPI3_CS_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(SPI3_DC_GPIO_Port, SPI3_DC_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_Transmit(&hspi3, &command, 1U,
                                               TFT_SPI_TIMEOUT);
    if ((status == HAL_OK) && (size != 0U))
    {
        HAL_GPIO_WritePin(SPI3_DC_GPIO_Port, SPI3_DC_Pin, GPIO_PIN_SET);
        status = HAL_SPI_Transmit(&hspi3, data, size, TFT_SPI_TIMEOUT);
    }
    HAL_GPIO_WritePin(SPI3_CS_GPIO_Port, SPI3_CS_Pin, GPIO_PIN_SET);
    return status == HAL_OK;
}

bool driver_tft_init(void)
{
    initialized = false;
    /* SPI clock: 170 MHz / 16 = 10.625 MHz.
     * Software NSS also supports panel CS tied directly to GND. */
    hspi3.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_16;
    hspi3.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    if (HAL_SPI_Init(&hspi3) != HAL_OK)
        return false;

    HAL_GPIO_WritePin(SPI3_CS_GPIO_Port, SPI3_CS_Pin, GPIO_PIN_SET);
    HAL_GPIO_WritePin(SPI3_RST_GPIO_Port, SPI3_RST_Pin, GPIO_PIN_SET);
    HAL_Delay(10U);
    HAL_GPIO_WritePin(SPI3_RST_GPIO_Port, SPI3_RST_Pin, GPIO_PIN_RESET);
    HAL_Delay(20U);
    HAL_GPIO_WritePin(SPI3_RST_GPIO_Port, SPI3_RST_Pin, GPIO_PIN_SET);
    HAL_Delay(120U);

    if (!write_command(0x01U, NULL, 0U)) /* Software reset */
        return false;
    HAL_Delay(150U);
    if (!write_command(0x11U, NULL, 0U)) /* Sleep out */
        return false;
    HAL_Delay(120U);

    /* Panel settings verified on the connected 240x320 ST7789 module. */
    static const uint8_t pixel_format[] = {0x55U}; /* RGB565 */
    static const uint8_t orientation[] = {TFT_MADCTL};
    static const uint8_t porch[] = {0x0CU, 0x0CU, 0x00U, 0x33U, 0x33U};
    static const uint8_t gate[] = {0x35U};
    static const uint8_t vcom[] = {0x19U};
    static const uint8_t lcm[] = {0x2CU};
    static const uint8_t vdv_enable[] = {0x01U};
    static const uint8_t vrh[] = {0x12U};
    static const uint8_t vdv[] = {0x20U};
    static const uint8_t frame_rate[] = {0x0FU};
    static const uint8_t power[] = {0xA4U, 0xA1U};

    if (!write_command(0x3AU, pixel_format, sizeof(pixel_format)) ||
        !write_command(0x36U, orientation, sizeof(orientation)) ||
        !write_command(0xB2U, porch, sizeof(porch)) ||
        !write_command(0xB7U, gate, sizeof(gate)) ||
        !write_command(0xBBU, vcom, sizeof(vcom)) ||
        !write_command(0xC0U, lcm, sizeof(lcm)) ||
        !write_command(0xC2U, vdv_enable, sizeof(vdv_enable)) ||
        !write_command(0xC3U, vrh, sizeof(vrh)) ||
        !write_command(0xC4U, vdv, sizeof(vdv)) ||
        !write_command(0xC6U, frame_rate, sizeof(frame_rate)) ||
        !write_command(0xD0U, power, sizeof(power)) ||
        !write_command(TFT_INVERSION, NULL, 0U) ||
        !write_command(0x13U, NULL, 0U)) /* Normal display mode */
        return false;

    initialized = true;
    if (!driver_tft_clear(TFT_BLACK) || !write_command(0x29U, NULL, 0U))
    {
        initialized = false;
        return false;
    }
    HAL_Delay(20U);
    return true;
}

bool driver_tft_fill_rect(uint16_t x, uint16_t y, uint16_t width,
                          uint16_t height, uint16_t rgb565)
{
    if (!initialized || (x >= TFT_WIDTH) || (y >= TFT_HEIGHT) ||
        (width == 0U) || (height == 0U) ||
        (width > TFT_WIDTH - x) || (height > TFT_HEIGHT - y))
        return false;

    uint16_t x_end = x + width - 1U;
    uint16_t y_end = y + height - 1U;
    uint8_t columns[] = {(uint8_t)(x >> 8), (uint8_t)x,
                         (uint8_t)(x_end >> 8), (uint8_t)x_end};
    uint8_t rows[] = {(uint8_t)(y >> 8), (uint8_t)y,
                      (uint8_t)(y_end >> 8), (uint8_t)y_end};
    if (!write_command(0x2AU, columns, sizeof(columns)) ||
        !write_command(0x2BU, rows, sizeof(rows)))
        return false;

    /* One scanline buffer instead of a full framebuffer. Send MSB first. */
    uint8_t pixels[TFT_WIDTH * 2U];
    for (uint16_t i = 0U; i < width; ++i)
    {
        pixels[2U * i] = (uint8_t)(rgb565 >> 8);
        pixels[2U * i + 1U] = (uint8_t)rgb565;
    }

    uint8_t command = 0x2CU; /* RAM write; keep CS low throughout pixels. */
    HAL_GPIO_WritePin(SPI3_CS_GPIO_Port, SPI3_CS_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(SPI3_DC_GPIO_Port, SPI3_DC_Pin, GPIO_PIN_RESET);
    HAL_StatusTypeDef status = HAL_SPI_Transmit(&hspi3, &command, 1U,
                                               TFT_SPI_TIMEOUT);
    HAL_GPIO_WritePin(SPI3_DC_GPIO_Port, SPI3_DC_Pin, GPIO_PIN_SET);
    for (uint16_t row = 0U; (row < height) && (status == HAL_OK); ++row)
        status = HAL_SPI_Transmit(&hspi3, pixels, width * 2U, TFT_SPI_TIMEOUT);

    HAL_GPIO_WritePin(SPI3_CS_GPIO_Port, SPI3_CS_Pin, GPIO_PIN_SET);
    return status == HAL_OK;
}

bool driver_tft_clear(uint16_t rgb565)
{
    return driver_tft_fill_rect(0U, 0U, TFT_WIDTH, TFT_HEIGHT, rgb565);
}
