/* Real driver state machine with a fake SPI sink. Checks complete scanline
 * payloads, backpressure, caller buffer reuse, timeout and legacy text. */
#include <assert.h>
#include <stdio.h>
#include "../User/driver_tft.c"
SPI_HandleTypeDef hspi3;
static uint32_t now;
static unsigned int dc, transfers;
static uint8_t command;
static unsigned int win_x, win_y, win_w, win_h;
static unsigned int window_offset;
static uint16_t framebuffer[320][240];
static bool pending;
static uint8_t *dma_pointer;
static uint8_t dma_copy[480];
static uint16_t dma_size;
static bool auto_complete, fail_abort, fail_deinit;
static unsigned int generated_inits, hal_inits, hal_deinits;
static uint32_t generated_prescaler = SPI_BAUDRATEPRESCALER_4;
static void complete(void);

uint32_t HAL_GetTick(void)
{
    /* During the driver's blocking boot clear, emulate DMA IRQs and time. */
    if (auto_complete) {
        if (pending) complete();
        ++now;
    }
    return now;
}
void HAL_Delay(uint32_t delay) { now += delay; }
void HAL_GPIO_WritePin(unsigned int port, unsigned int pin, unsigned int value)
{ (void)pin; if (port == SPI3_DC_GPIO_Port) dc = value; }
HAL_StatusTypeDef HAL_SPI_Abort(SPI_HandleTypeDef *spi)
{
    spi->State = HAL_SPI_STATE_READY; /* HAL may report READY even on abort failure. */
    if (fail_abort) return HAL_ERROR;
    pending = false;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_SPI_DeInit(SPI_HandleTypeDef *spi)
{
    ++hal_deinits;
    if (fail_deinit) return HAL_ERROR;
    pending = false;
    spi->State = HAL_SPI_STATE_RESET;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef *spi)
{
    ++hal_inits;
    spi->State = HAL_SPI_STATE_READY;
    return HAL_OK;
}
HAL_SPI_StateTypeDef HAL_SPI_GetState(const SPI_HandleTypeDef *spi) { return spi->State; }
void MX_SPI3_Init(void)
{
    ++generated_inits;
    hspi3.Init.BaudRatePrescaler = generated_prescaler;
    hspi3.Init.NSSPMode = SPI_NSS_PULSE_DISABLE;
    hspi3.Init.Direction = SPI_DIRECTION_2LINES;
    assert(HAL_SPI_Init(&hspi3) == HAL_OK);
}
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *spi, const uint8_t *data, uint16_t size, uint32_t timeout)
{
    (void)timeout;
    assert(spi->State == HAL_SPI_STATE_READY);
    if (!dc) {
        assert(size == 1); command = data[0];
        if (command == 0x2C) window_offset = 0;
    }
    else if (command == 0x2A || command == 0x2B) {
        assert(size == 4);
        unsigned int first = ((unsigned int)data[0] << 8) | data[1];
        unsigned int last = ((unsigned int)data[2] << 8) | data[3];
        assert(last >= first);
        if (command == 0x2A) { win_x = first; win_w = last - first + 1; }
        else { win_y = first; win_h = last - first + 1; }
    }
    return HAL_OK;
}
HAL_StatusTypeDef HAL_SPI_Transmit_DMA(SPI_HandleTypeDef *spi, uint8_t *data, uint16_t size)
{
    assert(spi->State == HAL_SPI_STATE_READY);
    assert(!pending && command == 0x2C && size <= 480 && (size % 2) == 0);
    assert(win_x + win_w <= 240 && win_y + win_h <= 320);
    dma_pointer = data;
    dma_size = size;
    memcpy(dma_copy, data, size);
    pending = true;
    spi->State = HAL_SPI_STATE_BUSY_TX;
    ++transfers;
    return HAL_OK;
}
static void complete(void)
{
    assert(pending && memcmp(dma_copy, dma_pointer, dma_size) == 0);
    assert(window_offset + dma_size / 2U <= win_w * win_h);
    for (unsigned int i = 0; i < dma_size / 2; ++i)
        framebuffer[win_y + (window_offset + i) / win_w][win_x + (window_offset + i) % win_w] =
            (uint16_t)(((unsigned int)dma_copy[2 * i] << 8) | dma_copy[2 * i + 1]);
    window_offset += dma_size / 2U;
    pending = false;
    hspi3.State = HAL_SPI_STATE_READY;
    driver_tft_tx_complete();
}
static void finish(void)
{
    unsigned int limit = 100;
    while (driver_tft_busy() && limit-- > 0) {
        driver_tft_process();
        if (pending) {
            unsigned int before = transfers;
            driver_tft_process(); /* DMA still owns its buffer. */
            assert(before == transfers);
            complete();
        }
    }
    assert(!driver_tft_busy() && !driver_tft_failed());
}
int main(void)
{
    assert(!driver_tft_init()); /* CubeMX must initialize the bus first. */
    assert(hal_inits == 0 && hal_deinits == 0 && transfers == 0);
    const uint32_t prescalers[] = {SPI_BAUDRATEPRESCALER_8, SPI_BAUDRATEPRESCALER_4};
    for (unsigned int i = 0; i < 2U; ++i) {
        generated_prescaler = prescalers[i];
        MX_SPI3_Init();
        SPI_HandleTypeDef configured = hspi3;
        memset(framebuffer, 0xFF, sizeof(framebuffer));
        auto_complete = true;
        assert(driver_tft_init());
        auto_complete = false;
        assert(memcmp(&hspi3.Init, &configured.Init, sizeof(hspi3.Init)) == 0);
        assert(generated_inits == i + 1U && hal_inits == i + 1U && hal_deinits == 0);
        assert(!driver_tft_busy() && !driver_tft_failed());
        for (unsigned int y = 0; y < 320; ++y)
            for (unsigned int x = 0; x < 240; ++x) assert(framebuffer[y][x] == TFT_BLACK);
    }
    transfers = 0;
    char label[] = "Parameters";
    assert(driver_tft_ui_band(8, label, 0xFFFF, 0x1946, false, 0));
    label[0] = 'X'; /* Driver must own a copy. */
    assert(!driver_tft_ui_band(24, "busy", 0, 0, false, 0));
    finish();
    assert(transfers == 16);
    tft_ui_band_t expected = {0};
    expected.bg = 0x1946;
    expected.spans[0] = (tft_ui_span_t){.text = "Parameters", .x = 20, .width = 200, .fg = 0xFFFF};
    for (unsigned int y = 0; y < 16; ++y)
        for (unsigned int x = 0; x < 240; ++x)
            assert(framebuffer[y + 8][x] == tft_ui_strip_pixel(x, y, &expected));
    assert(!driver_tft_ui_band(305, "", 0, 0, false, 0));
    assert(!driver_tft_ui_band(0, "123456789012345678901", 0, 0, false, 0));
    assert(!driver_tft_ui_band(0, "12345678901", 0, 0, true, 0));
    assert(!driver_tft_ui_band(0, "", 0, 0, false, 1));
    assert(!driver_tft_ui_band(0, NULL, 0, 0, false, 0));
    /* Positioned fields, title fit, caller ownership and validation. */
    tft_ui_band_t strip = {0};
    strip.spans[0] = (tft_ui_span_t){.text = "DIAGNOSTICS", .x = 10,
        .width = 220, .fg = TFT_WHITE, .large = true};
    assert(driver_tft_ui_strip(40, &strip));
    expected = strip;
    strip.spans[0].text[0] = 'X';
    finish();
    for (unsigned int y = 0; y < 16; ++y)
        for (unsigned int x = 0; x < 240; ++x)
            assert(framebuffer[y + 40][x] == tft_ui_strip_pixel(x, y, &expected));
    strip.spans[0].width = 219;
    assert(!driver_tft_ui_strip(40, &strip));
    strip.spans[0].width = 231;
    assert(!driver_tft_ui_strip(40, &strip));
    strip.spans[0].width = 220;
    memset(strip.spans[0].text, 'X', sizeof(strip.spans[0].text));
    assert(!driver_tft_ui_strip(40, &strip));
    assert(!driver_tft_ui_strip(40, NULL));
    strip = (tft_ui_band_t){.bg = 0x1946, .divider = true, .rule = true,
        .selected = true, .rule_color = TFT_CYAN};
    strip.spans[0] = (tft_ui_span_t){.text = "-12345", .x = 12, .width = 100,
        .fg = TFT_WHITE, .align = TFT_UI_RIGHT};
    strip.spans[1] = (tft_ui_span_t){.text = "+320", .x = 128, .width = 100,
        .fg = TFT_WHITE, .align = TFT_UI_RIGHT};
    assert(driver_tft_ui_strip(40, &strip)); finish();
    for (unsigned int y = 0; y < 16; ++y)
        for (unsigned int x = 0; x < 240; ++x)
            assert(framebuffer[y + 40][x] == tft_ui_strip_pixel(x, y, &strip));
    assert(framebuffer[40][119] == TFT_CYAN && framebuffer[55][12] == TFT_CYAN);
    /* Rounded surfaces preserve gutters and compact captions fit by pixels,
     * independently of the regular font's twelve-pixel cells. */
    strip = (tft_ui_band_t){.surface = 2, .surface_color = 0x10C4,
        .surface_top = true, .surface_bottom = true};
    assert(driver_tft_ui_strip(40, &strip)); finish();
    assert(framebuffer[40][8] == TFT_BLACK); /* Rounded top corner. */
    assert(framebuffer[45][8] == 0x10C4);
    assert(framebuffer[45][115] == 0x10C4);
    assert(framebuffer[45][119] == TFT_BLACK); /* Pair gutter. */
    assert(framebuffer[45][124] == 0x10C4);
    assert(framebuffer[55][231] == TFT_BLACK);
    strip.spans[0] = (tft_ui_span_t){.text = "CAPTION", .x = 12,
        .width = 70, .fg = TFT_WHITE, .compact = true};
    assert(driver_tft_ui_strip(40, &strip)); finish();
    strip.spans[0].compact = false;
    assert(!driver_tft_ui_strip(40, &strip));
    strip = (tft_ui_band_t){0};
    assert(driver_tft_ui_strip(40, &strip)); finish();
    for (unsigned int y = 40; y < 56; ++y)
        for (unsigned int x = 0; x < 240; ++x) assert(framebuffer[y][x] == TFT_BLACK);
    for (unsigned int part = 0; part < 2; ++part) {
        assert(driver_tft_ui_band((uint16_t)(104 + 16 * part), " +1.3500  ", 0x5E38, 0, true, part));
        finish();
    }
    /* Returning to an empty regular band erases the old large glyphs. */
    assert(driver_tft_ui_band(104, "", 0, 0, false, 0)); finish();
    assert(driver_tft_ui_band(120, "", 0, 0, false, 0)); finish();
    for (unsigned int y = 104; y < 136; ++y)
        for (unsigned int x = 0; x < 240; ++x) assert(framebuffer[y][x] == 0);
    assert(driver_tft_ui_band(0, "timeout", 0xFFFF, 0, false, 0));
    driver_tft_process();
    now += 100;
    driver_tft_process();
    assert(!driver_tft_busy() && driver_tft_failed());
    assert(driver_tft_ui_band(0, "retry", 0xFFFF, 0, false, 0)); finish();
    assert(driver_tft_text_bg(0, 0, "Legacy", 0xFFFF, 0)); finish();
    /* A failed abort cannot allow the DMA buffer to be reused. Recovery is
     * the only path that deinitializes the bus, then calls generated init. */
    assert(driver_tft_ui_strip(40, &strip));
    driver_tft_process();
    assert(pending);
    fail_abort = true;
    driver_tft_tx_error();
    driver_tft_process();
    assert(driver_tft_failed() && !driver_tft_busy());
    assert(!driver_tft_ui_strip(40, &strip));
    fail_deinit = true;
    assert(!driver_tft_init());
    assert(pending && memcmp(dma_copy, dma_pointer, dma_size) == 0);
    assert(generated_inits == 2U);
    fail_abort = fail_deinit = false;
    auto_complete = true;
    assert(driver_tft_init());
    auto_complete = false;
    assert(generated_inits == 3U && hal_inits == 3U && hal_deinits == 2U);
    assert(hspi3.Init.BaudRatePrescaler == SPI_BAUDRATEPRESCALER_4);
    assert(driver_tft_ui_strip(40, &strip)); finish();
    puts("TFT band/DMA regression checks passed");
    return 0;
}
