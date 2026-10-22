#include "driver_tft.h"
#include "main.h"
#include "spi.h"
#include "tft_graphics.h"
#include <string.h>

/* Portrait RGB, full 240x320 RAM area. Some modules require BGR (0x08)
 * or inversion off; adjust these two values if the panel colors differ. */
#define TFT_MADCTL       0x00U
#define TFT_INVERSION    0x21U
#define TFT_SPI_TIMEOUT  2U
#define TFT_DMA_TIMEOUT  100U
#define TFT_DMA_BYTES    (TFT_WIDTH * 2U)

static bool initialized;
static bool bus_recovery_required;
typedef enum { JOB_NONE, JOB_FILL, JOB_TEXT, JOB_RECT, JOB_LINE, JOB_UI } job_kind_t;
typedef enum { DMA_IDLE, DMA_WAIT, DMA_DONE, DMA_ERROR } dma_state_t;
static volatile dma_state_t dma_state;
static bool failed;
static uint32_t dma_started_ms;
/* DMA must never reference a stack buffer. One job owns this buffer until
 * completion; only the main loop prepares pixels and starts transfers. */
static uint8_t pixels[TFT_DMA_BYTES];
static struct {
    job_kind_t kind;
    uint16_t x, y, width, height, foreground, background;
    uint16_t index, length;
    char text[TFT_WIDTH / TFT_FONT_WIDTH + 1U];
    int32_t line_x, line_y, end_x, end_y, dx, dy, sx, sy, error;
    uint32_t remaining;
    bool last_region;
    tft_ui_band_t band;
} job;

static void fail_job(void)
{
    /* Called outside interrupts. Stop hardware before releasing the buffer.
     * HAL abort may wait on hardware flags on this exceptional path. */
    if (HAL_SPI_Abort(&hspi3) != HAL_OK) {
        initialized = false;
        bus_recovery_required = true;
    }
    HAL_GPIO_WritePin(SPI3_CS_GPIO_Port, SPI3_CS_Pin, GPIO_PIN_SET);
    dma_state = DMA_IDLE;
    job.kind = JOB_NONE;
    failed = true;
}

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
    if (driver_tft_busy())
        return false;
    initialized = false;
    /* main() owns normal peripheral initialization through CubeMX. Only a
     * failed abort needs a bus reset; reuse the generated configuration then
     * too, rather than maintaining another set of SPI/DMA settings here. */
    if (bus_recovery_required) {
        if (HAL_SPI_DeInit(&hspi3) != HAL_OK)
            return false;
        MX_SPI3_Init();
        bus_recovery_required = false;
    }
    if (HAL_SPI_GetState(&hspi3) != HAL_SPI_STATE_READY)
        return false;
    failed = false;
    dma_state = DMA_IDLE;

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
    if (!driver_tft_clear(TFT_BLACK))
        return false;
    /* Boot only: finish the DMA clear before enabling the panel. Runtime
     * drawing never waits here; app_ui_process() advances each job. */
    uint32_t start = HAL_GetTick();
    while (driver_tft_busy()) {
        driver_tft_process();
        if ((uint32_t)(HAL_GetTick() - start) >= 1000U) {
            fail_job();
            break;
        }
    }
    if (failed || !write_command(0x29U, NULL, 0U))
    {
        initialized = false;
        return false;
    }
    HAL_Delay(20U);
    return true;
}

static bool valid_rect(uint16_t x, uint16_t y, uint16_t width, uint16_t height)
{
    return initialized && x < TFT_WIDTH && y < TFT_HEIGHT &&
           width != 0U && height != 0U &&
           width <= TFT_WIDTH - x && height <= TFT_HEIGHT - y;
}

/* Success leaves CS asserted and DC high until the caller ends the transfer. */
static bool begin_pixels(uint16_t x, uint16_t y, uint16_t width, uint16_t height)
{
    if (!valid_rect(x, y, width, height))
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

    uint8_t command = 0x2CU;
    HAL_GPIO_WritePin(SPI3_CS_GPIO_Port, SPI3_CS_Pin, GPIO_PIN_RESET);
    HAL_GPIO_WritePin(SPI3_DC_GPIO_Port, SPI3_DC_Pin, GPIO_PIN_RESET);
    if (HAL_SPI_Transmit(&hspi3, &command, 1U, TFT_SPI_TIMEOUT) != HAL_OK) {
        HAL_GPIO_WritePin(SPI3_CS_GPIO_Port, SPI3_CS_Pin, GPIO_PIN_SET);
        return false;
    }
    HAL_GPIO_WritePin(SPI3_DC_GPIO_Port, SPI3_DC_Pin, GPIO_PIN_SET);
    return true;
}

/* Build one region. The buffer is not modified while DMA is reading it. */
static bool prepare_region(void)
{
    uint16_t x = job.x, y = job.y, width = job.width, height = job.height;
    job.last_region = true;
    if (job.kind == JOB_UI) {
        y += job.index;
        height = 1U;
        for (unsigned int col = 0; col < TFT_WIDTH; ++col) {
            uint16_t color = tft_ui_strip_pixel(col, job.index, &job.band);
            pixels[col * 2U] = (uint8_t)(color >> 8);
            pixels[col * 2U + 1U] = (uint8_t)color;
        }
        job.last_region = ++job.index == 16U;
    } else if (job.kind == JOB_TEXT) {
        uint8_t ch = (uint8_t)job.text[job.index];
        if (ch < 32U || ch > 126U) ch = '?';
        const uint8_t *glyph = tft_font[ch - 32U];
        x += job.index * TFT_FONT_WIDTH;
        width = TFT_FONT_WIDTH;
        height = TFT_FONT_HEIGHT;
        for (uint16_t row = 0U; row < height; ++row) {
            for (uint16_t col = 0U; col < width; ++col) {
                bool ink = col / 2U < 5U && row / 2U < 7U &&
                           (glyph[col / 2U] & (1U << (row / 2U))) != 0U;
                uint16_t color = ink ? job.foreground : job.background;
                uint16_t offset = 2U * (row * width + col);
                pixels[offset] = (uint8_t)(color >> 8);
                pixels[offset + 1U] = (uint8_t)color;
            }
        }
        job.last_region = ++job.index == job.length;
    } else {
        if (job.kind == JOB_RECT) {
            switch (job.index++) {
            case 0: height = 1U; break;
            case 1: y += height - 1U; height = 1U; break;
            case 2: width = 1U; break;
            default: x += width - 1U; width = 1U; break;
            }
            job.last_region = job.index == 4U;
        } else if (job.kind == JOB_LINE) {
            x = (uint16_t)job.line_x;
            y = (uint16_t)job.line_y;
            width = height = 1U;
            job.last_region = job.line_x == job.end_x && job.line_y == job.end_y;
            if (!job.last_region) {
                int32_t twice_error = 2 * job.error;
                if (twice_error >= job.dy) { job.error += job.dy; job.line_x += job.sx; }
                if (twice_error <= job.dx) { job.error += job.dx; job.line_y += job.sy; }
            }
        }
        /* Small regions only need their actual payload. Larger solid regions
         * reuse one full buffer for every DMA chunk, including the last one. */
        uint32_t bytes = (uint32_t)width * height * 2U;
        uint16_t fill_bytes = bytes < sizeof(pixels) ? bytes : sizeof(pixels);
        for (uint16_t i = 0U; i < fill_bytes; i += 2U) {
            pixels[i] = (uint8_t)(job.foreground >> 8);
            pixels[i + 1U] = (uint8_t)job.foreground;
        }
    }
    job.remaining = (uint32_t)width * height * 2U;
    return begin_pixels(x, y, width, height);
}

bool driver_tft_busy(void)
{
    return job.kind != JOB_NONE;
}

bool driver_tft_failed(void)
{
    return failed;
}

void driver_tft_tx_complete(void)
{
    /* HAL has waited for the final SPI bit before invoking this callback. */
    if (dma_state == DMA_WAIT)
        dma_state = DMA_DONE;
}

void driver_tft_tx_error(void)
{
    if (dma_state != DMA_IDLE)
        dma_state = DMA_ERROR;
}

void driver_tft_process(void)
{
    if (!driver_tft_busy())
        return;
    /* Sample once: an IRQ changing WAIT to ERROR between separate reads must
     * never let execution fall through and start another transfer. */
    dma_state_t state = dma_state;
    if (state == DMA_ERROR) {
        fail_job();
        return;
    }
    if (state == DMA_WAIT) {
        if ((uint32_t)(HAL_GetTick() - dma_started_ms) >= TFT_DMA_TIMEOUT)
            fail_job();
        return;
    }
    if (state == DMA_DONE) {
        dma_state = DMA_IDLE;
        if (job.remaining == 0U) {
            HAL_GPIO_WritePin(SPI3_CS_GPIO_Port, SPI3_CS_Pin, GPIO_PIN_SET);
            if (job.last_region) {
                job.kind = JOB_NONE;
                return;
            }
        }
    }
    if (job.remaining == 0U && !prepare_region()) {
        fail_job();
        return;
    }
    uint16_t count = job.remaining > sizeof(pixels) ? sizeof(pixels) : job.remaining;
    /* Solid regions reuse the same pixels across chunks. A glyph fits in one
     * chunk. CS stays low throughout the complete region, including gaps. */
    job.remaining -= count;
    dma_started_ms = HAL_GetTick();
    dma_state = DMA_WAIT;
    __DMB();
    if (HAL_SPI_Transmit_DMA(&hspi3, pixels, count) != HAL_OK)
        fail_job();
}

static bool submit(job_kind_t kind, uint16_t x, uint16_t y, uint16_t width,
                    uint16_t height, uint16_t foreground)
{
    if (driver_tft_busy() || !valid_rect(x, y, width, height))
        return false;
    job.x = x;
    job.y = y;
    job.width = width;
    job.height = height;
    job.foreground = foreground;
    job.index = 0U;
    job.remaining = 0U;
    job.kind = kind;
    failed = false;
    return true;
}

bool driver_tft_fill_rect(uint16_t x, uint16_t y, uint16_t width,
                          uint16_t height, uint16_t rgb565)
{
    return submit(JOB_FILL, x, y, width, height, rgb565);
}

bool driver_tft_clear(uint16_t rgb565)
{
    return driver_tft_fill_rect(0U, 0U, TFT_WIDTH, TFT_HEIGHT, rgb565);
}

bool driver_tft_pixel(uint16_t x, uint16_t y, uint16_t rgb565)
{
    return driver_tft_fill_rect(x, y, 1U, 1U, rgb565);
}

bool driver_tft_rect(uint16_t x, uint16_t y, uint16_t width,
                     uint16_t height, uint16_t rgb565)
{
    return submit(width == 1U || height == 1U ? JOB_FILL : JOB_RECT,
                  x, y, width, height, rgb565);
}

bool driver_tft_line(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1,
                     uint16_t rgb565)
{
    if (driver_tft_busy() || !valid_rect(x0, y0, 1U, 1U) || !valid_rect(x1, y1, 1U, 1U))
        return false;
    if (y0 == y1)
        return driver_tft_fill_rect(x0 < x1 ? x0 : x1, y0,
                                     (x0 < x1 ? x1 - x0 : x0 - x1) + 1U,
                                     1U, rgb565);
    if (x0 == x1)
        return driver_tft_fill_rect(x0, y0 < y1 ? y0 : y1, 1U,
                                     (y0 < y1 ? y1 - y0 : y0 - y1) + 1U,
                                     rgb565);
    job.line_x = x0;
    job.line_y = y0;
    job.end_x = x1;
    job.end_y = y1;
    job.dx = x1 > x0 ? x1 - x0 : x0 - x1;
    job.dy = -(y1 > y0 ? y1 - y0 : y0 - y1);
    job.sx = x0 < x1 ? 1 : -1;
    job.sy = y0 < y1 ? 1 : -1;
    job.error = job.dx + job.dy;
    return submit(JOB_LINE, x0, y0, 1U, 1U, rgb565);
}

bool driver_tft_text_bg(uint16_t x, uint16_t y, const char *text,
                        uint16_t foreground, uint16_t background)
{
    if (driver_tft_busy() || text == NULL || !valid_rect(x, y, 1U, 1U))
        return false;
    if (*text == '\0')
        return true;
    if (TFT_FONT_HEIGHT > TFT_HEIGHT - y)
        return false;
    uint16_t capacity = (TFT_WIDTH - x) / TFT_FONT_WIDTH;
    uint16_t length = 0U;
    while (text[length] != '\0') {
        if (length == capacity)
            return false;
        ++length;
    }
    /* Caller may immediately reuse its string after successful submission. */
    memcpy(job.text, text, length + 1U);
    job.length = length;
    job.background = background;
    return submit(JOB_TEXT, x, y, length * TFT_FONT_WIDTH, TFT_FONT_HEIGHT, foreground);
}

bool driver_tft_text(uint16_t x, uint16_t y, const char *text, uint16_t rgb565)
{
    return driver_tft_text_bg(x, y, text, rgb565, TFT_BLACK);
}

bool driver_tft_ui_band(uint16_t y, const char *text, uint16_t foreground,
                        uint16_t background, bool large, unsigned int part)
{
    if (driver_tft_busy() || text == NULL || part > (large ? 1U : 0U) ||
        !valid_rect(0U, y, TFT_WIDTH, 16U)) return false;
    size_t length = 0U;
    size_t capacity = large ? 10U : 16U;
    while (text[length] != '\0') {
        if (length == capacity) return false;
        ++length;
    }
    tft_ui_band_t band = {0};
    band.bg = background;
    band.spans[0] = (tft_ui_span_t){.x = 20U, .width = 200U,
        .fg = foreground, .large = large, .part = (uint8_t)part};
    memcpy(band.spans[0].text, text, length + 1U);
    return driver_tft_ui_strip(y, &band);
}

bool driver_tft_ui_strip(uint16_t y, const tft_ui_band_t *band)
{
    if (driver_tft_busy() || band == NULL || band->surface > 2U ||
        !valid_rect(0U, y, TFT_WIDTH, 16U))
        return false;
    if (band->surface_width &&
        (band->surface_x > TFT_WIDTH || band->surface_width < 8U ||
         band->surface_width > TFT_WIDTH - band->surface_x)) return false;
    for (unsigned int i = 0; i < TFT_UI_SPANS; ++i) {
        const tft_ui_span_t *s = &band->spans[i];
        size_t length = 0;
        while (length <= TFT_UI_TEXT_CAPACITY && s->text[length] != '\0') ++length;
        if (length > TFT_UI_TEXT_CAPACITY || s->x > TFT_WIDTH ||
            s->width > TFT_WIDTH - s->x ||
            length * tft_ui_cell_width(s) > s->width ||
            s->part > (s->large ? 1U : 0U) || s->align > TFT_UI_CENTER)
            return false;
    }
    job.band = *band;
    return submit(JOB_UI, 0U, y, TFT_WIDTH, 16U, band->bg);
}
