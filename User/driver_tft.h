#ifndef DRIVER_TFT_H
#define DRIVER_TFT_H

#include <stdbool.h>
#include <stdint.h>

#define TFT_WIDTH  240U
#define TFT_HEIGHT 320U
#define TFT_FONT_WIDTH  12U
#define TFT_FONT_HEIGHT 16U

#define TFT_BLACK   0x0000U
#define TFT_WHITE   0xFFFFU
#define TFT_RED     0xF800U
#define TFT_GREEN   0x07E0U
#define TFT_BLUE    0x001FU
#define TFT_YELLOW  0xFFE0U
#define TFT_CYAN    0x07FFU
#define TFT_MAGENTA 0xF81FU

/* Owns SPI3 and CS/DC/RESET. Main-loop only, interrupts enabled.
 * Call CubeMX MX_GPIO_Init(), MX_DMA_Init(), MX_SPI3_Init() before init().
 * SPI speed, mode, GPIO and DMA configuration belong to CubeMX; init() normally
 * initializes only the panel. Failed-abort recovery reuses MX_SPI3_Init().
 * init() blocks for panel reset and the initial DMA clear; call at startup.
 * Drawing submits ONE job: true = accepted, false = busy/invalid/not initialized.
 * Pixel payloads always use DMA. Short commands use bounded blocking SPI transfers in
 * process(). Call process() frequently (app_ui already does this).
 * busy() remains true until process() retires the last DMA transfer.
 * failed() reports the last accepted job's failure, cleared on a new job/init.
 * Hardware failures can leave a partial drawing. Retry only after !busy();
 * if abort failed, init() is required before more jobs can be accepted. */
bool driver_tft_init(void);
void driver_tft_process(void);
bool driver_tft_busy(void);
bool driver_tft_failed(void);
bool driver_tft_clear(uint16_t rgb565);
bool driver_tft_fill_rect(uint16_t x, uint16_t y, uint16_t width,
                          uint16_t height, uint16_t rgb565);

bool driver_tft_pixel(uint16_t x, uint16_t y, uint16_t rgb565);
bool driver_tft_line(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1,
                     uint16_t rgb565);
bool driver_tft_rect(uint16_t x, uint16_t y, uint16_t width,
                     uint16_t height, uint16_t rgb565);

/* Fixed 12x16 cells, printable ASCII (32..126); other bytes become '?'.
 * Single line, no wrapping/newline handling. text() uses a black background.
 * Entire cells are overwritten; pad shorter replacement strings with spaces.
 * The string is copied internally on submission (at most 20 characters).
 * NULL/out-of-bounds arguments return false before drawing. Empty text is a
 * no-op at valid coordinates when idle; it does not clear the failure flag. */
bool driver_tft_text(uint16_t x, uint16_t y, const char *text,
                     uint16_t rgb565);
bool driver_tft_text_bg(uint16_t x, uint16_t y, const char *text,
                        uint16_t foreground, uint16_t background);

/* A retained 240x16 strip with independently positioned text fields. No full
 * framebuffer: the driver copies a strip and rasterizes one DMA scanline. */
#define TFT_UI_SPANS 3U
#define TFT_UI_TEXT_CAPACITY 20U
typedef enum { TFT_UI_LEFT, TFT_UI_RIGHT, TFT_UI_CENTER } tft_ui_align_t;
typedef struct {
    char text[TFT_UI_TEXT_CAPACITY + 1U];
    uint16_t x, width, fg;
    bool large;
    bool compact;    /* 10x16 captions, ignored for large glyphs. */
    bool bold;
    uint8_t part;
    tft_ui_align_t align;
} tft_ui_span_t;
typedef struct {
    uint16_t bg;
    uint16_t rule_color;
    bool rule;       /* Bottom hairline, inset 12px. */
    bool selected;   /* Left selection rail. */
    bool divider;    /* Center divider for paired measurements. */
    uint16_t surface_color;
    /* Zero width preserves the standard x=8..232 panel bounds. */
    uint16_t surface_x, surface_width;
    uint16_t surface_right_color;
    bool surface_split_color; /* Independent right-hand paired panel color. */
    uint8_t surface; /* 0 = canvas, 1 = inset panel, 2 = paired panels. */
    bool surface_top, surface_bottom;
    bool short_rule;
    tft_ui_span_t spans[TFT_UI_SPANS];
} tft_ui_band_t;

static inline unsigned int tft_ui_cell_width(const tft_ui_span_t *span)
{
    return span->large ? 20U : span->compact ? 10U : 12U;
}
bool driver_tft_ui_strip(uint16_t y, const tft_ui_band_t *band);

/* Compatibility helper: 12x16 or 20x32 text at x=20, part 0/1 for large. */
bool driver_tft_ui_band(uint16_t y, const char *text, uint16_t foreground,
                        uint16_t background, bool large, unsigned int part);

/* IRQ hooks, dispatched only for SPI3 by hal_callbacks.c. */
void driver_tft_tx_complete(void);
void driver_tft_tx_error(void);

#endif
