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
 * init() blocks for panel reset and the initial DMA clear; call at startup.
 * Drawing submits ONE job: true = accepted, false = busy/invalid/not initialized.
 * Normally pixels use DMA; config.h TFT_USE_DMA=0 selects a polling diagnostic
 * fallback (one blocking pixel chunk per process() call). Short commands use
 * bounded blocking SPI transfers in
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

/* IRQ hooks, dispatched only for SPI3 by hal_callbacks.c. */
void driver_tft_tx_complete(void);
void driver_tft_tx_error(void);

#endif
