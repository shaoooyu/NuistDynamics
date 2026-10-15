#ifndef DRIVER_TFT_H
#define DRIVER_TFT_H

#include <stdbool.h>
#include <stdint.h>

#define TFT_WIDTH  240U
#define TFT_HEIGHT 320U

#define TFT_BLACK   0x0000U
#define TFT_WHITE   0xFFFFU
#define TFT_RED     0xF800U
#define TFT_GREEN   0x07E0U
#define TFT_BLUE    0x001FU
#define TFT_YELLOW  0xFFE0U
#define TFT_CYAN    0x07FFU
#define TFT_MAGENTA 0xF81FU

/* Owns SPI3 and CS/DC/RESET. Uses blocking transfers.
 * Call only from the main loop with interrupts enabled. */
bool driver_tft_init(void);
bool driver_tft_clear(uint16_t rgb565);
bool driver_tft_fill_rect(uint16_t x, uint16_t y, uint16_t width,
                          uint16_t height, uint16_t rgb565);

/* Reserved interfaces; not implemented yet. */
void driver_tft_process(void);
bool driver_tft_text(uint16_t x, uint16_t y, const char *text,
                     uint16_t rgb565);

#endif
