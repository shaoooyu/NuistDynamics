#include "app_ui.h"
#include "config.h"
#include "driver_tft.h"

#if APP_UI_DISPLAY_TEST
#include <stdio.h>

static uint8_t test_step;
static uint32_t test_count;
static uint32_t test_updated_ms;

static void display_test(uint32_t now_ms)
{
    /* One DMA job at a time. A failed transfer stops the demo for inspection. */
    if (driver_tft_busy() || driver_tft_failed())
        return;

    bool accepted;
    switch (test_step) {
    case 0:
        accepted = driver_tft_text(12U, 40U,
                                  TFT_USE_DMA ? "SPI DMA TEST" : "SPI POLL TEST", TFT_CYAN);
        break;
    case 1:
        accepted = driver_tft_text(12U, 64U, "ABC xyz 0123456789", TFT_WHITE);
        break;
    case 2:
        accepted = driver_tft_text(12U, 88U, "+-*/=<>!?%()[]{}", TFT_YELLOW);
        break;
    case 3:
        accepted = driver_tft_text_bg(12U, 112U, "WHITE ON BLUE",
                                       TFT_WHITE, TFT_BLUE);
        break;
    case 4:
        accepted = driver_tft_fill_rect(12U, 152U, 64U, 32U, TFT_RED);
        break;
    case 5:
        accepted = driver_tft_fill_rect(88U, 152U, 64U, 32U, TFT_GREEN);
        break;
    case 6:
        accepted = driver_tft_fill_rect(164U, 152U, 64U, 32U, TFT_BLUE);
        break;
    case 7:
        accepted = driver_tft_line(12U, 208U, 227U, 208U, TFT_WHITE);
        break;
    case 8:
        accepted = driver_tft_rect(12U, 224U, 216U, 44U, TFT_CYAN);
        break;
    case 9:
        accepted = driver_tft_text(24U, 238U,
                                  TFT_USE_DMA ? "DMA ACTIVE" : "POLL ACTIVE", TFT_GREEN);
        break;
    default: {
        if ((uint32_t)(now_ms - test_updated_ms) < 500U)
            return;
        char text[21];
        int length = snprintf(text, sizeof(text), "COUNT: %06lu",
                              (unsigned long)test_count);
        if (length > 0 && (size_t)length < sizeof(text) &&
            driver_tft_text(12U, 288U, text, TFT_WHITE)) {
            test_count = (test_count + 1U) % 1000000U;
            test_updated_ms = now_ms;
        }
        return;
    }
    }
    if (accepted)
        ++test_step;
}
#endif

bool app_ui_init(void)
{
#if APP_UI_DISPLAY_TEST
    test_step = 0U;
    test_count = 0U;
    test_updated_ms = 0U;
#endif
    /* Runs before the control timer starts; no full-screen refresh at runtime. */
    return driver_tft_init() &&
           driver_tft_text(12U, 12U, "NuistDynamics", TFT_WHITE);
}

void app_ui_process(uint32_t now_ms)
{
    driver_tft_process();
#if APP_UI_DISPLAY_TEST
    display_test(now_ms);
#endif
    /* UI actions will consume driver_key_get_event() here later.
     * Vehicle control is owned by app_control. */
}
