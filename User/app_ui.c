#include "app_ui.h"
#include "config.h"
#include "driver_key.h"
#include "driver_tft.h"

#if APP_UI_KEY_TEST
#include <stdio.h>

static uint8_t key_test_row;
static uint32_t key_test_count;
static const char *key_test_name;

static void key_display_test(void)
{
    /* Consume presses even while the screen is busy. */
    driver_key_t key = driver_key_get_event();
    if (key != DRIVER_KEY_NONE) {
        switch (key) {
        case DRIVER_KEY_UP:     key_test_name = "UP";     break;
        case DRIVER_KEY_LEFT:   key_test_name = "LEFT";   break;
        case DRIVER_KEY_RIGHT:  key_test_name = "RIGHT";  break;
        case DRIVER_KEY_CENTER: key_test_name = "CENTER"; break;
        case DRIVER_KEY_DOWN:   key_test_name = "DOWN";   break;
        default: return;
        }
        ++key_test_count;
        if (key_test_row > 1U)
            key_test_row = 1U;
    }

    if (driver_tft_busy() || driver_tft_failed() || key_test_row > 2U)
        return;

    char text[20];
    switch (key_test_row) {
    case 0:
        snprintf(text, sizeof(text), "KEY TEST");
        break;
    case 1:
        /* Pad the name to erase a previous, longer direction. */
        snprintf(text, sizeof(text), "LAST: %-6s", key_test_name);
        break;
    default:
        snprintf(text, sizeof(text), "COUNT: %10lu", (unsigned long)key_test_count);
        break;
    }
    if (driver_tft_text(12U, (uint16_t)(40U + 24U * key_test_row), text,
                        key_test_row == 0U ? TFT_CYAN : TFT_WHITE))
        ++key_test_row;
}
#elif APP_UI_IMU_TEST
#include "driver_imu.h"
#include "main.h"
#include <math.h>
#include <stdio.h>
#include <string.h>

static uint8_t imu_row;
static uint32_t imu_updated_ms;
static uint32_t imu_age_ms;
static driver_imu_data_t imu_sample;

/* Fixed-point output avoids enabling newlib-nano's floating printf. */
static void imu_value_text(char *text, size_t size, const char *label,
                           float value, const char *unit)
{
    if (!imu_sample.valid || !isfinite(value) || fabsf(value) > 9999.9f) {
        snprintf(text, size, "%s: --- %s", label, unit);
        return;
    }
    int32_t tenths = (int32_t)(value * 10.0f + (value < 0.0f ? -0.5f : 0.5f));
    uint32_t magnitude = (uint32_t)(tenths < 0 ? -tenths : tenths);
    snprintf(text, size, "%s:%c%4lu.%lu %s", label,
             tenths < 0 ? '-' : '+', (unsigned long)(magnitude / 10U),
             (unsigned long)(magnitude % 10U), unit);
}

static void imu_display_test(uint32_t now_ms)
{
    if (driver_tft_busy() || driver_tft_failed())
        return;
    if (imu_row == 1U && (uint32_t)(now_ms - imu_updated_ms) < 200U)
        return;

    if (imu_row == 1U) {
        /* Only the copy is protected; formatting and drawing run with IRQs on. */
        uint32_t primask = __get_PRIMASK();
        __disable_irq();
        imu_sample = driver_imu_data;
        __set_PRIMASK(primask);
        imu_updated_ms = HAL_GetTick();
        imu_age_ms = (uint32_t)(imu_updated_ms - imu_sample.timestamp_ms);
    }

    char text[20]; /* 19 cells from x=12 to the right edge. */
    uint16_t color = TFT_WHITE;
    switch (imu_row) {
    case 0:
        snprintf(text, sizeof(text), "CH040 IMU TEST");
        color = TFT_CYAN;
        break;
    case 1:
        snprintf(text, sizeof(text), "IMU: %s", !imu_sample.valid ? "WAIT DATA" :
                 imu_age_ms > IMU_TIMEOUT_MS ? "TIMEOUT" : "OK");
        color = !imu_sample.valid ? TFT_YELLOW :
                imu_age_ms > IMU_TIMEOUT_MS ? TFT_RED : TFT_GREEN;
        break;
    case 2:
        imu_value_text(text, sizeof(text), "ROLL", imu_sample.roll_rad *
                       57.2957795f, "deg");
        break;
    case 3:
        imu_value_text(text, sizeof(text), "RATE", imu_sample.roll_rate_rad_s *
                       57.2957795f, "d/s");
        break;
    case 4:
        imu_value_text(text, sizeof(text), "AX", imu_sample.accel_x_m_s2, "m/s2");
        break;
    case 5:
        imu_value_text(text, sizeof(text), "AY", imu_sample.accel_y_m_s2, "m/s2");
        break;
    case 6:
        imu_value_text(text, sizeof(text), "AZ", imu_sample.accel_z_m_s2, "m/s2");
        break;
    case 7:
        if (imu_sample.valid)
            snprintf(text, sizeof(text), "AGE:%10lu ms", (unsigned long)imu_age_ms);
        else
            snprintf(text, sizeof(text), "AGE: --- ms");
        break;
    default:
        if (imu_sample.valid)
            snprintf(text, sizeof(text), "RX:%10lu ms",
                     (unsigned long)imu_sample.timestamp_ms);
        else
            snprintf(text, sizeof(text), "RX: --- ms");
        break;
    }
    /* Overwrite the full row, including remnants of longer previous values. */
    size_t length = strlen(text);
    memset(text + length, ' ', sizeof(text) - 1U - length);
    text[sizeof(text) - 1U] = '\0';
    if (driver_tft_text(12U, (uint16_t)(40U + 24U * imu_row), text, color)) {
        if (++imu_row > 8U)
            imu_row = 1U;
    }
}
#elif APP_UI_DISPLAY_TEST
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
    driver_key_init();
#if APP_UI_KEY_TEST
    key_test_row = 0U;
    key_test_count = 0U;
    key_test_name = "NONE";
#elif APP_UI_IMU_TEST
    imu_row = 0U;
    imu_updated_ms = HAL_GetTick() - 200U;
#elif APP_UI_DISPLAY_TEST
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
    driver_key_process(now_ms);
    driver_tft_process();
#if APP_UI_KEY_TEST
    key_display_test();
#elif APP_UI_IMU_TEST
    imu_display_test(now_ms);
#elif APP_UI_DISPLAY_TEST
    display_test(now_ms);
#endif
    /* Outside the key test, events remain available for future UI actions.
     * Vehicle control is owned by app_control. */
}
