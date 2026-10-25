#include "driver_key.h"

#include "main.h"
#include <stdbool.h>

static driver_key_t raw_key;
static driver_key_t stable_key;
static driver_key_t pending_key;
static uint32_t changed_ms;
static uint32_t center_pressed_ms;
static bool center_long_pending;

/* Contacts to GND, with pull-ups configured by MX_GPIO_Init. */
static driver_key_t read_key(void)
{
    if (HAL_GPIO_ReadPin(GPIOD, GPIO_PIN_8) == GPIO_PIN_RESET) return DRIVER_KEY_UP;
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_14) == GPIO_PIN_RESET) return DRIVER_KEY_LEFT;
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_13) == GPIO_PIN_RESET) return DRIVER_KEY_RIGHT;
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_15) == GPIO_PIN_RESET) return DRIVER_KEY_CENTER;
    if (HAL_GPIO_ReadPin(GPIOB, GPIO_PIN_12) == GPIO_PIN_RESET) return DRIVER_KEY_DOWN;
    return DRIVER_KEY_NONE;
}

void driver_key_init(void)
{
    raw_key = read_key();
    /* A key held during boot is not a new press. Require release first so
     * the home-page balance button cannot start the vehicle at power-on. */
    stable_key = raw_key;
    pending_key = DRIVER_KEY_NONE;
    center_long_pending = false;
    changed_ms = HAL_GetTick();
}

void driver_key_process(uint32_t now_ms)
{
    driver_key_t key = read_key();

    /* A release or another direction cancels the hold immediately, even
     * before release debounce, so an interrupted press cannot start later. */
    if (key != DRIVER_KEY_CENTER) center_long_pending = false;

    if (key != raw_key) {
        raw_key = key;
        changed_ms = now_ms;
    }

    if (key != stable_key &&
        (uint32_t)(now_ms - changed_ms) >= DRIVER_KEY_DEBOUNCE_MS) {
        /* Accept a new press only after all contacts have been released. */
        if (stable_key == DRIVER_KEY_NONE && pending_key == DRIVER_KEY_NONE) {
            pending_key = key;
            if (key == DRIVER_KEY_CENTER) {
                center_pressed_ms = now_ms;
                center_long_pending = true;
            }
        }
        stable_key = key;
    }

    if (center_long_pending && stable_key == DRIVER_KEY_CENTER &&
        pending_key == DRIVER_KEY_NONE &&
        (uint32_t)(now_ms - center_pressed_ms) >= DRIVER_KEY_LONG_PRESS_MS) {
        pending_key = DRIVER_KEY_CENTER_LONG;
        center_long_pending = false;
    }
}

driver_key_t driver_key_get_event(void)
{
    driver_key_t key = pending_key;
    pending_key = DRIVER_KEY_NONE;
    return key;
}
