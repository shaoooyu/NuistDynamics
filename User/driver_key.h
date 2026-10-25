#ifndef DRIVER_KEY_H
#define DRIVER_KEY_H

#include <stdint.h>

#define DRIVER_KEY_DEBOUNCE_MS 20U
#define DRIVER_KEY_LONG_PRESS_MS 1000U

typedef enum {
    DRIVER_KEY_NONE = 0,
    DRIVER_KEY_UP,
    DRIVER_KEY_LEFT,
    DRIVER_KEY_RIGHT,
    DRIVER_KEY_CENTER,
    DRIVER_KEY_DOWN,
    DRIVER_KEY_CENTER_LONG
} driver_key_t;

/* Main-loop interfaces. Initialize after MX_GPIO_Init. */
void driver_key_init(void);
/* Call frequently with HAL_GetTick(); press/release debounce is 20 ms. */
void driver_key_process(uint32_t now_ms);
/* Read and clear one pending event (NONE if empty); newer presses are dropped
 * until read. CENTER_LONG follows an accepted CENTER press after 1000 ms of
 * continuous holding, once per press. No other repeat until release/debounce.
 * Keys held during initialization generate neither press nor long events.
 * Multiple keys: UP > LEFT > RIGHT > CENTER > DOWN. */
driver_key_t driver_key_get_event(void);

#endif
