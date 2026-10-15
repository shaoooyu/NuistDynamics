#ifndef DRIVER_KEY_H
#define DRIVER_KEY_H

#include <stdint.h>

typedef enum {
    DRIVER_KEY_NONE = 0,
    DRIVER_KEY_UP,
    DRIVER_KEY_LEFT,
    DRIVER_KEY_RIGHT,
    DRIVER_KEY_CENTER,
    DRIVER_KEY_DOWN
} driver_key_t;

/* Owns five GPIO inputs and debounce state. */
void driver_key_init(void);
void driver_key_process(uint32_t now_ms);
driver_key_t driver_key_get_event(void);

#endif
