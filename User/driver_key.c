#include "driver_key.h"

static driver_key_t pending_key;

void driver_key_init(void)
{
    pending_key = DRIVER_KEY_NONE;
}

void driver_key_process(uint32_t now_ms)
{
    (void)now_ms;
    /* GPIO sampling and debounce will be added during UI bring-up. */
}

driver_key_t driver_key_get_event(void)
{
    driver_key_t key = pending_key;
    pending_key = DRIVER_KEY_NONE;
    return key;
}
