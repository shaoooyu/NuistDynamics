#include <assert.h>
#include <stdio.h>
#include "driver_key.h"
#include "main.h"

static uint32_t now;
static uint16_t pressed_b, pressed_d;
uint32_t HAL_GetTick(void) { return now; }
GPIO_PinState HAL_GPIO_ReadPin(unsigned int port, uint16_t pin)
{
    return ((port == GPIOB ? pressed_b : pressed_d) & pin) ? GPIO_PIN_RESET : GPIO_PIN_SET;
}
static void advance(uint32_t ms)
{
    now += ms;
    driver_key_process(now);
}
static void release(void)
{
    pressed_b = pressed_d = 0U;
    advance(0U);
    advance(DRIVER_KEY_DEBOUNCE_MS);
    assert(driver_key_get_event() == DRIVER_KEY_NONE);
}
static void center_press(void)
{
    pressed_b = GPIO_PIN_15;
    advance(0U);
    advance(DRIVER_KEY_DEBOUNCE_MS - 1U);
    assert(driver_key_get_event() == DRIVER_KEY_NONE);
    advance(1U);
    assert(driver_key_get_event() == DRIVER_KEY_CENTER);
}
static void check_long_once(void)
{
    advance(DRIVER_KEY_LONG_PRESS_MS - 1U);
    assert(driver_key_get_event() == DRIVER_KEY_NONE);
    advance(1U);
    assert(driver_key_get_event() == DRIVER_KEY_CENTER_LONG);
    advance(3U * DRIVER_KEY_LONG_PRESS_MS);
    assert(driver_key_get_event() == DRIVER_KEY_NONE);
}
int main(void)
{
    /* Power-on holding never generates either event. */
    pressed_b = GPIO_PIN_15;
    driver_key_init();
    advance(2U * DRIVER_KEY_LONG_PRESS_MS);
    assert(driver_key_get_event() == DRIVER_KEY_NONE);
    release();
    center_press();
    check_long_once();
    release();

    /* A short tap and a raw release at the threshold cannot become a hold. */
    center_press();
    advance(100U);
    release();
    advance(DRIVER_KEY_LONG_PRESS_MS);
    assert(driver_key_get_event() == DRIVER_KEY_NONE);
    center_press();
    advance(DRIVER_KEY_LONG_PRESS_MS - 1U);
    pressed_b = 0U;
    advance(1U);
    assert(driver_key_get_event() == DRIVER_KEY_NONE);
    pressed_b = GPIO_PIN_15; /* Even a brief interruption cancels the hold. */
    advance(1U);
    advance(DRIVER_KEY_LONG_PRESS_MS);
    assert(driver_key_get_event() == DRIVER_KEY_NONE);
    release();

    /* Another direction cancels the center hold; all contacts must release. */
    center_press();
    pressed_b |= GPIO_PIN_14;
    advance(DRIVER_KEY_LONG_PRESS_MS);
    advance(DRIVER_KEY_DEBOUNCE_MS);
    assert(driver_key_get_event() == DRIVER_KEY_NONE);
    pressed_b = GPIO_PIN_15;
    advance(0U);
    advance(DRIVER_KEY_DEBOUNCE_MS + DRIVER_KEY_LONG_PRESS_MS);
    assert(driver_key_get_event() == DRIVER_KEY_NONE);
    release();

    /* Hold duration remains correct across the millisecond counter wrap. */
    now = UINT32_MAX - 500U;
    driver_key_init();
    center_press();
    check_long_once();
    release();

    pressed_b = GPIO_PIN_12;
    advance(0U);
    advance(DRIVER_KEY_DEBOUNCE_MS);
    assert(driver_key_get_event() == DRIVER_KEY_DOWN);
    advance(2U * DRIVER_KEY_LONG_PRESS_MS);
    assert(driver_key_get_event() == DRIVER_KEY_NONE);
    release();
    puts("Key debounce/long-press checks passed");
    return 0;
}
