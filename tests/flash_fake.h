/* In-memory Flash with erase/write failure injection. Included by host tests. */
#include "driver_flash.h"
static uint8_t flash_data[2][DRIVER_FLASH_AREA_SIZE];
static unsigned int erase_count;
static int fail_word = -1;
static bool fail_erase;
static bool run_during_write;
bool driver_flash_read(unsigned int area, size_t offset, void *data, size_t size)
{
    assert(area < 2 && offset + size <= DRIVER_FLASH_AREA_SIZE);
    memcpy(data, flash_data[area] + offset, size);
    return true;
}
bool driver_flash_erase(unsigned int area)
{
    if (fail_erase) return false;
    assert(area < 2);
    memset(flash_data[area], 0xFF, DRIVER_FLASH_AREA_SIZE);
    ++erase_count;
    return true;
}
bool driver_flash_write(unsigned int area, size_t offset, const void *data, size_t size)
{
    assert(area < 2 && offset + size <= DRIVER_FLASH_AREA_SIZE && !(size % 8));
    if (run_during_write) {
        app_control_request_balance(true);
        assert(!app_control_balance_requested());
        driver_comm_command.run = true;
        driver_comm_command.valid = true;
        driver_comm_command.timestamp_ms = HAL_GetTick();
        app_control_tick();
        assert(app_control_mode == APP_CONTROL_STOP);
    }
    for (size_t i = 0; i < size; i += 8) {
        if (fail_word == 0) {
            /* Partial doubleword, including the final commit marker. */
            memcpy(flash_data[area] + offset + i, (const uint8_t *)data + i, 3);
            return false;
        }
        if (fail_word > 0) --fail_word;
        for (unsigned int b = 0; b < 8; ++b) assert(flash_data[area][offset + i + b] == 0xFF);
        memcpy(flash_data[area] + offset + i, (const uint8_t *)data + i, 8);
    }
    return true;
}
