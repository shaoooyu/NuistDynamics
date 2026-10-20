#include "app_ui.h"
#include "config.h"
#include "driver_key.h"
#include "driver_tft.h"

bool app_ui_init(void)
{
    driver_key_init();
    return driver_tft_init() &&
           driver_tft_text(12U, 12U, "NuistDynamics", TFT_WHITE);
}

void app_ui_process(uint32_t now_ms)
{
    driver_key_process(now_ms);
    driver_tft_process();
}
