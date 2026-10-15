#include "app_ui.h"

bool app_ui_init(void)
{
    /* Driver initialization and screen layout will be added in the UI stage. */
    return true;
}

void app_ui_process(uint32_t now_ms)
{
    (void)now_ms;
    /* Read keys and update the TFT/beeper here later. Vehicle control is
     * owned by app_control and does not consume UI request events. */
}
