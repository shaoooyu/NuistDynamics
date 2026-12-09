#include "app_capture.h"
bool app_capture_mark(uint32_t id) { (void)id; return false; }
app_capture_status_t app_capture_status(void) { return (app_capture_status_t){.state=APP_CAPTURE_EMPTY}; }
