#include "driver_comm.h"

volatile driver_comm_command_t driver_comm_command;
volatile driver_comm_status_t driver_comm_status;

bool driver_comm_init(void)
{
    driver_comm_command = (driver_comm_command_t){0};
    driver_comm_status = (driver_comm_status_t){0};
    /* Placeholder: hardware reception and protocol setup are not implemented. */
    return true;
}

void driver_comm_process(void)
{
    /* Placeholder: command parsing and status transmission will be added later. */
}
