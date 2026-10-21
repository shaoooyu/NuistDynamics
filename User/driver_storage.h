#ifndef DRIVER_STORAGE_H
#define DRIVER_STORAGE_H
#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>

/* Two independent 4 KiB areas reserved by the linker at the end of Flash.
 * Main loop only, outputs must be stopped for the complete transaction. */
#define DRIVER_STORAGE_AREA_SIZE 4096U
bool driver_storage_read(unsigned int area, size_t offset, void *data, size_t size);
bool driver_storage_erase(unsigned int area);
bool driver_storage_write(unsigned int area, size_t offset, const void *data, size_t size);
/* Called by NMI: handle only Flash ECC errors during guarded storage reads. */
bool driver_storage_nmi(void);
#endif
