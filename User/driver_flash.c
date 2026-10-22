#include "driver_flash.h"
#include "main.h"
#include <string.h>

#define FLASH_STORAGE_BASE 0x0807E000UL
static volatile bool read_in_progress;
static volatile bool read_ecc_error;

bool driver_flash_handle_ecc_nmi(void)
{
    if (read_in_progress && (__HAL_FLASH_GET_FLAG(FLASH_FLAG_ECCD) ||
                    __HAL_FLASH_GET_FLAG(FLASH_FLAG_ECCD2))) {
        read_ecc_error = true;
        __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ECCD | FLASH_FLAG_ECCD2);
        return true;
    }
    return false;
}

static bool valid_storage_range(unsigned int area, size_t offset, size_t size)
{
    /* Refuse remapped banks rather than erase a physical bank by mistake. */
    return area < 2U && offset <= DRIVER_FLASH_AREA_SIZE &&
           size <= DRIVER_FLASH_AREA_SIZE - offset && FLASH_SIZE == 512U * 1024U &&
           (SYSCFG->MEMRMP & SYSCFG_MEMRMP_FB_MODE) == 0U;
}

bool driver_flash_read(unsigned int area, size_t offset, void *data, size_t size)
{
    if (data == NULL || !valid_storage_range(area, offset, size)) return false;
    read_ecc_error = false;
    read_in_progress = true;
    __DSB();
    const volatile uint8_t *source = (const volatile uint8_t *)(uintptr_t)
        (FLASH_STORAGE_BASE + area * DRIVER_FLASH_AREA_SIZE + offset);
    for (size_t i = 0; i < size && !read_ecc_error; ++i) ((uint8_t *)data)[i] = source[i];
    __DSB();
    read_in_progress = false;
    return !read_ecc_error;
}

bool driver_flash_erase(unsigned int area)
{
    if (!valid_storage_range(area, 0U, DRIVER_FLASH_AREA_SIZE)) return false;
    uint32_t address = FLASH_STORAGE_BASE + area * DRIVER_FLASH_AREA_SIZE;
    bool dual = (FLASH->OPTR & FLASH_OPTR_DBANK) != 0U;
    FLASH_EraseInitTypeDef erase = {0};
    erase.TypeErase = FLASH_TYPEERASE_PAGES;
    erase.Banks = dual ? FLASH_BANK_2 : FLASH_BANK_1;
    erase.Page = dual ? (address - FLASH_BASE - 256U * 1024U) / FLASH_PAGE_SIZE :
                       (address - FLASH_BASE) / FLASH_PAGE_SIZE_128_BITS;
    erase.NbPages = dual ? 2U : 1U;
    uint32_t error;
    if (HAL_FLASH_Unlock() != HAL_OK) return false;
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
    bool ok = HAL_FLASHEx_Erase(&erase, &error) == HAL_OK;
    (void)HAL_FLASH_Lock();
    return ok;
}

bool driver_flash_write(unsigned int area, size_t offset, const void *data, size_t size)
{
    if (data == NULL || !valid_storage_range(area, offset, size) || (offset % 8U) || (size % 8U)) return false;
    if (HAL_FLASH_Unlock() != HAL_OK) return false;
    __HAL_FLASH_CLEAR_FLAG(FLASH_FLAG_ALL_ERRORS);
    bool ok = true;
    for (size_t i = 0; i < size; i += 8U) {
        uint64_t word;
        memcpy(&word, (const uint8_t *)data + i, sizeof(word));
        if (HAL_FLASH_Program(FLASH_TYPEPROGRAM_DOUBLEWORD,
                FLASH_STORAGE_BASE + area * DRIVER_FLASH_AREA_SIZE + offset + i, word) != HAL_OK) {
            ok = false;
            break;
        }
    }
    (void)HAL_FLASH_Lock();
    return ok;
}
