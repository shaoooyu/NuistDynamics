#include "app_settings.h"
#include "driver_storage.h"
#include <stddef.h>
#include <string.h>

#define SETTINGS_MAGIC 0x4E445031UL
#define SETTINGS_VERSION 2UL
#define SETTINGS_COMMIT UINT64_C(0x53A6C901B24E7D08)
typedef struct {
    uint32_t magic, version, sequence, active, occupied;
    app_control_tuning_t slots[APP_SETTINGS_SLOTS];
    uint32_t crc, reserved[2];
    uint64_t commit;
} settings_record_t;
_Static_assert(sizeof(app_control_tuning_t) == 52U, "Bump storage version when tuning layout changes");
_Static_assert(offsetof(settings_record_t, commit) == 344U, "Storage layout must be stable");
_Static_assert(sizeof(settings_record_t) == 352U, "Storage layout must be stable");

static settings_record_t current;
static int current_area;

static uint32_t crc32(const void *data, size_t size)
{
    const uint8_t *bytes = data;
    uint32_t crc = UINT32_MAX;
    for (size_t i = 0; i < size; ++i) {
        crc ^= bytes[i];
        for (unsigned int bit = 0; bit < 8U; ++bit)
            crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320UL : 0U);
    }
    return ~crc;
}

static bool read_record(unsigned int area, settings_record_t *record)
{
    uint64_t commit;
    /* Read commit first: an interrupted payload must never be used. */
    if (!driver_storage_read(area, offsetof(settings_record_t, commit), &commit, sizeof(commit)) ||
        commit != SETTINGS_COMMIT || !driver_storage_read(area, 0, record, sizeof(*record))) return false;
    if (record->magic != SETTINGS_MAGIC || record->version != SETTINGS_VERSION ||
        record->active != 0U || record->occupied == 0U ||
        (record->occupied & ~((1U << APP_SETTINGS_SLOTS) - 1U)) ||
        !(record->occupied & (1U << record->active)) ||
        record->crc != crc32(record, offsetof(settings_record_t, crc))) return false;
    for (unsigned int i = 0; i < APP_SETTINGS_SLOTS; ++i)
        if ((record->occupied & (1U << i)) && !app_control_tuning_valid(&record->slots[i])) return false;
    return true;
}

void app_settings_init(void)
{
    memset(&current, 0, sizeof(current));
    current_area = -1;
    settings_record_t candidate;
    for (unsigned int area = 0; area < 2U; ++area) {
        if (read_record(area, &candidate) && (current_area < 0 ||
            (int32_t)(candidate.sequence - current.sequence) > 0)) {
            current = candidate;
            current_area = (int)area;
        }
    }
    if (current_area >= 0) (void)app_control_apply_tuning(&current.slots[current.active]);
}

unsigned int app_settings_active_slot(void) { return current.active; }

bool app_settings_load(unsigned int slot, app_control_tuning_t *tuning)
{
    if (slot >= APP_SETTINGS_SLOTS || tuning == NULL || !(current.occupied & (1U << slot))) return false;
    *tuning = current.slots[slot];
    return true;
}

app_settings_result_t app_settings_save(unsigned int slot, const app_control_tuning_t *tuning)
{
    if (slot >= APP_SETTINGS_SLOTS || !app_control_tuning_valid(tuning)) return APP_SETTINGS_INVALID;
    if (!app_control_storage_begin()) return APP_SETTINGS_BUSY;
    bool changed = !(current.occupied & 1U) ||
                   memcmp(&current.slots[0], tuning, sizeof(*tuning)) != 0 ||
                   !(current.occupied & (1U << slot)) ||
                   memcmp(&current.slots[slot], tuning, sizeof(*tuning)) != 0;
    app_settings_result_t result = APP_SETTINGS_IO_ERROR;
    if (changed) {
        /* Main-loop-only transaction; avoid two full records on the small
         * Cortex-M interrupt-shared stack while HAL and IRQs are active. */
        static settings_record_t next;
        static settings_record_t check;
        next = current;
        next.magic = SETTINGS_MAGIC;
        next.version = SETTINGS_VERSION;
        next.sequence = current.sequence + 1U;
        next.active = 0U;
        next.occupied |= (1U << slot) | 1U;
        next.slots[0] = *tuning;
        next.slots[slot] = *tuning;
        next.crc = crc32(&next, offsetof(settings_record_t, crc));
        next.reserved[0] = next.reserved[1] = 0U;
        next.commit = SETTINGS_COMMIT;
        unsigned int area = current_area == 0 ? 1U : 0U;
        /* Never erase the currently committed copy. Program commit last. */
        if (!driver_storage_erase(area) ||
            !driver_storage_write(area, 0, &next, offsetof(settings_record_t, commit)) ||
            !driver_storage_read(area, 0, &check, offsetof(settings_record_t, commit)) ||
            memcmp(&check, &next, offsetof(settings_record_t, commit)) != 0 ||
            !driver_storage_write(area, offsetof(settings_record_t, commit), &next.commit, sizeof(next.commit)) ||
            !read_record(area, &check)) goto done;
        current = next;
        current_area = (int)area;
    }
    result = app_control_apply_tuning(tuning) ? APP_SETTINGS_OK : APP_SETTINGS_BUSY;
done:
    app_control_storage_end();
    return result;
}
