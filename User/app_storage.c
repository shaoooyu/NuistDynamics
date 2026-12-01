#include "app_storage.h"
#include "app_control.h"
#include "app_config.h"
#include "config.h"
#include "driver_flash.h"
#include "main.h"
#include <math.h>
#include <stddef.h>
#include <string.h>

#define STORAGE_MAGIC 0x4E444335UL
/* v5..v16 read-only migration. v16 retains fast/moving modes, appends profile=0.
 * v15 retains response; new modes default OFF. v13 used the v1 equilibrium semantics;
 * retain its LQR/legacy prefix, reset ONLY equilibrium to v2 defaults OFF.
 * v14 preserves the entire validated v2 configuration, appending response=1.
 * No boot-time flash write. */
#define STORAGE_VERSION 17UL
#define STORAGE_COMMIT UINT64_C(0x53A6C901B24E7D08)
typedef struct {
    uint32_t magic, version, sequence, active, occupied;
    app_balance_tuning_t slots[APP_STORAGE_SLOTS];
    uint32_t crc, reserved[2];
    uint64_t commit;
} storage_record_t;
_Static_assert(sizeof(app_balance_tuning_t) == 260U, "Bump storage version when tuning layout changes");
_Static_assert(offsetof(storage_record_t, commit) == 1592U, "Storage layout must be stable");
_Static_assert(sizeof(storage_record_t) == 1600U, "Storage layout must be stable");
typedef struct {
    uint32_t magic, version, sequence, active, occupied;
    unsigned char slots[APP_STORAGE_SLOTS][128];
    uint32_t crc, reserved[2];
    uint64_t commit;
} storage_v5_t;
_Static_assert(offsetof(storage_v5_t,commit)==800 && sizeof(storage_v5_t)==808,"v5 migration layout");
typedef struct {
    uint32_t magic, version, sequence, active, occupied;
    unsigned char slots[APP_STORAGE_SLOTS][160];
    uint32_t crc, reserved[2];
    uint64_t commit;
} storage_v6_t;
_Static_assert(offsetof(storage_v6_t,commit)==992 && sizeof(storage_v6_t)==1000,"v6 migration layout");

_Static_assert(sizeof(storage_record_t)<=DRIVER_FLASH_AREA_SIZE,"Record exceeds flash area");
_Static_assert(offsetof(storage_record_t,commit)%8==0,"Flash alignment");
static storage_record_t stored_record;
static int stored_area;

void app_storage_get_tuning(app_balance_tuning_t *tuning)
{
    if (tuning == NULL) return;
    uint32_t mask = __get_PRIMASK();
    __disable_irq();
    *tuning = *app_balance_current_tuning();
    __set_PRIMASK(mask);
}

bool app_storage_tuning_valid(const app_balance_tuning_t *tuning)
{
    return app_config_validate(tuning)==NULL;
}

bool app_storage_apply_tuning(const app_balance_tuning_t *tuning)
{
    return app_config_owner()==CONFIG_NONE && app_config_publish(tuning)==NULL;
}

bool app_storage_has_saved(void) { return stored_area>=0; }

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

static void migrate_wheel_limit(app_balance_tuning_t *tuning, uint32_t version)
{
    /* Upgrade the old factory trip point, preserving explicitly lower limits
     * and every unrelated tuning field. No flash write occurs during boot. */
    if (version < 9U && tuning->wheel_limit_rpm == 2000.0f)
        tuning->wheel_limit_rpm = WHEEL_TRIP_SPEED_RPM;
}

static bool read_record(unsigned int area, storage_record_t *record)
{
    uint64_t commit;
    uint32_t header[2];
    if(!driver_flash_read(area,0,header,sizeof(header)) || header[0]!=STORAGE_MAGIC) return false;
    if(header[1]>=5U && header[1]<=16U) {
        /* One shared scratch buffer for all old layouts; do not allocate
         * three permanent legacy records in the nearly-full MCU RAM. */
        static union { uint64_t align; unsigned char bytes[1576]; } legacy;
        size_t prefix=header[1]==16 ? 256U : header[1]==15 ? 248U : header[1]==14 ? 244U : header[1]==13 ? 240U : header[1]==12 ? 216U : header[1]==11 ? 212U : header[1]==5 ? 128U : header[1]==6 ? 160U : (header[1]==7 || header[1]==10) ? 192U : 204U;
        size_t crc_offset=20U+APP_STORAGE_SLOTS*prefix;
        size_t commit_offset=(crc_offset+12U+7U)&~7U;
        uint32_t active,occupied,sequence,checksum;
        if(!driver_flash_read(area,0,legacy.bytes,commit_offset+8U)) return false;
        memcpy(&sequence,legacy.bytes+8,4);memcpy(&active,legacy.bytes+12,4);
        memcpy(&occupied,legacy.bytes+16,4);memcpy(&checksum,legacy.bytes+crc_offset,4);
        memcpy(&commit,legacy.bytes+commit_offset,8);
        if(active || !occupied || !(occupied&1U) || (occupied&~((1U<<APP_STORAGE_SLOTS)-1U)) ||
           commit!=STORAGE_COMMIT || checksum!=crc32(legacy.bytes,crc_offset)) return false;
        memset(record,0,sizeof(*record));record->magic=STORAGE_MAGIC;record->version=header[1];
        record->sequence=sequence;record->occupied=occupied;
        for(unsigned i=0;i<APP_STORAGE_SLOTS;++i) {
            record->slots[i]=*app_balance_defaults();
            memcpy(&record->slots[i],legacy.bytes+20+i*prefix,
                   header[1]==13 ? 216U : header[1]>=11 ? prefix : prefix < 192U ? prefix : 192U);
            migrate_wheel_limit(&record->slots[i], header[1]);
            if((occupied&(1U<<i)) && !app_storage_tuning_valid(&record->slots[i])) return false;
        }
        return true; /* No boot-time write; explicit save migrates alternate area. */
    }
    /* Read commit first: an interrupted payload must never be used. */
    if (!driver_flash_read(area, offsetof(storage_record_t, commit), &commit, sizeof(commit)) ||
        commit != STORAGE_COMMIT || !driver_flash_read(area, 0, record, sizeof(*record))) return false;
    if (record->magic != STORAGE_MAGIC || record->version != STORAGE_VERSION ||
        record->active != 0U || record->occupied == 0U ||
        (record->occupied & ~((1U << APP_STORAGE_SLOTS) - 1U)) ||
        !(record->occupied & (1U << record->active)) ||
        record->crc != crc32(record, offsetof(storage_record_t, crc))) return false;
    for (unsigned int i = 0; i < APP_STORAGE_SLOTS; ++i) {
        migrate_wheel_limit(&record->slots[i], record->version);
        if ((record->occupied & (1U << i)) && !app_storage_tuning_valid(&record->slots[i])) return false;
    }
    return true;
}

void app_storage_init(void)
{
    memset(&stored_record, 0, sizeof(stored_record));
    stored_area = -1;
    storage_record_t candidate;
    for (unsigned int area = 0; area < 2U; ++area) {
        if (read_record(area, &candidate) && (stored_area < 0 ||
            (int32_t)(candidate.sequence - stored_record.sequence) > 0)) {
            stored_record = candidate;
            stored_area = (int)area;
        }
    }
    /* Boot only, before TIM7 starts. Loading RAM parameters must not depend on
     * a CAN stop handshake that has not run yet. Saves still require STOP ACK. */
    if (stored_area >= 0) app_balance_configure(&stored_record.slots[stored_record.active]);
}

unsigned int app_storage_active_slot(void) { return stored_record.active; }

bool app_storage_read_slot(unsigned int slot, app_balance_tuning_t *tuning)
{
    if (slot >= APP_STORAGE_SLOTS || tuning == NULL || !(stored_record.occupied & (1U << slot))) return false;
    *tuning = stored_record.slots[slot];
    return true;
}

static app_storage_result_t store(unsigned int slot, const app_balance_tuning_t *tuning, bool apply)
{
    if (slot >= APP_STORAGE_SLOTS || !app_storage_tuning_valid(tuning)) return APP_STORAGE_INVALID;
    if (!app_control_begin_parameter_update()) return APP_STORAGE_BUSY;
    if (!apply && memcmp(tuning,app_balance_current_tuning(),sizeof(*tuning))) {
        app_control_end_parameter_update(); return APP_STORAGE_INVALID;
    }
    /* Viewing/confirming unchanged factory defaults is not a first save. */
    if (apply && stored_area<0 && !memcmp(tuning,app_balance_current_tuning(),sizeof(*tuning))) {
        app_control_end_parameter_update(); return APP_STORAGE_OK;
    }
    bool changed = stored_record.version!=STORAGE_VERSION || !(stored_record.occupied & 1U) ||
                   memcmp(&stored_record.slots[0], tuning, sizeof(*tuning)) != 0 ||
                   !(stored_record.occupied & (1U << slot)) ||
                   memcmp(&stored_record.slots[slot], tuning, sizeof(*tuning)) != 0;
    app_storage_result_t result = APP_STORAGE_IO_ERROR;
    if (changed) {
        /* Main-loop-only transaction; avoid two full records on the small
         * Cortex-M interrupt-shared stack while HAL and IRQs are active. */
        static storage_record_t next;
        static storage_record_t check;
        next = stored_record;
        next.magic = STORAGE_MAGIC;
        next.version = STORAGE_VERSION;
        next.sequence = stored_record.sequence + 1U;
        next.active = 0U;
        next.occupied |= (1U << slot) | 1U;
        next.slots[0] = *tuning;
        next.slots[slot] = *tuning;
        next.crc = crc32(&next, offsetof(storage_record_t, crc));
        next.reserved[0] = next.reserved[1] = 0U;
        next.commit = STORAGE_COMMIT;
        unsigned int area = stored_area == 0 ? 1U : 0U;
        /* Never erase the currently committed copy. Program commit last. */
        if (!driver_flash_erase(area) ||
            !driver_flash_write(area, 0, &next, offsetof(storage_record_t, commit)) ||
            !driver_flash_read(area, 0, &check, offsetof(storage_record_t, commit)) ||
            memcmp(&check, &next, offsetof(storage_record_t, commit)) != 0 ||
            !driver_flash_write(area, offsetof(storage_record_t, commit), &next.commit, sizeof(next.commit)) ||
            !read_record(area, &check)) goto done;
        stored_record = next;
        stored_area = (int)area;
    }
    /* Commit and verify before publishing RAM, under the SAME STOP guard.
     * Failed writes leave applied/revision untouched. No-op commits must not
     * reset controller history or invalidate another unchanged draft. */
    if (apply && memcmp(tuning,app_balance_current_tuning(),sizeof(*tuning)))
        app_balance_configure(tuning);
    result = APP_STORAGE_OK;
done:
    app_control_end_parameter_update();
    return result;
}

app_storage_result_t app_storage_commit_current(const app_balance_tuning_t *tuning)
{
    return store(0U, tuning, true);
}

app_storage_result_t app_storage_save(unsigned int slot, const app_balance_tuning_t *tuning)
{
    return store(slot, tuning, false);
}
