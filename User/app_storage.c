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
/* v5..v17 read-only migration. v17 appends feedback_profile=0. v16 retains fast/moving modes, appends profile=0.
 * v15 retains response; new modes default OFF. v13 used the v1 equilibrium semantics;
 * retain its LQR/legacy prefix, reset ONLY equilibrium to v2 defaults OFF.
 * v14 preserves the entire validated v2 configuration, appending response=1.
 * No boot-time flash write. */
#define STORAGE_VERSION 18UL
#define STORAGE_COMMIT UINT64_C(0x53A6C901B24E7D08)
typedef struct {
    uint32_t magic, version, sequence, active, occupied;
    app_balance_tuning_t slots[APP_STORAGE_SLOTS];
    uint32_t crc, reserved[2];
    uint64_t commit;
} storage_record_t;
_Static_assert(sizeof(app_balance_tuning_t) == 264U, "Bump storage version when tuning layout changes");
_Static_assert(offsetof(storage_record_t, commit) == 1616U, "Storage layout must be stable");
_Static_assert(sizeof(storage_record_t) == 1624U, "Storage layout must be stable");
_Static_assert(offsetof(storage_record_t, slots) == 20U &&
               offsetof(storage_record_t, crc) == 1604U, "Serialized header/payload layout");
/* Serialized slot stride and retained prefix are different for retired periodic
 * fields (v8/9) and the replaced equilibrium v1 algorithm (v13). All versions
 * use one decoder; migrations never write Flash at boot. */
typedef struct { uint16_t stride, retained; } storage_layout_t;
static const storage_layout_t layouts[] = {
    {128,128}, {160,160}, {192,192}, {204,192}, {204,192},
    {192,192}, {212,212}, {216,216}, {240,216}, {244,244},
    {248,248}, {256,256}, {260,260}, {264,264}
};
_Static_assert(sizeof(layouts)/sizeof(layouts[0]) == STORAGE_VERSION-4, "Missing Flash layout");
_Static_assert(sizeof(storage_record_t)<=DRIVER_FLASH_AREA_SIZE,"Record exceeds flash area");
_Static_assert(offsetof(storage_record_t,commit)%8==0,"Flash alignment");
static storage_record_t stored_record;
/* Boot and STOP-only main-loop transactions share this workspace. Never used
 * by an ISR; stored_record remains untouched until verification succeeds. */
static storage_record_t workspace;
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
    uint32_t header[5], checksum;
    uint64_t commit;
    if (!driver_flash_read(area,0,header,sizeof(header)) || header[0]!=STORAGE_MAGIC ||
        header[1]<5 || header[1]>STORAGE_VERSION || header[3]!=0 || !(header[4]&1U) ||
        (header[4]&~((1U<<APP_STORAGE_SLOTS)-1U))) return false;
    storage_layout_t layout=layouts[header[1]-5];
    size_t crc_offset=sizeof(header)+APP_STORAGE_SLOTS*layout.stride;
    size_t commit_offset=(crc_offset+12U+7U)&~(size_t)7U;
    /* Commit first; CRC is checked on original bytes BEFORE any migration. */
    if (!driver_flash_read(area,commit_offset,&commit,sizeof(commit)) || commit!=STORAGE_COMMIT ||
        !driver_flash_read(area,0,record,commit_offset+sizeof(commit))) return false;
    unsigned char *bytes=(unsigned char *)record;
    memcpy(&checksum,bytes+crc_offset,sizeof(checksum));
    if (memcmp(record,header,sizeof(header)) || checksum!=crc32(record,crc_offset)) return false;
    /* Expand backwards in place so no unread compact slot is overwritten.
     * One slot on the stack replaces a permanent full legacy record. */
    for (unsigned i=APP_STORAGE_SLOTS; i-- > 0;) {
        app_balance_tuning_t slot=*app_balance_defaults();
        memcpy(&slot,bytes+sizeof(header)+i*layout.stride,layout.retained);
        migrate_wheel_limit(&slot,header[1]);
        if ((header[4]&(1U<<i)) && !app_storage_tuning_valid(&slot)) return false;
        record->slots[i]=slot;
    }
    record->crc=0; record->reserved[0]=record->reserved[1]=0;
    record->commit=STORAGE_COMMIT;
    return true;
}

static bool verify_payload(unsigned area, const storage_record_t *record)
{
    uint8_t block[64];
    const uint8_t *expected=(const uint8_t *)record;
    const size_t end=offsetof(storage_record_t,commit);
    for (size_t offset=0;offset<end;offset+=sizeof(block)) {
        size_t count=end-offset < sizeof(block) ? end-offset : sizeof(block);
        if (!driver_flash_read(area,offset,block,count) || memcmp(block,expected+offset,count)) return false;
    }
    return true;
}

void app_storage_init(void)
{
    memset(&stored_record, 0, sizeof(stored_record));
    stored_area = -1;
    storage_record_t *candidate=&workspace;
    for (unsigned int area = 0; area < 2U; ++area) {
        if (read_record(area, candidate) && (stored_area < 0 ||
            (int32_t)(candidate->sequence - stored_record.sequence) > 0)) {
            stored_record = *candidate;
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
        storage_record_t *next=&workspace;
        *next = stored_record;
        next->magic = STORAGE_MAGIC;
        next->version = STORAGE_VERSION;
        next->sequence = stored_record.sequence + 1U;
        next->active = 0U;
        next->occupied |= (1U << slot) | 1U;
        next->slots[0] = *tuning;
        next->slots[slot] = *tuning;
        next->crc = crc32(next, offsetof(storage_record_t, crc));
        next->reserved[0] = next->reserved[1] = 0U;
        next->commit = STORAGE_COMMIT;
        unsigned int area = stored_area == 0 ? 1U : 0U;
        /* Never erase the currently committed copy. Program commit last. */
        if (!driver_flash_erase(area) ||
            !driver_flash_write(area, 0, next, offsetof(storage_record_t, commit)) ||
            !verify_payload(area,next) ||
            !driver_flash_write(area, offsetof(storage_record_t, commit), &next->commit, sizeof(next->commit)) ||
            !read_record(area, next)) goto done;
        stored_record = *next;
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
