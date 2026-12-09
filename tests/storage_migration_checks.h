/* Construct legacy wire records independently of the storage implementation. */
static uint32_t legacy_crc32(const uint8_t *bytes, size_t size)
{
    uint32_t crc = UINT32_MAX;
    for (size_t i = 0; i < size; ++i) {
        crc ^= bytes[i];
        for (unsigned bit = 0; bit < 8; ++bit)
            crc = (crc >> 1) ^ ((crc & 1U) ? 0xEDB88320UL : 0);
    }
    return ~crc;
}

static void legacy_storage_migration(void)
{
    for (unsigned version = 5; version <= 18; ++version) {
        fresh_setup();
        app_balance_tuning_t expected = *app_balance_defaults();
        expected.dynamic.k = 123;
        expected.dynamic.mode = 2;
        expected.filter.mode = 2;
        if (version == 9) expected.wheel_limit_rpm = 2000;
        if (version >= 6) expected.slow.mode = 1;
        if (version >= 7) expected.observer.mode = 2;
        if (version>=11) { expected.slow.mode=2; expected.momentum.mode=2; expected.momentum.gain_max=1.5f; }
        if (version>=12) expected.lqr.mode=2;
        if (version>=14) {expected.equilibrium.mode=2;expected.momentum.mode=1;expected.lqr_wheel_scale=1.5f;}
        if(version==15) expected.lqr_response_scale=1.25f;
        if(version==16) {expected.fast_mode=2;expected.equilibrium_moving_mode=1;}
        if(version==18)expected.lqr_feedback_profile=1;
        size_t slot_bytes = version == 18 ? 264 : version == 17 ? 260 : version == 16 ? 256 : version == 15 ? 248 : version == 14 ? 244 : version == 13 ? 240 : version == 12 ? 216 : version == 11 ? 212 : version == 5 ? 128 : version == 6 ? 160 : (version == 7 || version == 10) ? 192 : 204;
        size_t crc_offset = 20 + 6 * slot_bytes;
        size_t commit_offset = (crc_offset + 12 + 7) & ~(size_t)7;
        uint8_t record[1624] = {0};
        const uint32_t header[] = {0x4E444335, version, 42, 0, 63};
        memcpy(record, header, sizeof(header));
        app_balance_tuning_t old = expected;
        /* Previously saved v1 ON must not silently become the faster v2 ON. */
        if(version==13) {old.equilibrium.mode=2;old.equilibrium.cutoff_hz=.1f;old.equilibrium.slew_rad_s=.001396263402f;}
        old.wheel_limit_rpm = version < 9 ? 2000 : expected.wheel_limit_rpm;
        memcpy(record + 20, &old, version >= 11 ? slot_bytes : slot_bytes < 192 ? slot_bytes : 192);
        old.wheel_limit_rpm = 1500; /* Explicitly lower backup trip stays intact. */
        memcpy(record + 20 + 3 * slot_bytes, &old, version >= 11 ? slot_bytes : slot_bytes < 192 ? slot_bytes : 192);
        if (version == 8 || version == 9) {
            /* Live periodic ON in old flash must not affect retained tuning. */
            const float tail[] = {2, 6, .03f};
            memcpy(record + 20 + 192, tail, sizeof(tail));
            memcpy(record + 20 + 3 * slot_bytes + 192, tail, sizeof(tail));
        }
        /* Exercise in-place expansion all the way to the final slot, with
         * distinct values that expose accidentally overwritten compact input. */
        for(unsigned i=1;i<6;++i) if(i!=3) {
            app_balance_tuning_t extra=expected;extra.dynamic.k=123+(float)i;
            if(version<9)extra.wheel_limit_rpm=2000;
            memcpy(record+20+i*slot_bytes,&extra,version==13 ? 216 : version>=11 ? slot_bytes : slot_bytes<192 ? slot_bytes : 192);
        }
        uint32_t crc = legacy_crc32(record, crc_offset);
        memcpy(record + crc_offset, &crc, 4);
        const uint64_t commit = UINT64_C(0x53A6C901B24E7D08);
        memcpy(record + commit_offset, &commit, 8);
        memcpy(flash_data[0], record, commit_offset + 8);
        unsigned erases = erase_count;
        app_storage_init();
        assert(app_storage_has_saved() && erase_count == erases);
        assert(!memcmp(app_balance_current_tuning(), &expected, sizeof(expected)));
        app_balance_tuning_t backup;
        assert(app_storage_read_slot(3, &backup));
        assert(backup.wheel_limit_rpm == 1500);
        backup.wheel_limit_rpm = expected.wheel_limit_rpm;
        assert(!memcmp(&backup, &expected, sizeof(expected)));
        for(unsigned i=1;i<6;++i) if(i!=3) {
            assert(app_storage_read_slot(i,&backup));
            assert(backup.dynamic.k==123+(float)i);
            backup.dynamic.k=expected.dynamic.k;
            assert(!memcmp(&backup,&expected,sizeof(expected)));
        }
        flash_data[0][24] ^= 1;
        app_storage_init();
        assert(!app_storage_has_saved());
        flash_data[0][24] ^= 1;
        app_storage_init();
        assert(app_storage_save(1, &expected) == APP_STORAGE_OK);
        assert(erase_count == erases + 1);
        uint32_t saved_version;
        memcpy(&saved_version, flash_data[1] + 4, 4);
        assert(saved_version == 18U); /* Flash format migration version. */
        assert(!memcmp(flash_data[0], record, commit_offset + 8));
        app_balance_init();
        app_storage_init();
        assert(!memcmp(app_balance_current_tuning(), &expected, sizeof(expected)));
    }
    puts("Storage: legacy CRC, defaults, backup slots and alternate-area migration passed");
}
