#pragma once
#include <stdbool.h>
#include <stdint.h>

/* TIM7 counts microseconds. Each valid, consecutive IMU frame can trim one
 * interval. Shorten a late tick and lengthen an early tick. */
typedef struct {
    uint32_t sequence;
    bool valid;
} control_phase_t;

static inline uint16_t control_phase_period(control_phase_t *s, bool valid, uint32_t sequence,
                                            uint32_t now_cycles, uint32_t publish_cycles)
{
    enum { NOMINAL_US = 2000, TARGET_US = 200, MAX_TRIM_US = 20 };
    bool consecutive = valid && s->valid && sequence - s->sequence == 1U;
    s->sequence = sequence;
    s->valid = valid;
    uint32_t age_us = (now_cycles - publish_cycles) / 170U;
    if (!consecutive || age_us >= NOMINAL_US) return NOMINAL_US;

    int trim = (TARGET_US - (int)age_us) / 4;
    if (trim > MAX_TRIM_US) trim = MAX_TRIM_US;
    if (trim < -MAX_TRIM_US) trim = -MAX_TRIM_US;
    return (uint16_t)(NOMINAL_US + trim);
}
