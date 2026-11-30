#ifndef FOC_CAN_FEEDBACK_H
#define FOC_CAN_FEEDBACK_H

#include "wheel_can.h"
#include "driver_motor.h"

/* Owned by CAN RX. Only a fast packet publishes a new control sample. */
typedef struct {
    driver_motor_protocol_feedback_t sample;
    uint32_t operation_ms, electrical_ms, uptime_ms;
    bool version_seen, electrical_seen;
} foc_feedback_cache_t;

static inline bool foc_feedback_receive(foc_feedback_cache_t *cache, unsigned kind,
                                        const uint8_t p[8], uint32_t now)
{
    driver_motor_protocol_feedback_t *s = &cache->sample;
    switch (kind) {
    case WHEEL_OPERATION - WHEEL_FAST:
        cache->version_seen = p[0] == WHEEL_CAN_VERSION;
        if (cache->version_seen) {
            s->setup_operation = p[1];
            s->setup_result = p[2];
            s->init_phase = p[3];
            s->setup_sequence = wheel_u16(p + 4);
            s->ilimit_ma = wheel_u16(p + 6);
            cache->operation_ms = now;
        }
        return false;
    case WHEEL_ELECTRICAL - WHEEL_FAST:
        s->vq_mv = (int16_t)wheel_i16(p);
        s->vbus_mv = wheel_u16(p + 2);
        cache->uptime_ms = wheel_u16(p + 4) | ((uint32_t)wheel_u16(p + 6) << 16);
        cache->electrical_ms = now;
        cache->electrical_seen = true;
        return false;
    case 0:
        if (!cache->version_seen || now - cache->operation_ms >= 100U)
            return false;
        s->iq_ma = wheel_i16(p) * 2;
        s->rpm_x10 = wheel_rpm_x10(p);
        s->applied_control_sequence = wheel_u16(p + 4);
        s->status = wheel_u16(p + 6) & 0x1fffU;
        if (!cache->electrical_seen || now - cache->electrical_ms >= 100U) {
            s->vq_mv = 0;
            s->vbus_mv = 0;
        }
        return true;
    default:
        return false;
    }
}
#endif
