#ifndef WHEEL_CAN_H
#define WHEEL_CAN_H

#include <stdint.h>

/* Classic CAN, standard IDs. The rear wheel adds 0x10 to node-local IDs. */
enum {
    WHEEL_CAN_VERSION = 5, WHEEL_NODE_STRIDE = 0x10,
    WHEEL_ESTOP_ALL = 0x080, WHEEL_STOP = 0x081, WHEEL_ESTOP = 0x082,
    WHEEL_SETUP = 0x202, WHEEL_CURRENT = 0x203, WHEEL_SPEED = 0x204,
    WHEEL_FAST = 0x281, WHEEL_OPERATION = 0x282, WHEEL_ELECTRICAL = 0x283,
    WHEEL_TRACE_REPLY = 0x284
};

static inline uint16_t wheel_u16(const uint8_t *p)
{
    return (uint16_t)(p[0] | (uint16_t)p[1] << 8);
}
static inline int32_t wheel_i16(const uint8_t *p)
{
    int32_t v = wheel_u16(p);
    return v < 32768 ? v : v - 65536;
}
static inline void wheel_put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}
static inline void wheel_put_signed(uint8_t *p, int32_t v)
{
    wheel_put16(p, (uint16_t)(v < -32768 ? -32768 : v > 32767 ? 32767 : v));
}
static inline void wheel_command(uint8_t p[8], int16_t target, uint16_t slew_10ma_s,
                                 uint16_t arm_request, uint16_t sequence)
{
    wheel_put16(p, (uint16_t)target);
    wheel_put16(p + 2, slew_10ma_s);
    wheel_put16(p + 4, arm_request);
    wheel_put16(p + 6, sequence);
}
static inline void wheel_fast(uint8_t p[8], int32_t iq_ma, int32_t rpm_x10,
                              uint16_t applied, uint16_t flags)
{
    wheel_put_signed(p, iq_ma / 2);
    /* Keep 0.1 rpm resolution above the flywheel's overspeed/braking thresholds.
     * Bits 7:5 of the fault byte carry rpm[18:16], in signed two's complement. */
    if (rpm_x10 > 262143) rpm_x10 = 262143;
    if (rpm_x10 < -262144) rpm_x10 = -262144;
    wheel_put16(p + 2, (uint16_t)rpm_x10);
    wheel_put16(p + 4, applied);
    p[6] = (uint8_t)flags;
    p[7] = (uint8_t)(((flags >> 8) & 31U) | (((uint32_t)rpm_x10 >> 11) & 0xe0U));
}
static inline int32_t wheel_rpm_x10(const uint8_t p[8])
{
    int32_t bits = wheel_u16(p + 2) | ((int32_t)(p[7] & 0xe0U) << 11);
    return bits >= 262144 ? bits - 524288 : bits;
}
static inline void wheel_operation(uint8_t p[8], uint8_t op, uint8_t result,
                                   uint8_t phase, uint16_t sequence, uint16_t limit_ma)
{
    p[0] = WHEEL_CAN_VERSION;
    p[1] = op;
    p[2] = result;
    p[3] = phase;
    wheel_put16(p + 4, sequence);
    wheel_put16(p + 6, limit_ma);
}
#endif
