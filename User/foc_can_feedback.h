#ifndef FOC_CAN_FEEDBACK_H
#define FOC_CAN_FEEDBACK_H

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* Bounded snapshots, owned only by RX. Frames carry tag + 7 bytes. */
#define FOC_CAN_PROTOCOL_VERSION 4U
#define FOC_FEEDBACK_BYTES 21U

#define FOC_FEEDBACK_WINDOW 8U
#define FOC_FRAGMENT_TIMEOUT_MS 10U
typedef struct {
    uint32_t began_ms;
    uint8_t data[FOC_FEEDBACK_BYTES], tag, mask;
    bool used, closed;
} foc_feedback_slot_t;

typedef struct {
    foc_feedback_slot_t slots[FOC_FEEDBACK_WINDOW];
    uint32_t last_input_ms;
    uint8_t latest_tag, published_tag;
    bool tracking, published;
} foc_feedback_assembler_t;

static inline bool foc_feedback_push(foc_feedback_assembler_t *a, uint8_t part,
                                     const uint8_t frame[8], uint32_t now,
                                     uint8_t payload[FOC_FEEDBACK_BYTES])
{
    if (part >= 3U) return false;
    uint8_t tag = frame[0];
    if (!a->tracking || (uint32_t)(now - a->last_input_ms) >= FOC_FRAGMENT_TIMEOUT_MS) {
        memset(a, 0, sizeof(*a));
        a->tracking = true;
        a->latest_tag = tag;
    }
    uint8_t delta = (uint8_t)(tag - a->latest_tag);
    if (delta && delta < 128U) {
        a->latest_tag = tag;
        for (unsigned i = 0U; i < FOC_FEEDBACK_WINDOW; ++i) {
            if (a->slots[i].used && (uint8_t)(tag - a->slots[i].tag) >= FOC_FEEDBACK_WINDOW)
                a->slots[i].used = false;
        }
    } else if (delta >= 128U && (uint8_t)(a->latest_tag - tag) >= FOC_FEEDBACK_WINDOW) {
        return false;
    }
    a->last_input_ms = now;
    /* A late old group must never replace an already published newer one. */
    delta = (uint8_t)(tag - a->published_tag);
    if (a->published && (!delta || delta >= 128U)) return false;

    foc_feedback_slot_t *s = &a->slots[tag % FOC_FEEDBACK_WINDOW];
    if (!s->used || s->tag != tag) {
        memset(s, 0, sizeof(*s));
        s->used = true;
        s->tag = tag;
        s->began_ms = now;
    }
    if (s->closed) return false;
    if ((uint32_t)(now - s->began_ms) >= FOC_FRAGMENT_TIMEOUT_MS) {
        s->closed = true;
        return false;
    }
    uint8_t bit = (uint8_t)(1U << part);
    uint8_t *destination = s->data + 7U * part;
    if ((s->mask & bit) && memcmp(destination, frame + 1, 7U) != 0) {
        s->closed = true;
        return false;
    }
    memcpy(destination, frame + 1, 7U);
    s->mask |= bit;
    if (s->mask != 7U) return false;
    s->closed = true;
    /* v4 has no version byte or padding; byte20 is Vbus high byte. */
    memcpy(payload, s->data, FOC_FEEDBACK_BYTES);
    a->published = true;
    a->published_tag = tag;
    return true;
}

#endif
