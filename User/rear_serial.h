#pragma once
#include <stdbool.h>
#include <stdint.h>
bool RearSerialStart(void);
bool RearSerialSend(unsigned id, const uint8_t *data, unsigned len);
bool RearSerialBusy(void);
void RearSerialIRQ(void);
void RearSerialRxIRQ(void);
typedef struct {
    uint32_t overrun, framing, noise, parity, bad_packet, dma_late, dma_error;
} RearSerialErrors;
void RearSerialGetErrors(RearSerialErrors *out);
void RearSerialBadFrame(void);
void RearSerialReceive(unsigned id, const uint8_t *data, unsigned len);
