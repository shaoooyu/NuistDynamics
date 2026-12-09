#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

/* Fixed 23 bytes: A5 6C, little-endian v5 identifier, length, 16 padded
 * payload bytes, CRC16/CCITT-FALSE (little endian) over bytes 2..20. */
enum { REAR_WIRE_BYTES = 23, REAR_STOP_ACK = 0x295, REAR_PHASE_INFO = 0x296,
       REAR_PHASE_DETAIL = 0x297, REAR_KEEPALIVE = 0x215 };
typedef struct { uint8_t bytes[REAR_WIRE_BYTES], used; } RearParser;
static inline uint16_t rear_crc(const uint8_t *p, unsigned n)
{
    uint16_t crc = 0xffff;
    while (n--) {
        crc ^= (uint16_t)*p++ << 8;
        for (unsigned i=0; i<8; ++i)
            crc = (crc & 0x8000) ? (uint16_t)((crc << 1) ^ 0x1021) : (uint16_t)(crc << 1);
    }
    return crc;
}
static inline void rear_encode(uint8_t *b, unsigned id, const uint8_t *p, unsigned n)
{
    b[0]=0xa5; b[1]=0x6c; b[2]=(uint8_t)id; b[3]=(uint8_t)(id>>8); b[4]=(uint8_t)n;
    memset(b+5,0,16);
    if (n) memcpy(b+5,p,n);
    uint16_t crc=rear_crc(b+2,19);
    b[21]=(uint8_t)crc; b[22]=(uint8_t)(crc>>8);
}
/* 1 = complete frame, -1 = invalid frame, 0 = gathering. On damage retain
 * any following sync prefix, including one embedded in the broken payload. */
static inline int rear_parse(RearParser *r, uint8_t byte)
{
    uint8_t *b=r->bytes;
    if (!r->used && byte!=0xa5) return 0;
    if (r->used==1 && byte!=0x6c) { r->used=(byte==0xa5); return 0; }
    b[r->used++]=byte;
    if (r->used<REAR_WIRE_BYTES) return 0;
    r->used=0;
    if (b[4]<=16 && rear_crc(b+2,19)==(uint16_t)(b[21] | b[22]<<8)) return 1;
    for (unsigned i=1;i<REAR_WIRE_BYTES;++i) {
        if (b[i]==0xa5 && (i+1==REAR_WIRE_BYTES || b[i+1]==0x6c)) {
            r->used=REAR_WIRE_BYTES-i; memmove(b,b+i,r->used); break;
        }
    }
    return -1;
}
