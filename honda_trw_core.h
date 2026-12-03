#pragma once
/**
 * Honda TRW PPA-GF33 TPMS (FCC GQ4-36T) - platform independent core.
 * Port of rtl_433 src/devices/tpms_honda.c (merbanan/rtl_433#3447).
 *
 * RF: 315.000 MHz, 2-FSK ~+-25 kHz, PCM half-bit 50 us, IEEE 802.3 Manchester.
 * Raw stream starts with a 23-bit desync marker 0xDAE354 (top 23 bits),
 * followed by 8 Manchester-coded bytes: PP TT II II II II FF CC
 *   P pressure raw*0.2 PSI, T temp C+50, I 32-bit ID, F flags, C CRC-8/SMBUS (poly 7, init 0)
 *
 * Feed it (level, duration_us) pairs; call honda_core_flush() on a long gap.
 */
#include <stdint.h>
#include <stdbool.h>
#include <string.h>

#define HONDA_TE_US 50
#define HONDA_RAW_MAX 320 /* raw half-bits buffered per burst */
#define HONDA_MARKER_BITS 23

typedef struct {
    uint8_t raw[HONDA_RAW_MAX / 8];
    uint16_t n;
} HondaCore;

typedef struct {
    uint8_t b[8];
    uint32_t id;
    float psi;
    int temp_c;
    uint8_t flags;
} HondaFrame;

static inline void honda_core_reset(HondaCore* c) {
    memset(c, 0, sizeof(*c));
}

static inline int honda_bit(const uint8_t* buf, unsigned pos) {
    return (buf[pos >> 3] >> (7 - (pos & 7))) & 1;
}

static inline void honda_push(HondaCore* c, int bit) {
    if(c->n >= HONDA_RAW_MAX) return;
    if(bit) c->raw[c->n >> 3] |= (uint8_t)(0x80 >> (c->n & 7));
    c->n++;
}

static inline uint8_t honda_crc8(const uint8_t* d, int len) {
    uint8_t crc = 0;
    for(int i = 0; i < len; i++) {
        crc ^= d[i];
        for(int k = 0; k < 8; k++) crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^ 0x07) : (uint8_t)(crc << 1);
    }
    return crc;
}

/* Try to decode the buffered raw stream (optionally inverted). */
static inline bool honda_try(const HondaCore* c, bool invert, HondaFrame* out) {
    static const uint32_t marker = 0xDAE354 >> 1; /* 23 bits */
    if(c->n < HONDA_MARKER_BITS + 128) return false;
    for(unsigned start = 0; start + HONDA_MARKER_BITS + 128 <= c->n; start++) {
        uint32_t w = 0;
        for(unsigned i = 0; i < HONDA_MARKER_BITS; i++)
            w = (w << 1) | (uint32_t)(honda_bit(c->raw, start + i) ^ invert);
        if(w != marker) continue;
        uint8_t b[8] = {0};
        unsigned p = start + HONDA_MARKER_BITS;
        bool ok = true;
        for(int i = 0; i < 64; i++) {
            int b1 = honda_bit(c->raw, p++) ^ invert, b2 = honda_bit(c->raw, p++) ^ invert;
            if(b1 == b2) { ok = false; break; }
            if(b2) b[i >> 3] |= (uint8_t)(0x80 >> (i & 7));
        }
        if(!ok || honda_crc8(b, 7) != b[7]) continue;
        if(b[0] > 0 && b[0] < 50) continue; /* same plausibility filter as rtl_433 */
        memcpy(out->b, b, 8);
        out->psi = b[0] * 0.2f;
        out->temp_c = (int)b[1] - 50;
        out->id = ((uint32_t)b[2] << 24) | ((uint32_t)b[3] << 16) | ((uint32_t)b[4] << 8) | b[5];
        out->flags = b[6];
        return true;
    }
    return false;
}

/* End of burst: attempt decode, then clear. Returns true if a frame was found. */
static inline bool honda_core_flush(HondaCore* c, HondaFrame* out) {
    bool found = honda_try(c, false, out) || honda_try(c, true, out);
    honda_core_reset(c);
    return found;
}

/* Feed one level/duration. Returns true when a complete frame decoded. */
static inline bool honda_core_feed(HondaCore* c, bool level, uint32_t duration, HondaFrame* out) {
    uint32_t units = (duration + HONDA_TE_US / 2) / HONDA_TE_US;
    if(units == 0) return false; /* glitch */
    if(units > 4) {               /* gap / idle -> end of burst */
        bool f = honda_core_flush(c, out);
        return f;
    }
    for(uint32_t i = 0; i < units; i++) honda_push(c, level ? 1 : 0);
    if(c->n >= HONDA_RAW_MAX) return honda_core_flush(c, out);
    return false;
}
