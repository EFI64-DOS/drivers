// SPDX-License-Identifier: MIT OR GPL-2.0-only OR GPL-3.0-or-later
#include "fw.h"

// IEEE 1212 CRC-16, x^16 + x^12 + x^5 + 1. Feed bits MSB first.
uint16_t FwCrc(const uint32_t *words, unsigned count) {
    uint16_t state = 0;
    for (unsigned i = 0; i < count; i++) {
        for (uint32_t bit = 1u << 31; bit; bit >>= 1) {
            unsigned feedback = (state >> 15) ^ !!(words[i] & bit);
            state <<= 1;
            if (feedback) state ^= 0x1021;
        }
    }
    return state;
}

typedef struct {
    FwLink *link;
    uint16_t node;
    uint32_t words[256];
    uint8_t fetched[256];
} Rom;

static int fetch(Rom *r, unsigned index) {
    if (index >= 256) return 0;
    if (!r->fetched[index])
        r->fetched[index] = FwReadQuad(r->link, r->node, FW_ROM_BASE + 4*index,
                                     &r->words[index]);
    return r->fetched[index];
}

// Return an exclusive end index. A directory may only refer forward,
// outside its own entries, so malformed offsets cannot create cycles.
static unsigned section(Rom *r, unsigned index) {
    if (!fetch(r,index)) return 0;
    unsigned count = r->words[index] >> 16;
    if (!index) {
        if ((count >> 8) != 4 || (count & 255) < 4) return 0;
        count &= 255;
    }
    unsigned end = index + 1 + count;
    if (!count || end > 256) return 0;
    for (unsigned j = index+1; j < end; j++)
        if (!fetch(r,j)) return 0;
    return FwCrc(r->words+index+1,count) == (uint16_t)r->words[index] ? end : 0;
}

static void scanUnit(Rom *r, unsigned start) {
    unsigned end = section(r,start), issuer = 0, protocol = 0, port = 0;
    for (unsigned j = start+1; j < end; j++) {
        unsigned value = r->words[j] & 0xffffff;
        switch (r->words[j] >> 24) {
        case 0x12: issuer = value; break;
        case 0x13: protocol = value; break;
        case 0x54: port = value; break;
        }
    }
    if (issuer != 0x609e || protocol != 0x10483 || !port) return;
    uint64_t agent = UINT64_C(0xfffff0000000) + port*4;
    for (unsigned j = start+1; j < end; j++) {
        unsigned first = j, limit = j+1;
        if (r->words[j] >> 24 == 0xd4) {
            unsigned sub = j + (r->words[j] & 0xffffff);
            if (sub < end) continue;
            limit = section(r,sub);
            first = sub+1;
        }
        for (unsigned k = first; k < limit; k++)
            if (r->words[k] >> 24 == 0x14)
                FwLogin(r->link,r->node,(uint16_t)r->words[k],agent);
    }
}

void FwScan(FwLink *link, uint16_t node) {
    Rom rom = {.link=link, .node=node};
    if (!section(&rom,0) || rom.words[1] != 0x31333934) return;
    unsigned end = section(&rom,5);
    for (unsigned i = 6; i < end; i++) {
        unsigned unit = i + (rom.words[i] & 0xffffff);
        if (rom.words[i] >> 24 == 0xd1 && unit >= end) scanUnit(&rom,unit);
    }
}
