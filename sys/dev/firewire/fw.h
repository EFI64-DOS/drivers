// SPDX-License-Identifier: MIT OR GPL-2.0-only OR GPL-3.0-or-later
#pragma once
#include <stdint.h>

enum { FW_PAYLOAD = 512, FW_COMPLETE = 17, FW_PENDING = 18 };
#define FW_ROM_BASE UINT64_C(0xfffff0000400)

// OHCI headers are native-endian. Inline quadlet payloads and SBP-2
// structures are byte strings in big-endian order.
typedef struct {
    uint32_t header[4];
    uint8_t body[FW_PAYLOAD];
    unsigned length;
} FwPacket;

typedef struct {
    uint16_t id;
    int (*transmit)(int reply, const FwPacket *packet);
    int (*receive)(int reply, FwPacket *packet);
    int (*progress)(void);
} FwLink;

static inline unsigned FwType(const FwPacket *p) { return (p->header[0] >> 4) & 15; }
static inline uint64_t FwAddress(const FwPacket *p) {
    return ((uint64_t)(p->header[1] & 65535) << 32) | p->header[2];
}
static inline unsigned FwHeaderSize(unsigned type) {
    return type == 2 || type == 4 || type == 14 ? 12 : 16;
}

void FireWireInit(void);
uint16_t FwCrc(const uint32_t *words, unsigned count);
void FwScan(FwLink *link, uint16_t node);
void FwLogin(FwLink *link, uint16_t node, uint16_t lun, uint64_t management);
int FwReadQuad(FwLink *link, uint16_t node, uint64_t address, uint32_t *result);
int FwWrite(FwLink *link, uint16_t node, uint64_t address, const void *data, unsigned size);
int FwService(FwLink *link);
int FwExchange(uint16_t node, uint64_t address, void *data, unsigned size, int put);
