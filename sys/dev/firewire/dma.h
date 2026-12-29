// SPDX-License-Identifier: MIT OR GPL-2.0-only OR GPL-3.0-or-later
#pragma once
#include "fw.h"

enum { FW_PAGES=4, FW_PAGE=4096 };
typedef struct {
    uint32_t control, buffer;
    volatile uint32_t next, status;
} FwDescriptor;

typedef struct {
    FwDescriptor entries[FW_PAGES];
    unsigned current, consumed;
    uint8_t bytes[FW_PAGES][FW_PAGE] __attribute__((aligned(FW_PAGE)));
} FwStream;

typedef struct {
    FwDescriptor immediate;
    uint32_t header[4];
    FwDescriptor payload;
    uint8_t bytes[FW_PAYLOAD];
} FwTransfer;

typedef struct {
    uint32_t selfID[512], config[256];
    FwTransfer output[2];
    FwStream input[2];
} FwMemory;

extern FwMemory fwMemory;
static inline uint32_t FwPhysical(const void *memory) { return (uint32_t)(uintptr_t)memory; }

void FwPrepare(void);
int FwDequeue(int reply, FwPacket *packet);
int FwQueue(int reply, const FwPacket *packet);
int FwStartOutput(int reply, unsigned descriptors);
void FwResume(int reply);
