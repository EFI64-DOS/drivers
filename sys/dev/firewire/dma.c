// SPDX-License-Identifier: MIT OR GPL-2.0-only OR GPL-3.0-or-later
#include "dma.h"
#include <string.h>

FwMemory fwMemory;
_Static_assert(sizeof(FwDescriptor)==16 && sizeof(FwTransfer)%16==0,"OHCI descriptor alignment");

void FwPrepare(void) {
    for (unsigned i=0; i<2; i++) {
        FwStream *stream = &fwMemory.input[i];
        stream->current = stream->consumed = 0;
        for (unsigned j=0; j<FW_PAGES; j++) {
            FwDescriptor *d = &stream->entries[j];
            d->control = 0x200c0000 | FW_PAGE; // INPUT_MORE with unconditional branch
            d->buffer = FwPhysical(stream->bytes[j]);
            d->status = FW_PAGE;
            d->next = j+1==FW_PAGES ? 0 : FwPhysical(d+1)|1;
        }
    }
}

int FwQueue(int reply, const FwPacket *packet) {
    FwTransfer *t = &fwMemory.output[reply];
    if (packet->length > FW_PAYLOAD) return 0;
    unsigned headerSize = FwHeaderSize(FwType(packet));
    memcpy(t->header,packet->header,headerSize);
    t->immediate = (FwDescriptor){.control=0x02000000 | headerSize};
    FwDescriptor *last = &t->immediate;
    if (packet->length) {
        memcpy(t->bytes,packet->body,packet->length);
        last = &t->payload;
        *last = (FwDescriptor){.control=packet->length,.buffer=FwPhysical(t->bytes)};
    }
    last->control |= 0x103c0000; // OUTPUT_LAST, completion event, end of list
    return FwStartOutput(reply,packet->length ? 3 : 2);
}

// DMA updates the residual after each packet. Never advance the consumer
// until both header and trailer are present, even across a page boundary.
static int peek(FwStream *s, uint8_t *out, unsigned count) {
    unsigned page = s->current, start = s->consumed;
    while (count) {
        unsigned space = FW_PAGE-start;
        unsigned n = count<space ? count : space;
        if ((s->entries[page].status&65535) > space-n) return 0;
        __asm__ volatile("lfence" ::: "memory");
        memcpy(out,s->bytes[page]+start,n);
        out += n;
        count -= n;
        page = (page+1)%FW_PAGES;
        start = 0;
    }
    return 1;
}

int FwDequeue(int reply, FwPacket *packet) {
    FwStream *s = &fwMemory.input[reply];
    uint32_t raw[5+FW_PAYLOAD/4];
    if (!peek(s,(uint8_t *)raw,16)) return 0;
    unsigned code = (raw[0]>>4)&15, n = 0;
    switch (code) {
    case 0: case 2: case 4: case 5: case 6: case 14: break;
    case 1: case 7: case 9: case 11: n = raw[3]>>16; break;
    default: return -1;
    }
    unsigned head = FwHeaderSize(code);
    unsigned size = head + ((n+3)&~3u) + 4;
    if (size>sizeof raw) return -1;
    if (!peek(s,(uint8_t *)raw,size)) return 0;
    memcpy(packet->header,raw,head);
    packet->length = n;
    if (n) memcpy(packet->body,raw+4,n);
    s->consumed += size;
    if (s->consumed >= FW_PAGE) {
        unsigned old = s->current;
        unsigned tail = (old+FW_PAGES-1)%FW_PAGES;
        s->current = (old+1)%FW_PAGES;
        s->consumed -= FW_PAGE;
        s->entries[old].next = 0;
        s->entries[old].status = FW_PAGE;
        __asm__ volatile("sfence" ::: "memory");
        s->entries[tail].next = FwPhysical(s->entries+old)|1;
        FwResume(reply);
    }
    return (raw[size/4-1]>>16)&31;
}
