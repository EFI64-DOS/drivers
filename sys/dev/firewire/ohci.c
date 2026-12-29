// SPDX-License-Identifier: MIT OR GPL-2.0-only OR GPL-3.0-or-later
#include "dma.h"
#include "clock.h"
#include "fs.h"
#include "vmm.h"
#include <dev/pci/pci_scan.h>

// OHCI-1394 PCI register offsets, in bytes.
enum {
    RETRIES=8, ROM_HEADER=0x18, OPTIONS=0x20, GUID0=0x24, GUID1=0x28, ROM_MAP=0x34,
    HOST=0x50, HOST_CLEAR=0x54, SELF_BUFFER=0x64, SELF_COUNT=0x68,
    EVENTS=0x80, EVENTS_CLEAR=0x84, MASK_CLEAR=0x8c, LINK=0xe0, NODE=0xe8,
    PHY=0xec, CYCLE=0xf0, REQUESTS=0x100, PHYS_HI_CLEAR=0x114,
    PHYS_LO_CLEAR=0x11c, PHYS_LIMIT=0x120, TX=0x180, RX=0x1c0,
    RUN=0x8000, WAKE=0x1000, ACTIVE=0x400, DEAD=0x800,
    BUS_RESET=1<<17, SELF_READY=1<<16
};
static volatile uint32_t *base;
static uint32_t epoch;
static FwLink link;

static uint32_t get(unsigned offset) { return base[offset/4]; }
static void set(unsigned offset,uint32_t value) { base[offset/4]=value; }

static int waitBits(unsigned offset,uint32_t mask,uint32_t wanted,unsigned ms) {
    unsigned start=ClockUptimeMs();
    do {
        if ((get(offset)&mask)==wanted) return 1;
        __asm__ volatile("pause");
    } while (ClockUptimeMs()-start < ms);
    return 0;
}

static void settle(unsigned ms) {
    unsigned start=ClockUptimeMs();
    while (ClockUptimeMs()-start < ms) __asm__ volatile("pause");
}

static int connected(void) {
    return !(get(EVENTS)&BUS_RESET) && (get(NODE)>>31) && (get(SELF_COUNT)>>16)==epoch;
}

static int output(int reply,const FwPacket *packet) {
    unsigned context=TX+32*reply;
    set(context+4,RUN);
    if (!connected() || !waitBits(context,ACTIVE,0,100)) return 0;
    return FwQueue(reply,packet);
}

int FwStartOutput(int reply,unsigned descriptors) {
    FwTransfer *t=&fwMemory.output[reply];
    unsigned context=TX+32*reply;
    if (reply) t->immediate.status=((get(CYCLE)>>12)+8192)&65535;
    __asm__ volatile("sfence" ::: "memory");
    set(context+12,FwPhysical(t)|descriptors);
    set(context,RUN);
    FwDescriptor *last=descriptors==2 ? &t->immediate : &t->payload;
    unsigned start=ClockUptimeMs();
    for (;;) {
        unsigned status=last->status>>16;
        if (status) return status&31;
        if (!connected() || (get(context)&DEAD) || ClockUptimeMs()-start>=250) return 0;
    }
}

void FwResume(int reply) {
    __asm__ volatile("sfence" ::: "memory");
    set(RX+32*reply,WAKE);
}

static int input(int reply,FwPacket *p) {
    if (!connected() || (get(RX+32*reply)&DEAD)) return -1;
    return FwDequeue(reply,p);
}
static int progress(void) { return FwService(&link); }

static void publishRom(void) {
    uint32_t identity[]={0x31333934,0x8010,get(GUID0),get(GUID1)};
    uint32_t capabilities=0x0c0083c0;
    uint32_t prefix=0x04040000 | FwCrc(identity,4);
    uint32_t *rom=fwMemory.config;
    rom[0]=__builtin_bswap32(prefix);
    for (unsigned i=0;i<4;i++) rom[1+i]=__builtin_bswap32(identity[i]);
    rom[5]=__builtin_bswap32(0x10000 | FwCrc(&capabilities,1));
    rom[6]=__builtin_bswap32(capabilities);
    set(OPTIONS,identity[1]);
    set(ROM_HEADER,prefix);
    set(ROM_MAP,FwPhysical(rom));
}

static int initialize(void) {
    set(HOST,1u<<16);
    if (!waitBits(HOST,1u<<16,0,100)) return 0;
    set(MASK_CLEAR,UINT32_MAX);
    set(HOST,1u<<19); // PHY power
    settle(50);
    set(HOST_CLEAR,(1u<<30)|(1u<<18));
    set(PHYS_HI_CLEAR,UINT32_MAX);
    set(PHYS_LO_CLEAR,UINT32_MAX);
    set(PHYS_LIMIT,0);
    publishRom();
    FwPrepare();
    set(SELF_BUFFER,FwPhysical(fwMemory.selfID));
    set(RETRIES,0xffff0fff);
    set(EVENTS_CLEAR,UINT32_MAX);
    set(LINK,(1u<<20)|(1u<<9));
    set(HOST,1u<<17);
    for (unsigned i=0;i<2;i++) {
        set(RX+32*i+12,FwPhysical(fwMemory.input[i].entries)|1);
        set(RX+32*i,RUN);
    }
    set(PHY,0x417f); // Write PHY register 1, initiate reset.
    if (!waitBits(EVENTS,SELF_READY,SELF_READY,1500)) return 0;
    unsigned count=get(SELF_COUNT);
    unsigned words=(count>>2)&1023;
    epoch=count>>16;
    __asm__ volatile("lfence" ::: "memory");
    if ((count>>31) || !(words&1) || words>512 ||
        ((fwMemory.selfID[0]>>16)&255)!=(epoch&255)) return 0;
    set(EVENTS_CLEAR,BUS_RESET|SELF_READY);
    set(REQUESTS,1u<<31); // accept asynchronous requests on the local bus
    link=(FwLink){0xffc0|(get(NODE)&63),output,input,progress};
    settle(200);
    if (!connected()) return 0;
    for (unsigned i=1;i<words && connected();i+=2) {
        unsigned sid=fwMemory.selfID[i];
        if ((sid^fwMemory.selfID[i+1])!=UINT32_MAX || (sid&0xc00000)!=0x400000) continue;
        uint16_t peer=0xffc0|((sid>>24)&63);
        if (peer!=link.id && peer!=0xffff) FwScan(&link,peer);
    }
    return 1;
}

void FireWireInit(void) {
    if ((uintptr_t)&fwMemory+sizeof fwMemory > UINT64_C(0x100000000) ||
        !VmmIdentityRange((uintptr_t)&fwMemory,sizeof fwMemory)) return;
    PciScan pci={0};
    while (PciNextClass(&pci,256,0x0c)) {
        if (pci.subclass || (PciReadConfig(pci.bdf,8)&0xffffff00)!=0x0c001000) continue;
        uint32_t bar=PciReadConfig(pci.bdf,16);
        if ((bar&7) || !(bar&~15u) || !VmmIdentityRange(bar&~15u,2048)) continue;
        base=(void *)(uintptr_t)(bar&~15u);
        uint16_t saved=PciReadConfig(pci.bdf,4);
        PciSetCommand(pci.bdf,saved|0x406);
        if (initialize()) FsSerialPrintf("FireWire: OHCI ready at %x\n",pci.bdf);
        else {
            set(HOST,1u<<16);
            PciSetCommand(pci.bdf,saved&~4u);
            FsSerialPrintf("FireWire: link initialization failed at %x\n",pci.bdf);
        }
        return;
    }
}
