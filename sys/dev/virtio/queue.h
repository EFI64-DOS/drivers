// SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
// VirtIO PCI split request queue. Like IDE and AHCI, storage calls are
// serialized by the kernel. Only one descriptor chain is ever in flight.
#pragma once
#include "fs.h"
#include "vmm.h"
#include "clock.h"
#include <efi64dos/pci.h>
#include "port_io.h"
#include <string.h>

enum { NEXT=1, DEVICE_WRITE=2 };
typedef struct {
    uint64_t address;
    uint32_t length;
    uint16_t flags,next;
} Descriptor;
typedef struct {
    uint16_t flags,index;
    struct { uint32_t id,length; } ring[];
} Used;
typedef struct {
    uint16_t io,size,posted;
    volatile uint8_t *common,*config,*notifyBase;
    volatile uint16_t *notify;
    uint32_t multiplier,notifyLength;
    Descriptor *desc;
    volatile uint16_t *avail;
    volatile Used *used;
    int stopped;
} VirtQueue;

static uint16_t read16(uint16_t port) {
    uint16_t v;
    __asm__ volatile("inw %1,%0":"=a"(v):"Nd"(port));
    return v;
}
static void write16(uint16_t port,uint16_t v) {
    __asm__ volatile("outw %0,%1"::"a"(v),"Nd"(port):"memory");
}
static void write32(uint16_t port,uint32_t v) {
    __asm__ volatile("outl %0,%1"::"a"(v),"Nd"(port):"memory");
}

#define REG(base,type,offset) (*(volatile type *)((base)+(offset)))
#define COMMON(type,offset) REG(h->common,type,offset)

// Firmware can put a 64-bit PCI BAR above 4 GiB. Only use addresses
// covered by the inherited supervisor identity map in every address space.
static int capabilities(VirtQueue *h,uint16_t bdf) {
    unsigned cap=PciReadConfig(bdf,0x34)&0xfc;
    for (unsigned i=0;cap>=0x40 && cap<=0xfc && i<48;i++) {
        uint32_t hdr=PciReadConfig(bdf,cap);
        unsigned type=hdr>>24, length=(hdr>>16)&255;
        if ((hdr&255)==9 && length>=16 && cap+length<=256 &&
            (type==1 || type==2 || type==4)) {
            unsigned index=PciReadConfig(bdf,cap+4)&255;
            if (index>5) return 0;
            unsigned reg=0x10+4*index;
            uint32_t bar=PciReadConfig(bdf,reg);
            if (bar&1) return 0;
            uint64_t address=bar&~15u;
            if ((bar&6)==4) {
                if (index==5) return 0;
                address|=(uint64_t)PciReadConfig(bdf,reg+4)<<32;
            }
            if (!address || address>=(1ULL<<47)) return 0;
            uint64_t base=address+PciReadConfig(bdf,cap+8);
            uint32_t span=PciReadConfig(bdf,cap+12);
            if (!VmmIdentityRange(base,span)) {
                FsSerialPrintf("VirtIO: unmapped PCI window %llx (%u bytes)\n",
                               (unsigned long long)base,span);
                return 0;
            }
            if (type==1 && span>=56) h->common=(void *)base;
            if (type==4 && span>=36) h->config=(void *)base;
            if (type==2 && length>=20) {
                h->notifyBase=(void *)base;
                h->notifyLength=span;
                h->multiplier=PciReadConfig(bdf,cap+16);
            }
        }
        cap=(hdr>>8)&0xfc;
    }
    return h->common && h->notifyBase;
}

static void status(VirtQueue *h,uint8_t value) {
    if (h->io) outb(h->io+18,value);
    else COMMON(uint8_t,20)=value;
}

static uint8_t getStatus(VirtQueue *h) {
    return h->io ? inb(h->io+18) : COMMON(uint8_t,20);
}

static int setupQueue(VirtQueue *h,unsigned queue) {
    status(h,0);
    for (unsigned i=0;getStatus(h);i++) if (i==100000) return 0;
    status(h,1);
    status(h,3);
    if (h->io) {
        write32(h->io+4,0);
        write16(h->io+14,queue);
        h->size=read16(h->io+12);
    } else {
        COMMON(uint32_t,0)=1;
        if (!(COMMON(uint32_t,4)&1)) return 0;
        COMMON(uint32_t,8)=0;
        COMMON(uint32_t,12)=0;
        COMMON(uint32_t,8)=1;
        COMMON(uint32_t,12)=1; // VIRTIO_F_VERSION_1
        status(h,11);
        if (!(getStatus(h)&8)) return 0;
        COMMON(uint16_t,22)=queue;
        h->size=COMMON(uint16_t,24);
        uint64_t off=(uint64_t)COMMON(uint16_t,30)*h->multiplier;
        if (off+2>h->notifyLength) return 0;
        h->notify=(volatile uint16_t *)(h->notifyBase+off);
    }
    unsigned n=h->size;
    if (n<4 || n>32768 || (n&(n-1))) return 0;
    size_t usedOff=PAGE_ROUND(sizeof(Descriptor)*n+6+2*n);
    h->desc=VmmAllocate(usedOff+6+8*n);
    if (!h->desc) return 0;
    h->avail=(void *)(h->desc+n);
    h->used=(void *)((uint8_t *)h->desc+usedOff);
    h->avail[0]=1; // VRING_AVAIL_F_NO_INTERRUPT
    if (h->io) {
        if ((uintptr_t)h->desc>>44) return 0;
        write32(h->io+8,(uintptr_t)h->desc>>12);
        status(h,7);
    } else {
        COMMON(uint64_t,32)=(uintptr_t)h->desc;
        COMMON(uint64_t,40)=(uintptr_t)h->avail;
        COMMON(uint64_t,48)=(uintptr_t)h->used;
        COMMON(uint16_t,28)=1;
        status(h,15);
    }
    return 1;
}

static unsigned postQueue(VirtQueue *h,unsigned queue) {
    unsigned slot=h->posted&(h->size-1);
    h->avail[2+slot]=0;
    __asm__ volatile("sfence" ::: "memory");
    h->avail[1]=++h->posted;
    __asm__ volatile("mfence" ::: "memory");
    if (h->io) write16(h->io+16,queue);
    else *h->notify=queue;
    return slot;
}
