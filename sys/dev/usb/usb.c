// SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
#include "usb.h"
#include "heap.h"
#include <stdlib.h>
#include <dev/pci/pci_scan.h>

#include "scsi.h"

// Keep controller allocations pinned. Device allocations are pooled only
// after slot disable or schedule quiescence confirms that DMA has stopped.
typedef struct Dma {
    struct Dma *next;
    size_t size;
    void *ptr;
} Dma;
static Dma *available, *owned[128];
static unsigned char usedPool[128];
static Dma **allocating;
static void recycle(Dma **list) {
    while (*list) {
        Dma *b=*list;
        *list=b->next;
        b->next=available;
        available=b;
    }
}
void *UsbDma(size_t size,unsigned alignment,int low) {
    if (!size || !alignment || (alignment&(alignment-1)) || size>SIZE_MAX-alignment) return NULL;
    Dma *block=NULL;
    if (allocating) {
        for (Dma **p=&available;*p;p=&(*p)->next) {
            uintptr_t a=(uintptr_t)(*p)->ptr;
            if ((*p)->size!=size || (a&(alignment-1)) || (low && a+size>UINT64_C(0x100000000))) continue;
            block=*p;
            *p=block->next;
            block->next=*allocating;
            *allocating=block;
            return memset(block->ptr,0,size);
        }
        block=HeapTryAlloc(sizeof *block);
        if (!block) return NULL;
    }
    void *raw=HeapTryAlloc(size+alignment-1);
    if (!raw) { free(block); return NULL; }
    uintptr_t p=((uintptr_t)raw+alignment-1)&~(uintptr_t)(alignment-1);
    if (low && p+size>UINT64_C(0x100000000)) {
        // UEFI may place the entire heap above a 32-bit controller's DMA
        // window. Use a bounded pool in the kernel's low image in that case.
        static uint8_t pool[128*1024];
        static size_t used;
        free(raw);
        p=((uintptr_t)pool+used+alignment-1)&~(uintptr_t)(alignment-1);
        size_t end=p-(uintptr_t)pool+size;
        if (end>sizeof pool || p+size>UINT64_C(0x100000000) || !VmmIdentityRange(p,size))
            { free(block); return NULL; }
        used=end;
    } else if (!VmmIdentityRange(p,size)) {
        free(raw); free(block);
        return NULL;
    }
    if (block) {
        *block=(Dma){*allocating,size,(void *)p};
        *allocating=block;
    }
    return memset((void *)p,0,size);
}

int UsbControl(UsbDevice *d,uint8_t type,uint8_t request,uint16_t value,uint16_t index,uint16_t length) {
    UsbSetup setup={type,request,value,index,length};
    if (length>USB_IO) return USB_ERROR;
    return d->transfer(d,&setup,0,length);
}

void UsbInit(void) {
    // EHCI routes full/low speed ports before companions inspect them.
    for (unsigned companion=0;companion<=1;companion++) {
        PciScan scan={0};
        while (PciNextClass(&scan,256,0x0c)) {
            if (scan.subclass!=3) continue;
            unsigned mode=(PciReadConfig(scan.bdf,8)>>8)&255;
            if ((mode<0x20)!=companion) continue;
            if (!mode) { UhciStart(scan.bdf); continue; }
            if (mode!=0x10 && mode!=0x20 && mode!=0x30) continue;
            uint32_t bar=PciReadConfig(scan.bdf,16);
            if ((bar&7)!=0 && (bar&7)!=4) continue;
            uintptr_t base=bar&~15u;
            if (bar&4) base|=(uint64_t)PciReadConfig(scan.bdf,20)<<32;
            if (!base || !VmmIdentityRange(base,256)) continue;
            PciSetCommand(scan.bdf,PciReadConfig(scan.bdf,4)|0x402);
            const char *name=mode==0x30?"xHCI":mode==0x20?"EHCI":"OHCI";
            FsSerialPrintf("USB: %s controller at PCI %x\n",name,scan.bdf);
            if (mode==0x30) XhciStart(scan.bdf,base);
            else if (mode==0x20) EhciStart(scan.bdf,base);
            else UsbOhciStart(scan.bdf,base);
        }
    }
}

static UsbBus *buses;
static int running;
static volatile int scanning;
int UsbScanning(void) { return scanning; }

static int hubAttach(UsbDevice *d,unsigned size) {
    uint8_t *b=d->buffer;
    if (size<18 || b[0]!=9 || b[4]==0 || b[9]<9 || b[10]!=4 || b[14]!=9) return 0;
    unsigned config=b[5], super=d->speed>=4;
    if (d->depth>=5 || !config || UsbControl(d,0,9,config,0,0)!=0) return 1;
    if (super && UsbControl(d,0x20,12,d->depth,0,0)!=0) return 1;
    if (UsbControl(d,0xa0,6,super?0x2a00:0x2900,0,super?12:7)<7 || !b[2]) return 1;
    unsigned delay=2*b[5]+20;
    d->ports=b[2]>15?15:b[2];
    if (d->bus->hub && !d->bus->hub(d)) { d->ports=0; return 1; }
    for (unsigned i=1;i<=d->ports;i++) UsbControl(d,0x23,3,8,i,0);
    UsbDelay(delay);
    FsSerialPrintf("USB: %s hub %u, %u ports\n",d->bus->name,d->address,d->ports);
    return 1;
}

static void enumerate(UsbDevice *d,const char *name) {
    uint8_t *b=d->buffer;
    if (UsbControl(d,0x80,6,0x100,0,8)!=8 || b[0]<18 || b[1]!=1) return;
    if (d->speed==1 && d->mps!=b[7]) {
        if (b[7]!=16 && b[7]!=32 && b[7]!=64) return;
        d->mps=b[7];
        if (d->packetSize && !d->packetSize(d)) return;
    }
    if (UsbControl(d,0x80,6,0x200,0,9)!=9 || b[0]!=9 || b[1]!=2) return;
    unsigned size=b[2]|b[3]<<8;
    if (size<9 || size>USB_IO || UsbControl(d,0x80,6,0x200,0,size)!=(int)size ||
        b[0]!=9 || b[1]!=2) return;
    if (!hubAttach(d,size) && !UsbHidAttach(d,name,size)) UsbStorageAttach(d,name,size);
}

static unsigned hubStatus(UsbDevice *hub,unsigned port) {
    if (UsbControl(hub,0xa3,0,0,port,4)!=4) return UINT32_MAX;
    unsigned state;
    memcpy(&state,hub->buffer,4);
    for (unsigned i=0;i<5;i++)
        if (state&(1u<<(16+i))) UsbControl(hub,0x23,1,16+i,port,0);
    return state;
}

static unsigned hubReset(UsbDevice *hub,unsigned port) {
    if (UsbControl(hub,0x23,3,4,port,0)!=0) return 0;
    for (unsigned tries=0;tries<20;tries++) {
        UsbDelay(10);
        unsigned s=hubStatus(hub,port);
        if (s==UINT32_MAX || !(s&1)) break;
        if ((s&18)==2) {
            UsbDelay(10);
            return hub->speed>=4 ? 4 : (s&512) ? 2 : (s&1024) ? 3 : 1;
        }
    }
    return 0;
}

static void detach(UsbBus *bus,unsigned slot) {
    UsbDevice *d=bus->devices[slot];
    for (unsigned i=0;i<32;i++)
        if (bus->devices[i] && bus->devices[i]->parent==d) detach(bus,i);
    if (d->storage) DiskRemoveScsi(d);
    FsSerialPrintf("USB: %s disconnected address %u\n",bus->name,d->address);
    unsigned pool=d->pool;
    int safe=bus->remove(d);
    UsbHidDetach(d);
    bus->devices[slot]=NULL;
    if (safe) {
        recycle(&owned[pool]);
        usedPool[pool]=0;
    }
}

static void scanPorts(UsbBus *bus,UsbDevice *hub) {
    unsigned ports=hub?hub->ports:bus->ports;
    for (unsigned p=1;p<=ports;p++) {
        unsigned state=hub?hubStatus(hub,p):bus->status(bus,p);
        if (state==UINT32_MAX) continue; // failed status read is not a disconnect
        unsigned slot=0;
        for (;slot<32;slot++) {
            UsbDevice *d=bus->devices[slot];
            if (d && d->parent==hub && d->downstream==p) break;
        }
        if (slot<32 && (!(state&1) || (state&65536) || bus->devices[slot]->lost)) {
            detach(bus,slot);
            slot=32;
        }
        if (!(state&1)) continue;
        if (slot==32) {
            unsigned pool=0;
            while (pool<128 && usedPool[pool]) pool++;
            for (slot=0;slot<32 && bus->devices[slot];slot++) {}
            if (slot==32 || pool==128) continue;
            if (running) UsbDelay(100);
            unsigned speed=hub?hubReset(hub,p):bus->reset(bus,p);
            if (!speed) continue;
            usedPool[pool]=1;
            bus->quarantine=0;
            allocating=&owned[pool];
            UsbDevice *d=bus->address(bus,hub,p,speed);
            if (d) {
                d->pool=pool;
                d->bus=bus;
                d->parent=hub;
                d->downstream=p;
                d->depth=hub?hub->depth+1:0;
                bus->devices[slot]=d;
                enumerate(d,bus->name);
            } else if (!bus->quarantine) {
                recycle(&owned[pool]);
                usedPool[pool]=0;
            }
            allocating=NULL;
        }
        UsbDevice *d=bus->devices[slot];
        if (d && d->ports) scanPorts(bus,d);
    }
}

void UsbRegister(UsbBus *bus) {
    bus->next=buses;
    buses=bus;
    scanPorts(bus,NULL);
}

void UsbPoll(void) {
    static unsigned last;
    unsigned now=ClockUptimeMs();
    if (scanning || now-last<250) return;
    scanning=running=1;
    for (UsbBus *bus=buses;bus;bus=bus->next) scanPorts(bus,NULL);
    last=ClockUptimeMs();
    scanning=0;
}
