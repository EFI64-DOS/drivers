// SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
// UHCI companion for EHCI ports handed off at low/full speed.
#include "../usb.h"
#include <efi64dos/pci.h>

enum { RUN=0xc1, ACTIVE=1<<23, SETUP=0x2d, PID_IN=0x69, PID_OUT=0xe1 };
typedef struct {
    uint32_t link;
    volatile uint32_t status;
    uint32_t token, buffer;
} Td;
typedef struct {
    uint32_t next;
    volatile uint32_t element;
    uint32_t pad[2];
    Td td;
} Queue;
typedef struct {
    UsbBus bus;
    unsigned io,dead;
    Queue *control;
    uint8_t *buffer;
    UsbSetup setup;
} Uhci;
typedef struct {
    Queue q;
    UsbDevice *device;
    unsigned toggle;
    uint8_t bytes[64],report[64];
} Input;
typedef struct { UsbDevice usb; unsigned toggle[2]; } Device;

static uint16_t read16(unsigned port) {
    uint16_t value;
    __asm__ volatile("inw %1,%0":"=a"(value):"d"((uint16_t)port));
    return value;
}
static void write16(unsigned port,uint16_t v) {
    __asm__ volatile("outw %0,%1"::"a"(v),"d"((uint16_t)port):"memory");
}
static uint32_t dma(void *p) { return (uintptr_t)p; }

static void queue(Queue *q,UsbDevice *d,unsigned ep,unsigned pid,unsigned toggle,
                  void *buffer,unsigned n) {
    q->td=(Td){1,ACTIVE|(3u<<27)|(d->speed==2?1u<<26:0),
        pid|(d->address<<8)|(ep<<15)|(toggle<<19)|(((n-1)&2047)<<21),dma(buffer)};
    __asm__ volatile("sfence" ::: "memory");
    q->element=dma(&q->td);
}

static int result(Queue *q,unsigned n) {
    unsigned status=q->td.status;
    if (status&(1u<<22)) return USB_STALL;
    unsigned bytes=(status+1)&2047;
    if ((status&0xbe0000) || bytes>n) return USB_ERROR;
    return bytes;
}

static int packet(UsbDevice *d,unsigned ep,unsigned pid,unsigned toggle,void *data,unsigned n) {
    Uhci *h=(Uhci *)d->bus;
    Queue *q=h->control;
    if (h->dead || !(read16(h->io+14+2*d->port)&4)) return USB_ERROR;
    queue(q,d,ep,pid,toggle,data,n);
    unsigned start=ClockUptimeMs();
    while ((q->td.status&ACTIVE) || (!(q->element&1) && !(q->td.status&0x7e0000))) {
        if (ClockUptimeMs()-start>500) {
            q->element=1;
            UsbDelay(2);
            return USB_ERROR;
        }
        __asm__ volatile("pause");
    }
    q->element=1;
    return result(q,n);
}

static int transfer(UsbDevice *d,const UsbSetup *setup,unsigned pipe,unsigned bytes) {
    Uhci *h=(Uhci *)d->bus;
    unsigned ep=setup?0:d->bulk[pipe].address&15;
    unsigned size=setup?d->mps:d->bulk[pipe].packet;
    unsigned in=setup?setup->type>>7:pipe;
    unsigned toggle=1,done=0;
    if (setup) {
        h->setup=*setup;
        int rc=packet(d,0,SETUP,0,&h->setup,8);
        if (rc!=8) return rc<0?rc:USB_ERROR;
    } else toggle=((Device *)d)->toggle[pipe];
    while (done<bytes) {
        unsigned n=bytes-done<size?bytes-done:size;
        int rc=packet(d,ep,in?PID_IN:PID_OUT,toggle,h->buffer+done,n);
        if (rc<0) return rc;
        toggle^=1;
        done+=rc;
        if ((unsigned)rc<n) break;
    }
    if (!setup) ((Device *)d)->toggle[pipe]=toggle;
    else {
        int rc=packet(d,0,in?PID_OUT:PID_IN,1,NULL,0);
        if (rc<0) return rc;
    }
    return done;
}

static void arm(UsbInput *in) {
    Input *q=in->pipe;
    queue(&q->q,in->device,in->endpoint,PID_IN,q->toggle,q->bytes,in->packet);
}
static int pollInput(UsbInput *in) {
    Input *q=in->pipe;
    if ((q->q.td.status&ACTIVE) || !(q->q.element&1)) return 0;
    int n=result(&q->q,in->packet);
    if (n<0) return n;
    memcpy(q->report,q->bytes,n);
    q->toggle^=1;
    arm(in);
    return n;
}
static int interruptIn(UsbInput *in) {
    Uhci *h=(Uhci *)in->device->bus;
    Input *q=UsbDma(sizeof *q,128,1);
    if (!q) return 0;
    q->device=in->device;
    q->q.next=h->control->next;
    in->pipe=q;
    in->report=q->report;
    in->poll=pollInput;
    arm(in);
    __asm__ volatile("sfence" ::: "memory");
    h->control->next=dma(q)|2;
    return 1;
}

static int removeDevice(UsbDevice *d) {
    Uhci *h=(Uhci *)d->bus;
    uint32_t *link=&h->control->next;
    while (!(*link&1)) {
        Input *q=(void *)(uintptr_t)(*link&~15u);
        if (q->device==d) *link=q->q.next;
        else link=&q->q.next;
    }
    __asm__ volatile("sfence" ::: "memory");
    UsbDelay(3);
    return !h->dead;
}
static unsigned status(UsbBus *bus,unsigned p) {
    unsigned reg=((Uhci *)bus)->io+14+2*p;
    unsigned v=read16(reg);
    if (v&2) write16(reg,v|2);
    return (v&1)|((v&2)<<15);
}
static unsigned reset(UsbBus *bus,unsigned p) {
    unsigned reg=((Uhci *)bus)->io+14+2*p;
    write16(reg,0x200);
    UsbDelay(55);
    write16(reg,0);
    UsbDelay(10);
    write16(reg,0xe);
    UsbDelay(10);
    unsigned v=read16(reg);
    return (v&4)?((v&256)?2:1):0;
}
static int configure(UsbDevice *d) { return d->speed==1; }
static int clear(UsbDevice *d,unsigned pipe) { ((Device *)d)->toggle[pipe]=0; return 1; }

static UsbDevice *addressDevice(UsbBus *bus,UsbDevice *parent,unsigned port,unsigned speed) {
    unsigned addr=1;
    while (addr<=32 && bus->devices[addr-1]) addr++;
    if (addr>32 || speed>2) return NULL;
    Device *dev=UsbDma(sizeof *dev,16,1);
    if (!dev) return NULL;
    UsbDevice *d=&dev->usb;
    *d=(UsbDevice){.bus=bus,.port=parent?parent->port:port,.speed=speed,.mps=8,
        .buffer=((Uhci *)bus)->buffer,.transfer=transfer,.configure=configure,
        .interruptIn=interruptIn,.clear=clear};
    if (UsbControl(d,0,5,addr,0,0)!=0) return NULL;
    d->address=addr;
    UsbDelay(3);
    return d;
}

void UhciStart(uint16_t pci) {
    unsigned bar=PciReadConfig(pci,0x20);
    if (!(bar&1) || !(bar&0xffe0) || bar>65535) return;
    unsigned io=bar&0xffe0;
    PciSetCommand(pci,PciReadConfig(pci,4)|0x405);
    PciSelect(pci,0xc0);
    write16(0xcfc,0x8f00);
    write16(io,2);
    UsbDelay(10);
    if (read16(io)&2) return;
    Uhci *h=UsbDma(sizeof *h,16,1);
    uint32_t *frames=UsbDma(4096,4096,1);
    if (!h || !frames || !(h->control=UsbDma(sizeof(Queue),32,1)) ||
        !(h->buffer=UsbDma(USB_IO,4096,1))) return;
    h->io=io;
    h->control->element=h->control->next=1;
    for (int i=0;i<1024;i++) frames[i]=dma(h->control)|2;
    write16(io+4,0);
    write16(io+6,0);
    __asm__ volatile("outl %0,%1"::"a"(dma(frames)),"d"((uint16_t)(io+8)):"memory");
    write16(io,RUN);
    h->bus=(UsbBus){.name="UHCI",.ports=2,.status=status,.reset=reset,
        .address=addressDevice,.remove=removeDevice};
    FsSerialPrintf("USB: UHCI companion at PCI %x\n",pci);
    UsbRegister(&h->bus);
}
