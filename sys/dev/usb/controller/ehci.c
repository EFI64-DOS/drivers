// SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
#include "../usb.h"
#include <efi64dos/pci.h>

enum { CMD=0, STATUS=4, INTR=8, SEGMENT=16, ASYNC=24, ROUTE=64, PORT=68,
       RUN=1, RESET=2, ENABLE_ASYNC=32, HALTED=4096, ASYNC_ACTIVE=32768 };
typedef struct {
    uint32_t next,alt;
    volatile uint32_t token;
    uint32_t page[5];
} Qtd;
typedef struct {
    uint32_t next,endpoint,route,current;
    Qtd overlay;
} Qh;
typedef struct {
    Qh head;
    uint32_t reserved[4];
    Qtd td[3];
    UsbSetup setup;
    uintptr_t op;
    uint8_t *buffer;
    int dead;
    uint32_t *frames;
    unsigned periodic;
    UsbBus bus;
} Ehci;
typedef struct {
    UsbDevice usb;
    Ehci *host;
    unsigned toggle[2];
} Device;
_Static_assert(sizeof(Qtd)==32 && offsetof(Ehci,td)%32==0,"EHCI queue alignment");

static uint32_t address(const void *ptr) { return (uintptr_t)ptr; }

static void prepare(Qtd *q,unsigned pid,unsigned toggle,void *data,unsigned bytes) {
    q->next=q->alt=1;
    q->token=(toggle<<31)|(bytes<<16)|(3<<10)|(pid<<8)|0x80;
    q->page[0]=address(data);
    for (unsigned i=1;i<5;i++) q->page[i]=(q->page[0]&~4095u)+4096*i;
}

static int stopSchedule(Ehci *h) {
    *UsbReg(h->op,CMD)=RUN|h->periodic;
    if (UsbWait(UsbReg(h->op,STATUS),ASYNC_ACTIVE,0,100)) return 1;
    h->dead=1;
    *UsbReg(h->op,CMD)=0;
    return 0;
}

static int transfer(UsbDevice *d,const UsbSetup *setup,unsigned pipe,unsigned bytes) {
    Device *dev=(Device *)d;
    Ehci *h=dev->host;
    if (h->dead || !(*UsbReg(h->op,PORT+4*(d->port-1))&4)) return USB_ERROR;
    unsigned ep=setup ? 0 : d->bulk[pipe].address&15;
    unsigned mps=setup ? d->mps : d->bulk[pipe].packet;
    Qtd *first=h->td, *last=first, *payload=first;
    if (setup) {
        h->setup=*setup;
        prepare(first,2,0,&h->setup,8);
        unsigned in=setup->type>>7;
        if (bytes) {
            payload=++last;
            prepare(payload,in,1,h->buffer,bytes);
            payload->next=payload->alt=address(last+1);
        }
        prepare(++last,bytes && in ? 0 : 1,1,NULL,0);
        first->next=address(first+1);
    } else prepare(first,pipe,dev->toggle[pipe],h->buffer,bytes);

    // A single circular reclamation head. Only edit it with ASS clear.
    Qh *head=&h->head;
    memset(head,0,sizeof *head);
    head->next=address(head)|2;
    head->endpoint=d->address|(ep<<8)|(2<<12)|(3<<14)|(mps<<16)|(4u<<28);
    head->route=1u<<30;
    if (d->speed<3) {
        head->endpoint=(head->endpoint&~(3u<<12))|((d->speed==2)<<12)|(setup?1u<<27:0);
        head->route|=(d->tt<<16)|(d->ttPort<<23);
    }
    head->overlay.next=address(first);
    head->overlay.alt=1;
    __asm__ volatile("sfence" ::: "memory");
    *UsbReg(h->op,ASYNC)=address(head);
    *UsbReg(h->op,CMD)=RUN|h->periodic|ENABLE_ASYNC;
    unsigned start=ClockUptimeMs();
    while (last->token&0x80) {
        if ((head->overlay.token&0x40) || ClockUptimeMs()-start>3000) break;
        __asm__ volatile("pause");
    }
    if (!stopSchedule(h)) return USB_ERROR;
    __asm__ volatile("lfence" ::: "memory");
    for (Qtd *q=first;q<=last;q++) {
        if (q->token&0x40) return (q->token&0x3c) ? USB_ERROR : USB_STALL;
        if (q->token&0x80) return USB_ERROR;
    }
    unsigned left=(payload->token>>16)&0x7fff;
    if (left>bytes) return USB_ERROR;
    if (!setup) dev->toggle[pipe]=payload->token>>31;
    return bytes-left;
}

static int configure(UsbDevice *d) {
    return d->speed==1 || (d->bulk[0].packet==512 && d->bulk[1].packet==512);
}
static int clear(UsbDevice *d,unsigned pipe) {
    ((Device *)d)->toggle[pipe]=0;
    return 1;
}

typedef struct {
    Qh head;
    uint32_t stride, reserved[3];
    Qtd td;
    uint8_t dma[64], report[64];
} Interrupt;

static void arm(Interrupt *q,unsigned bytes) {
    prepare(&q->td,1,0,q->dma,bytes);
    __asm__ volatile("sfence" ::: "memory");
    q->head.overlay.next=address(&q->td);
}

static int pollInput(UsbInput *in) {
    Ehci *h=((Device *)in->device)->host;
    Interrupt *q=in->pipe;
    if (h->dead || !(*UsbReg(h->op,PORT+4*(in->device->port-1))&4)) return USB_ERROR;
    unsigned token=q->td.token;
    if (token&0x80) return 0;
    __asm__ volatile("lfence" ::: "memory");
    unsigned left=(token>>16)&0x7fff;
    if ((token&0x7c) || left>in->packet) return USB_ERROR;
    unsigned n=in->packet-left;
    memcpy(in->report,q->dma,n);
    arm(q,in->packet);
    return n;
}

static int interruptIn(UsbInput *in) {
    Ehci *h=((Device *)in->device)->host;
    Interrupt *q=UsbDma(sizeof *q,256,1);
    if (!q) return 0;
    *UsbReg(h->op,CMD)=RUN;
    if (!UsbWait(UsbReg(h->op,STATUS),1<<14,0,100)) return 0;
    // Hardware maintains the interrupt toggle in the QH. Shorter periods
    // share the tail of the power-of-two periodic schedule.
    unsigned period=in->device->speed<3?8:1u<<(in->interval-1);
    unsigned mask=period==1?255:period==2?85:period==4?17:1;
    unsigned stride=period<8?1:period/8;
    if (stride>1024) stride=1024;
    q->head.endpoint=in->device->address|(in->endpoint<<8)|(2<<12)|(in->packet<<16);
    q->head.route=(1u<<30)|mask;
    if (in->device->speed<3) {
        stride=1;
        while (stride*2<=in->interval) stride*=2;
        q->head.endpoint=(q->head.endpoint&~(3u<<12))|((in->device->speed==2)<<12);
        q->head.route=(1u<<30)|1|(0x1c<<8)|(in->device->tt<<16)|(in->device->ttPort<<23);
    }
    q->head.overlay.alt=1;
    in->pipe=q;
    in->report=q->report;
    arm(q,in->packet);
    q->head.next=1;
    for (unsigned i=0;i<1024;i+=stride) {
        uint32_t *link=&h->frames[i];
        while (!(*link&1) && *link!=(address(q)|2)) {
            Interrupt *other=(void *)(uintptr_t)(*link&~31u);
            if (other->stride<stride) break;
            link=&other->head.next;
        }
        if (*link!=(address(q)|2)) {
            q->head.next=*link;
            *link=address(q)|2;
        }
    }
    q->stride=stride;
    __asm__ volatile("sfence" ::: "memory");
    h->periodic=16;
    *UsbReg(h->op,CMD)=RUN|h->periodic;
    in->poll=pollInput;
    return 1;
}

static Ehci *controller(UsbBus *bus) {
    return (Ehci *)((uint8_t *)bus - offsetof(Ehci,bus));
}
static unsigned rootStatus(UsbBus *bus,unsigned p) {
    Ehci *h=controller(bus);
    volatile uint32_t *port=UsbReg(h->op,PORT+4*(p-1));
    unsigned v=*port;
    if (h->dead || (v&0x2000)) return 0;
    if (v&2) *port=(v&~0x2a)|2;
    return (v&1)|((v&2)<<15);
}

static unsigned reset(UsbBus *bus,unsigned p) {
    Ehci *h=controller(bus);
    volatile uint32_t *port=UsbReg(h->op,PORT+4*(p-1));
    if (!(*port&1) || (*port&0x2000)) return 0;
    *port=(*port&~0x2eu)|0x100;
    UsbDelay(55);
    *port &= ~0x12eu;
    if (!UsbWait(port,0x100,0,100)) return 0;
    UsbDelay(15);
    if (*port&4) return 3;
    *port|=0x2000;
    return 0;
}

static int removeDevice(UsbDevice *d) {
    Ehci *h=((Device *)d)->host;
    if (!h->periodic) return !h->dead;
    *UsbReg(h->op,CMD)=RUN;
    if (!UsbWait(UsbReg(h->op,STATUS),1<<14,0,100)) { h->dead=1; return 0; }
    for (unsigned i=0;i<1024;i++) {
        uint32_t *link=&h->frames[i];
        while (!(*link&1)) {
            Interrupt *q=(void *)(uintptr_t)(*link&~31u);
            if ((q->head.endpoint&127)==d->address) *link=q->head.next;
            else link=&q->head.next;
        }
    }
    __asm__ volatile("sfence" ::: "memory");
    *UsbReg(h->op,CMD)=RUN|h->periodic;
    return 1;
}

static UsbDevice *addressDevice(UsbBus *bus,UsbDevice *parent,unsigned p,unsigned speed) {
    Ehci *h=controller(bus);
    unsigned addr=1;
    while (addr<=32 && bus->devices[addr-1]) ++addr;
    if (addr>32) return NULL;
    Device *dev=UsbDma(sizeof *dev,16,1);
    if (!dev) return NULL;
    dev->host=h;
    dev->usb=(UsbDevice){.port=parent?parent->port:p,.speed=speed,.mps=speed==3?64:8,
        .buffer=h->buffer,.transfer=transfer,.interruptIn=interruptIn,.configure=configure,.clear=clear};
    if (parent && speed<3) {
        dev->usb.tt=parent->speed==3?parent->address:parent->tt;
        dev->usb.ttPort=parent->speed==3?p:parent->ttPort;
    }
    if (UsbControl(&dev->usb,0,5,addr,0,0)!=0) return NULL;
    UsbDelay(3);
    dev->usb.address=addr;
    return &dev->usb;
}

void EhciStart(uint16_t pci,uintptr_t base) {
    unsigned len=*UsbReg(base,0)&255, caps=*UsbReg(base,8);
    unsigned params=*UsbReg(base,4), ports=params&15;
    if (len<16 || !ports || !VmmIdentityRange(base,len+PORT+4*ports)) return;
    unsigned legacy=(caps>>8)&255;
    for (unsigned i=0;legacy>=64 && legacy<=248 && i<48;i++) {
        uint32_t cap=PciReadConfig(pci,legacy);
        if ((cap&255)!=1) {
            legacy=(cap>>8)&255;
            continue;
        }
        PciSelect(pci,legacy);
        __asm__ volatile("outb %0,%1"::"a"((uint8_t)1),"Nd"((uint16_t)0xcff));
        unsigned start=ClockUptimeMs();
        while (PciReadConfig(pci,legacy)&(1u<<16))
            if (ClockUptimeMs()-start>1000) return;
        PciSelect(pci,legacy+4);
        __asm__ volatile("outl %0,%1"::"a"(0u),"Nd"((uint16_t)0xcfc));
        break;
    }
    uintptr_t op=base+len;
    *UsbReg(op,CMD)=0;
    if (!UsbWait(UsbReg(op,STATUS),HALTED,HALTED,100)) return;
    *UsbReg(op,CMD)=RESET;
    if (!UsbWait(UsbReg(op,CMD),RESET,0,500)) return;
    Ehci *h=UsbDma(sizeof *h,4096,1);
    if (!h || !(h->buffer=UsbDma(USB_IO,4096,1))) return;
    h->op=op;
    PciSetCommand(pci,PciReadConfig(pci,4)|6);
    *UsbReg(op,INTR)=0;
    if (caps&1) *UsbReg(op,SEGMENT)=0;
    *UsbReg(op,CMD)=RUN;
    if (!UsbWait(UsbReg(op,STATUS),HALTED,0,100)) return;
    *UsbReg(op,ROUTE)=1;
    if (params&16) for (unsigned i=0;i<ports;i++) *UsbReg(op,PORT+4*i)|=4096;
    UsbDelay(100);
    h->frames=UsbDma(4096,4096,1);
    if (!h->frames) return;
    for (unsigned i=0;i<1024;i++) h->frames[i]=1;
    *UsbReg(h->op,20)=address(h->frames);
    h->bus=(UsbBus){.name="EHCI",.ports=ports,.status=rootStatus,.reset=reset,
        .address=addressDevice,.remove=removeDevice};
    UsbRegister(&h->bus);
}
