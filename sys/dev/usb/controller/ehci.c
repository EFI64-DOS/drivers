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
    *UsbReg(h->op,CMD)=RUN;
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
    head->overlay.next=address(first);
    head->overlay.alt=1;
    __asm__ volatile("sfence" ::: "memory");
    *UsbReg(h->op,ASYNC)=address(head);
    *UsbReg(h->op,CMD)=RUN|ENABLE_ASYNC;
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
    return d->bulk[0].packet==512 && d->bulk[1].packet==512;
}
static int clear(UsbDevice *d,unsigned pipe) {
    ((Device *)d)->toggle[pipe]=0;
    return 1;
}

static void probe(Ehci *h,unsigned index) {
    volatile uint32_t *port=UsbReg(h->op,PORT+index*4);
    if (!(*port&1) || (*port&0x2000)) return;
    *port=(*port&~0x2eu)|0x100;
    UsbDelay(55);
    *port &= ~0x12eu;
    if (!UsbWait(port,0x100,0,100)) return;
    UsbDelay(15);
    if (!(*port&4)) {
        // Full/low speed devices require a companion controller.
        *port |= 0x2000;
        return;
    }
    Device *dev=UsbDma(sizeof *dev,16,1);
    if (!dev) return;
    dev->host=h;
    dev->usb=(UsbDevice){.port=index+1,.speed=3,.mps=64,.buffer=h->buffer,
                         .transfer=transfer,.configure=configure,.clear=clear};
    if (UsbControl(&dev->usb,0,5,index+1,0,0)!=0) {
        *port &= ~4u;
        return;
    }
    UsbDelay(3);
    dev->usb.address=index+1;
    UsbEnumerate(&dev->usb,"EHCI");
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
    for (unsigned i=0;i<ports && !h->dead;i++) probe(h,i);
}
