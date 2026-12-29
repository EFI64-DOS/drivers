// SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
#include "../usb.h"
#include <efi64dos/pci.h>

enum {
    USBCMD=0, USBSTS=4, PAGESIZE=8, CRCR=24, DCBAAP=48, CONFIG=56, PORTSC=1024,
    ERSTSZ=8, ERSTBA=16, ERDP=24, NOT_READY=2048,
    NORMAL=1, SETUP=2, DATA=3, STATUS_STAGE=4, LINK=6,
    ENABLE_SLOT=9, DISABLE_SLOT=10, ADDRESS_DEVICE=11, CONFIGURE_EP=12,
    EVALUATE=13, RESET_EP=14, SET_DEQUEUE=16,
    TRANSFER_EVENT=32, COMMAND_EVENT=33, PORT_EVENT=34,
    TRANSFER_TIMEOUT=-4, TRBS=64, SLOTS=16, IOC=32, IMMEDIATE=64, DIR_IN=1<<16
};
typedef struct {
    uint64_t pointer;
    uint32_t status;
    volatile uint32_t control;
} Trb;
_Static_assert(sizeof(Trb)==16,"xHCI TRB size");
typedef struct {
    Trb *base;
    unsigned pos, cycle;
} Ring;
typedef struct {
    UsbBus bus;
    unsigned slots;
    uintptr_t op, door, interrupter;
    unsigned stride, low, dead;
    uint64_t *dcbaa;
    Ring commands, events;
    uint8_t *buffer;
    uint32_t *input;
    struct Interrupt *interrupts;
    volatile unsigned waiting;
} Xhci;
typedef struct {
    UsbDevice usb;
    Xhci *host;
    uint32_t *output;
    Ring ring[3]; // control, bulk OUT, bulk IN
} Device;

static void set64(uintptr_t base,unsigned off,uint64_t value) {
    *UsbReg(base,off)=value;
    *UsbReg(base,off+4)=value>>32;
}
static int newRing(Xhci *h,Ring *r) {
    r->base=UsbDma(sizeof(Trb)*TRBS,1024,h->low);
    r->cycle=1;
    return r->base!=NULL;
}

static void publish(Trb *t,uint64_t p,uint32_t status,uint32_t control) {
    t->pointer=p;
    t->status=status;
    __asm__ volatile("sfence" ::: "memory");
    t->control=control;
}

// The final entry links back to the first and flips the producer cycle.
// Defer publishing the link until the first entry of the next lap is due.
static Trb *enqueue(Ring *r,uint64_t p,uint32_t status,unsigned type,unsigned flags) {
    if (r->pos==TRBS-1) {
        publish(&r->base[r->pos],(uintptr_t)r->base,0,(LINK<<10)|2|r->cycle);
        r->cycle^=1;
        r->pos=0;
    }
    Trb *t=&r->base[r->pos++];
    publish(t,p,status,(type<<10)|flags|r->cycle);
    return t;
}

static int failed(Xhci *h) {
    if (!h->dead) {
        h->dead=1;
        *UsbReg(h->op,USBCMD)=0;
        FsSerialPrintf("USB: xHCI stopped after controller error or timeout\n");
    }
    return USB_ERROR;
}

typedef struct Interrupt {
    struct Interrupt *next;
    Ring ring;
    UsbInput *input;
    Trb *pending;
    unsigned ep;
    int length;
} Interrupt;

static void arm(Interrupt *q) {
    UsbDevice *d=q->input->device;
    Xhci *h=((Device *)d)->host;
    q->pending=enqueue(&q->ring,(uintptr_t)(q->input->report+64),q->input->packet,NORMAL,IOC|4);
    __asm__ volatile("sfence" ::: "memory");
    *UsbReg(h->door,4*d->address)=q->ep;
}

// HID shares the event ring with storage. Retire the TD here, but let
// the input worker consume its report before handing the buffer back.
static int completeInput(Xhci *h,unsigned control,uint64_t ptr,unsigned code,unsigned left) {
    for (Interrupt *q=h->interrupts;q;q=q->next) {
        if ((control>>24)!=q->input->device->address || ((control>>16)&31)!=q->ep ||
            ptr!=(uintptr_t)q->pending) continue;
        q->length=(code==1 || code==13) && left<=q->input->packet ?
                  (int)(q->input->packet-left) : USB_ERROR;
        q->pending=NULL;
        return 1;
    }
    return 0;
}

// One synchronous command or transfer per controller. A short control IN
// data stage can post a second event before the status stage completes.
static int consumeEvents(Xhci *h,unsigned slot,unsigned ep,Trb *last,unsigned bytes) {
    Ring *r=&h->events;
    unsigned start=ClockUptimeMs();
    int count=bytes;
    while (ClockUptimeMs()-start<3000) {
        Trb *t=&r->base[r->pos];
        unsigned control=t->control;
        if ((control&1)!=r->cycle) {
            if (!last) return 0;
            if (*UsbReg(h->op,USBSTS)&5) break;
            __asm__ volatile("pause");
            continue;
        }
        __asm__ volatile("lfence" ::: "memory");
        unsigned kind=(control>>10)&63, code=t->status>>24, left=t->status&0xffffff;
        uint64_t ptr=t->pointer;
        if (++r->pos==TRBS) { r->pos=0; r->cycle^=1; }
        set64(h->interrupter,ERDP,(uintptr_t)&r->base[r->pos]|8);
        if (kind==PORT_EVENT) continue;
        if (kind==TRANSFER_EVENT && completeInput(h,control,ptr,code,left)) continue;
        if (!ep && kind==COMMAND_EVENT && ptr==(uintptr_t)last) {
            if (code==1) return control>>24;
            FsSerialPrintf("USB: xHCI command %u error %u\n",(last->control>>10)&63,code);
            return USB_ERROR;
        }
        if (kind!=TRANSFER_EVENT || !ep || control>>24!=slot || ((control>>16)&31)!=ep)
            return failed(h);
        if (code==6) return USB_STALL;
        if (code==13 && left<=bytes) count=bytes-left;
        else if (code!=1) return USB_ERROR;
        if (ptr==(uintptr_t)last) return count;
    }
    // A detached device may never complete its data TD. Stop just its
    // slot before the shared controller buffer can be reused.
    if (ep && !(*UsbReg(h->op,USBSTS)&5)) return TRANSFER_TIMEOUT;
    return failed(h);
}

static int waitEvent(Xhci *h,unsigned slot,unsigned ep,Trb *last,unsigned bytes) {
    int rc=consumeEvents(h,slot,ep,last,bytes);
    h->waiting=0;
    return rc;
}

static int command(Xhci *h,unsigned type,unsigned slot,unsigned ep,uint64_t p) {
    if (h->dead) return USB_ERROR;
    Trb *t=enqueue(&h->commands,p,0,type,(slot<<24)|(ep<<16));
    __asm__ volatile("sfence" ::: "memory");
    h->waiting=1;
    *UsbReg(h->door,0)=0;
    return waitEvent(h,0,0,t,0);
}

static unsigned endpoint(UsbDevice *d,unsigned pipe) {
    return (d->bulk[pipe].address&15)*2+pipe;
}

static int recover(Device *dev,unsigned index,unsigned ep) {
    Ring *r=&dev->ring[index];
    unsigned slot=dev->usb.address;
    if (command(dev->host,RESET_EP,slot,ep,0)<0) return 0;
    uintptr_t next=(uintptr_t)&r->base[r->pos]|r->cycle;
    return command(dev->host,SET_DEQUEUE,slot,ep,next)>=0;
}

static int transfer(UsbDevice *d,const UsbSetup *setup,unsigned pipe,unsigned bytes) {
    Device *dev=(Device *)d;
    Xhci *h=dev->host;
    unsigned index=setup ? 0 : 1+pipe, ep=setup ? 1 : endpoint(d,pipe);
    Ring *r=&dev->ring[index];
    if (d->lost || h->dead || !(*UsbReg(h->op,PORTSC+16*(d->port-1))&2)) return USB_ERROR;
    Trb *last;
    if (setup) {
        uint64_t packet;
        memcpy(&packet,setup,8);
        unsigned in=setup->type>>7;
        unsigned trt=bytes ? (in?3:2) : 0;
        enqueue(r,packet,8,SETUP,IMMEDIATE|(trt<<16));
        if (bytes) enqueue(r,(uintptr_t)d->buffer,bytes,DATA,in ? DIR_IN|4 : 0);
        last=enqueue(r,0,0,STATUS_STAGE,IOC|((in && bytes)?0:DIR_IN));
    } else {
        last=enqueue(r,(uintptr_t)d->buffer,bytes,NORMAL,IOC|(pipe?4:0));
    }
    __asm__ volatile("sfence" ::: "memory");
    h->waiting=1;
    *UsbReg(h->door,4*d->address)=ep;
    int rc=waitEvent(h,d->address,ep,last,bytes);
    if (rc==TRANSFER_TIMEOUT) {
        d->lost=1;
        if (command(h,DISABLE_SLOT,d->address,0,0)<0) return failed(h);
        h->dcbaa[d->address]=0;
        return USB_ERROR;
    }
    if (rc<0 && !h->dead && !recover(dev,index,ep)) return USB_ERROR;
    return rc;
}

// The ring was already restarted on a stall. If BOT reset recovery
// clears a running endpoint, use Reset Endpoint only for a halted context.
static int clear(UsbDevice *d,unsigned pipe) {
    Device *dev=(Device *)d;
    unsigned ep=endpoint(d,pipe);
    unsigned state=dev->output[ep*dev->host->stride]&7;
    return state==1 || (state==2 && recover(dev,pipe+1,ep));
}

static uint32_t *input(Device *dev,unsigned flags) {
    Xhci *h=dev->host;
    memset(h->input,0,4096);
    h->input[1]=flags;
    return h->input+h->stride;
}

static void pipeContext(Device *dev,unsigned index,unsigned ep,unsigned type,
                        unsigned packet,unsigned burst) {
    uint32_t *ctx=dev->host->input+(ep+1)*dev->host->stride;
    uint64_t ptr=(uintptr_t)dev->ring[index].base|1;
    ctx[1]=(packet<<16)|(burst<<8)|(type<<3)|(3<<1);
    ctx[2]=ptr;
    ctx[3]=ptr>>32;
    ctx[4]=ep==1 ? 8 : packet;
}

static int packetSize(UsbDevice *d) {
    Device *dev=(Device *)d;
    Xhci *h=dev->host;
    uint32_t *ep=input(dev,2)+h->stride;
    ep[1]=d->mps<<16;
    return command(h,EVALUATE,d->address,0,(uintptr_t)h->input)>=0;
}

static int configure(UsbDevice *d) {
    Device *dev=(Device *)d;
    Xhci *h=dev->host;
    unsigned out=endpoint(d,0), in=endpoint(d,1);
    uint32_t *slot=input(dev,1|(1u<<out)|(1u<<in));
    memcpy(slot,dev->output,12);
    slot[0]=(slot[0]&0x07ffffff)|((out>in?out:in)<<27);
    for (unsigned p=0;p<2;p++) {
        if (!newRing(h,&dev->ring[p+1])) return 0;
        pipeContext(dev,p+1,endpoint(d,p),p?6:2,d->bulk[p].packet,d->bulk[p].burst);
    }
    return command(h,CONFIGURE_EP,d->address,0,(uintptr_t)h->input)>=0;
}

static int pollInput(UsbInput *in) {
    Device *dev=(Device *)in->device;
    Xhci *h=dev->host;
    Interrupt *q=in->pipe;
    if (dev->usb.lost || h->dead || !(*UsbReg(h->op,PORTSC+16*(dev->usb.port-1))&2)) return USB_ERROR;
    if (h->waiting) return 0;
    if (q->pending && consumeEvents(h,0,0,NULL,0)<0) return USB_ERROR;
    if (q->pending) return 0;
    int n=q->length;
    if (n<0) return n;
    memcpy(in->report,in->report+64,n);
    arm(q);
    return n;
}

static int interruptIn(UsbInput *in) {
    Device *dev=(Device *)in->device;
    Xhci *h=dev->host;
    Interrupt *q=UsbDma(sizeof *q,16,h->low);
    if (!q || !newRing(h,&q->ring) || !(in->report=UsbDma(128,64,h->low))) return 0;
    unsigned ep=2*in->endpoint+1, interval=in->interval-1;
    if (dev->usb.speed<3) {
        interval=3;
        for (unsigned n=in->interval;n>1;n>>=1) ++interval;
    }
    uint32_t *slot=input(dev,1|(1u<<ep));
    memcpy(slot,dev->output,12);
    if ((slot[0]>>27)<ep) slot[0]=(slot[0]&0x07ffffff)|(ep<<27);
    uint32_t *ctx=slot+ep*h->stride;
    uintptr_t addr=(uintptr_t)q->ring.base|1;
    ctx[0]=interval<<16;
    ctx[1]=(in->packet<<16)|(7<<3)|(3<<1);
    ctx[2]=addr; ctx[3]=addr>>32;
    ctx[4]=in->packet*65537u;
    if (command(h,CONFIGURE_EP,dev->usb.address,0,(uintptr_t)h->input)<0) return 0;
    q->input=in;
    q->ep=ep;
    q->next=h->interrupts;
    h->interrupts=q;
    in->pipe=q;
    in->poll=pollInput;
    arm(q);
    return 1;
}

static unsigned rootStatus(UsbBus *bus,unsigned port) {
    Xhci *h=(Xhci *)bus;
    if (h->dead) return 0;
    consumeEvents(h,0,0,NULL,0);
    volatile uint32_t *reg=UsbReg(h->op,PORTSC+16*(port-1));
    unsigned value=*reg;
    if (value&0xfe0000) *reg=value&0xfe0e00;
    return (value&1)|((value>>1)&65536);
}

static unsigned reset(UsbBus *bus,unsigned port) {
    Xhci *h=(Xhci *)bus;
    volatile uint32_t *reg=UsbReg(h->op,PORTSC+16*(port-1));
    if (!(*reg&1)) return 0;
    if (((*reg>>10)&15)<4 || !(*reg&2)) {
        *reg=(*reg&0xe00)|(1u<<4);
        if (!UsbWait(reg,0x12,2,500)) return 0;
        UsbDelay(15);
    }
    return (*reg>>10)&15;
}

static int hubContext(UsbDevice *d) {
    Device *dev=(Device *)d;
    Xhci *h=dev->host;
    uint32_t *slot=input(dev,1);
    memcpy(slot,dev->output,12);
    slot[0]|=1u<<26;
    slot[1]|=d->ports<<24;
    return command(h,CONFIGURE_EP,d->address,0,(uintptr_t)h->input)>=0;
}

static int removeDevice(UsbDevice *d) {
    Xhci *h=((Device *)d)->host;
    int safe=!h->dcbaa[d->address] || command(h,DISABLE_SLOT,d->address,0,0)>=0;
    if (safe) h->dcbaa[d->address]=0;
    Interrupt **link=&h->interrupts;
    while (*link) {
        if ((*link)->input->device==d) *link=(*link)->next;
        else link=&(*link)->next;
    }
    return safe;
}

static UsbDevice *addressDevice(UsbBus *bus,UsbDevice *parent,unsigned p,unsigned speed) {
    Xhci *h=(Xhci *)bus;
    unsigned port=parent?parent->port:p;
    int id=command(h,ENABLE_SLOT,0,0,0);
    if (id<=0 || (unsigned)id>h->slots) return NULL;
    Device *dev=UsbDma(sizeof *dev,16,h->low);
    if (!dev || !newRing(h,&dev->ring[0]) ||
        !(dev->output=UsbDma(4096,4096,h->low))) goto drop;
    dev->host=h;
    dev->usb=(UsbDevice){.port=port,.address=id,.speed=speed,.buffer=h->buffer,
        .mps=speed>=4 ? 512 : speed==3 ? 64 : 8,.transfer=transfer,
        .interruptIn=interruptIn,.configure=configure,.clear=clear,.packetSize=packetSize};
    h->dcbaa[id]=(uintptr_t)dev->output;
    uint32_t *slot=input(dev,3);
    if (parent) {
        dev->usb.route=parent->route|(p<<(4*parent->depth));
        if (speed<=2) {
            dev->usb.tt=parent->speed==3?parent->address:parent->tt;
            dev->usb.ttPort=parent->speed==3?p:parent->ttPort;
        }
    }
    slot[0]=(1u<<27)|(speed<<20)|dev->usb.route;
    slot[2]=dev->usb.tt|(dev->usb.ttPort<<8);
    slot[1]=port<<16;
    pipeContext(dev,0,1,4,dev->usb.mps,0);
    if (command(h,ADDRESS_DEVICE,id,0,(uintptr_t)h->input)<0) goto drop;
    UsbDelay(3);
    return &dev->usb;
drop:
    if (command(h,DISABLE_SLOT,id,0,0)<0) bus->quarantine=1;
    else h->dcbaa[id]=0;
    return NULL;
}

static int ownership(uintptr_t base,unsigned offset) {
    for (unsigned i=0;offset && i<64;i++) {
        if (!VmmIdentityRange(base+offset,8)) return 0;
        volatile uint32_t *cap=UsbReg(base,offset);
        if ((*cap&255)==1) {
            *cap|=1u<<24;
            if (!UsbWait(cap,1u<<16,0,1000)) return 0;
            cap[1]=0;
            return 1;
        }
        unsigned next=(*cap>>8)&255;
        if (!next) break;
        offset+=next*4;
    }
    return 1;
}

void XhciStart(uint16_t pci,uintptr_t base) {
    unsigned length=*UsbReg(base,0)&255, limits=*UsbReg(base,4);
    unsigned slots=limits&255,ports=limits>>24, caps=*UsbReg(base,16);
    if (slots>SLOTS) slots=SLOTS;
    uintptr_t op=base+length,door=base+(*UsbReg(base,20)&~3u);
    uintptr_t irq=base+(*UsbReg(base,24)&~31u)+32;
    if (length<32 || !ports || !slots || !VmmIdentityRange(op,PORTSC+16*ports) ||
        !VmmIdentityRange(door,4*(slots+1)) || !VmmIdentityRange(irq,32) ||
        !ownership(base,(caps>>16)*4)) return;
    if (!UsbWait(UsbReg(op,USBSTS),NOT_READY,0,1000)) return;
    *UsbReg(op,USBCMD)=0;
    if (!UsbWait(UsbReg(op,USBSTS),1,1,100)) return;
    *UsbReg(op,USBCMD)=2;
    if (!UsbWait(UsbReg(op,USBCMD),2,0,1000) ||
        !UsbWait(UsbReg(op,USBSTS),NOT_READY,0,1000) || !(*UsbReg(op,PAGESIZE)&1)) return;
    int low=!(caps&1);
    Xhci *h=UsbDma(sizeof *h,16,low);
    if (!h) return;
    h->op=op;
    h->door=door;
    h->interrupter=irq;
    h->stride=caps&4 ? 16 : 8;
    h->low=low;
    h->dcbaa=UsbDma(2048,2048,low);
    h->input=UsbDma(4096,4096,low);
    h->buffer=UsbDma(USB_IO,USB_IO,low);
    uint64_t *table=UsbDma(64,64,low);
    if (!table || !h->dcbaa || !h->input || !h->buffer ||
        !newRing(h,&h->commands) || !newRing(h,&h->events)) return;
    unsigned hc2=*UsbReg(base,8);
    unsigned pages=((hc2>>27)&31)|((hc2>>16)&0x3e0);
    if (pages) {
        uint64_t *list=UsbDma(pages*8,4096,low);
        if (!list) return;
        h->dcbaa[0]=(uintptr_t)list;
        for (unsigned i=0;i<pages;i++)
            if (!(list[i]=(uintptr_t)UsbDma(4096,4096,low))) return;
    }
    PciSetCommand(pci,PciReadConfig(pci,4)|6);
    *UsbReg(op,CONFIG)=slots;
    set64(op,DCBAAP,(uintptr_t)h->dcbaa);
    set64(op,CRCR,(uintptr_t)h->commands.base|1);
    table[0]=(uintptr_t)h->events.base;
    table[1]=TRBS;
    *UsbReg(irq,ERSTSZ)=1;
    set64(irq,ERDP,table[0]);
    set64(irq,ERSTBA,(uintptr_t)table);
    __asm__ volatile("sfence" ::: "memory");
    *UsbReg(op,USBCMD)=1;
    if (!UsbWait(UsbReg(op,USBSTS),1,0,100)) return;
    for (unsigned i=0;i<ports;i++) {
        volatile uint32_t *reg=UsbReg(op,PORTSC+16*i);
        if (!(*reg&512)) *reg=512;
    }
    UsbDelay(100);
    h->slots=slots;
    h->bus=(UsbBus){.name="xHCI",.ports=ports,.status=rootStatus,.reset=reset,
        .address=addressDevice,.remove=removeDevice,.hub=hubContext};
    UsbRegister(&h->bus);
}
