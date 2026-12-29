// SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
// PCI OpenHCI USB 1.1. One synchronous control/bulk request at a time,
// plus independently scheduled interrupt IN endpoints for boot HID.
#include "../usb.h"
#include <efi64dos/pci.h>

enum {
    REV=0, CONTROL=4, COMMAND=8, IRQ_STATUS=12, IRQ_DISABLE=20, HCCA=24,
    CONTROL_HEAD=32, CONTROL_CURRENT=36, BULK_HEAD=40, BULK_CURRENT=44,
    INTERVAL=52, PERIODIC_START=64, RH_A=72, RH_STATUS=80, PORT=84,
    PERIODIC=4, CTRL_LIST=16, BULK_LIST=32, OPERATIONAL=128, ROUTING=256,
    DONE=2, FATAL=16, ROUNDING=1<<18, PID_OUT=1<<19, PID_IN=2<<19,
    DATA0=2<<24, DATA1=3<<24, UNTOUCHED=0xfu<<28
};

typedef struct {
    uint32_t periodic[32];
    volatile uint16_t frame;
    uint16_t pad;
    volatile uint32_t done;
    uint8_t reserved[120];
} Hcca;
typedef struct {
    volatile uint32_t flags,tail,head,next;
} Ed;
typedef struct {
    volatile uint32_t flags,buffer,next,end;
    volatile uint32_t retired;
    uint32_t reserved[3];
} Td;
typedef struct {
    Ed ed;
    Td td[2]; // rotate the dummy tail into service on each submission
    unsigned index;
} Queue;
typedef struct {
    Queue queue;
    UsbDevice *device;
    unsigned stride;
    uint8_t data[64], report[64];
} Input;
typedef struct {
    UsbBus bus;
    uintptr_t base;
    Hcca *area;
    Queue *control,*bulk;
    uint8_t *buffer;
    UsbSetup setup;
    unsigned dead;
    volatile unsigned draining;
} Ohci;
typedef struct { UsbDevice usb; unsigned carry[2]; } Device;

_Static_assert(sizeof(Hcca)==256 && sizeof(Ed)==16 && sizeof(Td)==32,"OHCI DMA layout");
static uint32_t dma(void *ptr) { return (uintptr_t)ptr; }
static volatile uint32_t *reg(Ohci *h,unsigned offset) { return UsbReg(h->base,offset); }

static void stop(Ohci *h) {
    *reg(h,CONTROL)=0;
    h->dead=1;
    FsSerialPrintf("USB: OHCI controller stopped\n");
}

// The controller links completed TDs in reverse order, including those
// from the periodic list. Only recycle a TD after its done-list writeback.
static void drain(Ohci *h) {
    if (__atomic_exchange_n(&h->draining,1,__ATOMIC_ACQUIRE)) return;
    unsigned status=*reg(h,IRQ_STATUS);
    if (status&FATAL) { FsSerialPrintf("USB: OHCI unrecoverable error %x\n",status); stop(h); }
    else if (status&DONE) {
        uint32_t addr=h->area->done&~15u;
        h->area->done=0;
        __asm__ volatile("mfence" ::: "memory");
        *reg(h,IRQ_STATUS)=DONE;
        while (addr) {
            Td *td=(void *)(uintptr_t)addr;
            addr=td->next&~15u;
            td->retired=1;
        }
    }
    __atomic_store_n(&h->draining,0,__ATOMIC_RELEASE);
}

static int frames(Ohci *h,unsigned count) {
    drain(h);
    uint16_t start=h->area->frame;
    unsigned now=ClockUptimeMs();
    while ((uint16_t)(h->area->frame-start)<count) {
        drain(h);
        if (h->dead) return 0;
        if (ClockUptimeMs()-now>150 && (uint16_t)(h->area->frame-start)<count) {
            FsSerialPrintf("USB: OHCI frame timeout\n");
            stop(h);
            return 0;
        }
        __asm__ volatile("pause");
    }
    drain(h);
    return !h->dead;
}

static unsigned endpoint(UsbDevice *d,unsigned ep,unsigned packet) {
    return d->address|(ep<<7)|((d->speed==2)<<13)|(packet<<16);
}

static Td *submit(Queue *q,unsigned flags,void *buf,unsigned n) {
    Td *td=&q->td[q->index];
    q->index^=1;
    uint32_t next=dma(&q->td[q->index]);
    *td=(Td){.flags=UNTOUCHED|flags,.buffer=n?dma(buf):0,.next=next,
             .end=n?dma(buf)+n-1:0};
    __asm__ volatile("sfence" ::: "memory");
    q->ed.tail=next;
    return td;
}

static int result(Td *td,unsigned n) {
    unsigned code=td->flags>>28;
    if (code==4) return USB_STALL;
    if (code) return USB_ERROR;
    unsigned left=td->buffer?td->end-td->buffer+1:0;
    return left>n?USB_ERROR:(int)(n-left);
}

static int stage(Ohci *h,Queue *q,unsigned flags,void *buf,unsigned n) {
    Td *td=submit(q,flags,buf,n);
    *reg(h,COMMAND)=q==h->control?2:4;
    unsigned start=ClockUptimeMs();
    while (!td->retired) {
        drain(h);
        if (h->dead) return USB_ERROR;
        if (ClockUptimeMs()-start>1500) {
            // Stop just the affected list before reusing its bounce buffer.
            unsigned bit=q==h->control?CTRL_LIST:BULK_LIST;
            *reg(h,CONTROL)&=~bit;
            if (!frames(h,2)) return USB_ERROR;
            *reg(h,q==h->control?CONTROL_CURRENT:BULK_CURRENT)=0;
            q->ed.head=q->ed.tail;
            *reg(h,CONTROL)|=bit;
            return USB_ERROR;
        }
        __asm__ volatile("pause");
    }
    return result(td,n);
}

static int transfer(UsbDevice *d,const UsbSetup *setup,unsigned pipe,unsigned bytes) {
    Ohci *h=(Ohci *)d->bus;
    if (h->dead || !(*reg(h,PORT+4*(d->port-1))&2)) return USB_ERROR;
    Queue *q=setup?h->control:h->bulk;
    unsigned ep=setup?0:d->bulk[pipe].address&15;
    unsigned packet=setup?d->mps:d->bulk[pipe].packet;
    unsigned in=setup?setup->type>>7:pipe;
    Device *device=(Device *)d;
    q->ed.flags=endpoint(d,ep,packet);
    q->ed.head=q->ed.tail|(setup?0:device->carry[pipe]);
    if (setup) {
        h->setup=*setup;
        int rc=stage(h,q,DATA0,&h->setup,8);
        if (rc!=8) return rc<0?rc:USB_ERROR;
    }
    unsigned done=0;
    while (done<bytes) {
        // A general TD spans at most two pages. The shared buffer is page aligned.
        unsigned n=bytes-done;
        // Bound OUT work per descriptor. QEMU revisits the ED once per
        // packet and treats more than 32 iterations as a list loop.
        unsigned limit=in?8192:packet*32;
        if (n>limit) n=limit;
        unsigned flags=in?PID_IN|ROUNDING:PID_OUT;
        if (setup && !done) flags|=DATA1;
        int rc=stage(h,q,flags,d->buffer+done,n);
        if (rc<0) return rc;
        done+=rc;
        if ((unsigned)rc<n) break;
    }
    if (setup) {
        int rc=stage(h,q,DATA1|(in?PID_OUT:PID_IN),NULL,0);
        if (rc<0) return rc;
    } else device->carry[pipe]=q->ed.head&2;
    return done;
}

static int pollInput(UsbInput *in) {
    Ohci *h=(Ohci *)in->device->bus;
    Input *input=in->pipe;
    Queue *q=&input->queue;
    if (h->dead) return USB_ERROR;
    drain(h);
    if (h->dead) return USB_ERROR;
    Td *td=&q->td[q->index^1];
    if (!td->retired) return 0;
    int n=result(td,in->packet);
    if (n<0) return n;
    memcpy(in->report,input->data,n);
    submit(q,PID_IN|ROUNDING,input->data,in->packet);
    return n;
}

static void initQueue(Queue *q) {
    q->ed.head=q->ed.tail=dma(&q->td[0]);
}

static int interruptIn(UsbInput *in) {
    Ohci *h=(Ohci *)in->device->bus;
    Input *input=UsbDma(sizeof *input,256,1);
    if (!input || h->dead) return 0;
    input->device=in->device;
    unsigned stride=1;
    while (stride<32 && stride*2<=in->interval) stride*=2;
    input->stride=stride;
    Queue *q=&input->queue;
    initQueue(q);
    q->ed.flags=endpoint(in->device,in->endpoint,in->packet);
    submit(q,PID_IN|ROUNDING,input->data,in->packet);
    // Slower endpoints precede faster ones so all branches share tails.
    *reg(h,CONTROL)&=~PERIODIC;
    if (!frames(h,2)) return 0;
    for (unsigned i=0;i<32;i+=stride) {
        volatile uint32_t *link=&h->area->periodic[i];
        while (*link && *link!=dma(q)) {
            Input *other=(void *)(uintptr_t)*link;
            if (other->stride<stride) break;
            link=&other->queue.ed.next;
        }
        if (*link!=dma(q)) {
            q->ed.next=*link;
            *link=dma(q);
        }
    }
    in->pipe=input;
    in->report=input->report;
    in->poll=pollInput;
    __asm__ volatile("sfence" ::: "memory");
    *reg(h,CONTROL)|=PERIODIC;
    return 1;
}

static int removeDevice(UsbDevice *d) {
    Ohci *h=(Ohci *)d->bus;
    if (h->dead) return 0;
    *reg(h,CONTROL)&=~PERIODIC;
    if (!frames(h,2)) return 0;
    for (unsigned i=0;i<32;i++) {
        volatile uint32_t *link=&h->area->periodic[i];
        while (*link) {
            Input *input=(void *)(uintptr_t)*link;
            if (input->device==d) *link=input->queue.ed.next;
            else link=&input->queue.ed.next;
        }
    }
    __asm__ volatile("sfence" ::: "memory");
    *reg(h,CONTROL)|=PERIODIC;
    return 1;
}

static unsigned status(UsbBus *bus,unsigned p) {
    Ohci *h=(Ohci *)bus;
    if (h->dead) return 0;
    volatile uint32_t *port=reg(h,PORT+4*(p-1));
    unsigned v=*port;
    if (v&0x1f0000) *port=v&0x1f0000;
    return v&0x10001;
}
static unsigned reset(UsbBus *bus,unsigned p) {
    Ohci *h=(Ohci *)bus;
    volatile uint32_t *port=reg(h,PORT+4*(p-1));
    *port=16;
    if (!UsbWait(port,19,3,150)) return 0;
    UsbDelay(10);
    *port=1u<<20;
    return (*port&512)?2:1;
}
static int configure(UsbDevice *d) { return d->speed==1; }
static int clear(UsbDevice *d,unsigned pipe) { ((Device *)d)->carry[pipe]=0; return 1; }

static UsbDevice *addressDevice(UsbBus *bus,UsbDevice *parent,unsigned p,unsigned speed) {
    unsigned addr=1;
    while (addr<=32 && bus->devices[addr-1]) addr++;
    if (addr>32 || speed>2) return NULL;
    Device *dev=UsbDma(sizeof *dev,16,1);
    if (!dev) return NULL;
    UsbDevice *d=&dev->usb;
    *d=(UsbDevice){.bus=bus,.port=parent?parent->port:p,.speed=speed,.mps=8,
        .buffer=((Ohci *)bus)->buffer,.transfer=transfer,.configure=configure,
        .interruptIn=interruptIn,.clear=clear};
    if (UsbControl(d,0,5,addr,0,0)!=0) return NULL;
    d->address=addr;
    UsbDelay(3);
    return d;
}

void UsbOhciStart(uint16_t pci,uintptr_t base) {
    Ohci *h=UsbDma(sizeof *h,16,1);
    if (!h) return;
    h->base=base;
    unsigned ports=*reg(h,RH_A)&255;
    if ((*reg(h,REV)&255)!=0x10 || !ports || ports>15) return;
    if (*reg(h,CONTROL)&ROUTING) {
        *reg(h,COMMAND)=8;
        if (!UsbWait(reg(h,CONTROL),ROUTING,0,500)) return;
    }
    *reg(h,IRQ_DISABLE)=UINT32_MAX;
    *reg(h,CONTROL)=0;
    UsbDelay(10);
    *reg(h,COMMAND)=1;
    if (!UsbWait(reg(h,COMMAND),1,0,100)) return;
    h->area=UsbDma(sizeof(Hcca),256,1);
    h->control=UsbDma(sizeof(Queue),128,1);
    h->bulk=UsbDma(sizeof(Queue),128,1);
    h->buffer=UsbDma(USB_IO,4096,1);
    if (!h->area || !h->control || !h->bulk || !h->buffer) return;
    initQueue(h->control);
    initQueue(h->bulk);
    PciSetCommand(pci,PciReadConfig(pci,4)|6);
    *reg(h,HCCA)=dma(h->area);
    *reg(h,CONTROL_HEAD)=dma(h->control);
    *reg(h,BULK_HEAD)=dma(h->bulk);
    unsigned interval=11999;
    *reg(h,INTERVAL)=((*reg(h,INTERVAL)^0x80000000)&0x80000000)|
                     (((interval-210)*6/7)<<16)|interval;
    *reg(h,PERIODIC_START)=interval*9/10;
    *reg(h,IRQ_STATUS)=UINT32_MAX;
    *reg(h,CONTROL)=OPERATIONAL|CTRL_LIST|BULK_LIST|PERIODIC;
    *reg(h,RH_STATUS)=1<<16;
    for (unsigned i=0;i<ports;i++) *reg(h,PORT+4*i)=256;
    UsbDelay(20+2*(*reg(h,RH_A)>>24));
    h->bus=(UsbBus){.name="OHCI",.ports=ports,.status=status,.reset=reset,
        .address=addressDevice,.remove=removeDevice};
    UsbRegister(&h->bus);
}
