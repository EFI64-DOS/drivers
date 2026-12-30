// SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
#include "scsi.h"
#include "../queue.h"
enum { REQUEST_QUEUE=2, MAX_BYTES=64*1024 };
#pragma pack(push,1)
typedef struct {
    uint8_t lun[8];
    uint64_t tag;
    uint8_t attr,priority,crn,cdb[32];
} Request;
#pragma pack(pop)
typedef struct {
    uint32_t senseLen,residual;
    uint16_t qualifier;
    uint8_t status,response,sense[96];
} Response;
_Static_assert(sizeof(Request)==51 && sizeof(Response)==108,"VirtIO SCSI layout");
typedef struct {
    VirtQueue queue;
    Request request;
    Response response;
    uint8_t data[MAX_BYTES];
} Controller;

static int stop(Controller *h) {
    // Quarantine the queue on a timeout. Its DMA memory remains reserved
    // even if the controller never acknowledges reset.
    h->queue.stopped=1;
    status(&h->queue,0);
    FsSerialPrintf("VirtIO-SCSI: request queue stopped\n");
    return SCSI_ERROR;
}

static int submit(const ScsiDevice *dev,const uint8_t *cdb,unsigned length,
                  void *data,unsigned bytes,int write) {
    Controller *h=dev->host;
    if (h->queue.stopped || bytes>sizeof h->data || length>16) return SCSI_ERROR;
    Request *req=&h->request;
    Response *res=&h->response;
    memset(req,0,sizeof *req);
    memset(res,0,sizeof *res);
    req->lun[0]=1;
    req->lun[1]=dev->target;
    req->lun[2]=0x40 | (dev->lun>>8);
    req->lun[3]=dev->lun;
    req->tag=h->queue.posted;
    memcpy(req->cdb,cdb,length);
    h->queue.desc[0]=(Descriptor){(uintptr_t)req,sizeof *req,NEXT,1};
    if (write) {
        memcpy(h->data,data,bytes);
        h->queue.desc[1]=(Descriptor){(uintptr_t)h->data,bytes,NEXT,2};
    }
    h->queue.desc[write ? 2 : 1]=(Descriptor){(uintptr_t)res,sizeof *res,
        DEVICE_WRITE | (bytes && !write ? NEXT : 0),2};
    if (bytes && !write)
        h->queue.desc[2]=(Descriptor){(uintptr_t)h->data,bytes,DEVICE_WRITE,0};

    unsigned slot=postQueue(&h->queue,REQUEST_QUEUE);
    unsigned start=ClockUptimeMs();
    for (unsigned spin=0;h->queue.used->index!=h->queue.posted;spin++) {
        if (spin==100000000 || (!(spin&4095) && ClockUptimeMs()-start>=5000)) return stop(h);
        __asm__ volatile("pause");
    }
    __asm__ volatile("lfence" ::: "memory");
    if (h->queue.used->ring[slot].id || h->queue.used->ring[slot].length<sizeof *res) return stop(h);
    if (res->response) return SCSI_ERROR;
    if (res->status) {
        if (res->status==2 && res->senseLen>=3) {
            unsigned key=res->sense[(res->sense[0]&0x7f)>=0x72 ? 1 : 2]&15;
            if (key==6) return SCSI_ATTENTION;
        }
        return SCSI_ERROR;
    }
    if (res->residual>bytes) return SCSI_ERROR;
    bytes-=res->residual;
    if (bytes && !write) {
        if (h->queue.used->ring[slot].length<sizeof *res+bytes) return SCSI_ERROR;
        memcpy(data,h->data,bytes);
    }
    return bytes;
}

void VirtioScsiInit(uint16_t bdf) {
    Controller *h=VmmAllocate(sizeof *h);
    if (!h) return;
    uint32_t bar=PciReadConfig(bdf,0x10);
    if ((bar&1) && (bar&~3u) && bar<0xffc0) h->queue.io=bar&~3u;
    else if (!capabilities(&h->queue,bdf) || !h->queue.config) {
        FsSerialPrintf("VirtIO-SCSI: no accessible PCI transport\n");
        VmmFree(h);
        return;
    }
    if (!setupQueue(&h->queue,REQUEST_QUEUE)) {
        status(&h->queue,0);
        if (h->queue.desc) VmmFree(h->queue.desc);
        VmmFree(h);
        return;
    }
    unsigned maxTarget=h->queue.io ? read16(h->queue.io+20+30) : REG(h->queue.config,uint16_t,30);
    unsigned sectors=h->queue.io ? read16(h->queue.io+20+8) : REG(h->queue.config,uint32_t,8);
    unsigned limit=sectors && sectors<MAX_BYTES/512 ? sectors*512 : MAX_BYTES;
    FsSerialPrintf("VirtIO-SCSI: %s PCI queue size %u\n",h->queue.io?"legacy":"modern",h->queue.size);
    for (unsigned id=0;id<=maxTarget && id<=255 && !h->queue.stopped;id++) {
        ScsiDevice dev={.submit=submit,.host=h,.target=id,.maxBytes=limit};
        ScsiScanTarget(&dev);
    }
}
