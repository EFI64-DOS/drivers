// SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
#include "../usb.h"
#include "scsi.h"

// USB Mass Storage Bulk-Only Transport, transparent SCSI command set.
#pragma pack(push,1)
typedef struct {
    uint32_t signature, tag, bytes;
    uint8_t flags, lun, length, cdb[16];
} Command;
typedef struct { uint32_t signature, tag, residue; uint8_t status; } Status;
#pragma pack(pop)
_Static_assert(sizeof(Command)==31 && sizeof(Status)==13,"BOT wrappers");
enum { BULK_OUT, BULK_IN, COMMAND_FAILED=-3 };
static unsigned sequence, target;

static int clearHalt(UsbDevice *d,unsigned pipe) {
    return UsbControl(d,2,1,0,d->bulk[pipe].address,0)==0 && d->clear(d,pipe);
}

static int bulk(UsbDevice *d,unsigned pipe,unsigned n) {
    return d->transfer(d,NULL,pipe,n);
}

static int exchange(const ScsiDevice *dev,const uint8_t *cdb,unsigned length,
                    void *data,unsigned bytes,int write) {
    UsbDevice *d=dev->host;
    Command cb={.signature=0x43425355,.tag=++sequence,.bytes=bytes,
                .flags=write?0:0x80,.lun=dev->lun,.length=length};
    memcpy(cb.cdb,cdb,length);
    memcpy(d->buffer,&cb,sizeof cb);
    if (bulk(d,BULK_OUT,sizeof cb)!=sizeof cb) return USB_ERROR;
    int got=0;
    if (bytes) {
        if (write) memcpy(d->buffer,data,bytes);
        got=bulk(d,write?BULK_OUT:BULK_IN,bytes);
        if (got==USB_STALL && clearHalt(d,write?BULK_OUT:BULK_IN)) got=0;
        if (got<0 || (unsigned)got>bytes) return USB_ERROR;
        if (!write) memcpy(data,d->buffer,got);
    }
    Status cs;
    int n=bulk(d,BULK_IN,sizeof cs);
    if (n==USB_STALL && clearHalt(d,BULK_IN)) n=bulk(d,BULK_IN,sizeof cs);
    if (n!=sizeof cs) return USB_ERROR;
    memcpy(&cs,d->buffer,sizeof cs);
    if (cs.signature!=0x53425355 || cs.tag!=cb.tag || cs.residue>bytes) return USB_ERROR;
    if (cs.status==1) return COMMAND_FAILED;
    if (cs.status || (unsigned)got<bytes-cs.residue) return USB_ERROR;
    return bytes-cs.residue;
}

static int submit(const ScsiDevice *dev,const uint8_t *cmd,unsigned length,
                  void *data,unsigned bytes,int write) {
    if (!length || length>16 || bytes>USB_IO || (bytes && !data)) return SCSI_ERROR;
    int rc=exchange(dev,cmd,length,data,bytes,write);
    if (rc>=0) return rc;
    if (rc==COMMAND_FAILED) {
        uint8_t sense[18], query[]={3,0,0,0,sizeof sense,0};
        rc=exchange(dev,query,sizeof query,sense,sizeof sense,0);
        if (rc>=3) {
            unsigned key=sense[(sense[0]&0x7e)==0x72 ? 1 : 2]&15;
            if (key==6) return SCSI_ATTENTION;
        }
    }
    if (rc==USB_ERROR) {
        UsbDevice *d=dev->host;
        // Reset recovery never replays a possibly completed write.
        if (UsbControl(d,0x21,0xff,0,d->interface,0)==0 && clearHalt(d,BULK_IN))
            clearHalt(d,BULK_OUT);
    }
    return SCSI_ERROR;
}

static int endpoints(UsbDevice *d,unsigned size) {
    int match=0, last=-1;
    for (unsigned pos=0; pos+2<=size;) {
        uint8_t *p=d->buffer+pos;
        unsigned len=p[0];
        if (len<2 || len>size-pos) return 0;
        if (p[1]==4) {
            if (match && d->bulk[BULK_IN].packet && d->bulk[BULK_OUT].packet) break;
            match=len>=9 && p[3]==0 && p[5]==8 && p[6]==6 && p[7]==0x50;
            if (match) {
                d->interface=p[2];
                memset(d->bulk,0,sizeof d->bulk);
            }
            last=-1;
        } else if (match && p[1]==5 && len>=7 && (p[3]&3)==2) {
            unsigned packet=p[4]|(p[5]<<8);
            if (!(p[2]&15) || (p[2]&0x70)) return 0;
            if (d->speed==1) {
                if (packet!=8 && packet!=16 && packet!=32 && packet!=64) return 0;
            } else if (packet!=(d->speed>=4 ? 1024 : 512)) return 0;
            last=p[2]>>7;
            d->bulk[last]=(UsbEndpoint){.address=p[2],.packet=packet};
        } else if (match && p[1]==48 && len>=6 && last>=0) {
            d->bulk[last].burst=p[2]&15;
        }
        pos+=len;
    }
    return match && d->bulk[BULK_IN].packet && d->bulk[BULK_OUT].packet;
}

void UsbEnumerate(UsbDevice *d,const char *name) {
    uint8_t *b=d->buffer;
    if (UsbControl(d,0x80,6,0x100,0,8)!=8 || b[0]<18 || b[1]!=1) return;
    if (d->speed==1 && d->mps!=b[7]) {
        if (b[7]!=16 && b[7]!=32 && b[7]!=64) return;
        d->mps=b[7];
        if (!d->packetSize || !d->packetSize(d)) return;
    }
    if (UsbControl(d,0x80,6,0x200,0,9)!=9 || b[0]!=9 || b[1]!=2) return;
    unsigned size=b[2]|b[3]<<8;
    if (size<9 || size>USB_IO || UsbControl(d,0x80,6,0x200,0,size)!=(int)size ||
        b[0]!=9 || b[1]!=2) return;
    if (!endpoints(d,size)) { UsbHidAttach(d,name,size); return; }
    uint8_t config=b[5];
    if (!config || !d->configure(d) || UsbControl(d,0,9,config,0,0)!=0) return;
    int rc=UsbControl(d,0xa1,0xfe,0,d->interface,1);
    if (rc!=1 && rc!=USB_STALL && rc!=0) return;
    unsigned max=rc==1 && *b<=15 ? *b : 0;
    ScsiDevice dev={.host=d,.submit=submit,.target=target++,.maxBytes=USB_IO};
    FsSerialPrintf("USB: %s port %u mass storage, %u LUN(s)\n",name,d->port,max+1);
    for (dev.lun=0;dev.lun<=max;dev.lun++) {
        dev.serial[0]=0;
        // A disk can still be spinning up just after SET_CONFIGURATION.
        for (unsigned attempt=0;attempt<3;attempt++) {
            if (ScsiProbe(&dev)) {
                DiskRegisterScsi(&dev);
                break;
            }
            if (attempt<2) UsbDelay(150);
        }
    }
}
