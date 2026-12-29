// SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
// Guest-only SBP-2 peer. It receives wire-format ORB pointers and must fetch
// every command and exchange every byte through the initiator's address space.
#include <dev/firewire/dma.h>
#define wire(x) __builtin_bswap32((uint32_t)(x))
#include "disk_controller.h"
#include "fs.h"
#include <string.h>

enum { NODE=0xffc2, LOCAL=0xffc1, BLOCKS=48 };
static const uint64_t management=0xfffff0001000ULL, agent=0xfffff0002000ULL;
static uint8_t media[BLOCKS*512], pattern[20*512], result[20*512];
static uint32_t rom[12]={0x04040000,0x31333934,0x8010,1,2,0,0xd1000001,0,
                         0x1200609e,0x13010483,0x54000400,0x14000003};
static uint64_t orb, fifo;
static unsigned writes, flushes, attention, pending, resets;
static int badStatus;

static int readRom(unsigned node,unsigned i,uint32_t *value) {
    if (node!=NODE || i>=12) return 0;
    *value=rom[i];
    return 1;
}

static int writeRemote(unsigned node,uint64_t addr,const void *p,unsigned n) {
    if (node!=NODE) return 0;
    if (addr==agent+4 && n==4) { ++resets; return 1; }
    if (n!=8 || (addr!=management && addr!=agent+8)) return 0;
    uint32_t ptr[2];
    memcpy(ptr,p,8);
    if ((wire(ptr[0])>>16)!=LOCAL) return 0;
    orb=((uint64_t)(wire(ptr[0])&65535)<<32)|wire(ptr[1]);
    pending=addr==management ? 1 : 2;
    return 1;
}

// Test controller. Feed incoming transactions into the real receive stream.
static int poll(void);
static FwLink bus={LOCAL,FwQueue,FwDequeue,poll};
static uint8_t *destination;
static unsigned requested;
static int accepted;
static unsigned recycled;
void FwResume(int reply) { if (!reply) recycled++; }

static int inject(int reply,const uint32_t *packet,unsigned size) {
    FwStream *s=&fwMemory.input[reply];
    unsigned page=s->current;
    const uint8_t *src=(const uint8_t *)packet;
    while (size) {
        FwDescriptor *d=s->entries+page;
        unsigned room=d->status&65535;
        if (!room || room>FW_PAGE || d->buffer!=FwPhysical(s->bytes[page])) return 0;
        unsigned take=size<room ? size : room;
        memcpy(s->bytes[page]+FW_PAGE-room,src,take);
        d->status-=take;
        src+=take;
        size-=take;
        page=(page+1)%FW_PAGES;
        if (size && d->next!=(FwPhysical(s->entries+page)|1)) return 0;
    }
    return 1;
}

int FwStartOutput(int reply,unsigned descriptors) {
    FwTransfer *t=&fwMemory.output[reply];
    const uint32_t *h=t->header;
    unsigned code=(h[0]>>4)&15;
    if (descriptors==3 && ((t->payload.control&65535)!=h[3]>>16 ||
        t->payload.buffer!=FwPhysical(t->bytes))) return 0;
    if (reply) {
        if (h[1]&0xf000) return FW_COMPLETE;
        if (destination) {
            if (code!=7 || descriptors!=3 || h[3]>>16!=requested) return 0;
            memcpy(destination,t->bytes,requested);
        } else if (code!=2 || descriptors!=2) return 0;
        accepted=1;
        return FW_COMPLETE;
    }
    uint64_t addr=((uint64_t)(h[1]&65535)<<32)|h[2];
    unsigned peer=h[1]>>16;
    if (code==4) {
        uint32_t v;
        if (addr<FW_ROM_BASE || !readRom(peer,(addr-FW_ROM_BASE)/4,&v)) return 0;
        uint32_t result[]={((uint32_t)LOCAL<<16)|(h[0]&0xfc00)|0x60,
                           peer<<16,0,wire(v),FW_COMPLETE<<16};
        return inject(1,result,sizeof result) ? FW_PENDING : 0;
    }
    if (code==0) return writeRemote(peer,addr,h+3,4) ? FW_COMPLETE : 0;
    return code==1 && descriptors==3 && writeRemote(peer,addr,t->bytes,h[3]>>16)
        ? FW_COMPLETE : 0;
}

static int FwTestRequest(unsigned node,uint64_t addr,void *data,unsigned n,int write) {
    uint32_t raw[5+FW_PAYLOAD/4]={0};
    if (!n || n>FW_PAYLOAD) return 0;
    raw[0]=((uint32_t)LOCAL<<16) | (write ? 0x10 : 0x50);
    raw[1]=(node<<16)|(addr>>32);
    raw[2]=addr;
    raw[3]=n<<16;
    unsigned words=4;
    if (write) {
        memcpy(raw+4,data,n);
        words+=(n+3)/4;
    }
    raw[words++]=FW_PENDING<<16;
    requested=n;
    destination=write ? NULL : data;
    accepted=0;
    return inject(0,raw,words*4) && FwService(&bus) && accepted;
}

static int poll(void) {
    uint32_t cmd[8], status[3]={wire(0x01000000 | (orb>>32)),wire(orb),0};
    unsigned kind=pending;
    pending=0;
    if (!kind || FwTestRequest(NODE+1,orb,cmd,32,0) || FwTestRequest(NODE,orb,cmd,32,1) ||
        !FwTestRequest(NODE,orb,cmd,32,0)) return 0;
    uint64_t data=((uint64_t)(wire(cmd[2])&65535)<<32)|wire(cmd[3]);
    unsigned flags=wire(cmd[4]), n=flags&65535, len=8;
    if (!(flags&0x80000000u)) return 0;
    // Login and data commands address host memory. SYNCHRONIZE CACHE
    // carries no payload and must leave the entire descriptor empty.
    if (kind==1 || n) {
        if ((wire(cmd[2])>>16)!=LOCAL) return 0;
    } else if (cmd[2] || cmd[3]) return 0;
    if (kind==1) {
        if (n!=3 || wire(cmd[5])!=16) return 0;
        fifo=((uint64_t)(wire(cmd[6])&65535)<<32)|wire(cmd[7]);
        uint32_t login[]={wire(0x00100001),wire(0xffff),wire(0xf0002000),0};
        if (!FwTestRequest(NODE,data,login,sizeof login,1)) return 0;
    } else {
        uint8_t *c=(uint8_t *)(cmd+5), reply[64]={0};
        if (wire(cmd[0])!=0x80000000u || FwTestRequest(NODE,data+n,reply,1,1)) return 0;
        switch (c[0]) {
        case 0x12:
            if (!attention++) {
                status[0]=wire(0x02000000 | (orb>>32));
                status[2]=wire(0x02060000); // CHECK CONDITION, unit attention
                len=12;
                break;
            }
            if (c[1]) {
                reply[1]=0x80; reply[3]=6; memcpy(reply+4,"FW0001",6);
                n=10;
            } else {
                if (n!=36) return 0;
                memcpy(reply+8,"EFI64DOSRAM SBP2 DISK   ",24);
            }
            if (!FwTestRequest(NODE,data,reply,n,1)) return 0;
            break;
        case 0x25:
            reply[3]=BLOCKS-1; reply[6]=2;
            if (n!=8 || !FwTestRequest(NODE,data,reply,8,1)) return 0;
            break;
        case 0x28: case 0x2a: {
            unsigned block=(uint32_t)c[2]<<24 | c[3]<<16 | c[4]<<8 | c[5];
            int read=c[0]==0x28;
            if (block>=BLOCKS || n>(BLOCKS-block)*512 || n!=512u*(c[7]*256+c[8]) ||
                !!(flags&0x08000000)!=read) return 0;
            if (!read) ++writes;
            for (unsigned i=n; i; i-=256)
                if (!FwTestRequest(NODE,data+i-256,media+block*512+i-256,256,read)) return 0;
            break;
        }
        case 0x35: ++flushes; break;
        default: return 0;
        }
    }
    status[1]^=1;
    if (FwTestRequest(NODE,fifo,status,len,1)) return 0;
    status[1]^=1;
    if (badStatus) status[0]|=wire(0x00010000);
    return FwTestRequest(NODE,fifo,status,len,1);
}

#define CHECK(test) do { if (!(test)) { FsSerialPrintf("SBP-2 test FAIL line %u\n",__LINE__); return; } } while (0)
void FireWireInit(void) {
    FwPrepare();
    unsigned disk=DiskCount();
    // Independent CRC-16/XMODEM fixtures for the three big-endian sections.
    rom[0]|=0x351b;
    rom[5]=0x1ce96;
    rom[7]=0x404ee;
    rom[7]^=1;
    FwScan(&bus,NODE);
    CHECK(DiskCount()==disk && !fifo);
    rom[7]^=1;
    FwScan(&bus,NODE);
    CHECK(DiskCount()==disk+1 && resets==2);
    UINT32 blocks;
    char model[41], serial[21];
    CHECK(DiskIdentify(disk,&blocks,model,serial) && blocks==BLOCKS && !strcmp(serial,"FW0001"));
    for (unsigned i=0; i<sizeof pattern; ++i) pattern[i]=(uint8_t)(i*7+i/512);
    CHECK(DiskWriteSectors(disk,2,20,pattern) && writes==2);
    CHECK(DiskFlush(disk) && flushes==1);
    CHECK(DiskReadSectors(disk,2,20,result) && !memcmp(pattern,result,sizeof result));
    CHECK(!DiskWriteSectors(disk,BLOCKS,1,pattern) && writes==2);
    CHECK(recycled>=2);
    badStatus=1;
    CHECK(!DiskFlush(disk));
    badStatus=0;
    CHECK(DiskFlush(disk));
    FsSerialPrintf("SBP-2 test PASS: OHCI packets, ROM, login, LUN 3, attention, 20-sector write/read, bounds, flush, status\n");
}
