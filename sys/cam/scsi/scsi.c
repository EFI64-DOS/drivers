// SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
#include "scsi.h"
#include <string.h>

enum { INQUIRY=0x12, READ_CAPACITY=0x25, READ_10=0x28, WRITE_10=0x2a, SYNC_CACHE=0x35, REPORT_LUNS=0xa0 };

static uint32_t be32(const uint8_t *p) {
    return (uint32_t)p[0]<<24 | (uint32_t)p[1]<<16 | p[2]<<8 | p[3];
}

static int command(const ScsiDevice *dev,const uint8_t *cdb,unsigned length,
                   void *data,unsigned bytes,int write) {
    int rc=dev->submit(dev,cdb,length,data,bytes,write);
    // A reset or a newly inserted medium can report unit attention once.
    if (rc==SCSI_ATTENTION && !write)
        rc=dev->submit(dev,cdb,length,data,bytes,write);
    return rc;
}

static void text(char *out,const uint8_t *p,unsigned len) {
    for (unsigned i=0;i<len;i++) out[i]=p[i]>=32 && p[i]<127 ? p[i] : ' ';
    while (len && out[len-1]==' ') --len;
    out[len]=0;
}

int ScsiProbe(ScsiDevice *dev) {
    uint8_t data[64], inquiry[16]={INQUIRY,0,0,0,36};
    if (command(dev,inquiry,6,data,36,0)!=36 || (data[0]>>5)) return 0;
    unsigned type=data[0]&31;
    if (type!=0 && type!=5) return 0;
    text(dev->model,data+8,24);
    uint8_t capacity[16]={READ_CAPACITY};
    if (command(dev,capacity,10,data,8,0)!=8) return 0;
    uint32_t last=be32(data), size=be32(data+4);
    // The filesystem and Setup expose a 32-bit sector count. Never wrap
    // READ CAPACITY(10)'s sentinel or expose a truncated installation disk.
    if (last==UINT32_MAX || size!=(type==5 ? 2048 : 512) || size>dev->maxBytes) return 0;
    dev->blocks=last+1;
    dev->blockSize=size;
    uint8_t serial[16]={INQUIRY,1,0x80,0,sizeof data};
    int n=command(dev,serial,6,data,sizeof data,0);
    if (n>=4 && data[1]==0x80) {
        unsigned len=(data[2]<<8)|data[3];
        if (len>(unsigned)n-4) len=n-4;
        text(dev->serial,data+4,len>20 ? 20 : len);
    }
    return 1;
}

// REPORT LUNS can enumerate targets without media at LUN zero.
// Fall back to probing zero on devices without this command.
void ScsiScanTarget(ScsiDevice *dev) {
    uint8_t data[8+24*8];
    static const uint8_t zero[6];
    uint8_t cdb[16]={REPORT_LUNS,0,0,0,0,0,0,0,0,sizeof data};
    int n=command(dev,cdb,12,data,sizeof data,0);
    if (n<8 || !be32(data)) {
        if (ScsiProbe(dev)) DiskRegisterScsi(dev);
        return;
    }
    uint32_t length=be32(data);
    if (length>(unsigned)n-8) length=n-8;
    for (unsigned i=8;i<=length;i+=8) {
        // Support single-level peripheral and flat-space addressing.
        if (data[i]>=0x80 || (data[i] && data[i]<0x40) ||
            memcmp(data+i+2,zero,sizeof zero)) continue;
        ScsiDevice unit=*dev;
        unit.lun=((data[i]&63)<<8)|data[i+1];
        if (ScsiProbe(&unit)) DiskRegisterScsi(&unit);
    }
}

static int transfer(const ScsiDevice *dev,uint64_t block,uint32_t count,void *data,int write) {
    if (!dev || !dev->submit || !data || !count || !dev->blockSize ||
        block>=dev->blocks || count>dev->blocks-block || (write && dev->blockSize!=512)) return 0;
    unsigned limit=dev->maxBytes/dev->blockSize;
    if (!limit) return 0;
    if (limit>65535) limit=65535;
    uint8_t *p=data;
    while (count) {
        unsigned n=count>limit ? limit : count;
        unsigned bytes=n*dev->blockSize;
        uint8_t cdb[16]={write ? WRITE_10 : READ_10,0,block>>24,block>>16,
                         block>>8,block,0,n>>8,n};
        if (command(dev,cdb,10,p,bytes,write)!=(int)bytes) return 0;
        block+=n;
        count-=n;
        p+=bytes;
    }
    return 1;
}

int ScsiRead(const ScsiDevice *dev,uint64_t block,uint32_t count,void *data) {
    return transfer(dev,block,count,data,0);
}

int ScsiWrite(const ScsiDevice *dev,uint64_t block,uint32_t count,const void *data) {
    return transfer(dev,block,count,(void *)data,1);
}

int ScsiFlush(const ScsiDevice *dev) {
    uint8_t cdb[16]={SYNC_CACHE};
    return command(dev,cdb,10,NULL,0,0)==0;
}
