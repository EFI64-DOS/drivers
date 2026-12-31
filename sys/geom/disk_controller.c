// SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
//
// Created by Jiamei on 2026/12/17.
//

#include "disk_controller.h"
#include "scsi.h"
#include "fs.h"
#include <dev/ata/ata.h>
#include <dev/ahci/ahci.h>
#include <dev/pci/pci_scan.h>
#include <dev/usb/usb.h>
#include <string.h>
#ifdef EFI64DOS_FIREWIRE
#include <dev/firewire/fw.h>
#endif

#define MAX_DISKS 24
static int online;
static unsigned ideCount, ahciCount;
static ScsiDevice scsi[MAX_DISKS],packet;
static unsigned scsiCount,scsiCdCount;
static const ScsiDevice *selectedCd;

void DiskRegisterScsi(const ScsiDevice *dev) {
    int optical=dev->blockSize==2048;
    unsigned slot=0, count=optical?scsiCdCount:scsiCount;
    while (slot<count && scsi[optical?MAX_DISKS-1-slot:slot].submit) slot++;
    if (slot==count) {
        if (scsiCount+scsiCdCount>=MAX_DISKS) return;
        if (optical) scsiCdCount++;
        else scsiCount++;
    }
    if (optical) slot=MAX_DISKS-1-slot;
    scsi[slot]=*dev;
    FsSerialPrintf("SCSI: target %u LUN %u %s %s, %u blocks of %u bytes\n",
                   dev->target,dev->lun,dev->model,dev->serial,dev->blocks,dev->blockSize);
    if (online && !optical) FsDiskAttached(ideCount+ahciCount+slot);
}

// Preserve all other disk numbers and invalidate before reusing a slot.
void DiskRemoveScsi(void *host) {
    for (unsigned i=0;i<MAX_DISKS;i++) {
        if (scsi[i].host!=host) continue;
        if (i<scsiCount) {
            unsigned disk=ideCount+ahciCount+i;
            DiskInvalidate(disk,0,UINT32_MAX);
            FsDiskDetached(disk);
        }
        if (selectedCd==scsi+i) selectedCd=NULL;
        scsi[i]=(ScsiDevice){0};
    }
    while (scsiCount && !scsi[scsiCount-1].submit) scsiCount--;
    while (scsiCdCount && !scsi[MAX_DISKS-scsiCdCount].submit) scsiCdCount--;
}

static unsigned ataCount(void) { return ideCount+ahciCount; }
unsigned DiskCount(void) { return ataCount()+scsiCount; }

static DiskBusType gActiveBus = DISK_BUS_NONE;

BOOLEAN DiskControllerInit(VOID) {
    gActiveBus = DISK_BUS_NONE;
    ideCount = IdeInit();
    AhciResetInventory();
    scsiCount=scsiCdCount=0;
    selectedCd=NULL;

    PciScan scan = {0};
    while (PciNextClass(&scan, 8, 0x01)) {
        UINT16 bdf = scan.bdf;
        UINT32 cmd = PciReadConfig(bdf, 0x04);
        PciSetCommand(bdf, cmd | 0x07);
        if (scan.subclass == 0 && (scan.id == 0x10041af4 || scan.id == 0x10481af4))
            VirtioScsiInit(bdf);
        else if (scan.subclass == 0x06) {
            UINT32 bar5 = PciReadConfig(bdf, 0x24);
            UINT64 abar = (UINT64)(bar5 & 0xFFFFFFF0);
            if (abar) AhciProbe(abar);
        }
    }
    unsigned virtioDisks = scsiCount;
#ifdef EFI64DOS_FIREWIRE
    FireWireInit();
#endif
    unsigned beforeUsb = scsiCount;
    UsbInit();
    ahciCount = AhciDiskCount();
    if (ideCount) gActiveBus = DISK_BUS_IDE_PIO;
    else if (ahciCount) gActiveBus = DISK_BUS_AHCI_SATA;
    else if (virtioDisks) gActiveBus = DISK_BUS_VIRTIO_SCSI;
    else if (beforeUsb) gActiveBus = DISK_BUS_FIREWIRE;
    else if (scsiCount) gActiveBus = DISK_BUS_USB;
    online=1;
    return DiskCount() != 0;
}
DiskBusType DiskGetActiveBus(VOID) {
    return gActiveBus;
}
static void IdentifyText(const UINT16 *words, char *out, unsigned length) {
    for (unsigned i=0; i<length; ++i) {
        UINT8 c = words[i/2] >> ((i&1) ? 0 : 8);
        out[i] = c >= 32 && c < 127 ? c : ' ';
    }
    while (length && out[length-1]==' ') --length;
    out[length]=0;
}

BOOLEAN DiskIdentify(unsigned disk, UINT32 *sectors, char model[41], char serial[21]) {
    UINT16 words[256];
    if (disk >= DiskCount()) return FALSE;
    if (disk>=ataCount()) {
        // Setup calls DiskIdentify again immediately before writing.
        const ScsiDevice *d=&scsi[disk-ataCount()];
        if (!d->submit) return FALSE;
        ScsiDevice current=*d;
        current.serial[0]=0;
        if (!ScsiProbe(&current) || current.blocks!=d->blocks ||
            current.blockSize!=d->blockSize || strcmp(current.model,d->model) ||
            strcmp(current.serial,d->serial)) return FALSE;
        *sectors=d->blocks;
        memcpy(model,d->model,sizeof d->model);
        memcpy(serial,d->serial,sizeof d->serial);
        return TRUE;
    }
    if (disk < ideCount) IdeIdentify(disk, words);
    else if (!AhciIdentify(disk - ideCount, words)) return FALSE;
    if (!(words[49] & (1<<9)) || ((words[106] & 0xd000) == 0x5000 &&
        (words[117] != 256 || words[118]))) return FALSE;
    UINT64 count = words[60] | ((UINT64)words[61]<<16);
    if (words[83] & (1<<10)) memcpy(&count, words+100, sizeof count);
    // Never truncate a disk to the limits of MBR or the IDE PIO driver.
    if (!count || count > 0xffffffffULL || (disk < ideCount && count > (1U<<28))) return FALSE;
    *sectors = (UINT32)count;
    IdentifyText(words+27, model, 40);
    IdentifyText(words+10, serial, 20);
    return TRUE;
}

static BOOLEAN ReadPhysical(unsigned disk, UINT64 Lba, UINT32 SectorCount, VOID *Buffer) {
    if (disk >= DiskCount() || !Buffer || !SectorCount) return FALSE;
    if (disk < ideCount) {
        return IdeReadSectors(disk, Lba, SectorCount, Buffer);
    }
    if (disk>=ataCount()) return ScsiRead(&scsi[disk-ataCount()],Lba,SectorCount,Buffer);
    return AhciTransfer(disk - ideCount, Lba, SectorCount, Buffer, FALSE);
}

// Disk transfers are synchronous on this uniprocessor. No controller path
// yields or runs from IRQ context. Never cache data from a failed transfer.
enum { CACHE_LINES=256, SECTORS=8 };
typedef struct {
    UINT64 block, stamp;
    unsigned disk, valid;
    UINT8 data[4096];
} CacheLine;
static CacheLine cache[CACHE_LINES];
static UINT64 hits, misses, sequence;

UINT32 DiskBufferKiB(void) {
    UINT32 occupied=0;
    for (unsigned i=0;i<CACHE_LINES;i++) if (cache[i].valid) occupied++;
    return occupied * (sizeof cache[0].data / 1024);
}

void DiskCacheStats(UINT64 *h,UINT64 *m) {
    *h=hits;
    *m=misses;
}

void DiskInvalidate(unsigned disk, UINT64 lba, UINT32 count) {
    if (!count) return;
    UINT64 first=lba/SECTORS, last=(lba+count-1)/SECTORS;
    for (unsigned i=0;i<CACHE_LINES;i++) {
        CacheLine *line=cache+i;
        if (line->disk==disk && line->block>=first && line->block<=last)
            line->valid=0;
    }
}

static CacheLine *lookup(unsigned disk,UINT64 block) {
    CacheLine *oldest=cache;
    for (unsigned i=0;i<CACHE_LINES;i++) {
        CacheLine *line=cache+i;
        if (line->valid && line->block==block && line->disk==disk) return line;
        if (!line->valid || (oldest->valid && line->stamp<oldest->stamp)) oldest=line;
    }
    oldest->disk=disk;
    oldest->block=block;
    oldest->valid=0;
    return oldest;
}

BOOLEAN DiskReadSectors(unsigned disk,UINT64 lba,UINT32 count,VOID *buffer) {
    if (disk>=DiskCount() || !buffer || !count || lba>UINT64_MAX-count) return FALSE;
    UINT8 *out=buffer;
    while (count) {
        unsigned offset=lba%SECTORS, n=SECTORS-offset;
        if (n>count) n=count;
        unsigned mask=((1u<<n)-1)<<offset;
        CacheLine *line=lookup(disk,lba/SECTORS);
        UINT8 *data=line->data+512*offset;
        if ((line->valid&mask)==mask) ++hits;
        else {
            ++misses;
            // Partial fills avoid reading beyond the end of a device.
            line->valid&=~mask;
            if (!ReadPhysical(disk,lba,n,data)) return FALSE;
            line->valid|=mask;
        }
        line->stamp=++sequence;
        memcpy(out,data,n*512);
        lba+=n;
        count-=n;
        out+=n*512;
    }
    return TRUE;
}

BOOLEAN DiskFlush(unsigned disk) {
    if (disk>=DiskCount()) return FALSE;
    if (disk<ideCount) return TRUE; // IDE writes already flush.
    if (disk>=ataCount()) return scsi[disk-ataCount()].submit && ScsiFlush(&scsi[disk-ataCount()]);
    return AhciFlush(disk - ideCount);
}

BOOLEAN DiskWriteSectors(unsigned disk, UINT64 Lba, UINT32 SectorCount, const VOID *Buffer) {
    // Write through. Even a failed command may have changed some sectors.
    if (disk>=DiskCount() || !Buffer || !SectorCount || Lba>UINT64_MAX-SectorCount) return FALSE;
    DiskInvalidate(disk,Lba,SectorCount);
    if (disk>=ataCount()) return ScsiWrite(&scsi[disk-ataCount()],Lba,SectorCount,Buffer);
    if (disk < ideCount) {
        return IdeWriteSectors(disk, Lba, SectorCount, Buffer);
    }
    return AhciTransfer(disk - ideCount, Lba,SectorCount,(void *)Buffer,TRUE);
}

unsigned DiskCdSlots(void) { return 4+AhciCdCount()+scsiCdCount; }

BOOLEAN DiskSelectCd(unsigned index) {
    selectedCd=NULL;
    if (index>=DiskCdSlots()) return FALSE;
    if (index>=4+AhciCdCount()) {
        if (!scsi[MAX_DISKS-1-(index-4-AhciCdCount())].submit) return FALSE;
        selectedCd=&scsi[MAX_DISKS-1-(index-4-AhciCdCount())];
        return TRUE;
    }
    packet=(ScsiDevice){.blocks=UINT32_MAX,.blockSize=2048,.maxBytes=2048};
    if (index >= 4) AhciSelectCd(index - 4, &packet);
    else if (!IdeSelectCd(index, &packet)) return FALSE;
    selectedCd = &packet;
    return TRUE;
}

BOOLEAN DiskReadCdBlock(UINT32 block, UINT8 *dest) {
    return ScsiRead(selectedCd,block,1,dest);
}
