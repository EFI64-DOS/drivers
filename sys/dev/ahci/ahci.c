// SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
#include "ahci.h"
#include <dev/ata/ata_status.h>
#include "clock.h"
#include "fs.h"
#include <string.h>

#define MAX_DISKS 24
static unsigned ahciCount;

#pragma pack(push, 1)
typedef volatile struct {
    UINT32 clb;
    UINT32 clbu;
    UINT32 fb;
    UINT32 fbu;
    UINT32 is;
    UINT32 ie;
    UINT32 cmd;
    UINT32 rsv0;
    UINT32 tfd;
    UINT32 sig;
    UINT32 ssts;
    UINT32 sctl;
    UINT32 serr;
    UINT32 sact;
    UINT32 ci;
    UINT32 sntf;
    UINT32 fbs;
    UINT32 rsv1[11];
    UINT32 vendor[4];
} HbaPort;

typedef volatile struct {
    UINT32 cap;
    UINT32 ghc;
    UINT32 is;
    UINT32 pi;
    UINT32 vs;
    UINT32 ccc_ctl;
    UINT32 ccc_pts;
    UINT32 em_loc;
    UINT32 em_ctl;
    UINT32 cap2;
    UINT32 bohc;
    UINT8  rsv[0xA0 - 0x2C];
    UINT8  vendor[0x100 - 0xA0];
    HbaPort ports[32];
} HbaMem;

typedef struct {
    UINT8  cfl : 5;
    UINT8  a   : 1;
    UINT8  w   : 1;
    UINT8  p   : 1;
    UINT8  r   : 1;
    UINT8  b   : 1;
    UINT8  c   : 1;
    UINT8  rsv0 : 1;
    UINT8  pmp : 4;
    UINT16 prdtl;
    volatile UINT32 prdbc;
    UINT32 ctba;
    UINT32 ctbau;
    UINT32 rsv1[4];
} HbaCmdHeader;

typedef struct {
    UINT32 dba;
    UINT32 dbau;
    UINT32 rsv0;
    UINT32 dbc : 22;
    UINT32 rsv1 : 9;
    UINT32 i : 1;
} HbaPrdtEntry;

typedef struct {
    UINT8 cfis[64];
    UINT8 acmd[16];
    UINT8 rsv[48];
    HbaPrdtEntry prdt[1];
} HbaCmdTable;

typedef struct {
    UINT8  fis_type;
    UINT8  pmport : 4;
    UINT8  rsv0 : 3;
    UINT8  c : 1;
    UINT8  command;
    UINT8  featurel;
    UINT8  lba0;
    UINT8  lba1;
    UINT8  lba2;
    UINT8  device;
    UINT8  lba3;
    UINT8  lba4;
    UINT8  lba5;
    UINT8  featureh;
    UINT8  countl;
    UINT8  counth;
    UINT8  icc;
    UINT8  control;
    UINT8  rsv1[4];
} FisRegH2D;
#pragma pack(pop)

static __attribute__((aligned(1024))) UINT8 commandLists[MAX_DISKS][1024];
static __attribute__((aligned(256)))  UINT8 fisBuffers[MAX_DISKS][256];
static __attribute__((aligned(128)))  UINT8 gAhciCmdTable[256];
static __attribute__((aligned(4096))) UINT8 gAhciDmaBounce[128 * 1024];

static HbaPort *ports[MAX_DISKS];
static unsigned ahciIndex, sataCdCount;

#define gAhciPort (ports[ahciIndex])
#define gAhciCmdList (commandLists[ahciIndex])
#define gAhciFis (fisBuffers[ahciIndex])

void AhciResetInventory(void) { ahciCount = sataCdCount = 0; }
unsigned AhciDiskCount(void) { return ahciCount; }
unsigned AhciCdCount(void) { return sataCdCount; }

void AhciProbe(UINT64 abar) {
    HbaMem *hba = (HbaMem *)(UINTN)abar;
    hba->ghc |= (1U << 31); // Enable AHCI mode (AE)

    UINT32 pi = hba->pi;
    for (UINT32 i = 0; i < 32; i++) {
        if (!(pi & (1U << i))) continue;
        HbaPort *port = &hba->ports[i];

        UINT32 ssts = port->ssts;
        UINT8 det = ssts & 0x0F;
        UINT8 ipm = (ssts >> 8) & 0x0F;
        BOOLEAN optical = port->sig == 0xeb140101;
        if (det != 3 || ipm != 1 || (!optical && port->sig != 0x00000101)) continue;
        if (ahciCount + sataCdCount == MAX_DISKS) break;

        port->cmd &= ~((1U << 0) | (1U << 4));
        unsigned spins=1000000;
        while ((port->cmd & ((1U<<15)|(1U<<14))) && --spins) {}
        if (!spins) continue;

        // Allocate optical slots from the high end so disk indexes stay dense.
        ahciIndex = optical ? MAX_DISKS - 1 - sataCdCount++ : ahciCount++;
        memset(gAhciCmdList, 0, sizeof(gAhciCmdList));
        memset(gAhciFis, 0, sizeof(gAhciFis));
        memset(gAhciCmdTable, 0, sizeof(gAhciCmdTable));

        port->clb  = (UINT32)(UINTN)gAhciCmdList;
        port->clbu = (UINT32)((UINT64)(UINTN)gAhciCmdList >> 32);
        port->fb   = (UINT32)(UINTN)gAhciFis;
        port->fbu  = (UINT32)((UINT64)(UINTN)gAhciFis >> 32);

        HbaCmdHeader *cmdHdr = (HbaCmdHeader *)gAhciCmdList;
        cmdHdr[0].ctba  = (UINT32)(UINTN)gAhciCmdTable;
        cmdHdr[0].ctbau = (UINT32)((UINT64)(UINTN)gAhciCmdTable >> 32);

        port->serr = 0xFFFFFFFF;
        port->is   = 0xFFFFFFFF;

        port->cmd |= (1U << 4);
        port->cmd |= (1U << 0);

        ports[ahciIndex] = port;
    }
}

// Slot zero, the FIS, DMA setup and completion path are common to ATA
// disk commands and SCSI packets on SATA optical drives.
static BOOLEAN AhciCommand(UINT8 op,UINT64 lba,void *data,UINT32 bytes,
                           BOOLEAN write,const UINT8 *packetCdb) {
    static BOOLEAN stopped;
    if (stopped || !gAhciPort || bytes>sizeof gAhciDmaBounce) return FALSE;
    unsigned start=ClockUptimeMs();
    for (unsigned n=0;gAhciPort->tfd & (ATA_SR_BSY|ATA_SR_DRQ);n++) {
        if (n==10000000 || (!(n&4095) && ClockUptimeMs()-start>=5000)) return FALSE;
    }
    if (write) memcpy(gAhciDmaBounce,data,bytes);
    HbaCmdHeader *header=(HbaCmdHeader *)gAhciCmdList;
    HbaCmdTable *table=(HbaCmdTable *)gAhciCmdTable;
    memset(table,0,sizeof *table);
    header->cfl=sizeof(FisRegH2D)/4;
    header->a=packetCdb!=NULL;
    header->w=write;
    header->prdtl=bytes!=0;
    header->prdbc=0;
    if (bytes) {
        table->prdt[0].dba=(UINT32)(UINTN)gAhciDmaBounce;
        table->prdt[0].dbau=(UINT64)(UINTN)gAhciDmaBounce>>32;
        table->prdt[0].dbc=bytes-1;
        table->prdt[0].i=1;
    }
    FisRegH2D *fis=(FisRegH2D *)table->cfis;
    fis->fis_type=0x27;
    fis->c=1;
    fis->command=op;
    if (packetCdb) {
        fis->featurel=1;
        fis->lba1=bytes;
        fis->lba2=bytes>>8;
        memcpy(table->acmd,packetCdb,sizeof table->acmd);
    } else if (bytes) {
        fis->device=1<<6;
        fis->lba0=lba;
        fis->lba1=lba>>8;
        fis->lba2=lba>>16;
        fis->lba3=lba>>24;
        fis->lba4=lba>>32;
        fis->lba5=lba>>40;
        fis->countl=bytes/512;
        fis->counth=bytes/(512*256);
    }
    gAhciPort->is=0xffffffff;
    __asm__ volatile("" ::: "memory");
    gAhciPort->ci=1;
    for (unsigned n=0;gAhciPort->ci&1;n++) {
        if (gAhciPort->is&(1U<<30)) return FALSE;
        if (n==10000000 || (!(n&4095) && ClockUptimeMs()-start>=5000)) {
            // A late DMA completion must not overwrite another port's data.
            stopped=TRUE;
            FsSerialPrintf("AHCI: command timed out, DMA stopped\n");
            return FALSE;
        }
    }
    __asm__ volatile("" ::: "memory");
    if ((gAhciPort->is&(1U<<30)) || (packetCdb && header->prdbc!=bytes)) return FALSE;
    if (!write && bytes) memcpy(data,gAhciDmaBounce,bytes);
    return TRUE;
}

BOOLEAN AhciTransfer(unsigned disk, UINT64 lba, UINT32 count, void *buffer, BOOLEAN write) {
    ahciIndex = disk;
    UINT8 *p=buffer;
    while (count) {
        UINT32 n=sizeof gAhciDmaBounce/512;
        if (n>count) n=count;
        if (!AhciCommand(write ? 0x35 : 0x25,lba,p,n*512,write,NULL)) return FALSE;
        p+=n*512;
        lba+=n;
        count-=n;
    }
    return TRUE;
}

static int AhciPacket(const ScsiDevice *dev,const UINT8 *cdb,unsigned length,
                      void *data,unsigned bytes,int write) {
    if (write || length>16) return SCSI_ERROR;
    ahciIndex=dev->target;
    return AhciCommand(0xa0,0,data,bytes,FALSE,cdb) ? (int)bytes : SCSI_ERROR;
}

BOOLEAN AhciIdentify(unsigned disk, UINT16 words[256]) {
    ahciIndex = disk;
    return AhciCommand(0xec, 0, words, 512, FALSE, NULL);
}

BOOLEAN AhciFlush(unsigned disk) {
    ahciIndex = disk;
    return AhciCommand(0xea, 0, NULL, 0, FALSE, NULL);
}

void AhciSelectCd(unsigned index, ScsiDevice *packet) {
    packet->submit = AhciPacket;
    packet->target = MAX_DISKS - 1 - index;
}
