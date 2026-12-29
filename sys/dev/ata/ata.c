// SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
#include "ata.h"
#include "ata_status.h"
#include "port_io.h"
#include <string.h>

static inline UINT16 inw(UINT16 port) {
    UINT16 ret;
    __asm__ __volatile__("inw %1, %0" : "=a"(ret) : "Nd"(port));
    return ret;
}

static inline void outw(UINT16 port, UINT16 val) {
    __asm__ __volatile__("outw %0, %1" : : "a"(val), "Nd"(port));
}

static unsigned ideCount;
static UINT8 ideDevices[4];
static UINT16 IdePort(unsigned device) { return device < 2 ? 0x1F0 : 0x170; }
static UINT8 IdeSelect(unsigned device) { return (device & 1) ? 0xB0 : 0xA0; }

#define ATA_PRIMARY_IO   0x1F0

static BOOLEAN IdeWaitReady(UINT16 ioBase) {
    for (UINT32 i = 0; i < 1000000; i++) {
        UINT8 st = inb(ioBase + 7);
        if (!(st & ATA_SR_BSY)) {
            if (st & ATA_SR_ERR) return FALSE;
            if (st & ATA_SR_DRQ) return TRUE;
        }
    }
    return FALSE;
}

static UINT8 ideBlock[4];
static UINT16 ideIdentify[4][256];

// A write must complete before another command (including CACHE FLUSH).
static BOOLEAN IdeComplete(UINT16 port) {
    for (unsigned i = 0; i < 4; i++) (void)inb(port + 0x206);
    for (unsigned i = 0; i < 1000000; i++) {
        UINT8 status = inb(port + 7);
        if (!(status & ATA_SR_BSY)) {
            if (status & (ATA_SR_ERR | 0x20)) return FALSE;
            if (!(status & ATA_SR_DRQ)) return TRUE;
        }
    }
    return FALSE;
}

static BOOLEAN IdeProbeDrive(unsigned device) {
    UINT16 ioBase = IdePort(device);
    UINT8 driveSel = IdeSelect(device);
    outb(ioBase + 6, driveSel);
    for (int i = 0; i < 4; i++) (void)inb(ioBase + 0x206); // 400ns delay

    outb(ioBase + 2, 0);
    outb(ioBase + 3, 0);
    outb(ioBase + 4, 0);
    outb(ioBase + 5, 0);
    outb(ioBase + 7, 0xEC); // IDENTIFY DEVICE

    UINT8 st = inb(ioBase + 7);
    if (st == 0 || st == 0xFF) return FALSE;

    while ((st & ATA_SR_BSY) != 0) {
        st = inb(ioBase + 7);
    }

    UINT8 lbaMid = inb(ioBase + 4);
    UINT8 lbaHi  = inb(ioBase + 5);
    if (lbaMid != 0 || lbaHi != 0) return FALSE;

    if (!IdeWaitReady(ioBase)) return FALSE;

    UINT16 *identify = ideIdentify[device];
    for (int i = 0; i < 256; i++) identify[i] = inw(ioBase);
    // Negotiate up to 8 KiB per DRQ. Older devices retain ordinary PIO.
    ideBlock[device] = 1;
    unsigned max = identify[47] & 255;
    if (max >= 2 && max <= 128 && !(max & (max - 1)) && IdeComplete(ioBase)) {
        UINT8 block = max > 16 ? 16 : max;
        outb(ioBase + 2, block);
        outb(ioBase + 7, 0xc6); // SET MULTIPLE MODE
        if (IdeComplete(ioBase)) ideBlock[device] = block;
    }
    return TRUE;
}

unsigned IdeInit(void) {
    ideCount = 0;
    for (unsigned i = 0; i < 4; ++i)
        if (IdeProbeDrive(i)) ideDevices[ideCount++] = i;
    return ideCount;
}

void IdeIdentify(unsigned disk, UINT16 words[256]) {
    memcpy(words, ideIdentify[ideDevices[disk]], sizeof ideIdentify[0]);
}

BOOLEAN IdeReadSectors(unsigned disk, UINT64 lba, UINT32 count, void *buffer) {
    unsigned ideIndex = ideDevices[disk];
    if (count == 0 || count > 255) return FALSE;
    UINT16 *dst = (UINT16 *)buffer;

    if (lba >= (1U << 28) || count > (1U << 28) - lba) return FALSE;
    UINT16 port = IdePort(ideIndex);
    outb(port + 6, IdeSelect(ideIndex) | 0x40 | (UINT8)(lba >> 24));
    for (int i = 0; i < 4; ++i) (void)inb(port + 0x206);
    while (inb(port + 7) & ATA_SR_BSY) {}
    outb(port + 2, (UINT8)count);
    outb(port + 3, (UINT8)(lba & 0xFF));
    outb(port + 4, (UINT8)((lba >> 8) & 0xFF));
    outb(port + 5, (UINT8)((lba >> 16) & 0xFF));
    unsigned block = ideBlock[ideIndex];
    outb(port + 7, block > 1 ? 0xc4 : 0x20); // READ MULTIPLE or READ SECTORS
    while (count) {
        if (!IdeWaitReady(port)) return FALSE;
        unsigned run = count < block ? count : block;
        UINTN words = run * 256;
        __asm__ volatile("cld; rep insw" : "+D"(dst), "+c"(words) : "d"(port) : "memory");
        count -= run;
    }
    return TRUE;
}

BOOLEAN IdeWriteSectors(unsigned disk, UINT64 lba, UINT32 count, const void *buffer) {
    unsigned ideIndex = ideDevices[disk];
    if (count == 0 || count > 255) return FALSE;
    const UINT16 *src = (const UINT16 *)buffer;

    if (lba >= (1U << 28) || count > (1U << 28) - lba) return FALSE;
    UINT16 port = IdePort(ideIndex);
    outb(port + 6, IdeSelect(ideIndex) | 0x40 | (UINT8)(lba >> 24));
    for (int i = 0; i < 4; ++i) (void)inb(port + 0x206);
    while (inb(port + 7) & ATA_SR_BSY) {}
    outb(port + 2, (UINT8)count);
    outb(port + 3, (UINT8)(lba & 0xFF));
    outb(port + 4, (UINT8)((lba >> 8) & 0xFF));
    outb(port + 5, (UINT8)((lba >> 16) & 0xFF));
    unsigned block = ideBlock[ideIndex];
    outb(port + 7, block > 1 ? 0xc5 : 0x30); // WRITE MULTIPLE or WRITE SECTORS
    while (count) {
        if (!IdeWaitReady(port)) return FALSE;
        unsigned run = count < block ? count : block;
        UINTN words = run * 256;
        __asm__ volatile("cld; rep outsw" : "+S"(src), "+c"(words) : "d"(port) : "memory");
        count -= run;
    }
    if (!IdeComplete(port)) return FALSE;
    outb(port + 7, 0xE7); // CACHE FLUSH
    return IdeComplete(port);
}

// Legacy IDE ATAPI uses its own device selection and 2048-byte blocks.
// Keep the FAT disk's sector size and controller selection unchanged.
static UINT16 cdPort;
static UINT8 cdSelect;

static BOOLEAN PacketReady(UINT16 port, BOOLEAN data) {
    for (unsigned i = 0; i < 4; ++i) (void)inb(port + 0x206);
    for (unsigned i = 0; i < 1000000; ++i) {
        UINT8 status = inb(port + 7);
        if (!status || status == 0xff) return FALSE;
        if (status & ATA_SR_BSY) continue;
        if (status & (ATA_SR_ERR | 0x20)) return FALSE;
        return !!(status & ATA_SR_DRQ) == data;
    }
    return FALSE;
}

static void SelectPacketDevice(void) {
    outb(cdPort + 6, cdSelect);
    for (unsigned i = 0; i < 4; ++i) (void)inb(cdPort + 0x206);
}

static unsigned packetWords;

static int IdePacket(const ScsiDevice *,const UINT8 *,unsigned,void *,unsigned,int);

BOOLEAN IdeSelectCd(unsigned index, ScsiDevice *packet) {
    cdPort = index < 2 ? 0x170 : ATA_PRIMARY_IO;
    cdSelect = (index & 1) ? 0xB0 : 0xA0;
    for (unsigned i = 0; i < ideCount; ++i)
        if (cdPort == IdePort(ideDevices[i]) && cdSelect == IdeSelect(ideDevices[i])) return FALSE;
    SelectPacketDevice();
    outb(cdPort + 7, 0xA1); // IDENTIFY PACKET DEVICE
    if (!PacketReady(cdPort, TRUE)) return FALSE;
    UINT16 config = inw(cdPort);
    for (unsigned i = 1; i < 256; ++i) (void)inw(cdPort);
    packetWords = (config & 1) ? 8 : 6;
    if (((config>>8)&31)!=5 || !PacketReady(cdPort,FALSE)) return FALSE;
    packet->submit=IdePacket;
    return TRUE;
}

static int IdePacket(const ScsiDevice *dev,const UINT8 *cmd,unsigned length,
                     void *data,unsigned size,int write) {
    if (write || length>packetWords*2) return SCSI_ERROR;
    UINT8 *dest=data;
    SelectPacketDevice();
    outb(cdPort + 1, 0);
    outb(cdPort + 4, size);
    outb(cdPort + 5, size>>8);
    outb(cdPort + 7, 0xA0); // PACKET
    if (!PacketReady(cdPort, TRUE) || (inb(cdPort + 2) & 3) != 1) return SCSI_ERROR;
    for (unsigned i = 0; i < packetWords; ++i)
        outw(cdPort, cmd[i*2] | (cmd[i*2+1] << 8));

    for (unsigned remaining = size; remaining;) {
        if (!PacketReady(cdPort, TRUE) || (inb(cdPort + 2) & 3) != 2) return SCSI_ERROR;
        unsigned bytes = inb(cdPort + 4) | (inb(cdPort + 5) << 8);
        if (!bytes || bytes > remaining || (bytes & 1)) return SCSI_ERROR;
        remaining -= bytes;
        for (unsigned i = 0; i < bytes; i += 2) {
            UINT16 word = inw(cdPort);
            *dest++ = word;
            *dest++ = word >> 8;
        }
    }
    return PacketReady(cdPort,FALSE) ? (int)size : SCSI_ERROR;
}
