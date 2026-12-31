#ifndef DISK_CONTROLLER_H
#define DISK_CONTROLLER_H

#include <efi/efi.h>

typedef enum _DiskBusType {
    DISK_BUS_NONE = 0,
    DISK_BUS_IDE_PIO,
    DISK_BUS_AHCI_SATA,
    DISK_BUS_VIRTIO_SCSI,
    DISK_BUS_FIREWIRE,
    DISK_BUS_USB
} DiskBusType;

// Scans PCI buses for AHCI, IDE, VirtIO-SCSI, FireWire or USB controllers and initializes the available drives
BOOLEAN DiskControllerInit(VOID);

// Returns the active controller type detected during DiskControllerInit()
DiskBusType DiskGetActiveBus(VOID);

unsigned DiskCount(void);
void UsbPoll(void);
// Addressable sectors for installation. Returns FALSE for unsupported geometry.
BOOLEAN DiskIdentify(unsigned disk, UINT32 *sectors, char model[41], char serial[21]);
BOOLEAN DiskReadSectors(unsigned disk, UINT64 Lba, UINT32 SectorCount, VOID *Buffer);

void DiskInvalidate(unsigned disk, UINT64 lba, UINT32 count);
UINT32 DiskBufferKiB(void);
void DiskCacheStats(UINT64 *hits,UINT64 *misses);
BOOLEAN DiskFlush(unsigned disk);
BOOLEAN DiskWriteSectors(unsigned disk, UINT64 Lba, UINT32 SectorCount, const VOID *Buffer);


unsigned DiskCdSlots(void);
BOOLEAN DiskSelectCd(unsigned index);
BOOLEAN DiskReadCdBlock(UINT32 block, UINT8 *dest);
#endif // DISK_CONTROLLER_H
