// SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
#pragma once
#include <stdint.h>

typedef struct ScsiDevice ScsiDevice;
enum { SCSI_ERROR=-1, SCSI_ATTENTION=-2 };
// Synchronous transport. Return the actual data length or a negative status.
// CDB storage is always 16 bytes, padded with zeroes for packet transports.
typedef int (*ScsiSubmit)(const ScsiDevice *,const uint8_t *cdb,unsigned length,
                          void *data,unsigned bytes,int write);
struct ScsiDevice {
    ScsiSubmit submit;
    void *host;
    unsigned target,lun;
    uint32_t blocks, blockSize, maxBytes;
    char model[41], serial[21];
};

void ScsiScanTarget(ScsiDevice *dev);
int ScsiProbe(ScsiDevice *dev);
int ScsiRead(const ScsiDevice *dev,uint64_t block,uint32_t count,void *data);
int ScsiWrite(const ScsiDevice *dev,uint64_t block,uint32_t count,const void *data);
int ScsiFlush(const ScsiDevice *dev);

// Register supported devices during the existing PCI scan.
void VirtioScsiInit(uint16_t bdf);
void DiskRemoveScsi(void *host);
void DiskRegisterScsi(const ScsiDevice *dev);
