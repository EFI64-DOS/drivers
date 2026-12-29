// SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
#pragma once
#include <efi/efi.h>
#include "scsi.h"

void AhciResetInventory(void);
void AhciProbe(UINT64 abar);
unsigned AhciDiskCount(void);
unsigned AhciCdCount(void);
BOOLEAN AhciIdentify(unsigned disk, UINT16 words[256]);
BOOLEAN AhciFlush(unsigned disk);
BOOLEAN AhciTransfer(unsigned disk, UINT64 lba, UINT32 count, void *buffer, BOOLEAN write);
void AhciSelectCd(unsigned index, ScsiDevice *packet);
