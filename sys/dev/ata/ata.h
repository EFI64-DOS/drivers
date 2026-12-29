// SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
#pragma once
#include <efi/efi.h>
#include "scsi.h"

unsigned IdeInit(void);
void IdeIdentify(unsigned disk, UINT16 words[256]);
BOOLEAN IdeReadSectors(unsigned disk, UINT64 lba, UINT32 count, void *buffer);
BOOLEAN IdeWriteSectors(unsigned disk, UINT64 lba, UINT32 count, const void *buffer);
BOOLEAN IdeSelectCd(unsigned index, ScsiDevice *packet);
