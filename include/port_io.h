// SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
#pragma once
#include <efi/efi.h>

void outb(UINT16 port, UINT8 val);
UINT8 inb(UINT16 port);
