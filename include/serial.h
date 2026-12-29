//
// Created by Jiamei on 2026/12/16.
//

#ifndef EFI64_DOS_SERIAL_H
#define EFI64_DOS_SERIAL_H

#include <efi/efi.h>

void SerialInit(void);
BOOLEAN SerialTryGetChar(CHAR8 *ch);
void SerialPutChar(CHAR8 ch);

#endif
