// SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
#pragma once
#include <efi64dos/pci.h>

typedef struct {
    unsigned next;
    uint16_t bdf;
    uint32_t id;
    uint8_t subclass;
} PciScan;

// Start with a zeroed cursor. Keep the next index wider than a PCI address
// so advancing past bus 255 terminates the scan instead of wrapping.
static inline int PciNextClass(PciScan *scan, unsigned busCount, uint8_t baseClass) {
    while (scan->next < busCount * 256u) {
        uint16_t bdf = scan->next++;
        uint32_t id = PciReadConfig(bdf, 0);
        if ((uint16_t)id == 0xffff) {
            if (!(bdf & 7)) scan->next += 7;
            continue;
        }
        uint32_t type = PciReadConfig(bdf, 8);
        if ((type >> 24) != baseClass) continue;
        scan->bdf = bdf;
        scan->id = id;
        scan->subclass = (uint8_t)(type >> 16);
        return 1;
    }
    return 0;
}
