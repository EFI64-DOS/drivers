// SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
#include "queue.h"

#include <errno.h>

// Serial kernel calls share a single pinned DMA page. Never issue a
// second request while the device still owns the previous descriptor.
static VirtQueue rng;
static uint8_t *page;
static int probed;

static void probe(void) {
    probed = 1;
    // Transitional and modern transports can report different PCI classes.
    for (uint16_t bdf = 0; bdf < 8 * 256; bdf++) {
        uint32_t id = PciReadConfig(bdf, 0);
        if ((uint16_t)id == 0xffff && !(bdf & 7))
            bdf += 7;
        if (id != 0x10051af4 && id != 0x10441af4)
            continue;
        uint32_t bar = PciReadConfig(bdf, 0x10);
        if ((bar & 1) && (bar & ~3u) && bar < 0xffc0)
            rng.io = bar & ~3u;
        else if (!capabilities(&rng, bdf))
            return;
        PciSetCommand(bdf, PciReadConfig(bdf, 4) | 7);
        if (setupQueue(&rng, 0))
            page = VmmAllocate(4096);
        if (!page)
            status(&rng, 0);
        else
            FsSerialPrintf("VirtIO RNG: queue ready\n");
        return;
    }
}

int VirtioRandom(void *buf, size_t len) {
    if (!probed)
        probe();
    if (!page || rng.stopped) {
        errno = ENODEV;
        return -1;
    }
    if (!len)
        return 0;
    if (len > 4096)
        len = 4096;
    rng.desc[0] = (Descriptor){(uintptr_t)page, len, DEVICE_WRITE, 0};
    unsigned slot = postQueue(&rng, 0), start = ClockUptimeMs();
    for (unsigned spin = 0; rng.used->index != rng.posted; spin++) {
        if (spin == 10000000 || (!(spin & 4095) && ClockUptimeMs() - start >= 500))
            goto fail;
        __asm__ volatile("pause");
    }
    __asm__ volatile("lfence" ::: "memory");
    unsigned n = rng.used->ring[slot].length;
    if (rng.used->ring[slot].id || !n || n > len)
        goto fail;
    memcpy(buf, page, n);
    memset(page, 0, n);
    return n;
fail:
    rng.stopped = 1;
    status(&rng, 0);
    errno = EIO;
    return -1;
}
