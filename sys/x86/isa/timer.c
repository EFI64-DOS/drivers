// SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
#include "isa_timer.h"
#include "port_io.h"

#define PIT_HZ 1193182ULL
#define PIT_COUNT 23864u  // about 20 ms

void IsaTimerInit(void) {
    // Native PIC and PIT. Guest ports are emulated independently.
    outb(0x20, 0x11);
    outb(0xA0, 0x11);
    outb(0x21, 0x20);
    outb(0xA1, 0x28);
    outb(0x21, 4);
    outb(0xA1, 2);
    outb(0x21, 1);
    outb(0xA1, 1);
    outb(0xA1, 0xFF);
    outb(0x21, 0xFE); // IRQ0 only
    const UINT16 divisor = PIT_HZ / 250;
    outb(0x43, 0x34);
    outb(0x40, divisor & 255);
    outb(0x40, divisor >> 8);
}

void IsaTimerAck(void) {
    outb(0x20, 0x20); // master PIC EOI
}

uint64_t PitCalibrateTsc(void) {
    // One-shot on PIT channel 2 with the speaker disabled. Leave the
    // input worker's periodic interrupt on channel 0 untouched.
    uint8_t saved = inb(0x61);
    outb(0x61, saved & ~3u);
    outb(0x43, 0xb0);
    outb(0x42, PIT_COUNT & 255);
    outb(0x42, PIT_COUNT >> 8);
    uint64_t hz = 0;
    if (!(inb(0x61) & 0x20)) {
        uint64_t start = ReadTsc();
        outb(0x61, (saved & ~2u) | 1u);
        // A missing or disabled PIT must not hang early boot.
        for (unsigned i = 0; i < 1000000; ++i) {
            if (inb(0x61) & 0x20) {
                uint64_t ticks = ReadTsc() - start;
                if (ticks < 1000000000ULL) hz = ticks * PIT_HZ / PIT_COUNT;
                break;
            }
            __asm__ volatile("pause");
        }
    }
    outb(0x61, saved);
    return hz;
}
