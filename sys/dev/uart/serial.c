#include <serial.h>
#include "port_io.h"

#define COM1 0x3F8

void SerialInit(void) {
    outb(COM1 + 1, 0x00); // Disable interrupts
    outb(COM1 + 3, 0x80); // Enable DLAB (set baud rate divisor)
    outb(COM1 + 0, 0x03); // 38400 baud (lo byte)
    outb(COM1 + 1, 0x00); //            (hi byte)
    outb(COM1 + 3, 0x03); // 8 bits, no parity, one stop bit
    outb(COM1 + 2, 0xC7); // Enable FIFO, clear them, 14-byte threshold
    outb(COM1 + 4, 0x0B); // IRQs enabled, RTS/DSR set
}

void SerialPutChar(CHAR8 ch) {
    while ((inb(COM1 + 5) & 0x20) == 0) { } // Wait for transmit buffer empty
    outb(COM1, (UINT8)ch);
}

BOOLEAN SerialTryGetChar(CHAR8 *ch) {
    if (!(inb(COM1 + 5) & 1)) return FALSE;
    *ch = inb(COM1);
    return TRUE;
}
