// SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
#pragma once
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#include "clock.h"
#include "fs.h"
#include "vmm.h"

enum { USB_IO=16384, USB_STALL=-2, USB_ERROR=-1 };
typedef struct {
    uint8_t type, request;
    uint16_t value, index, length;
} UsbSetup;
_Static_assert(sizeof(UsbSetup)==8,"setup packet");

typedef struct UsbDevice UsbDevice;
typedef struct {
    uint8_t address, burst;
    uint16_t packet;
} UsbEndpoint;
typedef struct UsbInput {
    UsbDevice *device;
    unsigned endpoint, packet, interval, protocol, interface;
    uint8_t *report;
    int (*poll)(struct UsbInput *);
    void *pipe;
    uint8_t previous[8];
    unsigned repeatAt;
    uint8_t repeat;
} UsbInput;
int UsbHidAttach(UsbDevice *d, const char *name, unsigned size);
typedef struct UsbBus {
    struct UsbBus *next;
    const char *name;
    unsigned ports;
    int quarantine;
    unsigned (*status)(struct UsbBus *, unsigned); // connected, changed
    unsigned (*reset)(struct UsbBus *, unsigned); // returns speed
    UsbDevice *(*address)(struct UsbBus *, UsbDevice *, unsigned, unsigned);
    int (*remove)(UsbDevice *);
    int (*hub)(UsbDevice *);
    UsbDevice *devices[32];
} UsbBus;
void UsbRegister(UsbBus *bus);
void UsbPoll(void);
int UsbScanning(void);
void UsbHidDetach(UsbDevice *);

void UsbOhciStart(uint16_t pci,uintptr_t base);
void UhciStart(uint16_t pci);
struct UsbDevice {
    UsbBus *bus;
    UsbDevice *parent;
    unsigned downstream, ports, depth, route, tt, ttPort;
    unsigned storage, pool, lost;

    unsigned port, speed, address, mps;
    uint8_t interface;
    UsbEndpoint bulk[2]; // OUT, IN
    uint8_t *buffer;
    // Transfers use the controller's aligned buffer, never caller memory.
    int (*transfer)(UsbDevice *, const UsbSetup *, unsigned pipe, unsigned bytes);
    int (*interruptIn)(UsbInput *);
    int (*configure)(UsbDevice *);
    int (*clear)(UsbDevice *,unsigned pipe);
    int (*packetSize)(UsbDevice *);
};
void UsbInit(void);
void UsbStorageAttach(UsbDevice *,const char *,unsigned);
void EhciStart(uint16_t pci,uintptr_t base);
void XhciStart(uint16_t pci,uintptr_t base);
int UsbControl(UsbDevice *d,uint8_t type,uint8_t request,uint16_t value,uint16_t index,uint16_t length);
void *UsbDma(size_t size,unsigned alignment,int low);
static inline void UsbDelay(unsigned ms) {
    unsigned start=ClockUptimeMs();
    while (ClockUptimeMs()-start<ms) __asm__ volatile("pause");
}
static inline volatile uint32_t *UsbReg(uintptr_t base,unsigned offset) {
    return (volatile uint32_t *)(base+offset);
}
static inline int UsbWait(volatile uint32_t *reg,uint32_t mask,uint32_t value,unsigned ms) {
    unsigned start=ClockUptimeMs();
    do {
        if ((*reg&mask)==value) return 1;
        __asm__ volatile("pause");
    } while (ClockUptimeMs()-start<ms);
    return 0;
}
