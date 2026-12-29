// SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
#include "usb.h"
#include "heap.h"
#include <stdlib.h>
#include <dev/pci/pci_scan.h>

// Boot-only allocations are pinned for the controller's lifetime. Never
// recycle a DMA buffer after a timeout while a controller may still own it.
void *UsbDma(size_t size,unsigned alignment,int low) {
    if (!size || !alignment || (alignment&(alignment-1)) || size>SIZE_MAX-alignment) return NULL;
    void *raw=HeapTryAlloc(size+alignment-1);
    if (!raw) return NULL;
    uintptr_t p=((uintptr_t)raw+alignment-1)&~(uintptr_t)(alignment-1);
    if (low && p+size>UINT64_C(0x100000000)) {
        // UEFI may place the entire heap above a 32-bit controller's DMA
        // window. Use a bounded pool in the kernel's low image in that case.
        static uint8_t pool[128*1024];
        static size_t used;
        free(raw);
        p=((uintptr_t)pool+used+alignment-1)&~(uintptr_t)(alignment-1);
        size_t end=p-(uintptr_t)pool+size;
        if (end>sizeof pool || p+size>UINT64_C(0x100000000) || !VmmIdentityRange(p,size))
            return NULL;
        used=end;
    } else if (!VmmIdentityRange(p,size)) {
        free(raw);
        return NULL;
    }
    return memset((void *)p,0,size);
}

int UsbControl(UsbDevice *d,uint8_t type,uint8_t request,uint16_t value,uint16_t index,uint16_t length) {
    UsbSetup setup={type,request,value,index,length};
    if (length>USB_IO) return USB_ERROR;
    return d->transfer(d,&setup,0,length);
}

void UsbStorageInit(void) {
    PciScan scan={0};
    while (PciNextClass(&scan,256,0x0c)) {
        if (scan.subclass!=3) continue;
        unsigned mode=(PciReadConfig(scan.bdf,8)>>8)&255;
        if (mode!=0x20 && mode!=0x30) continue;
        uint32_t bar=PciReadConfig(scan.bdf,16);
        if ((bar&7)!=0 && (bar&7)!=4) continue;
        uintptr_t base=bar&~15u;
        if (bar&4) base|=(uint64_t)PciReadConfig(scan.bdf,20)<<32;
        if (!base || !VmmIdentityRange(base,256)) continue;
        uint16_t cmd=PciReadConfig(scan.bdf,4);
        PciSetCommand(scan.bdf,cmd|0x402); // MMIO, mask legacy interrupts
        FsSerialPrintf("USB: %s controller at PCI %x\n",mode==0x30?"xHCI":"EHCI",scan.bdf);
        if (mode==0x30) XhciStart(scan.bdf,base);
        else EhciStart(scan.bdf,base);
    }
}
