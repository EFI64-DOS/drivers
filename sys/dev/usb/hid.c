// SPDX-License-Identifier: GPL-2.0-only OR GPL-3.0-or-later
#include "usb.h"
#include "keyboard.h"

// HID keyboard usage -> Set 1 make code. Bit 7 marks E0 extended keys.
static const uint8_t scan[256]={
    [4]=30,48,46,32,18,33,34,35,23,36,37,38,50,49,24,25,16,19,31,20,22,47,17,45,21,44,
    [30]=2,3,4,5,6,7,8,9,10,11,28,1,14,15,57,12,13,26,27,43,43,39,40,41,51,52,53,58,
    [58]=59,60,61,62,63,64,65,66,67,68,87,88,0xb7,70,0xff,
    [73]=0xd2,0xc7,0xc9,0xd3,0xcf,0xd1,0xcd,0xcb,0xd0,0xc8,
    [83]=69,0xb5,55,74,78,0x9c,79,80,81,75,76,77,71,72,73,82,83,43,
    [224]=29,42,56,0,0x9d,54,0xb8,0
};

static UsbInput inputs[24];
static unsigned count;
static uint8_t held[256];

static void change(unsigned usage,int down) {
    unsigned code=scan[usage];
    if (!code) return;
    if (down ? held[code]++==0 : --held[code]==0) KbdUsbScan(code,down);
}

static void keyboard(UsbInput *in, const uint8_t *next) {
    uint8_t *old=in->previous;
    for (int i=2;i<8;i++) if (next[i] && next[i]<4) return; // rollover
    for (int i=2;i<8;i++) {
        unsigned key=old[i];
        if (key && key<224 && !memchr(old+2,key,i-2) && !memchr(next+2,key,6)) {
            change(key,0);
            if (in->repeat==key) in->repeat=0;
        }
    }
    for (int bit=0;bit<8;bit++)
        if ((old[0]^next[0])&(1<<bit)) change(224+bit,!!(next[0]&(1<<bit)));
    for (int i=2;i<8;i++) {
        unsigned key=next[i];
        if (key && key<224 && !memchr(next+2,key,i-2) && !memchr(old+2,key,6)) {
            change(key,1);
            if ((key>=4 && key<=56) || (key>=73 && key<=82)) {
                in->repeat=key;
                in->repeatAt=ClockUptimeMs()+500;
            }
        }
    }
    memcpy(old,next,8);
}

void UsbInputPoll(void) {
    if (UsbScanning()) return;
    static const uint8_t released[8];
    for (unsigned i=0;i<count;i++) {
        UsbInput *in=&inputs[i];
        if (!in->poll) continue;
        int n=in->poll(in);
        if (n<0) in->poll=NULL;
        if (in->protocol==1) {
            if (n<0 || n>=8) keyboard(in,n<0 ? released : in->report);
            if (in->repeat && (int32_t)(ClockUptimeMs()-in->repeatAt)>=0) {
                KbdUsbScan(scan[in->repeat],1);
                in->repeatAt=ClockUptimeMs()+35;
            }
        } else if (n<0 || n>=3) {
            const uint8_t *r=n<0 ? released : in->report;
            in->previous[0]=r[0]&7;
            uint8_t buttons=0;
            for (unsigned j=0;j<count;j++)
                if (inputs[j].protocol==2) buttons|=inputs[j].previous[0];
            MouseUsbReport((int8_t)r[1],(int8_t)r[2],buttons);
        }
    }
}

int UsbHidAttach(UsbDevice *d,const char *name,unsigned size) {
    UsbInput pending[16];
    unsigned end=0,protocol=0,iface=0,config=d->buffer[5],used=0;
    if (!config || !d->interruptIn) return 0;
    // Save all matching descriptors before control transfers reuse the buffer.
    for (unsigned pos=0;pos+2<=size && end<16;) {
        uint8_t *p=d->buffer+pos;
        unsigned len=p[0];
        if (len<2 || len>size-pos) return 0;
        if (p[1]==4) {
            protocol=0;
            if (len>=9 && !p[3] && p[5]==3 && p[6]==1 && (p[7]==1 || p[7]==2)) {
                iface=p[2]; protocol=p[7];
            }
        } else if (protocol && p[1]==5 && len>=7 && (p[3]&3)==3 && (p[2]&0xf0)==0x80) {
            unsigned ep=p[2]&15, packet=p[4]|(p[5]<<8);
            if (!ep || (used&(1u<<ep)) || packet<(protocol==1?8:3) || packet>64 ||
                !p[6] || (d->speed>=3 && p[6]>16)) return 0;
            pending[end++]=(UsbInput){.device=d,.endpoint=ep,.packet=packet,.interval=p[6],
                                      .protocol=protocol,.interface=iface};
            used|=1u<<ep;
            protocol=0;
        }
        pos+=len;
    }
    if (!end || UsbControl(d,0,9,config,0,0)!=0) return 0;
    for (unsigned i=0;i<end;i++) {
        unsigned slot=0;
        while (slot<24 && inputs[slot].device) slot++;
        if (slot==24) break;
        UsbInput *in=&inputs[slot];
        *in=pending[i];
        if (count<=slot) count=slot+1;
        if (UsbControl(d,0x21,11,0,in->interface,0)!=0) continue; // SET_PROTOCOL boot
        UsbControl(d,0x21,10,0,in->interface,0); // report changes only
        if (d->interruptIn(in))
            FsSerialPrintf("USB: %s port %u HID %s\n",name,d->port,in->protocol==1?"keyboard":"mouse");
        else in->poll=NULL;
    }

    return 1;
}

void UsbHidDetach(UsbDevice *device) {
    static const uint8_t released[8];
    uint8_t buttons=0;
    int mouse=0;
    for (unsigned i=0;i<count;i++) {
        UsbInput *in=&inputs[i];
        if (in->device==device) {
            if (in->protocol==1) keyboard(in,released);
            else mouse=1;
            memset(in,0,sizeof *in);
        } else if (in->protocol==2) buttons|=in->previous[0];
    }
    if (mouse) MouseUsbReport(0,0,buttons);
}
