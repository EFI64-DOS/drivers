// SPDX-License-Identifier: MIT OR GPL-2.0-only OR GPL-3.0-or-later
#include "fw.h"
#include "clock.h"
#include <string.h>

enum { WRITE4=0, WRITE=1, WRITTEN=2, READ4=4, READ=5, VALUE=6, BLOCK=7 };

// Respond to target-initiated requests without enabling physical DMA.
int FwService(FwLink *link) {
    FwPacket request, answer = {0};
    int event = link->receive(0,&request);
    if (event < 0) return 0;
    if (event != FW_PENDING && event != FW_COMPLETE) return 1;
    unsigned code = FwType(&request);
    if (code != WRITE4 && code != WRITE && code != READ4 && code != READ) return 1;
    uint16_t peer = request.header[1] >> 16;
    unsigned n = (code & 1) ? request.header[3] >> 16 : 4;
    int put = code <= WRITE;
    void *payload = (code & 1) ? (void *)request.body : (void *)&request.header[3];
    int valid = n && n <= FW_PAYLOAD && (code != WRITE || n == request.length) &&
                FwExchange(peer,FwAddress(&request),payload,n,put);
    if (event == FW_COMPLETE) return 1;
    unsigned reply = put ? WRITTEN : code == READ ? BLOCK : VALUE;
    answer.header[0] = 0x800100 | (request.header[0] & 0xfc00) | (reply << 4);
    answer.header[1] = ((uint32_t)peer << 16) | (valid ? 0 : 0x7000);
    if (valid && !put) {
        if (reply == VALUE) memcpy(&answer.header[3],payload,4);
        else {
            answer.length = n;
            answer.header[3] = n << 16;
            memcpy(answer.body,payload,n);
        }
    }
    return link->transmit(1,&answer) == FW_COMPLETE;
}

static int issue(FwLink *link, uint16_t node, uint64_t address, FwPacket *out,
                 unsigned type, uint32_t *result) {
    static unsigned sequence;
    unsigned tag = (++sequence & 63) << 10;
    out->header[0] = 0x800100 | tag | (type << 4);
    out->header[1] = ((uint32_t)node << 16) | (address >> 32);
    out->header[2] = address;
    int ack = link->transmit(0,out);
    if (ack != FW_PENDING) return ack == FW_COMPLETE && !result;
    unsigned then = ClockUptimeMs();
    while (ClockUptimeMs()-then < 500) {
        FwPacket in;
        int status = link->receive(1,&in);
        if (status < 0) break;
        if (status == FW_COMPLETE && in.header[1] >> 16 == node &&
            (in.header[0] & 0xfc00) == tag) {
            if ((in.header[1] & 0xf000) || FwType(&in) != (result ? VALUE : WRITTEN)) break;
            if (result) *result = __builtin_bswap32(in.header[3]);
            return 1;
        }
        if (!FwService(link)) break;
    }
    return 0;
}

int FwReadQuad(FwLink *link, uint16_t node, uint64_t address, uint32_t *result) {
    FwPacket p = {0};
    return issue(link,node,address,&p,READ4,result);
}

int FwWrite(FwLink *link, uint16_t node, uint64_t address, const void *data, unsigned size) {
    FwPacket p = {0};
    if (!size || size > FW_PAYLOAD) return 0;
    if (size == 4) memcpy(&p.header[3],data,4);
    else {
        p.length = size;
        p.header[3] = size << 16;
        memcpy(p.body,data,size);
    }
    return issue(link,node,address,&p,size == 4 ? WRITE4 : WRITE,NULL);
}
