// SPDX-License-Identifier: MIT OR GPL-2.0-only OR GPL-3.0-or-later
#include "fw.h"
#include "scsi.h"
#include "fs.h"
#include "clock.h"
#include <string.h>

// EFI64-DOS serializes disk I/O. Keep a single active command and expose
// only synthetic 48-bit addresses to the peer, never kernel pointers.
enum { LIMIT=8192, DATA_OFFSET=4096, MAX_LOGINS=16 };
typedef struct {
    FwLink *link;
    uint16_t device, lun;
    uint64_t statusPort, commandPort;
} Session;

typedef struct {
    Session *owner;
    uint64_t token;
    uint8_t record[32];
    unsigned size;
    int toHost, finished, result;
} Command;

static Session sessions[MAX_LOGINS];
static unsigned sessionCount;
static Command *active;
static uint8_t bounce[LIMIT];
static uint64_t coverage[LIMIT/64];

static void encode(uint8_t *dst, uint64_t value, unsigned bytes) {
    while (bytes) {
        dst[--bytes] = value;
        value >>= 8;
    }
}

static uint64_t decode(const uint8_t *src, unsigned bytes) {
    uint64_t value = 0;
    while (bytes--) value = (value << 8) | *src++;
    return value;
}

static void pointer(Session *s, uint8_t *dst, uint64_t address) {
    encode(dst,s->link->id,2);
    encode(dst+2,address,6);
}

static int complete(Command *cmd, const uint8_t *p, unsigned n) {
    if (n < 8 || n != 4*((p[0]&7)+1) || (p[0]&0x80) ||
        decode(p+2,6) != cmd->token) return 0;
    cmd->finished = 1;
    cmd->result = SCSI_ERROR;
    if (p[0]&0x38 || p[1]) return 1;
    if (n > 8 && (p[8]&63)) {
        if ((p[8]&63)==2 && (p[9]&15)==6) cmd->result = SCSI_ATTENTION;
        return 1;
    }
    // Short INQUIRY responses are legal. Only return a contiguous prefix,
    // including when the target sent the blocks out of order.
    unsigned count = 0;
    while (count < cmd->size && (coverage[count/64] & (UINT64_C(1) << (count%64))))
        count++;
    cmd->result = count;
    return 1;
}

int FwExchange(uint16_t node, uint64_t address, void *data, unsigned n, int put) {
    Command *cmd = active;
    if (!cmd || cmd->finished || cmd->owner->device != node || !n || n > FW_PAYLOAD)
        return 0;
    if (put && address == cmd->owner->statusPort) return complete(cmd,data,n);
    uint64_t pos = address - cmd->token;
    if (pos < sizeof cmd->record) {
        if (put || n > sizeof cmd->record-pos) return 0;
        memcpy(data,cmd->record+pos,n);
        return 1;
    }
    pos -= DATA_OFFSET;
    if (put != cmd->toHost || pos >= cmd->size || n > cmd->size-pos) return 0;
    if (put) memcpy(bounce+pos,data,n);
    else memcpy(data,bounce+pos,n);
    for (unsigned i = pos; i < pos+n; i++)
        coverage[i/64] |= UINT64_C(1) << (i%64);
    return 1;
}

static int run(Command *cmd, uint64_t port) {
    static uint32_t serial;
    Session *s = cmd->owner;
    uint8_t reference[8];
    cmd->token = UINT64_C(0x400000000000) + ((uint64_t)serial++ << 14);
    pointer(s,reference,cmd->token);
    if (cmd->size) pointer(s,cmd->record+8,cmd->token+DATA_OFFSET);
    memset(coverage,0,((cmd->size+63)/64)*sizeof *coverage);
    active = cmd;
    unsigned start = ClockUptimeMs();
    int ok = FwWrite(s->link,s->device,port,reference,sizeof reference);
    while (ok && !cmd->finished && ClockUptimeMs()-start < 3000)
        ok = s->link->progress();
    active = NULL;
    return ok && cmd->finished ? cmd->result : SCSI_ERROR;
}

static int resetAgent(Session *s) {
    uint32_t reset = 0;
    return FwWrite(s->link,s->device,s->commandPort+4,&reset,sizeof reset);
}

static int dispatch(const ScsiDevice *dev, const uint8_t *cdb, unsigned length,
                    void *data, unsigned size, int writing) {
    if (active || length > 12 || size > LIMIT || (size && !data)) return SCSI_ERROR;
    Session *s = dev->host;
    Command cmd = {.owner=s, .size=size, .toHost=!writing};
    cmd.record[0] = 0x80; // null next pointer
    cmd.record[16] = !writing && size ? 0x88 : 0x80; // notify and direction
    cmd.record[17] = 0x70; // S100, 256-byte payload
    encode(cmd.record+18,size,2);
    memcpy(cmd.record+20,cdb,length);
    if (writing && size) memcpy(bounce,data,size);
    int transferred = run(&cmd,s->commandPort+8);
    if (transferred < 0) resetAgent(s);
    else if (!writing && transferred) memcpy(data,bounce,transferred);
    return transferred;
}

void FwLogin(FwLink *link, uint16_t node, uint16_t lun, uint64_t management) {
    if (active || sessionCount == MAX_LOGINS) return;
    for (unsigned i = 0; i < sessionCount; i++)
        if (sessions[i].device == node && sessions[i].lun == lun) return;
    Session *s = &sessions[sessionCount];
    *s = (Session){.link=link, .device=node, .lun=lun,
                   .statusPort=UINT64_C(0x800000000000)+64*sessionCount};
    Command login = {.owner=s, .size=16, .toHost=1};
    login.record[16] = 0x90; // notify, exclusive login
    encode(login.record+18,lun,2);
    encode(login.record+22,login.size,2);
    pointer(s,login.record+24,s->statusPort);
    int received = run(&login,management);
    if (received < 12 || decode(bounce,2) < 12 || decode(bounce,2) > (unsigned)received) return;
    s->commandPort = decode(bounce+6,6);
    if (!s->commandPort || s->commandPort > UINT64_C(0xfffffffffff0) ||
        (s->commandPort&3) || !resetAgent(s)) return;
    ScsiDevice dev = {.submit=dispatch, .host=s, .target=node&63, .lun=lun, .maxBytes=LIMIT};
    if (!ScsiProbe(&dev)) return;
    sessionCount++;
    FsSerialPrintf("FireWire: node %u LUN %u SBP-2 online\n",node&63,lun);
    DiskRegisterScsi(&dev);
}
