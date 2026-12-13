#ifdef PS2_PLATFORM

#include "platform/Log.h"
#include "ps2/input/Ps2PadRuntime.h"
#include "ps2/input/Ps2PadState.h"
#include "ps2/system/Ps2Iop.h"

#include <delaythread.h>
#include <kernel.h>
#include <libpad.h>
#include <sifrpc.h>
#include <stdio.h>
#include <string.h>
#include <tamtypes.h>

#define DS34USB_IRX_RPC_ID 0x1337D54
#define DS34USB_RPC_GET_DATA 1

namespace {

static const int CENTER_SAMPLES = 16;

struct PortState {
    u8 buffer[256] __attribute__((aligned(64)));
    bool open;
    bool analogTried;
    u16 previousButtons;
    bool calibrated;
    unsigned char centerLX, centerLY, centerRX, centerRY;
    int samples;
    int sumLX, sumLY, sumRX, sumRY;
    int badReads;
};

static PortState s_ports[2] = {};
static volatile bool s_ready = false;
static volatile bool s_initDone = false;
static u8 s_initStack[8192] __attribute__((aligned(16)));

static SifRpcClientData_t s_ds4Client __attribute__((aligned(64)));
static u8 s_ds4RpcBuf[64] __attribute__((aligned(64)));
static bool s_ds4Bound = false;
static bool s_ds4BtnLogged = false;
static u8 s_lastDs4[18] = {0xFF, 0xFF, 128, 128, 128, 128, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};
static bool s_hasLastDs4 = false;
static int s_ds4PollDivider = 0;

static bool axisCanCalibrate(unsigned char v) { return v >= 96 && v <= 160; }

static void resetCalibration(PortState& p) {
    p.calibrated = false;
    p.centerLX = p.centerLY = p.centerRX = p.centerRY = 128;
    p.samples = 0;
    p.sumLX = p.sumLY = p.sumRX = p.sumRY = 0;
}

static void calibrateRaw(PortState& p, unsigned char lx, unsigned char ly, unsigned char rx, unsigned char ry) {
    if (p.calibrated || !axisCanCalibrate(lx) || !axisCanCalibrate(ly)) return;
    p.sumLX += lx;
    p.sumLY += ly;
    p.sumRX += axisCanCalibrate(rx) ? rx : 128;
    p.sumRY += axisCanCalibrate(ry) ? ry : 128;
    if (++p.samples < CENTER_SAMPLES) return;
    p.centerLX = (unsigned char)(p.sumLX / p.samples);
    p.centerLY = (unsigned char)(p.sumLY / p.samples);
    p.centerRX = (unsigned char)(p.sumRX / p.samples);
    p.centerRY = (unsigned char)(p.sumRY / p.samples);
    p.calibrated = true;
}

static float normalize(unsigned char value, unsigned char center) {
    int c = (int)value - (int)center;
    if (c > -12 && c < 12) return 0.0f;
    if (c < -127) c = -127;
    if (c > 127) c = 127;
    return (float)c / 127.0f;
}

static void waitStable(int port) {
    for (int i = 0; i < 500; ++i) {
        if (padGetState(port, 0) == PAD_STATE_STABLE) return;
        DelayThread(1000);
    }
}

static void waitRequest(int port) {
    for (int i = 0; i < 500; ++i) {
        int state = padGetReqState(port, 0);
        if (state == PAD_RSTAT_COMPLETE || state == PAD_RSTAT_FAILED) return;
        DelayThread(1000);
    }
}

static bool openPort(int port) {
    PortState& p = s_ports[port];
    resetCalibration(p);
    if (padPortOpen(port, 0, p.buffer) == 0) return false;
    p.open = true;
    if (port == 0) {
        waitStable(port);
        bool analog = false;
        for (int attempt = 0; attempt < 30 && !analog; ++attempt) {
            padSetMainMode(port, 0, PAD_MMODE_DUALSHOCK, PAD_MMODE_LOCK);
            waitRequest(port);
            waitStable(port);
            analog = padInfoMode(port, 0, PAD_MODECURID, 0) == PAD_TYPE_DUALSHOCK;
            if (!analog) DelayThread(50000);
        }
    }
    return true;
}

static bool readDs4Usb(u8 outReport[18]) {
    if (!s_ds4Bound) {
        static int s_retryTimer = 0;
        if (s_ds4Client.server == NULL && (++s_retryTimer % 30) == 1) {
            memset(&s_ds4Client, 0, sizeof(s_ds4Client));
            SifBindRpc(&s_ds4Client, DS34USB_IRX_RPC_ID, 0);
        }
        if (s_ds4Client.server != NULL) {
            s_ds4Bound = true;
        } else {
            return false;
        }
    }

    s_ds4PollDivider++;
    if (s_hasLastDs4 && (s_ds4PollDivider % 2) != 0) {
        memcpy(outReport, s_lastDs4, 18);
        return true;
    }

    int padIdx = 0;
    memcpy(s_ds4RpcBuf, &padIdx, sizeof(int));
    if (SifCallRpc(&s_ds4Client, DS34USB_RPC_GET_DATA, 0, s_ds4RpcBuf, sizeof(int), s_ds4RpcBuf, 32, NULL, NULL) < 0) {
        return false;
    }

    int len = 0;
    memcpy(&len, s_ds4RpcBuf, sizeof(int));
    if (len >= 18) {
        memcpy(s_lastDs4, s_ds4RpcBuf + 4, 18);
        s_hasLastDs4 = true;
        memcpy(outReport, s_lastDs4, 18);

        if (!s_ds4BtnLogged && (outReport[0] != 0xFF || outReport[1] != 0xFF)) {
            FILE* f = fopen("mass0:/ds34_log.txt", "a");
            if (f) {
                fprintf(f, "BTN_CHANGE RAW=%02X %02X %02X %02X %02X %02X\n",
                        outReport[0], outReport[1], outReport[2], outReport[3], outReport[4], outReport[5]);
                fclose(f);
            }
            s_ds4BtnLogged = true;
        }
        return true;
    }
    return false;
}

static void initThread(void*) {
    Ps2Iop::ensureRomModule(Ps2Iop::RomModule::Pad);
    if (padInit(0) == 1 && openPort(0)) s_ready = true;
    openPort(1);
    s_initDone = true;
    ExitThread();
}

static void disconnect(int port) {
    PortState& p = s_ports[port];
    p.previousButtons = 0;
    p.analogTried = false;
    resetCalibration(p);
    ps2PadDisconnect(port);
}

static void pollPort(int port) {
    PortState& p = s_ports[port];
    u8 ds4[18] = {};
    bool ds4HasData = (port == 0) ? readDs4Usb(ds4) : false;

    if (p.open && (port != 0 || s_ready)) {
        int state = padGetState(port, 0);
        if (state != PAD_STATE_DISCONN && state != PAD_STATE_ERROR) {
            if (port == 1 && !p.analogTried && state == PAD_STATE_STABLE) {
                padSetMainMode(port, 0, PAD_MMODE_DUALSHOCK, PAD_MMODE_LOCK);
                p.analogTried = true;
            }
            padButtonStatus pad = {};
            if (padRead(port, 0, &pad) && pad.mode != 0 && pad.btns != 0x0000) {
                p.badReads = 0;
                calibrateRaw(p, pad.ljoy_h, pad.ljoy_v, pad.rjoy_h, pad.rjoy_v);
                const u16 held = (u16)(~pad.btns);
                const u16 pressed = held & ~p.previousButtons;
                const u16 released = p.previousButtons & ~held;
                p.previousButtons = held;
                float lx = 0, ly = 0, rx = 0, ry = 0;
                if (p.calibrated) {
                    lx = normalize(pad.ljoy_h, p.centerLX);
                    ly = normalize(pad.ljoy_v, p.centerLY);
                    rx = normalize(pad.rjoy_h, p.centerRX);
                    ry = normalize(pad.rjoy_v, p.centerRY);
                }
                ps2PadUpdateSnapshot(port, true, lx, ly, rx, ry, held, pressed, released);
                return;
            }
        }
    }

    if (ds4HasData) {
        p.badReads = 0;
        const u16 rawBtns = (u16)ds4[0] | ((u16)ds4[1] << 8);
        const u16 held = (u16)(~rawBtns);
        const u16 pressed = held & ~p.previousButtons;
        const u16 released = p.previousButtons & ~held;
        p.previousButtons = held;
        const u8 rxRaw = ds4[2];
        const u8 ryRaw = ds4[3];
        const u8 lxRaw = ds4[4];
        const u8 lyRaw = ds4[5];
        calibrateRaw(p, lxRaw, lyRaw, rxRaw, ryRaw);
        float lx = 0, ly = 0, rx = 0, ry = 0;
        if (p.calibrated) {
            lx = normalize(lxRaw, p.centerLX);
            ly = normalize(lyRaw, p.centerLY);
            rx = normalize(rxRaw, p.centerRX);
            ry = normalize(ryRaw, p.centerRY);
        }
        ps2PadUpdateSnapshot(0, true, lx, ly, rx, ry, held, pressed, released);
        return;
    }

    if (++p.badReads >= 5) {
        p.badReads = 0;
        disconnect(port);
    }
}

} // namespace

namespace Ps2PadRuntime {

void initialize() {
    ee_thread_t th = {};
    th.func = (void*)initThread;
    th.stack = s_initStack;
    th.stack_size = sizeof(s_initStack);
    th.gp_reg = &_gp;
    th.initial_priority = 100;
    int tid = CreateThread(&th);
    if (tid >= 0) {
        StartThread(tid, NULL);
    }
}

bool waitUntilReady() {
    for (int i = 0; i < 12000; ++i) {
        if (s_initDone) return true;
        DelayThread(1000);
    }
    return false;
}

void poll() {
    pollPort(0);
    pollPort(1);
}

} // namespace Ps2PadRuntime

#endif
