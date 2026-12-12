#include "ps2/input/Ps2PadRuntime.h"
#include "ps2/input/Ps2PadState.h"
#include "ps2/input/Ps2Ds4Usb.h"

#ifdef PS2_PLATFORM
#include <kernel.h>
#include <libpad.h>
#include <cstdint>
#include <cstring>

namespace {

static char g_pad_buf[2][256] __attribute__((aligned(64)));
static int g_init_done = 0;

struct PortState {
    bool open = false;
    bool calibrated = false;
    int calCount = 0;
    int calSumLX = 0;
    int calSumLY = 0;
    int calSumRX = 0;
    int calSumRY = 0;
    uint8_t centerLX = 128;
    uint8_t centerLY = 128;
    uint8_t centerRX = 128;
    uint8_t centerRY = 128;
};

static PortState g_ports[2];

static float normalizeAxis(uint8_t raw, uint8_t center)
{
    int delta = (int)raw - (int)center;
    if (delta >= -12 && delta <= 12) {
        return 0.0f;
    }
    float v = (delta > 0) ? ((float)(delta - 12) / 115.0f) : ((float)(delta + 12) / 116.0f);
    if (v > 1.0f) v = 1.0f;
    if (v < -1.0f) v = -1.0f;
    return v;
}

static int waitReady(int port, int maxTries)
{
    int state = padGetState(port, 0);
    int tries = 0;
    while (state != PAD_STATE_STABLE && state != PAD_STATE_FINDCTP1 && tries < maxTries) {
        if (state == PAD_STATE_DISCONN) {
            return -1;
        }
        state = padGetState(port, 0);
        tries++;
    }
    return (tries < maxTries) ? state : -1;
}

static void calibrateRaw(PortState &p, uint8_t lx, uint8_t ly, uint8_t rx, uint8_t ry)
{
    if (p.calibrated) {
        return;
    }
    p.calSumLX += lx;
    p.calSumLY += ly;
    p.calSumRX += rx;
    p.calSumRY += ry;
    p.calCount++;
    if (p.calCount >= 8) {
        p.centerLX = (uint8_t)(p.calSumLX / p.calCount);
        p.centerLY = (uint8_t)(p.calSumLY / p.calCount);
        p.centerRX = (uint8_t)(p.calSumRX / p.calCount);
        p.centerRY = (uint8_t)(p.calSumRY / p.calCount);
        p.calibrated = true;
    }
}

static bool openPort(int port)
{
    if (padPortOpen(port, 0, g_pad_buf[port]) == 0) {
        return false;
    }
    if (port == 0) {
        int st = waitReady(port, 50000);
        if (st < 0) {
            return false;
        }
        int modes = padInfoMode(port, 0, PAD_MODETABLE, -1);
        for (int i = 0; i < modes; i++) {
            if (padInfoMode(port, 0, PAD_MODETABLE, i) == PAD_TYPE_DUALSHOCK) {
                padSetMainMode(port, 0, PAD_MMODE_DUALSHOCK, PAD_MMODE_LOCK);
                break;
            }
        }
        waitReady(port, 50000);
    }
    g_ports[port].open = true;
    return true;
}

static void initThread(void *)
{
    padInit(0);
    openPort(0);
    openPort(1);
    g_init_done = 1;
    ExitDeleteThread();
}

static void pollPort(int port)
{
    PortState &p = g_ports[port];

    if (p.open) {
        int state = padGetState(port, 0);
        if (state == PAD_STATE_STABLE || state == PAD_STATE_FINDCTP1) {
            struct padButtonStatus buttons;
            int ret = padRead(port, 0, &buttons);
            if (ret != 0) {
                calibrateRaw(p, buttons.ljoy_h, buttons.ljoy_v, buttons.rjoy_h, buttons.rjoy_v);
                uint16_t mask = (uint16_t)(0xFFFF ^ buttons.btns);
                float lx = normalizeAxis(buttons.ljoy_h, p.centerLX);
                float ly = normalizeAxis(buttons.ljoy_v, p.centerLY);
                float rx = normalizeAxis(buttons.rjoy_h, p.centerRX);
                float ry = normalizeAxis(buttons.rjoy_v, p.centerRY);
                ps2PadUpdateSnapshot(port, true, lx, ly, rx, ry, mask, 0, 0);
                return;
            }
        }
    }

    if (port == 0) {
        uint8_t ds4[18];
        if (Ps2Ds4Usb::poll(0, ds4)) {
            uint16_t rawBtns = (uint16_t)ds4[0] | ((uint16_t)ds4[1] << 8);
            uint16_t mask = (uint16_t)(0xFFFF ^ rawBtns);
            uint8_t rx = ds4[2];
            uint8_t ry = ds4[3];
            uint8_t lx = ds4[4];
            uint8_t ly = ds4[5];
            calibrateRaw(p, lx, ly, rx, ry);
            float flx = normalizeAxis(lx, p.centerLX);
            float fly = normalizeAxis(ly, p.centerLY);
            float frx = normalizeAxis(rx, p.centerRX);
            float fry = normalizeAxis(ry, p.centerRY);
            ps2PadUpdateSnapshot(0, true, flx, fly, frx, fry, mask, 0, 0);
            return;
        }
    }

    p.calibrated = false;
    p.calCount = 0;
    p.calSumLX = p.calSumLY = p.calSumRX = p.calSumRY = 0;
    ps2PadUpdateSnapshot(port, false, 0.0f, 0.0f, 0.0f, 0.0f, 0, 0, 0);
}

} // namespace

void ps2PadRuntimeInit()
{
    if (g_init_done) {
        return;
    }

    static char stack[8192] __attribute__((aligned(16)));
    ee_thread_t t;
    std::memset(&t, 0, sizeof(t));
    t.func = (void *)initThread;
    t.stack = stack;
    t.stack_size = sizeof(stack);
    t.gp_reg = &_gp;
    t.initial_priority = 40;

    int tid = CreateThread(&t);
    if (tid >= 0) {
        StartThread(tid, NULL);
    }

    for (int i = 0; i < 30 && !g_init_done; i++) {
        nopdelay();
    }
}

void ps2PadRuntimePoll()
{
    if (!g_init_done) {
        return;
    }
    pollPort(0);
    pollPort(1);
}

#else

void ps2PadRuntimeInit() {}
void ps2PadRuntimePoll() {}

#endif
