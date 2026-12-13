#include "Ps2PadRuntime.h"
#include "Ps2PadState.h"
#include "Ps2Ds4Usb.h"
#include <libpad.h>
#include <kernel.h>
#include <cstdint>
#include <cstring>

namespace {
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

    char g_padBuf[2][256] __attribute__((aligned(64)));
    PortState g_ports[2];
    bool g_padInited = false;
    bool g_ready = false;

    float normalizeAxis(uint8_t raw, uint8_t center)
    {
        int diff = (int)raw - (int)center;
        if (diff > -12 && diff < 12) return 0.0f;
        float val = (float)diff / 127.0f;
        if (val < -1.0f) val = -1.0f;
        if (val > 1.0f) val = 1.0f;
        return val;
    }

    void calibrateRaw(int port, PortState &p, uint8_t lx, uint8_t ly, uint8_t rx, uint8_t ry)
    {
        if (p.calibrated) return;
        p.calSumLX += lx;
        p.calSumLY += ly;
        p.calSumRX += rx;
        p.calSumRY += ry;
        ++p.calCount;
        if (p.calCount >= 8) {
            p.centerLX = (uint8_t)(p.calSumLX / p.calCount);
            p.centerLY = (uint8_t)(p.calSumLY / p.calCount);
            p.centerRX = (uint8_t)(p.calSumRX / p.calCount);
            p.centerRY = (uint8_t)(p.calSumRY / p.calCount);
            p.calibrated = true;
        }
    }

    bool openPort(int port)
    {
        if (g_ports[port].open) return true;
        if (padPortOpen(port, 0, g_padBuf[port]) == 0) return false;
        g_ports[port].open = true;

        for (int i = 0; i < 40; ++i) {
            int st = padGetState(port, 0);
            if (st == PAD_STATE_STABLE || st == PAD_STATE_FINDCTP1) {
                padSetMainMode(port, 0, PAD_MMODE_DUALSHOCK, PAD_MMODE_LOCK);
                break;
            }
            nopdelay();
        }
        return true;
    }

    void pollPort(int port)
    {
        PortState &p = g_ports[port];
        if (p.open) {
            int state = padGetState(port, 0);
            if (state == PAD_STATE_STABLE || state == PAD_STATE_FINDCTP1) {
                padButtonStatus buttons;
                if (padRead(port, 0, &buttons) != 0) {
                    uint16_t mask = (uint16_t)(0xFFFF ^ buttons.btns);
                    calibrateRaw(port, p, buttons.ljoy_h, buttons.ljoy_v, buttons.rjoy_h, buttons.rjoy_v);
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
                calibrateRaw(0, p, lx, ly, rx, ry);
                float flx = normalizeAxis(lx, p.centerLX);
                float fly = normalizeAxis(ly, p.centerLY);
                float frx = normalizeAxis(rx, p.centerRX);
                float fry = normalizeAxis(ry, p.centerRY);
                ps2PadUpdateSnapshot(0, true, flx, fly, frx, fry, mask, 0, 0);
                return;
            }
        }

        ps2PadUpdateSnapshot(port, false, 0.0f, 0.0f, 0.0f, 0.0f, 0, 0, 0);
    }
}

namespace Ps2PadRuntime {

void initialize()
{
    if (g_padInited) return;
    g_padInited = true;
    padInit(0);
    openPort(0);
    openPort(1);
    Ps2Ds4Usb::initialize();
    g_ready = true;
}

bool waitUntilReady()
{
    if (!g_padInited) initialize();
    return g_ready;
}

void poll()
{
    if (!g_padInited) initialize();
    pollPort(0);
    pollPort(1);
}

} // namespace Ps2PadRuntime
