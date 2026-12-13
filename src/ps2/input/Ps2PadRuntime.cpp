#include "Ps2PadRuntime.h"
#include "Ps2PadState.h"

#if defined(PS2_PLATFORM) || defined(_EE) || defined(__PS2__)
#include <kernel.h>
#include <libpad.h>
#include <sifrpc.h>
#include <cstdint>
#include <cstring>
#include "system/Ps2IrxLoader.h"

#define DS34USB_IRX_RPC_ID 0x1337D54
#define DS34USB_RPC_GET_DATA 1

namespace {
    static char padBuf[2][256] __attribute__((aligned(64)));
    SifRpcClientData_t g_ds4Client __attribute__((aligned(64)));
    uint8_t g_ds4RpcBuf[64] __attribute__((aligned(64)));
    bool g_ds4Loaded = false;
    bool g_ds4Bound = false;
    int g_ds4BindAttempts = 0;
    int g_ds4WarmupFrames = 0;

    struct PortState {
        bool opened = false;
        bool analogRequested = false;
        bool calibrated = false;
        int calCount = 0;
        int calSumLX = 0, calSumLY = 0, calSumRX = 0, calSumRY = 0;
        uint8_t centerLX = 128;
        uint8_t centerLY = 128;
        uint8_t centerRX = 128;
        uint8_t centerRY = 128;
    };

    PortState g_ports[2];
    bool g_initialized = false;

    void ds4TryBind() {
        if (g_ds4WarmupFrames < 180) {
            g_ds4WarmupFrames++;
            return;
        }
        if (!g_ds4Loaded) {
            Ps2IrxLoader::load("irx/usbd.irx", "host:usbd.irx");
            int modId = Ps2IrxLoader::load("irx/ds34usb.irx", "host:ds34usb.irx");
            if (modId < 0) {
                g_ds4BindAttempts = 999;
                return;
            }
            g_ds4Loaded = true;
        }
        if (!g_ds4Bound && g_ds4BindAttempts < 30) {
            g_ds4BindAttempts++;
            std::memset(&g_ds4Client, 0, sizeof(g_ds4Client));
            if (SifBindRpc(&g_ds4Client, DS34USB_IRX_RPC_ID, 0) >= 0 && g_ds4Client.server != nullptr) {
                g_ds4Bound = true;
            }
        }
    }

    bool ds4Poll(uint8_t outReport[18]) {
        if (!g_ds4Bound) {
            ds4TryBind();
            if (!g_ds4Bound) return false;
        }
        int padIdx = 0;
        std::memcpy(g_ds4RpcBuf, &padIdx, sizeof(int));
        if (SifCallRpc(&g_ds4Client, DS34USB_RPC_GET_DATA, 0, g_ds4RpcBuf, sizeof(int), g_ds4RpcBuf, 32, nullptr, nullptr) < 0) {
            return false;
        }
        int len = 0;
        std::memcpy(&len, g_ds4RpcBuf, sizeof(int));
        if (len >= 18) {
            std::memcpy(outReport, g_ds4RpcBuf + 4, 18);
            return true;
        }
        return false;
    }

    float normalizeAxis(uint8_t val, uint8_t center) {
        int diff = (int)val - (int)center;
        if (diff > -14 && diff < 14) return 0.0f;
        float norm = (diff > 0)
            ? (float)(diff - 14) / (float)(255 - center - 14)
            : (float)(diff + 14) / (float)(center - 14);
        if (norm > 1.0f) norm = 1.0f;
        if (norm < -1.0f) norm = -1.0f;
        return norm;
    }

    void calibrateRaw(PortState &p, uint8_t lx, uint8_t ly, uint8_t rx, uint8_t ry) {
        if (p.calibrated) return;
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

    void pollPort(int port) {
        PortState &p = g_ports[port];
        if (!p.opened) {
            if (padPortOpen(port, 0, padBuf[port]) > 0) {
                p.opened = true;
            }
        }

        if (p.opened) {
            int state = padGetState(port, 0);
            if (state == PAD_STATE_STABLE || state == PAD_STATE_FINDCTP1) {
                if (!p.analogRequested) {
                    padSetMainMode(port, 0, PAD_MMODE_DUALSHOCK, PAD_MMODE_LOCK);
                    p.analogRequested = true;
                }
                struct padButtonStatus buttons;
                if (padRead(port, 0, &buttons) != 0) {
                    uint16_t mask = (uint16_t)(~buttons.btns);
                    calibrateRaw(p, buttons.ljoy_h, buttons.ljoy_v, buttons.rjoy_h, buttons.rjoy_v);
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
            if (ds4Poll(ds4)) {
                uint16_t rawBtns = (uint16_t)ds4[0] | ((uint16_t)ds4[1] << 8);
                uint16_t mask = (uint16_t)(~rawBtns);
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

        ps2PadUpdateSnapshot(port, false, 0.0f, 0.0f, 0.0f, 0.0f, 0, 0, 0);
    }
}

namespace Ps2PadRuntime {

void initialize() {
    if (g_initialized) return;
    padInit(0);
    g_ds4Loaded = false;
    g_ds4Bound = false;
    g_ds4BindAttempts = 0;
    g_ds4WarmupFrames = 0;
    g_initialized = true;
}

bool waitUntilReady() {
    if (!g_initialized) initialize();
    return true;
}

void poll() {
    if (!g_initialized) initialize();
    pollPort(0);
    pollPort(1);
}

}

#else
namespace Ps2PadRuntime {
void initialize() {}
bool waitUntilReady() { return true; }
void poll() {}
}
#endif
