#include "Ps2Ds4Usb.h"

#ifdef PS2_PLATFORM
#include <cstdint>
#include <kernel.h>
#include <sifrpc.h>
#include <cstring>
#include "system/Ps2IrxLoader.h"

#define DS34USB_IRX_RPC_ID 0x1337D54
#define DS34USB_RPC_GET_DATA 1

namespace {
    SifRpcClientData_t g_client __attribute__((aligned(64)));
    uint8_t g_rpcBuf[64] __attribute__((aligned(64)));
    bool g_loaded = false;
    bool g_bound = false;
    int g_bindAttempts = 0;

    void tryBind() {
        if (!g_loaded) {
            int modId = Ps2IrxLoader::load("irx/ds34usb.irx", "host:ds34usb.irx");
            if (modId < 0) {
                g_bindAttempts = 999;
                return;
            }
            g_loaded = true;
        }
        if (!g_bound && g_bindAttempts < 20) {
            g_bindAttempts++;
            std::memset(&g_client, 0, sizeof(g_client));
            if (SifBindRpc(&g_client, DS34USB_IRX_RPC_ID, 0) >= 0 && g_client.server != nullptr) {
                g_bound = true;
            }
        }
    }
}

namespace Ps2Ds4Usb {

void initialize() {
    g_loaded = false;
    g_bound = false;
    g_bindAttempts = 0;
}

bool poll(int port, uint8_t outReport[18]) {
    if (port != 0) return false;
    if (!g_bound) {
        tryBind();
        if (!g_bound) return false;
    }

    int padIdx = 0;
    std::memcpy(g_rpcBuf, &padIdx, sizeof(int));
    if (SifCallRpc(&g_client, DS34USB_RPC_GET_DATA, 0, g_rpcBuf, sizeof(int), g_rpcBuf, 32, nullptr, nullptr) < 0) {
        return false;
    }

    int len = 0;
    std::memcpy(&len, g_rpcBuf, sizeof(int));
    if (len >= 18) {
        std::memcpy(outReport, g_rpcBuf + 4, 18);
        return true;
    }
    return false;
}

} // namespace Ps2Ds4Usb

#else
namespace Ps2Ds4Usb {
void initialize() {}
bool poll(int, uint8_t[18]) { return false; }
}
#endif
