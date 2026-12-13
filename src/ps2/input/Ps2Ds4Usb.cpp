#include "Ps2Ds4Usb.h"

#ifdef PS2_PLATFORM
#include <kernel.h>
#include <sifrpc.h>
#include <cstring>
#include "system/Ps2IrxLoader.h"

#define DS34USB_IRX_RPC_ID 0x1337D54
#define DS34USB_RPC_GET_DATA 1

namespace {
    SifRpcClientData_t g_client;
    bool g_initialized = false;
    bool g_bound = false;
    int g_frameDelay = 0;
    int g_bindAttempts = 0;

    uint8_t g_rpcSend[16] __attribute__((aligned(64)));
    uint8_t g_rpcRecv[32] __attribute__((aligned(64)));

    void tryBind()
    {
        if (g_bound || g_bindAttempts >= 25) return;
        g_bindAttempts++;

        if (!g_initialized) {
            g_initialized = true;
            Ps2IrxLoader::load("irx/ds34usb.irx", "host:ds34usb.irx");
        }

        if (SifBindRpc(&g_client, DS34USB_IRX_RPC_ID, 0) >= 0 && g_client.server != nullptr) {
            g_bound = true;
        }
    }
}

namespace Ps2Ds4Usb {

void initialize()
{
    g_frameDelay = 0;
    g_bindAttempts = 0;
    g_bound = false;
    g_initialized = false;
}

bool poll(int port, uint8_t out18[18])
{
    if (!g_bound) {
        if (g_frameDelay < 90) {
            g_frameDelay++;
            return false;
        }
        tryBind();
        if (!g_bound) return false;
    }

    std::memset(g_rpcSend, 0, sizeof(g_rpcSend));
    std::memset(g_rpcRecv, 0, sizeof(g_rpcRecv));
    g_rpcSend[0] = (uint8_t)port;

    if (SifCallRpc(&g_client, DS34USB_RPC_GET_DATA, 0,
                   g_rpcSend, 16, g_rpcRecv, 32, nullptr, nullptr) < 0) {
        return false;
    }

    if (g_rpcRecv[0] != 1) {
        return false;
    }

    std::memcpy(out18, &g_rpcRecv[1], 18);
    return true;
}

} // namespace Ps2Ds4Usb

#else
namespace Ps2Ds4Usb {
void initialize() {}
bool poll(int, uint8_t[18]) { return false; }
}
#endif
