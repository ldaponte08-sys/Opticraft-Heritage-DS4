#include "Ps2Ds4Usb.h"
#include "system/Ps2IrxLoader.h"
#include <kernel.h>
#include <sifrpc.h>
#include <cstring>

#define DS34USB_IRX_RPC_ID 0x1337DS4

namespace {
    SifRpcClientData_t g_client __attribute__((aligned(64)));
    uint8_t g_recvBuf[64] __attribute__((aligned(64)));
    bool g_initialized = false;
    bool g_rpcBound = false;
    int g_delayFrames = 0;

    void tryBind()
    {
        if (g_rpcBound) return;

        Ps2IrxLoader::load("irx/usbd.irx", "host:usbd.irx");
        int modId = Ps2IrxLoader::load("irx/ds34usb.irx", "host:ds34usb.irx");
        if (modId < 0) return;

        std::memset(&g_client, 0, sizeof(g_client));
        for (int i = 0; i < 15; ++i) {
            if (SifBindRpc(&g_client, DS34USB_IRX_RPC_ID, 0) >= 0 && g_client.server != nullptr) {
                g_rpcBound = true;
                break;
            }
            for (int d = 0; d < 2000; ++d) {
                __asm__ __volatile__("nop");
            }
        }
    }
}

namespace Ps2Ds4Usb {

void initialize()
{
    if (g_initialized) return;
    g_initialized = true;
    g_delayFrames = 90;
}

bool poll(int padIndex, uint8_t outReport18[18])
{
    if (!g_initialized) initialize();

    if (!g_rpcBound) {
        if (g_delayFrames > 0) {
            --g_delayFrames;
            return false;
        }
        tryBind();
        if (!g_rpcBound) return false;
    }

    int padArg __attribute__((aligned(64))) = padIndex;
    std::memset(g_recvBuf, 0, sizeof(g_recvBuf));

    if (SifCallRpc(&g_client, 1, 0, &padArg, sizeof(padArg), g_recvBuf, 32, nullptr, nullptr) < 0) {
        return false;
    }

    if (g_recvBuf[0] == 0) {
        return false;
    }

    std::memcpy(outReport18, &g_recvBuf[1], 18);
    return true;
}

} // namespace Ps2Ds4Usb
