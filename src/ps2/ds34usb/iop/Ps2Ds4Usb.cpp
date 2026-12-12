#include "ps2/input/Ps2Ds4Usb.h"
#include "ps2/system/Ps2IrxLoader.h"
#include "core/Log.h"

#include <kernel.h>
#include <sifrpc.h>
#include <cstring>

namespace {

constexpr unsigned int kDs34UsbIrxId = 0xD53405B;
constexpr int kCmdGetData = 0x01;
constexpr int kCmdGetStatus = 0x02;
constexpr int kStatusRunning = 0x08;

SifRpcClientData_t g_client;
bool g_irx_loaded = false;
bool g_rpc_bound = false;
unsigned char g_rpc_buf[64] __attribute__((aligned(64)));

bool ensureBound()
{
    if (!g_irx_loaded) {
        int id = Ps2IrxLoader::load("irx/ds34usb.irx", "host:ds34usb.irx");
        if (id < 0) {
            MC_LOG_INFO("input", "[PS2] ds34usb.irx no encontrado (id=%d)\n", id);
            return false;
        }
        g_irx_loaded = true;
    }

    if (!g_rpc_bound) {
        std::memset(&g_client, 0, sizeof(g_client));
        if (SifBindRpc(&g_client, kDs34UsbIrxId, 0) < 0 || g_client.server == nullptr) {
            return false;
        }
        g_rpc_bound = true;
        MC_LOG_INFO("input", "[PS2] ds34usb RPC conectado\n");
    }

    return true;
}

} // namespace

bool ps2Ds4UsbPoll(int port, unsigned char out18[18])
{
    if (port != 0 || out18 == nullptr) {
        return false;
    }

    if (!ensureBound()) {
        return false;
    }

    std::memset(g_rpc_buf, 0, sizeof(g_rpc_buf));
    reinterpret_cast<int *>(g_rpc_buf)[0] = port;

    if (SifCallRpc(&g_client, kCmdGetStatus, 0, g_rpc_buf, 16, g_rpc_buf, 16, nullptr, nullptr) < 0) {
        g_rpc_bound = false;
        return false;
    }

    int status = reinterpret_cast<int *>(g_rpc_buf)[0];
    if ((status & kStatusRunning) == 0) {
        return false;
    }

    std::memset(g_rpc_buf, 0, sizeof(g_rpc_buf));
    reinterpret_cast<int *>(g_rpc_buf)[0] = port;
    reinterpret_cast<int *>(g_rpc_buf)[1] = 18;

    if (SifCallRpc(&g_client, kCmdGetData, 0, g_rpc_buf, 16, g_rpc_buf, 32, nullptr, nullptr) < 0) {
        g_rpc_bound = false;
        return false;
    }

    std::memcpy(out18, &g_rpc_buf[4], 18);
    return true;
}
