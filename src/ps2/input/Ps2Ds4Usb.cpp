#include "Ps2Ds4Usb.h"

#ifdef PS2_PLATFORM

#include <cstring>
#include <kernel.h>
#include <sifrpc.h>
#include "system/Ps2IrxLoader.h"

namespace {

constexpr unsigned int DS34USB_BIND_RPC_ID = 0x18E3878F;
constexpr int DS34USB_GET_DATA = 1;

SifRpcClientData_t g_rpcClient alignas(64);
unsigned char g_rpcBuffer[64] alignas(64);
bool g_rpcBound = false;
bool g_initAttempted = false;
int g_pollCounter = 0;

void busyWaitTicks(int loops)
{
    for (int i = 0; i < loops; ++i) {
        nopdelay();
    }
}

void tryLazyInit()
{
    if (g_initAttempted) {
        return;
    }
    // Esperar ~120 frames (~2 segundos) para asegurar que Ps2UsbInput ya cargo usbd.irx
    if (++g_pollCounter < 120) {
        return;
    }
    g_initAttempted = true;

    int modId = Ps2IrxLoader::load("irx/ds34usb.irx", "host:ds34usb.irx");
    if (modId < 0) {
        return;
    }

    std::memset(&g_rpcClient, 0, sizeof(g_rpcClient));
    for (int attempt = 0; attempt < 20; ++attempt) {
        if (SifBindRpc(&g_rpcClient, DS34USB_BIND_RPC_ID, 0) >= 0 && g_rpcClient.server != nullptr) {
            g_rpcBound = true;
            break;
        }
        busyWaitTicks(50000);
    }
}

} // namespace

namespace Ps2Ds4Usb {

void initialize()
{
    // Inicializacion diferida segura en poll() para no bloquear el arranque ni chocar con usbd.irx
}

bool poll(int port, uint8_t outReport[18])
{
    if (port != 0 || outReport == nullptr) {
        return false;
    }

    if (!g_rpcBound) {
        tryLazyInit();
        if (!g_rpcBound) {
            return false;
        }
    }

    std::memset(g_rpcBuffer, 0, sizeof(g_rpcBuffer));
    g_rpcBuffer[0] = 0;

    if (SifCallRpc(&g_rpcClient, DS34USB_GET_DATA, 0, g_rpcBuffer, 4, g_rpcBuffer, 20, nullptr, nullptr) < 0) {
        return false;
    }

    if (g_rpcBuffer[0] == 0) {
        return false;
    }

    std::memcpy(outReport, &g_rpcBuffer[1], 18);
    return true;
}

} // namespace Ps2Ds4Usb

#else

namespace Ps2Ds4Usb {
void initialize() {}
bool poll(int, uint8_t[18]) { return false; }
} // namespace Ps2Ds4Usb

#endif
