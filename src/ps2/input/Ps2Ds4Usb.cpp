#ifdef PS2_PLATFORM

#include "ps2/input/Ps2Ds4Usb.h"
#include "platform/Log.h"
#include "ps2/storage/assets/Ps2Assets.h"
#include "ps2/system/Ps2IrxLoader.h"

#include <delaythread.h>
#include <kernel.h>
#include <sifrpc.h>
#include <string.h>

namespace {

constexpr u32 DS34USB_RPC_ID = 0x80034500;
constexpr int CMD_INIT       = 1;
constexpr int CMD_GET_STATUS = 2;
constexpr int CMD_GET_DATA   = 3;

constexpr u8 DS34USB_STATE_RUNNING = 0x08;

SifRpcClientData_t s_client __attribute__((aligned(64)));
u32 s_rpcArgs[16] __attribute__((aligned(64)));
u32 s_rpcRet[16] __attribute__((aligned(64)));

volatile bool s_rpcReady = false;
u8 s_initStack[4096] __attribute__((aligned(16)));

void initThread(void*)
{
    while (!Ps2Assets::initComplete())
        DelayThread(50 * 1000);

    // Asegura que usbd.irx esté arriba (Ps2UsbInput también lo intenta, pero por si acaso)
    Ps2IrxLoader::load("irx/usbd.irx", "host:usbd.irx");

    const int modId = Ps2IrxLoader::load("irx/ds34usb.irx", "host:ds34usb.irx");
    if (modId < 0)
    {
        MC_LOG_INFO("input", "[PS2] ds34usb.irx no encontrado (id=%d)
", modId);
        ExitThread();
        return;
    }

    memset(&s_client, 0, sizeof(s_client));
    for (int attempt = 0; attempt < 100; ++attempt)
    {
        if (sceSifBindRpc(&s_client, DS34USB_RPC_ID, 0) >= 0 && s_client.server != nullptr)
            break;
        DelayThread(10 * 1000);
    }

    if (s_client.server == nullptr)
    {
        MC_LOG_ERROR("input", "[PS2] Fallo al enlazar RPC de ds34usb
");
        ExitThread();
        return;
    }

    // Habilita el puerto 0 (Jugador 1) y puerto 1 (Jugador 2)
    s_rpcArgs[0] = 0x03;
    s_rpcArgs[1] = 0x00;
    sceSifCallRpc(&s_client, CMD_INIT, 0, s_rpcArgs, 8, s_rpcRet, 4, nullptr, nullptr);

    s_rpcReady = true;
    MC_LOG_INFO("input", "[PS2] ds34usb RPC inicializado correctamente
");
    ExitThread();
}

} // namespace

namespace Ps2Ds4Usb {

void initialize()
{
    ee_thread_t th = {};
    th.func = (void*)initThread;
    th.stack = s_initStack;
    th.stack_size = sizeof(s_initStack);
    th.gp_reg = &_gp;
    th.initial_priority = 100;
    const int tid = CreateThread(&th);
    if (tid >= 0)
        StartThread(tid, nullptr);
}

bool isConnected(int port)
{
    if (!s_rpcReady || port < 0 || port > 1)
        return false;

    s_rpcArgs[0] = (u32)port;
    if (sceSifCallRpc(&s_client, CMD_GET_STATUS, 0, s_rpcArgs, 4, s_rpcRet, 4, nullptr, nullptr) < 0)
        return false;

    return (s_rpcRet[0] & DS34USB_STATE_RUNNING) != 0;
}

bool readPad(int port, padButtonStatus* outPad)
{
    if (!isConnected(port) || outPad == nullptr)
        return false;

    s_rpcArgs[0] = (u32)port;
    if (sceSifCallRpc(&s_client, CMD_GET_DATA, 0, s_rpcArgs, 4, s_rpcRet, 24, nullptr, nullptr) < 0)
        return false;

    const u8* ds2 = reinterpret_cast<const u8*>(&s_rpcRet[1]);
    memset(outPad, 0, sizeof(padButtonStatus));

    outPad->ok = 1;
    outPad->mode = (7 << 4) | 9; // DualShock 2 en modo analógico
    outPad->btns = (u16)(ds2[0] | (ds2[1] << 8));
    outPad->rjoy_h = ds2[2];
    outPad->rjoy_v = ds2[3];
    outPad->ljoy_h = ds2[4];
    outPad->ljoy_v = ds2[5];

    outPad->right_p    = ds2[6];
    outPad->left_p     = ds2[7];
    outPad->up_p       = ds2[8];
    outPad->down_p     = ds2[9];
    outPad->triangle_p = ds2[10];
    outPad->circle_p   = ds2[11];
    outPad->cross_p    = ds2[12];
    outPad->square_p   = ds2[13];
    outPad->l1_p       = ds2[14];
    outPad->r1_p       = ds2[15];
    outPad->l2_p       = ds2[16];
    outPad->r2_p       = ds2[17];

    return true;
}

} // namespace Ps2Ds4Usb

#endif // PS2_PLATFORM
