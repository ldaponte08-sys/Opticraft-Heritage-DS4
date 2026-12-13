#include <loadcore.h>
#include <tamtypes.h>
#include <stdio.h>
#include <sifrpc.h>
#include <sifcmd.h>
#include <thbase.h>
#include <sysclib.h>
#include <sys_utils.h>
#include "ds34usb.h"

#define DS34USB_IRX_RPC_ID 0x1337D54
#define CMD_GET_DATA 1
#define CMD_SET_MODE 2
#define CMD_SET_RUMBLE 3

static SifRpcDataQueue_t qd;
static SifRpcServerData_t sd;
static u32 rpc_buf[32] __attribute__((aligned(64)));
static volatile int g_init_ret = -99;
static u8 last_pad_data[18] = {0xFF, 0xFF, 128, 128, 128, 128, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

static void *rpc_handler(int cmd, void *buf, int size)
{
    u32 *args = (u32 *)buf;
    static u32 ret[16] __attribute__((aligned(64)));
    mips_memset(ret, 0, sizeof(ret));

    if (cmd == CMD_GET_DATA) {
        int port = (int)args[0];
        int st = ds34usb_get_status(port);
        static int mode_set = 0; if (!mode_set && (st & DS34USB_STATE_RUNNING)) { ds34usb_set_mode(1, 1, port); mode_set = 1; } if (0) {
            ds34usb_set_mode(1, 1, port);
            st = ds34usb_get_status(port);
        }
        u8 pad_data[18];
        mips_memset(pad_data, 0, sizeof(pad_data));
        int len = ds34usb_get_data(pad_data, 18, port);
        if (st & DS34USB_STATE_RUNNING) {
            mips_memcpy(last_pad_data, pad_data, 18);
        }
        if (st & DS34USB_STATE_RUNNING) {
            ret[0] = 18;
            mips_memcpy(&ret[1], last_pad_data, 18);
        } else {
            ret[0] = 0;
        }
        ret[6] = (u32)st;
        ret[7] = (u32)g_init_ret;
    } else if (cmd == CMD_SET_MODE) {
        ds34usb_set_mode((int)args[0], (int)args[1], (int)args[2]);
        ret[0] = 1;
    } else if (cmd == CMD_SET_RUMBLE) {
        ds34usb_set_rumble((u8)args[0], (u8)args[1], (int)args[2]);
        ret[0] = 1;
    }
    return ret;
}

static void rpc_thread(void *arg)
{
    SifInitRpc(0);
    SifSetRpcQueue(&qd, GetThreadId());
    SifRegisterRpc(&sd, DS34USB_IRX_RPC_ID, &rpc_handler, rpc_buf, NULL, NULL, &qd);
    SifRpcLoop(&qd);
}

int _start(int argc, char *argv[])
{
    iop_thread_t th;
    th.attr = TH_C;
    th.thread = rpc_thread;
    th.priority = 30;
    th.stacksize = 0x1000;
    th.option = 0;

    int tid = CreateThread(&th);
    if (tid >= 0) {
        StartThread(tid, NULL);
    }

    g_init_ret = ds34usb_init(1, 0);
    ds34usb_set_mode(1, 1, 0);

    return MODULE_RESIDENT_END;
}
