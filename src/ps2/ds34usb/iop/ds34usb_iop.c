#include <irx.h>
#include <loadcore.h>
#include <sifcmd.h>
#include <sifrpc.h>
#include <sysclib.h>
#include <thbase.h>
#include "ds34usb.h"
#include "sys_utils.h"

IRX_ID("ds34usb_opticraft", 1, 0);

#define DS34USB_RPC_ID 0x80034500

#define CMD_INIT       1
#define CMD_GET_STATUS 2
#define CMD_GET_DATA   3
#define CMD_SET_RUMBLE 4
#define CMD_SET_MODE   5

static SifRpcDataQueue_t qd;
static SifRpcServerData_t sd;
static u32 rpc_buf[32] __attribute__((aligned(16)));
static u8 ret_buf[32] __attribute__((aligned(16)));

static void *rpc_handler(int fno, void *buffer, int length)
{
    u32 *args = (u32 *)buffer;
    u32 *ret = (u32 *)ret_buf;

    switch (fno) {
        case CMD_INIT:
            ret[0] = ds34usb_init((u8)args[0], (u8)args[1]);
    ds34usb_set_mode(1, 1, 0);
            break;
        case CMD_GET_STATUS:
            ret[0] = ds34usb_get_status((int)args[0]);
            break;
        case CMD_GET_DATA: {
            int port = (int)args[0];
            u8 pad_data[18];
            mips_memset(pad_data, 0, sizeof(pad_data));
            if (!(ds34usb_get_status(0) & DS34USB_STATE_RUNNING)) ds34usb_set_mode(1, 1, 0);
            ret[0] = ds34usb_get_data(pad_data, 18, port);
            mips_memcpy(&ret[1], pad_data, 18);
            break;
        }
        case CMD_SET_RUMBLE:
            ds34usb_set_rumble((u8)args[0], (u8)args[1], (int)args[2]);
            ret[0] = 1;
            break;
        case CMD_SET_MODE:
            ds34usb_set_mode((int)args[0], (int)args[1], (int)args[2]);
            ret[0] = 1;
            break;
        default:
            ret[0] = 0;
            break;
    }
    return ret_buf;
}

static void rpc_thread(void *arg)
{
    sceSifInitRpc(0);
    sceSifInitRpc(0);
    SifSetRpcQueue(&qd, GetThreadId());
    sceSifRegisterRpc(&sd, DS34USB_RPC_ID, rpc_handler, rpc_buf, NULL, NULL, &qd);
    sceSifRpcLoop(&qd);
}

int _start(int argc, char *argv[])
{
    iop_thread_t th;
    int tid;

    th.attr = TH_C;
    th.thread = rpc_thread;
    th.priority = 40;
    th.stacksize = 0x1000;
    th.option = 0;

    tid = CreateThread(&th);
    if (tid > 0) {
        StartThread(tid, NULL);
        return MODULE_RESIDENT_END;
    }
    return MODULE_NO_RESIDENT_END;
}
