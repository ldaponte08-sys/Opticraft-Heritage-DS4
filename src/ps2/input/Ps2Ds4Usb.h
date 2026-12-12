#pragma once

#ifdef PS2_PLATFORM

#include <libpad.h>
#include <tamtypes.h>

namespace Ps2Ds4Usb
{
    void initialize();
    bool isConnected(int port);
    bool readPad(int port, padButtonStatus* outPad);
}

#endif // PS2_PLATFORM
