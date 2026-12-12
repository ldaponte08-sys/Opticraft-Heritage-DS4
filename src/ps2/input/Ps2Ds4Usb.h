#pragma once

#include <cstdint>

namespace Ps2Ds4Usb {
    bool poll(int port, uint8_t out18[18]);
}
