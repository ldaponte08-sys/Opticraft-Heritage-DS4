#pragma once

#include <cstdint>

namespace Ps2Ds4Usb {
    void initialize();
    bool poll(int port, uint8_t outReport[18]);
}
