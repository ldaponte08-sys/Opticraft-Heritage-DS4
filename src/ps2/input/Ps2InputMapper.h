#pragma once
#ifdef PS2_PLATFORM
namespace Ps2InputMapper
{
    void update(bool inMenu, bool specializedMenuNavigation);

    // Chat open request: the pad's SELECT + START combo and the USB
    // keyboard's T key set it, and Minecraft::runTick consumes it once a tick
    // (always consumed, so a request made outside a multiplayer world or
    // while a screen is open does not linger).
    void requestChat();
    bool consumeChatRequest();
}
#endif
