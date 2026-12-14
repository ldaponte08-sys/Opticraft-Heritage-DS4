<p align="center">
  <img src="https://vercel.app" width="480" alt="OptiCraft Heritage PS2 DS4">
</p>

<div align="center">

# [OptiCraft Heritage — PS2 DS3/DS4 USB Edition](https://vercel.app)
### Classic Minecraft-era gameplay on PlayStation 2 with native USB DualShock 3 / DualShock 4 support

</div>

> [!NOTE]
> ### Independent Clean-Room Architecture & Fork Scope
>
> **OptiCraft Heritage** is an independent, clean-room C++ reimplementation of classic voxel sandbox gameplay built for PlayStation 2 hardware.
> - **Zero Proprietary Code:** Contains no proprietary source code, decompiled binaries, or protected assets from Mojang Studios, Microsoft, or 4J Studios.
> - **PS2-Focused Fork:** This fork targets **PlayStation 2** exclusively and adds native USB gamepad support for official and third-party/replica **DualShock 3 and DualShock 4** controllers alongside standard DualShock 2 pads.

---

## What's New in This Fork (PS2 USB DS3 / DS4 Support)

- **Custom IOP USB Driver & SIF RPC Bridge (`ds34usb.irx`):**
  - Added a standalone `ds34usb.irx` IOP module (`src/ps2/ds34usb/iop/`) with a dedicated SIF RPC server (`0x1337D54`) bridged directly into `Ps2PadRuntime` (`src/ps2/input/Ps2PadRuntime.cpp`).
- **Third-Party / Replica DS4 Wake-Up Sequence:**
  - Implemented HID feature/output initialization (`0x02` / `0x05` / `0x11` report handling) so replica/clone DS4 USB controllers enumerate cleanly, switch their lightbar to active blue, and report all digital buttons and analog axes reliably.
- **Zero-Lag Chained USB Interrupt Polling:**
  - Chained `UsbInterruptTransfer` directly inside `usb_data_cb` on the IOP to drain high-frequency analog joystick packets immediately, eliminating USB 1.1 FIFO queuing delay (~1.4s joystick lag) while keeping bandwidth free for USB mass-storage texture streaming (`assets.pak`).
- **Seamless DS2 / DS4 Handover:**
  - Port 1 prioritizes a physical DualShock 2 controller when connected (`PAD_STATE_STABLE`) for early boot/save prompts and automatically hands control over to the USB DualShock 4 once assets finish mounting or when the DS2 is unplugged.

---

## PlayStation 2 Installation (USB / `mass:/`)

1. Copy the game folder (`OptiCraft Heritage PS2/` or `MCBETA/`) containing `OptiCraft.elf` and `data/` (`assets.pak`, `newfeatures.pak`, `proto.pak`) to your FAT32 USB drive (`mass:/`).
2. Copy **`ds34usb.irx`** into **both** of these locations on your USB drive:
   - `mass:/ds34usb.irx` (USB root)
   - `mass:/<GameFolder>/data/irx/ds34usb.irx`
3. Boot `OptiCraft.elf` via **uLaunchELF** (or OPL Apps with PADEMU set to `OFF`).
4. Select your save device at boot (using a DS2 if connected), then unplug the DS2 or use your **USB DS4 / DS3** directly once the lightbar turns **blue**.

---

## PS2 Controls & Extras

- **USB Keyboard & Mouse:** Plug-and-play alongside your controller (`ps2kbd.irx` and `ps2mouse.irx` in `data/irx/`).
- **In-Game Chat:** Press **Select + Start** together on your controller (or **T** on a USB keyboard).
- **PS2 Tuning Menu:** Accessible under **Video Options → PS2 Tuning...** to adjust live frame pacing, mesh/generation budgets, and performance presets (`Performance`, `Performance+`, `Performance Extreme`, `Performance Limit`).

---

## Building for PlayStation 2

CMake 3.21+ and the `ps2dev` toolchain (`PS2DEV` / `PS2SDK`) are required:

```bash
# Build IOP USB DS3/DS4 driver
make -C src/ps2/ds34usb/iop

# Configure and build PS2 ELF
cmake --preset ps2-release
cmake --build --preset ps2-release
```

On Windows, `build ps2.bat` drives the same release build (`build ps2.bat data` stages runtime asset packs).

## Third-Party Software

Third-party libraries under `external/` (`zlib`, `mbedtls`, `stb`, `miniaudio`, `quirc`) retain their respective licenses and notices.
