# Hardware Calculator

Firmware and PCB files for an RP2350B calculator with an LT7683 display controller and a 320×240 panel.

Install the Raspberry Pi Pico SDK and ARM toolchain, then build:

```sh
cmake -S fw/bridge -B fw/bridge/build -DPICO_SDK_PATH=/path/to/pico-sdk
cmake --build fw/bridge/build
```

Host tools use Python and `pyserial`; `tools/cam.py` takes its camera URL from `DROIDCAM_URL`.
See [hardware notes](docs/hardware.md) for wiring, display setup, and controls. Vendor manuals and toolchain binaries are not bundled.
