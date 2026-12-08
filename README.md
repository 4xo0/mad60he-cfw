# mad60he-cfw [![unicorn tests](tests/badge.svg)](tests/report.svg)

Bare-metal C firmware for the MADLIONS MAD60 HE (standard non-RGB, `373B:1053`).

- **Scan / USB:** 24 kHz full-matrix Hall scan phase-locked to 8000 Hz USB (~0.1–0.2 ms latency, ~0.48 LSB resting noise)
- **Features:** 0.01 mm Rapid Trigger, Snap Release, A/D SOCD, per-key overrides, 2-layer keymap, hold-ESC Bootmagic
- **Size:** ~20 KB raw binary (stock bootloader `373B:201F` is untouched)

Flash and configure in Chrome/Edge at [ex0.dev/mad60](https://ex0.dev/mad60), or build locally with `python build.py` and `python tools/flash.py build/mad60_open.bin`. Hold **ESC** while plugging in (or click Bootloader in the web flasher) to jump into the untouched stock bootloader (`373B:201F`) and reflash or return to stock. Hardware notes are in [docs.md](docs.md).

Tested on hardware and via Unicorn Cortex-M4 emulation (`python tests/test_firmware.py`). Flash at your own risk: while the stock bootloader is untouched and Bootmagic/software entry let you reflash or return to stock anytime, hardware recovery if a custom build fails to boot requires PCB `BOOT0`/SWD.
