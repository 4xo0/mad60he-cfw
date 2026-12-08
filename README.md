# mad60he-cfw [![unicorn tests](tests/badge.svg)](tests/report.svg)

Bare-metal C firmware for the **MADLIONS MAD60 HE** (standard non-RGB, `373B:1053`).

- **24 kHz** full-matrix Hall scan phase-locked to **8000 Hz USB** (~0.1–0.2 ms latency)
- **0.01 mm Rapid Trigger**, **Snap Release**, **A/D SOCD**, per-key overrides, and 2-layer keymap
- **~19 KB** raw binary — **stock bootloader (`373B:201F`) is untouched**

**Flash & configure** in Chrome/Edge at **[ex0.dev/mad60](https://ex0.dev/mad60)**, or build locally with `python build.py` and flash via `python tools/flash.py build/mad60_open.bin`. Hold **ESC** while plugging in (or click Bootloader in the web flasher) to jump back into the stock bootloader and reflash or return to stock. Extra notes are in [docs.md](docs.md).

**Tested on real hardware** and verified across **21 Unicorn Cortex-M4 emulator tests** (`python tests/test_firmware.py`). **Flash at your own risk:** the stock bootloader is never modified and Hold-ESC/software entry let you recover anytime, but if a bad custom build fails to boot you will need PCB `BOOT0`/SWD to unbrick it.
