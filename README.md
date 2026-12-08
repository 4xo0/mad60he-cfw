# mad60he-cfw [![unicorn tests](tests/badge.svg)](tests/test_firmware.py)

Bare-metal C firmware (~20 KB) for the MADLIONS MAD60 HE (standard non-RGB, `373B:1053`) running 8000 Hz USB, a 24 kHz full-matrix Hall scan phase-locked to USB, ~0.1–0.2 ms firmware latency, ~0.48 LSB resting noise, and 0.01 mm Rapid Trigger + SOCD. Flash and configure it in Chrome/Edge at [ex0.dev/mad60](https://ex0.dev/mad60), or build locally with `python build.py` and `python tools/flash.py build/mad60_open.bin`. The stock bootloader (`373B:201F`) is untouched so holding ESC while plugging in always lets you reflash or go back to stock, and hardware notes are in [docs.md](docs.md).

Tested on hardware and via Unicorn Cortex-M4 emulation (`python tests/test_firmware.py`). Flash at your own risk: while the bootloader is untouched and there's practically no risk of bricking, anything can happen.
