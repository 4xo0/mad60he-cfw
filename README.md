# mad60he-cfw

Had a spare MADLIONS MAD60 HE (standard non-RGB, `373B:1053`) sitting around so I opened its firmware in Ghidra to see how bad it was. Found a hardcoded +-5 ADC deadzone before rapid trigger even runs, a floor-truncated float kalman filter running inside the ADC ISR, an 840-cycle busy-wait stall on every column switch, and a 2700 mV clamp bug that breaks switches resting above 2700 mV after an EEPROM reset.

So I just wrote a replacement firmware from scratch in C (~12.6 KB vs 77 KB stock). It leaves the stock bootloader (`373B:201F`) alone so you can always reflash or go back to stock.

## What it does
- 8000 Hz USB High-Speed, full NKRO
- Triple Regular Simultaneous ADC (`ADC1+ADC2+ADC3` via `CDR` + DMA2, 2 slots/col) + free 2x hardware oversampling on the `ASDF` home row (~11.2 kHz clean, ~13.8 kHz fast clean, ~14.4 kHz max)
- Hot scanner state & Hall LUT in 64 KB zero-wait-state CCM RAM (`0x10000000`, zero DMA bus contention)
- Internal `VREFINT` + die temperature monitoring (rail-sag drift guard + live voltage/temp telemetry)
- `median3` + light Q4 EMA (~0.25 ms lag, <1 count RMS noise)
- Physical Hall-effect curve LUT (or linear if you prefer)
- 0.01 mm Rapid Trigger, Continuous RT, A/D SOCD, per-key overrides
- 0 ms press/release chatter guard (2 ms default, configurable down to 0)
- Dual-polarity Hall switch auto-detection during calibration
- Saves settings, 2-layer keymap, and per-key calibration to internal flash (Sector 7 append-only log, <10 ms save)
- Built-in sandbox mode (mutes all keypresses while keeping live telemetry working so you don't spam your desktop when testing)

## Build & flash
Needs `arm-none-eabi-gcc` and Python 3 with `hidapi` (`pip install hidapi`).

```bash
python build.py
python tools/flash.py build/mad60_open.bin
```

Safe test build (no keystrokes sent to PC):
```bash
python tools/flash.py build/mad60_open_sandbox.bin
```

If anything goes wrong, hold `ESC` while plugging the keyboard in to boot into the stock `373B:201F` bootloader and flash again.

## Config & calibration
You can configure everything in the browser (Chrome / Edge WebHID) at **https://ex0.dev/mad60**, or use the CLI:

```bash
python tools/scope.py info
python tools/scope.py dump
python tools/scope.py noise 44 200
python tools/scope.py fullcal 10
python tools/scope.py set --act 0.40 --rt-press 0.10 --rt-rel 0.10
python tools/scope.py key 44 --act 0.20 --rt-press 0.08 --rt-rel 0.08
python tools/scope.py save
```

Hardware notes (pinout, clocks, USB HS PHY, bootloader protocol) are in [docs.md](docs.md).
