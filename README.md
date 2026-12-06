# mad60he-cfw

Open-source custom firmware for the **MADLIONS MAD60 HE** (standard non-RGB, `373B:1053`).

I had a cheap ~$30 MAD60 HE lying around and made the mistake of opening the stock firmware in Ghidra to see what it was doing. It was pretty rough: a hidden deadzone before rapid trigger even runs, a slow Kalman filter choking the interrupt handler, wasted wait loops on every column, and a clamping bug that can literally break resting keys after a reset.

So I wrote a new firmware from scratch in C (~13 KB vs 77 KB stock). It doesn't touch the stock bootloader (`373B:201F`), so you can always flash back to stock whenever you want.

## What you actually get
- **True 8000 Hz USB** with full NKRO
- **9.4 to 16.0 kHz hardware-paced full-board scan rate** (runs all 3 internal ADCs in parallel driven autonomously by hardware timers + 5 DMA streams, with 2x oversampling on every key and 4x on the ASDF home row)
- **Sub-millisecond response** with zero forced press/release debounce lag
- **0.01 mm Rapid Trigger**, Continuous RT, toggleable **Snap Release** (velocity-assisted RT reversals), per-key actuation/RT overrides, and keymap-aware A/D SOCD
- **Real Hall-effect travel curve** (or linear if you prefer) + auto-detection for both normal and inverted-magnet switches
- **2-layer keymap + instant saves** (~10 ms flash save, no freezing)
- **Live voltage & MCU temp monitoring** + automatic drift tracking so keys don't randomly self-tap as the board warms up
- **Browser configurator & flasher** at **[ex0.dev/mad60](https://ex0.dev/mad60)** with a 3D live travel view (Chrome / Edge WebHID, nothing to install)

## Easiest way to install
1. Open **[ex0.dev/mad60](https://ex0.dev/mad60)** in Chrome or Edge.
2. Click **Bootloader**, then **Flash CFW**.
3. Run a quick **Calibrate** (press every key all the way down once) and hit **Save**.

If anything ever goes weird, hold **ESC** while plugging the keyboard in to boot straight into the stock bootloader (`373B:201F`) and reflash.

## Building from source
If you want to compile or tweak it yourself, you'll need `arm-none-eabi-gcc` and Python 3 with `hidapi` (`pip install hidapi`):

```bash
python build.py
python tools/flash.py build/mad60_open.bin
```

There's also a sandbox build (`build/mad60_open_sandbox.bin`) that mutes all keypresses while keeping live telemetry working, so you can mess with the scanner without spamming your desktop.

CLI tool if you prefer the terminal over the web app:
```bash
python tools/scope.py info
python tools/scope.py dump
python tools/scope.py fullcal 10
python tools/scope.py set --act 0.40 --rt-press 0.10 --rt-rel 0.10
python tools/scope.py save
```

All the nerdy hardware notes (pinout, clocks, triple-ADC setup, CCM RAM, USB HS PHY, bootloader protocol) are over in [docs.md](docs.md).

## Conclusion
Turns out this $30 AliExpress Hall-effect board actually had solid silicon under the hood the whole time, the stock firmware was just kneecapping it. With a clean custom firmware, it goes toe-to-toe with $200 boards like a Wooting on raw scan speed, rapid trigger responsiveness, and latency.

Still sounds and feels like a $30 plastic keyboard though. Haven't figured out how to patch the case in C yet.

*Note: AI was used to help speed up some of the boilerplate and boring parts (web UI, tooling, docs). All the hardware testing, reverse-engineering direction, and verification on real silicon was done by hand on my own board.*
