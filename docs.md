# MAD60 HE Standard Hardware Notes

Hardware map for the MADLIONS MAD60 HE Standard (no RGB, USB `0x373B:0x1053`, bootloader `0x373B:0x201F`).

## MCU & Clocks
- STM32F405-compatible Cortex-M4F (`DBGMCU_IDCODE = 0x0009A413`), 512 KB flash (`0x08000000..0x0807FFFF`), 128 KB SRAM (`0x20000000..0x2001FFFF`), 64 KB zero-wait-state CCM RAM (`0x10000000..0x1000FFFF`, `RCC_AHB1ENR` bit 20).
- 16 MHz HSE crystal. `RCC_PLLCFGR = 0x07405410` (M=16, N=336, P=2, Q=7) gives 168 MHz SYSCLK, 84 MHz APB2, 42 MHz APB1, 48 MHz USB.
- Flash wait states: `FLASH_ACR = 0x705` (5 WS + prefetch + ICache + DCache).

## Bootloader & Flash Layout
- `0x08000000..0x0801FFFF` (128 KB): stock DuckBread bootloader (`0x373B:0x201F`), untouched.
- `0x08020000..0x0803FFFF` (Sector 5, 128 KB): application slot.
- `0x08060000..0x0807FFFF` (Sector 7, 128 KB): CFW settings + per-key calibration + CRC32.
- Software jump to bootloader: write `0x96969696` to `0x2001FFFC` (top 4 bytes of SRAM, reserved in `src/linker.ld`), reset RCC/NVIC, set `VTOR = 0x08000000`, load MSP from `0x08000000`, jump to `0x08000004`.
- `.bin` wrapper format: 14-byte big-endian header (`app_vid, app_pid, boot_vid, boot_pid, ver_maj, ver_min, app_len`) + raw ARM binary + 4-byte big-endian checksum `(0x55555555 - sum(app)) & 0xFFFFFFFF`.
- Note for stock firmware: `[0x96, 0x96, 0x96, 0x96]` wipes EEPROM before jumping to bootloader. `[0x96, 0x96, 0x00, 0x96]` jumps without wiping.

## USB OTG HS
- `USB_OTG_HS` (`0x40040000`, IRQ 77) on `PB14` (DM) and `PB15` (DP), AF12.
- Uses an integrated HS PHY at `0x40040200` (`+0x00 |= 1`, `+0x04 |= 1`, `+0x10 |= 1`, `+0x24 = (val & 0xF8) | 5`), `GUSBCFG = 0x40002400`, `DCFG = 0x02200000`, `GCCFG = 0x00210000`.
- Runs at 480 Mbps High-Speed with `bInterval = 1` (125 us = 8000 Hz) on EP1 IN (16-byte NKRO keyboard) and EP2 IN/OUT (32-byte vendor HID `0xFF60/0x61`).

## Hall-Effect Matrix (5x14, 61 physical keys)
- 14 active-low column outputs driven **100% autonomously in hardware** by `TIM1` (168 MHz) + 4 circular `DMA2` streams (`Stream 5` `TIM1_UP` -> `GPIOA->BSRR`, `Stream 1` `TIM1_CH1` -> `GPIOB->BSRR`, `Stream 2` `TIM1_CH2` -> `GPIOC->BSRR`, `Stream 4` `TIM1_CH4` -> `GPIOD->BSRR`). `TIM1_CC3` (PWM Mode 2 rising edge at exact `settle_us`) hardware-triggers `ADC1+2+3` (`EXTSEL=2`, 6 ns precision): `PA8, PA9, PA10, PA11, PA12, PA15, PC10, PC11, PC12, PD2, PB3, PB4, PB5, PB6`.
- 5 analog row inputs scanned in 4 slots (`L=3`, 12 halfwords/col, 168-halfword circular ring via `DMA2_Stream0`) via **Triple Regular Simultaneous ADC** (`ADC1+ADC2+ADC3`, `ADC_COMMON->CCR` `MULTI=0x16`, DMA Mode 1 from `ADC_COMMON->CDR` at 21 MHz ADCCLK):
  - Slots 0 & 2: `ADC1=PA7` (CH7, R4), `ADC2=PA2` (CH2, R1), `ADC3=PA0` (CH0, R2)
  - Slots 1 & 3: `ADC1=PA3` (CH3, R0), `ADC2=PA1` (CH1, R3), `ADC3=PA0` (CH0, R2)
  - Gives 2x hardware oversampling on R0, R1, R3, R4 and 4x on R2 (`ASDF`), fed directly into Q4 fixed-point with linear Hall LUT interpolation.
- Internal `VREFINT` (`ADC1` CH17, factory cal at `0x1FFF7A2A`) and die temp sensor (`ADC1` CH16) sampled alternately at 1 Hz only while idle (0 us gameplay jitter).
- Empty matrix slots (9): R2C12, R3C1, R3C12, R4C3..C5, R4C7..C9.
