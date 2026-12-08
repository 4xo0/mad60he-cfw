import hashlib
import struct
import sys
import time
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(Path(__file__).resolve().parent))

from stm32_emu import (
    CFG_BASE,
    FLASH_REG_BASE,
    MATRIX_COLS,
    RCC_BASE,
    SCB_VTOR_ADDR,
    STM32F405Emu,
    TIM1_BASE,
    USB_BASE,
    nkro_keys,
)

FW_LIVE = ROOT / "build" / "obj_mad60_open" / "mad60_open.raw.bin"
FW_IAP = ROOT / "build" / "mad60_open.bin"
FW_SANDBOX = ROOT / "build" / "obj_mad60_open_sandbox" / "mad60_open_sandbox.raw.bin"

# Matrix indices (row * 14 + col)
IDX_1 = 1
IDX_W = 16
IDX_E = 17
IDX_A = 29
IDX_S = 30
IDX_D = 31
IDX_FN = 69

KC_A = 0x04
KC_D = 0x07
KC_E = 0x08
KC_S = 0x16
KC_W = 0x1A
KC_F1 = 0x3A
KC_UP = 0x52


def booted_emu(fw=FW_LIVE, **kwargs):
    e = STM32F405Emu(fw, **kwargs)
    e.boot()
    e.usb_reset_and_enumerate()
    e.step_scans(2)
    e.drain_nkro()
    return e


def cfg_cmd(
    sandbox=0,
    rt=1,
    act=150,
    rtp=15,
    rtr=15,
    rt_cont=1,
    socd=0,
    ema=1,
    tdz=20,
    curve=0,
    settle=1,
    smp=1,
    chat=4,
    snap_rt=0,
):
    return [
        0x03,
        sandbox,
        rt,
        act & 0xFF,
        (act >> 8) & 0xFF,
        rtp,
        rtr,
        rt_cont,
        socd,
        ema,
        tdz,
        curve,
        settle,
        smp,
        chat,
        snap_rt,
    ]


def read_key(emu, idx):
    r = emu.vendor_cmd([0x02, idx, 1])
    raw = r[2] | (r[3] << 8)
    travel = r[4] | (r[5] << 8)
    pressed = r[6]
    return raw, travel, pressed


class Mad60FirmwareTests(unittest.TestCase):
    def test_01_boot_clocks_and_gpio(self):
        e = booted_emu()
        self.assertEqual(e._r32(SCB_VTOR_ADDR), 0x08020000)
        self.assertEqual(e._r32(RCC_BASE + 0x04), 0x07405410)  # 168 MHz PLL
        self.assertEqual(e._r32(FLASH_REG_BASE + 0x00) & 0xF, 5)  # 5 wait states
        self.assertEqual(e._r32(TIM1_BASE + 0x2C), 499)  # 24 kHz period=500
        self.assertEqual(e._r32(TIM1_BASE + 0x3C), 128)  # pipelined CCR3=128

        # Column pins configured as medium-speed outputs (OSPEEDR=1)
        gpioa_ospeedr = e._r32(0x40020008)
        for pin in (8, 9, 10, 11, 12, 15):
            self.assertEqual((gpioa_ospeedr >> (pin * 2)) & 3, 1)

    def test_02_usb_enumeration_and_descriptors(self):
        e = STM32F405Emu(FW_LIVE)
        e.boot()
        e.gintsts |= (1 << 12) | (1 << 13)
        e.run_irq()

        dev_desc = e.usb_setup(0x80, 0x06, 0x0100, 0, 18)
        self.assertEqual(len(dev_desc), 18)
        vid, pid = struct.unpack_from("<HH", dev_desc, 8)
        self.assertEqual((vid, pid), (0x373B, 0x1053))
        self.assertEqual(dev_desc[7], 64)

        cfg_desc = e.usb_setup(0x80, 0x06, 0x0200, 0, 66)
        self.assertEqual(len(cfg_desc), 66)
        # EP1 IN: 0x81, 16B, bInterval=1 (8 kHz)
        self.assertEqual(cfg_desc[29], 0x81)
        self.assertEqual(cfg_desc[31], 16)
        self.assertEqual(cfg_desc[33], 1)

        kbd_rep = e.usb_setup(0x81, 0x06, 0x2200, 0, 57)
        vnd_rep = e.usb_setup(0x81, 0x06, 0x2200, 1, 34)
        self.assertEqual(len(kbd_rep), 57)
        self.assertEqual(len(vnd_rep), 34)

        mfg = e.usb_setup(0x80, 0x06, 0x0301, 0x0409, 64)
        prod = e.usb_setup(0x80, 0x06, 0x0302, 0x0409, 64)
        self.assertEqual(mfg[2:].decode("utf-16le"), "MADLIONS")
        self.assertEqual(prod[2:].decode("utf-16le"), "MAD60 HE CFW")

        e.usb_setup(0x00, 0x05, 9, 0, 0)
        self.assertEqual((e._r32(USB_BASE + 0x800) >> 4) & 0x7F, 9)
        e.usb_setup(0x00, 0x09, 1, 0, 0)
        r = e.vendor_cmd([0x01])
        self.assertEqual(bytes(r[1:4]), b"M60")

    def test_03_vendor_info_and_env(self):
        e = booted_emu()
        r = e.vendor_cmd([0x01])
        self.assertEqual(r[0], 0x01)
        self.assertEqual(bytes(r[1:4]), b"M60")
        self.assertEqual((r[4], r[5]), (5, 1))
        self.assertEqual(r[6], 0)  # live build
        self.assertEqual(r[16] | (r[17] << 8), 512)
        self.assertEqual(r[26] | (r[27] << 8), 3300)
        temp_c10 = struct.unpack_from("<h", r, 28)[0]
        self.assertEqual(temp_c10, 400)  # 40.0 C

    def test_04_actuation_travel_and_nkro(self):
        e = booted_emu()
        e.vendor_cmd(cfg_cmd(rt=0, act=150, ema=0, chat=0, curve=1))
        e.drain_nkro()

        travels = []
        for drop in (0, 100, 200, 350, 500, 800):
            e.set_key_adc(IDX_W, 2600 - drop)
            e.step_scans(4)
            _, tr, _ = read_key(e, IDX_W)
            travels.append(tr)
        self.assertEqual(travels, sorted(travels))
        self.assertEqual(travels[0], 0)
        self.assertEqual(travels[-1], 400)

        # At full press, NKRO report must have W pressed
        reps = e.drain_nkro()
        self.assertTrue(reps)
        self.assertIn(KC_W, nkro_keys(reps[-1]))

        # Bulk 0x0C travel poll agrees with pressed state
        bulk = e.vendor_cmd([0x0C, 0])
        b = bulk[2 + IDX_W]
        self.assertEqual(b >> 7, 1)
        self.assertGreaterEqual((b & 0x7F) * 4, 380)

        # Release back to top
        e.set_key_adc(IDX_W, 2600)
        e.step_scans(4)
        reps = e.drain_nkro()
        self.assertTrue(reps)
        self.assertNotIn(KC_W, nkro_keys(reps[-1]))

    def test_05_rapid_trigger_continuous_and_noncontinuous(self):
        e = booted_emu()
        e.vendor_cmd(cfg_cmd(rt=1, act=150, rtp=20, rtr=20, rt_cont=1, ema=0, chat=0, curve=1))
        e.drain_nkro()

        # Press to ~3.00 mm (linear span=800 -> drop=600)
        e.set_key_adc(IDX_W, 2600 - 600)
        e.step_scans(4)
        _, tr1, pr1 = read_key(e, IDX_W)
        self.assertEqual(pr1, 1)
        self.assertGreater(tr1, 250)

        # Lift by ~0.50 mm (still well below 1.50 mm actuation) -> RT releases immediately
        e.set_key_adc(IDX_W, 2600 - 500)
        e.step_scans(4)
        _, tr2, pr2 = read_key(e, IDX_W)
        self.assertEqual(pr2, 0)
        self.assertGreater(tr2, 180)

        # Press down ~0.40 mm -> RT re-actuates immediately
        e.set_key_adc(IDX_W, 2600 - 580)
        e.step_scans(4)
        _, _, pr3 = read_key(e, IDX_W)
        self.assertEqual(pr3, 1)

        # Lift above actuation (~0.80 mm) and test continuous RT still works above actuation
        e.set_key_adc(IDX_W, 2600 - 160)
        e.step_scans(4)
        self.assertEqual(read_key(e, IDX_W)[2], 0)
        e.set_key_adc(IDX_W, 2600 - 240)
        e.step_scans(4)
        self.assertEqual(read_key(e, IDX_W)[2], 1)

        # Release to top, switch to non-continuous RT
        e.set_key_adc(IDX_W, 2600)
        e.step_scans(4)
        e.vendor_cmd(cfg_cmd(rt=1, act=200, rtp=20, rtr=20, rt_cont=0, ema=0, chat=0, curve=1))

        # Press past 2.00 mm, then lift to ~0.90 mm (above actuation) -> RT exits
        e.set_key_adc(IDX_W, 2600 - 500)
        e.step_scans(4)
        self.assertEqual(read_key(e, IDX_W)[2], 1)
        e.set_key_adc(IDX_W, 2600 - 180)
        e.step_scans(4)
        self.assertEqual(read_key(e, IDX_W)[2], 0)
        # Small 0.30 mm dip while still above 2.00 mm must NOT re-actuate when rt_cont=0
        e.set_key_adc(IDX_W, 2600 - 240)
        e.step_scans(4)
        self.assertEqual(read_key(e, IDX_W)[2], 0)

    def test_06_snap_release_velocity(self):
        def lift_release_travel(snap_on, step_adc):
            e = booted_emu()
            e.vendor_cmd(cfg_cmd(rt=1, act=150, rtp=25, rtr=25, ema=0, chat=0, curve=1, snap_rt=snap_on))
            # Bottom out and hold steady
            e.set_key_adc(IDX_W, 2600 - 700)
            e.step_scans(10)
            self.assertEqual(read_key(e, IDX_W)[2], 1)
            # Ramp upward
            cur = 2600 - 700
            for _ in range(40):
                cur += step_adc
                e.set_key_adc(IDX_W, cur)
                e.step_scans(1)
                _, tr, pr = read_key(e, IDX_W)
                if pr == 0:
                    return tr
            self.fail("Key never released during lift")

        # Fast flick releases at deeper travel (earlier) with snap_rt=1 than snap_rt=0
        tr_no_snap = lift_release_travel(0, 12)
        tr_snap = lift_release_travel(1, 12)
        self.assertGreater(tr_snap, tr_no_snap)

    def test_07_socd_last_input_priority(self):
        e = booted_emu()
        e.vendor_cmd(cfg_cmd(rt=0, act=100, socd=1, ema=0, chat=0, curve=1))
        e.drain_nkro()

        # Hold A
        e.set_key_adc(IDX_A, 2600 - 500)
        e.step_scans(4)
        self.assertEqual(nkro_keys(e.drain_nkro()[-1]), {KC_A})

        # Press D while A is still held -> only D
        e.set_key_adc(IDX_D, 2600 - 500)
        e.step_scans(4)
        self.assertEqual(nkro_keys(e.drain_nkro()[-1]), {KC_D})

        # Release D while A is still held -> A returns immediately
        e.set_key_adc(IDX_D, 2600)
        e.step_scans(4)
        self.assertEqual(nkro_keys(e.drain_nkro()[-1]), {KC_A})

        # Disable SOCD -> both A and D reported together
        e.vendor_cmd(cfg_cmd(rt=0, act=100, socd=0, ema=0, chat=0, curve=1))
        e.set_key_adc(IDX_D, 2600 - 500)
        e.step_scans(4)
        self.assertEqual(nkro_keys(e.drain_nkro()[-1]), {KC_A, KC_D})

    def test_08_chatter_guard_zero_press_lag(self):
        e = booted_emu()
        # chatter_ms=4 -> 2.0 ms = 48 scans @ 24 kHz
        e.vendor_cmd(cfg_cmd(rt=1, act=150, rtp=15, rtr=15, ema=0, chat=4, curve=1))
        e.drain_nkro()

        # First press fires immediately (zero debounce delay)
        e.set_key_adc(IDX_W, 2600 - 500)
        e.step_scans(2)
        self.assertEqual(read_key(e, IDX_W)[2], 1)

        # Immediate bounce back up within refractory guard is suppressed
        e.set_key_adc(IDX_W, 2600)
        e.step_scans(5)
        self.assertEqual(read_key(e, IDX_W)[2], 1)

        # After refractory window expires (>48 scans), release takes effect
        e.step_scans(60)
        self.assertEqual(read_key(e, IDX_W)[2], 0)

    def test_09_per_key_overrides_and_clamping(self):
        e = booted_emu()
        e.vendor_cmd(cfg_cmd(rt=0, act=200, ema=0, chat=0, curve=1))

        # Set W to 0.30 mm override
        e.vendor_cmd([0x06, IDX_W, 30, 0, 10, 10])
        # Out-of-bounds clamping test on E: act=1 -> 5, rtp=250 -> 200
        e.vendor_cmd([0x06, IDX_E, 1, 0, 250, 250])

        r = e.vendor_cmd([0x0D, 14])
        # idx=16 is slot 2, idx=17 is slot 3
        o_w = 2 + 2 * 4
        o_e = 2 + 3 * 4
        self.assertEqual(r[o_w] | (r[o_w + 1] << 8), 30)
        self.assertEqual((r[o_w + 2], r[o_w + 3]), (10, 10))
        self.assertEqual(r[o_e] | (r[o_e + 1] << 8), 5)
        self.assertEqual((r[o_e + 2], r[o_e + 3]), (200, 200))

        # Clear E override so E uses global 2.00 mm
        e.vendor_cmd([0x06, IDX_E, 0, 0, 0, 0])

        # Press both W and E to ~0.80 mm -> W fires (0.30 mm), E does not (2.00 mm)
        e.set_key_adc(IDX_W, 2600 - 160)
        e.set_key_adc(IDX_E, 2600 - 160)
        e.step_scans(4)
        self.assertEqual(read_key(e, IDX_W)[2], 1)
        self.assertEqual(read_key(e, IDX_E)[2], 0)

    def test_10_calibration_dual_polarity_and_mute(self):
        e = booted_emu()
        e.vendor_cmd(cfg_cmd(rt=0, act=100, ema=0, chat=0, curve=1))
        e.drain_nkro()

        # Enter calibration mode (wipe all)
        r = e.vendor_cmd([0x07, 1, 1])
        self.assertEqual(r[1], 1)

        # Press normal-polarity W (ADC drops by 900) and inverted-polarity S (ADC rises by 900)
        e.set_key_adc(IDX_W, 2600 - 900)
        e.set_key_adc(IDX_S, 2600 + 900)
        e.step_scans(8)

        # Keys must be muted during calibration (zero keystrokes on EP1)
        for rep in e.drain_nkro():
            self.assertEqual(nkro_keys(rep), set())

        # Check 0x0B calibration bitmask
        cal = e.vendor_cmd([0x0B])
        self.assertTrue(cal[1 + (IDX_W >> 3)] & (1 << (IDX_W & 7)))
        self.assertTrue(cal[1 + (IDX_S >> 3)] & (1 << (IDX_S & 7)))

        # Release and exit cal mode
        e.set_key_adc(IDX_W, 2600)
        e.set_key_adc(IDX_S, 2600)
        e.step_scans(4)
        e.vendor_cmd([0x07, 0, 0])
        e.drain_nkro()

        # Verify inverted-polarity S fires when ADC rises
        e.set_key_adc(IDX_S, 2600 + 500)
        e.step_scans(4)
        self.assertEqual(read_key(e, IDX_S)[2], 1)
        self.assertIn(KC_S, nkro_keys(e.drain_nkro()[-1]))

    def test_11_keymap_remap_fn_layer_and_reset(self):
        e = booted_emu()
        e.vendor_cmd(cfg_cmd(rt=0, act=100, ema=0, chat=0, curve=1))

        # Remap W -> UP on layer 0
        e.vendor_cmd([0x09, 0, IDX_W, KC_UP])
        km = e.vendor_cmd([0x08, 0, IDX_W, 1])
        self.assertEqual(km[3], KC_UP)

        e.drain_nkro()
        e.set_key_adc(IDX_W, 2600 - 500)
        e.step_scans(4)
        self.assertEqual(nkro_keys(e.drain_nkro()[-1]), {KC_UP})
        e.set_key_adc(IDX_W, 2600)
        e.step_scans(4)
        e.drain_nkro()

        # Hold Fn + press 1 -> F1 on layer 1
        e.set_key_adc(IDX_FN, 2600 - 500)
        e.set_key_adc(IDX_1, 2600 - 500)
        e.step_scans(4)
        self.assertEqual(nkro_keys(e.drain_nkro()[-1]), {KC_F1})
        e.set_key_adc(IDX_FN, 2600)
        e.set_key_adc(IDX_1, 2600)
        e.step_scans(4)

        # Reset keymap -> W restored to 0x1A
        e.vendor_cmd([0x0A])
        km = e.vendor_cmd([0x08, 0, IDX_W, 1])
        self.assertEqual(km[3], KC_W)

    def test_12_flash_persistence_wear_leveling_and_wrap(self):
        e = booted_emu()
        e.vendor_cmd(cfg_cmd(rt=1, act=75, rtp=12, rtr=18, socd=1, snap_rt=1, settle=2, smp=1))
        e.vendor_cmd([0x06, IDX_W, 35, 0, 9, 11])
        e.vendor_cmd([0x09, 0, IDX_W, KC_UP])

        # Save #1 -> slot 0, zero erases
        r = e.vendor_cmd([0x05])
        self.assertEqual(r[1], 1)
        self.assertEqual(e.flash_erases, 0)
        s7 = e.get_sector7()
        magic, ver, seq = struct.unpack_from("<III", s7, 0)
        self.assertEqual((magic, ver, seq), (0x4D363043, 6, 1))

        # Cold reboot into a brand-new MCU instance with only Sector 7 preserved
        e2 = booted_emu(sector7_data=s7)
        info = e2.vendor_cmd([0x01])
        self.assertEqual(info[8] | (info[9] << 8), 75)
        self.assertEqual((info[10], info[11]), (12, 18))
        self.assertEqual(info[13], 1)  # socd
        self.assertEqual(info[21], 2)  # settle_us=2 (16 kHz)
        self.assertEqual(info[23], 1)  # flash_loaded=1
        self.assertEqual(info[30], 1)  # snap_rt=1

        ovr = e2.vendor_cmd([0x0D, 14])
        o_w = 2 + 2 * 4
        self.assertEqual(ovr[o_w] | (ovr[o_w + 1] << 8), 35)
        self.assertEqual(e2.vendor_cmd([0x08, 0, IDX_W, 1])[3], KC_UP)

        # Save #2 appends to slot 1 (0x400) with seq=2 and zero sector erases
        r2 = e2.vendor_cmd([0x05])
        self.assertEqual(r2[1], 1)
        self.assertEqual(e2.flash_erases, 0)
        s7_2 = e2.get_sector7()
        self.assertEqual(struct.unpack_from("<III", s7_2, 1024), (0x4D363043, 6, 2))

        # Pre-fill slots 0..127 so the next save triggers Sector 7 erase + wrap to slot 0
        full_s7 = bytearray(s7_2)
        for slot in range(2, 128):
            full_s7[slot * 1024 : slot * 1024 + 4] = b"\x00\x00\x00\x00"
        e3 = booted_emu(sector7_data=bytes(full_s7))
        r3 = e3.vendor_cmd([0x05])
        self.assertEqual(r3[1], 1)
        self.assertEqual(e3.flash_erases, 1)
        s7_3 = e3.get_sector7()
        self.assertEqual(struct.unpack_from("<III", s7_3, 0), (0x4D363043, 6, 3))
        self.assertEqual(s7_3[1024:1028], b"\xff\xff\xff\xff")

    def test_13_scan_modes_telemetry_and_sof_pll(self):
        e = booted_emu()
        p24 = e.vendor_cmd([0x0E])
        self.assertEqual(p24[0], 0x0E)
        self.assertEqual(p24[12] | (p24[13] << 8), 500)
        self.assertEqual(p24[31], 1)  # pipe24=1
        self.assertEqual(struct.unpack_from("<I", p24, 16)[0], 0)  # 0 overruns

        # Inject SOF IRQs and verify TIM1->ARR stays clamped within [493, 505]
        for cnt in (100, 250, 450):
            e.usb_sof(tim1_cnt=cnt)
            arr = e._r32(TIM1_BASE + 0x2C)
            self.assertGreaterEqual(arr, 499 - 6)
            self.assertLessEqual(arr, 499 + 6)

        # Switch to 16 kHz (settle=2, smp=1) -> nom_period=750, pipe24=0
        e.vendor_cmd(cfg_cmd(settle=2, smp=1))
        p16 = e.vendor_cmd([0x0E])
        self.assertEqual(p16[12] | (p16[13] << 8), 750)
        self.assertEqual(p16[31], 0)
        self.assertEqual(e._r32(TIM1_BASE + 0x2C), 749)

        # Switch to 12 kHz (settle=3, smp=1) -> sof_locked=0
        e.vendor_cmd(cfg_cmd(settle=3, smp=1))
        p12 = e.vendor_cmd([0x0E])
        self.assertEqual(p12[1], 0)
        self.assertGreater(p12[12] | (p12[13] << 8), 750)

    def test_14_ep1_isr_chaining(self):
        e = booted_emu()
        e.vendor_cmd(cfg_cmd(rt=0, act=100, ema=0, chat=0, curve=1))
        e.drain_nkro()

        # Press W without acknowledging EP1 XFRC yet so EP1 stays busy
        e.set_key_adc(IDX_W, 2600 - 500)
        e.step_scans(3, auto_xfrc_ep1=False)
        self.assertEqual(len(e.usb_ep_tx[1]), 1)
        self.assertEqual(nkro_keys(e.usb_ep_tx[1][0]), {KC_W})

        # While EP1 is still busy, also press E -> queued into g_ep1_queued_words
        e.set_key_adc(IDX_E, 2600 - 500)
        e.step_scans(3, auto_xfrc_ep1=False)
        self.assertEqual(len(e.usb_ep_tx[1]), 1)

        # Completing first XFRC immediately chains the queued report inside OTG_HS_IRQHandler
        e.usb_ep_in_xfrc(1)
        self.assertEqual(len(e.usb_ep_tx[1]), 2)
        self.assertEqual(nkro_keys(e.usb_ep_tx[1][1]), {KC_W, KC_E})
        e.usb_ep_in_xfrc(1)

        perf = e.vendor_cmd([0x0E])
        chain_cnt = struct.unpack_from("<I", perf, 24)[0]
        self.assertGreaterEqual(chain_cnt, 1)

    def test_15_noise_immunity_at_rest(self):
        e = booted_emu(noise_amp=3, seed=1337)
        e.vendor_cmd(cfg_cmd(rt=1, act=15, rtp=5, rtr=5, ema=1, tdz=20))
        e.drain_nkro()
        e.step_scans(200)
        for rep in e.drain_nkro():
            self.assertEqual(nkro_keys(rep), set(), "Phantom keystroke under rest noise")

    def test_16_sandbox_build_suppresses_keystrokes(self):
        e = booted_emu(fw=FW_SANDBOX)
        info = e.vendor_cmd([0x01])
        self.assertEqual(info[6], 1)  # sandbox=1
        e.drain_nkro()

        e.set_key_adc(IDX_W, 2600 - 700)
        e.set_key_adc(IDX_A, 2600 - 700)
        e.step_scans(6)

        _, tr, pr = read_key(e, IDX_W)
        self.assertEqual(pr, 1)
        self.assertGreater(tr, 250)
        self.assertEqual(e.drain_nkro(), [], "Sandbox build must never emit EP1 keyboard reports")

        # Re-zero resting baseline (0x04) after a baseline shift
        e.set_key_adc(IDX_W, 2500)
        r4 = e.vendor_cmd([0x04])
        self.assertEqual((r4[0], r4[1]), (0x04, 0x01))
        e.step_scans(4)
        _, tr0, pr0 = read_key(e, IDX_W)
        self.assertEqual((tr0, pr0), (0, 0))

    def test_17_bootloader_jump(self):
        e = booted_emu()
        e.vendor_cmd([0x96, 0x96, 0x00, 0x96], expect_reply=False)
        self.assertTrue(e.boot_jumped)
        self.assertEqual(e._r32(0x2001FFFC), 0x96969696)
        self.assertEqual(e._r32(SCB_VTOR_ADDR), 0x08000000)
        self.assertTrue(e._r32(USB_BASE + 0x804) & (1 << 1))  # DCTL.SDIS

    def test_18_edge_cases(self):
        e = booted_emu()
        # Out-of-bounds start offsets on read commands must return cleanly without faults
        for cmd in ([0x02, 250, 6], [0x08, 0, 250, 28], [0x0C, 250], [0x0D, 250]):
            r = e.vendor_cmd(cmd)
            self.assertEqual(r[0], cmd[0])

        # Disabling rt_enable mid-tracking clears rt_active cleanly
        e.vendor_cmd(cfg_cmd(rt=1, act=150, rtp=15, rtr=15, ema=0, chat=0, curve=1))
        e.set_key_adc(IDX_W, 2600 - 500)
        e.step_scans(4)
        self.assertEqual(read_key(e, IDX_W)[2], 1)
        e.vendor_cmd(cfg_cmd(rt=0, act=150, rtp=15, rtr=15, ema=0, chat=0, curve=1))
        e.set_key_adc(IDX_W, 2600 - 200)  # ~1.00 mm (below 1.50 mm actuation)
        e.step_scans(4)
        self.assertEqual(read_key(e, IDX_W)[2], 0)
        # Re-enabling RT while at 1.00 mm must not treat key as already in RT
        e.vendor_cmd(cfg_cmd(rt=1, act=150, rtp=15, rtr=15, ema=0, chat=0, curve=1))
        e.set_key_adc(IDX_W, 2600 - 260)  # +0.30 mm dip, still < 1.50 mm actuation
        e.step_scans(4)
        self.assertEqual(read_key(e, IDX_W)[2], 0)

        # Switching 24 kHz -> 16 kHz updates chatter guard immediately (32 scans instead of 48)
        e.set_key_adc(IDX_W, 2600)
        e.step_scans(4)
        e.vendor_cmd(cfg_cmd(rt=1, act=150, rtp=15, rtr=15, ema=0, chat=4, curve=1, settle=2, smp=1))
        e.set_key_adc(IDX_W, 2600 - 500)
        e.step_scans(2)
        self.assertEqual(read_key(e, IDX_W)[2], 1)
        e.set_key_adc(IDX_W, 2600)
        e.step_scans(36)  # >32 scans @ 16 kHz, <48 scans @ 24 kHz
        self.assertEqual(read_key(e, IDX_W)[2], 0)

    def test_19_bootloader_and_app_flash_protected(self):
        # Validate IAP image header, checksum, and Sector 5 size ceiling (<= 128 KB)
        iap = FW_IAP.read_bytes()
        app_vid, app_pid, boot_vid, boot_pid = struct.unpack_from(">HHHH", iap, 0)
        fw_len = struct.unpack_from(">I", iap, 10)[0]
        fw_body = iap[14 : 14 + fw_len]
        stored_chk = struct.unpack_from(">I", iap, 14 + fw_len)[0]
        self.assertEqual((app_vid, app_pid, boot_vid, boot_pid), (0x373B, 0x1053, 0x373B, 0x201F))
        self.assertEqual(18 + fw_len, len(iap))
        self.assertLessEqual(fw_len, 128 * 1024)
        self.assertEqual(stored_chk, (0x55555555 - sum(fw_body)) & 0xFFFFFFFF)

        # Force full Sector 7 wrap-erase + save + bootloader jump; bootloader/app flash & OPTCR must remain untouched
        full_s7 = bytearray(b"\x00" * (128 * 1024))
        e = booted_emu(sector7_data=bytes(full_s7))
        boot_before = bytes(e.uc.mem_read(0x08000000, 128 * 1024))
        app_before = bytes(e.uc.mem_read(0x08020000, 128 * 1024))

        r = e.vendor_cmd([0x05])
        self.assertEqual(r[1], 1)
        self.assertEqual(e.erased_sectors, [7])
        self.assertEqual(e.optcr_writes, 0)
        self.assertEqual(bytes(e.uc.mem_read(0x08000000, 128 * 1024)), boot_before)
        self.assertEqual(bytes(e.uc.mem_read(0x08020000, 128 * 1024)), app_before)

    def test_20_stack_headroom_and_no_magic_clobber(self):
        e = STM32F405Emu(FW_LIVE)
        # Paint stack + reserved bootloader magic area with canary before Reset_Handler
        e.uc.mem_write(0x20001000, b"\xa5" * (0x20020000 - 0x20001000))
        e.boot()
        e.usb_reset_and_enumerate()
        e.vendor_cmd([0x05])  # largest stack frame: flash_blob_t on stack
        e.vendor_cmd([0x04])  # scanner_calibrate_top acc/lo/hi arrays on stack
        e.set_key_adc(IDX_W, 2600 - 600)
        e.step_scans(10)

        # Reserved 16-byte bootloader magic region (0x2001FFF0..0x2001FFFF) untouched in normal op
        self.assertEqual(bytes(e.uc.mem_read(0x2001FFF0, 16)), b"\xa5" * 16)

        # Measure peak stack usage from top of stack (0x2001FFF0) downward
        sram = bytes(e.uc.mem_read(0x20001000, 0x2001FFF0 - 0x20001000))
        first_used = next(i for i, b in enumerate(sram) if b != 0xA5)
        peak_stack_bytes = len(sram) - first_used
        self.assertLess(peak_stack_bytes, 16 * 1024, f"Stack used {peak_stack_bytes} B")

    def test_21_bootmagic_esc_hold(self):
        # 1. Uncalibrated board: slight rest variance on ESC (-100 LSB) boots normally
        e_norm = STM32F405Emu(FW_LIVE, rest_adc=2550)
        e_norm.set_key_adc(0, 2450)
        e_norm.boot()
        self.assertFalse(e_norm.boot_jumped)

        # 2. Uncalibrated board: ESC held down (-800 LSB vs Row 0 neighbors) jumps straight to bootloader
        e_raw = STM32F405Emu(FW_LIVE, rest_adc=2550)
        e_raw.set_key_adc(0, 1750)
        e_raw.boot()
        self.assertTrue(e_raw.boot_jumped)
        self.assertEqual(e_raw._r32(0x2001FFFC), 0x96969696)
        self.assertEqual(e_raw._r32(SCB_VTOR_ADDR), 0x08000000)

        # 3. Calibrated board (Sector 7): calibrate ESC (normal polarity) + save, then cold-boot holding ESC
        e_cal = booted_emu(rest_adc=2500)
        e_cal.vendor_cmd([0x07, 1, 1])
        e_cal.set_key_adc(0, 2500 - 900)
        e_cal.step_scans(8)
        e_cal.set_key_adc(0, 2500)
        e_cal.step_scans(4)
        e_cal.vendor_cmd([0x07, 0, 0])
        self.assertEqual(e_cal.vendor_cmd([0x05])[1], 1)
        s7 = e_cal.get_sector7()

        # Reboot untouched -> must NOT jump
        e_ok = STM32F405Emu(FW_LIVE, sector7_data=s7, rest_adc=2500)
        e_ok.boot()
        self.assertFalse(e_ok.boot_jumped)

        # Reboot holding ESC past 65% of calibrated span -> jumps straight to bootloader
        e_hold = STM32F405Emu(FW_LIVE, sector7_data=s7, rest_adc=2500)
        e_hold.set_key_adc(0, 2500 - 700)
        e_hold.boot()
        self.assertTrue(e_hold.boot_jumped)
        self.assertEqual(e_hold._r32(0x2001FFFC), 0x96969696)


def write_badge_and_report(results, elapsed_s):
    total = len(results)
    passed = sum(1 for _, ok in results if ok)
    all_ok = passed == total and total > 0
    val = f"{passed}/{total} passing" if all_ok else f"{passed}/{total} failed"
    color = "#2ea043" if all_ok else "#d73a49"
    lw, rw = 88, 96
    w = lw + rw
    badge = (
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}" height="20" role="img" aria-label="unicorn tests: {val}">'
        f'<clipPath id="r"><rect width="{w}" height="20" rx="3" fill="#fff"/></clipPath>'
        f'<g clip-path="url(#r)">'
        f'<rect width="{lw}" height="20" fill="#24292f"/>'
        f'<rect x="{lw}" width="{rw}" height="20" fill="{color}"/>'
        f'</g>'
        f'<g fill="#fff" text-anchor="middle" font-family="Verdana,Geneva,DejaVu Sans,sans-serif" font-size="11">'
        f'<text x="{lw / 2:.1f}" y="14">unicorn tests</text>'
        f'<text x="{lw + rw / 2:.1f}" y="14">{val}</text>'
        f'</g></svg>\n'
    )
    out_dir = Path(__file__).resolve().parent
    (out_dir / "badge.svg").write_text(badge, encoding="utf-8")

    fw_raw = FW_LIVE.read_bytes()
    fw_sha = hashlib.sha256(fw_raw).hexdigest()[:12]
    cols = 2
    rows_n = (total + cols - 1) // cols
    row_h = 22
    pad_x, top_h, foot_h = 16, 44, 28
    col_w = 370
    rw_svg = pad_x * 2 + col_w * cols
    rh_svg = top_h + rows_n * row_h + foot_h

    lines = [
        f'<svg xmlns="http://www.w3.org/2000/svg" width="{rw_svg}" height="{rh_svg}" viewBox="0 0 {rw_svg} {rh_svg}">',
        f'<rect width="{rw_svg}" height="{rh_svg}" rx="6" fill="#0d1117" stroke="#30363d"/>',
        f'<g font-family="ui-monospace,SFMono-Regular,Menlo,Consolas,monospace" font-size="12">',
        f'<text x="{pad_x}" y="27" fill="#e6edf3" font-weight="600">mad60_open.raw.bin — Cortex-M4 Unicorn Suite</text>',
        f'<text x="{rw_svg - pad_x}" y="27" text-anchor="end" fill="{color}" font-weight="600">{val} ({elapsed_s:.2f}s)</text>',
        f'<line x1="{pad_x}" y1="36" x2="{rw_svg - pad_x}" y2="36" stroke="#21262d"/>',
    ]
    for i, (name, ok) in enumerate(results):
        col = i // rows_n
        row = i % rows_n
        x = pad_x + col * col_w
        y = top_h + 15 + row * row_h
        label = name.split("_", 2)[2] if name.startswith("test_") else name
        st_col = "#3fb950" if ok else "#f85149"
        st_txt = "PASS" if ok else "FAIL"
        lines.append(f'<text x="{x}" y="{y}" fill="{st_col}" font-weight="600">{st_txt}</text>')
        lines.append(f'<text x="{x + 42}" y="{y}" fill="#c9d1d9">{label}</text>')

    fy = rh_svg - 10
    lines.append(f'<line x1="{pad_x}" y1="{fy - 16}" x2="{rw_svg - pad_x}" y2="{fy - 16}" stroke="#21262d"/>')
    lines.append(
        f'<text x="{pad_x}" y="{fy}" fill="#8b949e" font-size="11">'
        f'binary: {len(fw_raw):,} B  sha256: {fw_sha}  cmd: python tests/test_firmware.py</text>'
    )
    lines.append("</g></svg>\n")
    (out_dir / "report.svg").write_text("\n".join(lines), encoding="utf-8")


if __name__ == "__main__":
    gen_badge = "--badge" in sys.argv
    argv = [a for a in sys.argv if a != "--badge"]
    t0 = time.perf_counter()
    res = unittest.main(argv=argv, verbosity=2, exit=False).result
    elapsed = time.perf_counter() - t0
    if gen_badge:
        bad = {t.id().split(".")[-1] for t, _ in res.failures + res.errors}
        names = sorted(m for m in dir(Mad60FirmwareTests) if m.startswith("test_"))
        write_badge_and_report([(n, n not in bad) for n in names], elapsed)
    sys.exit(0 if res.wasSuccessful() else 1)
