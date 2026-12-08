import random
import struct
from collections import deque
from pathlib import Path

from unicorn import (
    UC_ARCH_ARM,
    UC_HOOK_CODE,
    UC_HOOK_MEM_READ,
    UC_HOOK_MEM_WRITE,
    UC_MODE_MCLASS,
    UC_MODE_THUMB,
    UC_PROT_ALL,
    Uc,
)
from unicorn.arm_const import (
    UC_CPU_ARM_CORTEX_M4,
    UC_ARM_REG_LR,
    UC_ARM_REG_MSP,
    UC_ARM_REG_PC,
    UC_ARM_REG_R0,
    UC_ARM_REG_R1,
    UC_ARM_REG_R2,
    UC_ARM_REG_R3,
    UC_ARM_REG_R4,
    UC_ARM_REG_R5,
    UC_ARM_REG_R6,
    UC_ARM_REG_R7,
    UC_ARM_REG_R8,
    UC_ARM_REG_R9,
    UC_ARM_REG_R10,
    UC_ARM_REG_R11,
    UC_ARM_REG_R12,
    UC_ARM_REG_SP,
    UC_ARM_REG_XPSR,
)

FLASH_BASE = 0x08000000
FLASH_SIZE = 512 * 1024
APP_BASE = 0x08020000
CFG_BASE = 0x08060000
CFG_SIZE = 128 * 1024

CCM_BASE = 0x10000000
CCM_SIZE = 64 * 1024

OTP_BASE = 0x1FFF7000
OTP_SIZE = 0x1000

SRAM_BASE = 0x20000000
SRAM_SIZE = 128 * 1024

PERIPH_BASE = 0x40000000
PERIPH_SIZE = 0x00080000

PPB_BASE = 0xE0000000
PPB_SIZE = 0x00100000

BOOT_ENTRY = 0x08000200
IRQ_RET_ADDR = 0x08000100

RCC_BASE = 0x40023800
FLASH_REG_BASE = 0x40023C00
TIM1_BASE = 0x40010000
ADC1_BASE = 0x40012000
DMA2_BASE = 0x40026400
USB_BASE = 0x40040000
DWT_CYCCNT_ADDR = 0xE0001004
SCB_VTOR_ADDR = 0xE000ED08

MATRIX_ROWS = 5
MATRIX_COLS = 14
ADC_DMA_LEN = 6
ADC_RING_LEN = MATRIX_COLS * ADC_DMA_LEN

SAVE_REGS = (
    UC_ARM_REG_R0, UC_ARM_REG_R1, UC_ARM_REG_R2, UC_ARM_REG_R3,
    UC_ARM_REG_R4, UC_ARM_REG_R5, UC_ARM_REG_R6, UC_ARM_REG_R7,
    UC_ARM_REG_R8, UC_ARM_REG_R9, UC_ARM_REG_R10, UC_ARM_REG_R11,
    UC_ARM_REG_R12, UC_ARM_REG_LR, UC_ARM_REG_SP, UC_ARM_REG_PC,
    UC_ARM_REG_XPSR,
)


class STM32F405Emu:
    def __init__(self, fw_path, sector7_data=None, rest_adc=2600, noise_amp=0, seed=42):
        self.fw_path = Path(fw_path)
        self.fw_bytes = self.fw_path.read_bytes()
        self.rng = random.Random(seed)
        self.noise_amp = noise_amp
        self.adc_matrix = [[rest_adc for _ in range(MATRIX_COLS)] for _ in range(MATRIX_ROWS)]

        self.uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        self.uc.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)

        self.uc.mem_map(FLASH_BASE, FLASH_SIZE, UC_PROT_ALL)
        self.uc.mem_map(CCM_BASE, CCM_SIZE, UC_PROT_ALL)
        self.uc.mem_map(OTP_BASE, OTP_SIZE, UC_PROT_ALL)
        self.uc.mem_map(SRAM_BASE, SRAM_SIZE, UC_PROT_ALL)
        self.uc.mem_map(PERIPH_BASE, PERIPH_SIZE, UC_PROT_ALL)
        self.uc.mem_map(PPB_BASE, PPB_SIZE, UC_PROT_ALL)

        self.uc.mem_write(FLASH_BASE, b"\xff" * FLASH_SIZE)
        self.uc.mem_write(FLASH_BASE, struct.pack("<II", 0x2001F000, BOOT_ENTRY | 1))
        self.uc.mem_write(IRQ_RET_ADDR, b"\x00\xbf\x00\xbf")
        self.uc.mem_write(BOOT_ENTRY, b"\x00\xbf\x00\xbf")
        self.uc.mem_write(APP_BASE, self.fw_bytes)

        self.sector7 = bytearray(b"\xff" * CFG_SIZE if sector7_data is None else sector7_data)
        assert len(self.sector7) == CFG_SIZE
        self.uc.mem_write(CFG_BASE, bytes(self.sector7))

        # Factory OTP: 512 KB flash, VREFINT_CAL=1500, TS1=940, TS2=1260
        self.uc.mem_write(0x1FFF7A22, struct.pack("<H", 512))
        self.uc.mem_write(0x1FFF7A2A, struct.pack("<HHH", 1500, 940, 1260))

        self.msp, self.reset_vec, _, self.fault_vec = struct.unpack_from("<IIII", self.fw_bytes, 0)
        self.default_vec = struct.unpack_from("<I", self.fw_bytes, 11 * 4)[0]
        self.otg_hs_vec = struct.unpack_from("<I", self.fw_bytes, (16 + 77) * 4)[0]

        self.rcc_cr = 0x00000083
        self.rcc_cfgr = 0x00000000

        self.cyccnt = 0
        self.scan_cols_done = 0
        self.ndtr_reads = 0
        self.vref_adc = 1500
        self.temp_adc = 980

        self.flash_key_step = 0
        self.flash_cr = 1 << 31
        self.flash_erases = 0
        self.flash_writes = 0
        self.erased_sectors = []
        self.optcr_writes = 0
        self._sector7_dirty = False

        self.gintsts = 0
        self.diepint = {0: 0, 1: 0, 2: 0}
        self.doepint = {0: 0, 1: 0, 2: 0}
        self.usb_rx_queue = deque()
        self.usb_rx_words = deque()
        self.usb_ep_tx = {0: [], 1: [], 2: []}
        self._tx_buf = {0: bytearray(), 1: bytearray(), 2: bytearray()}
        self._tx_want = {0: 0, 1: 0, 2: 0}

        self.boot_jumped = False
        self.faulted = None

        self._install_hooks()
        self._reset_cpu()

    def _r32(self, addr):
        return struct.unpack("<I", self.uc.mem_read(addr, 4))[0]

    def _w32(self, addr, val):
        self.uc.mem_write(addr, struct.pack("<I", val & 0xFFFFFFFF))

    def _reset_cpu(self):
        self.uc.reg_write(UC_ARM_REG_MSP, self.msp)
        self.uc.reg_write(UC_ARM_REG_SP, self.msp)
        self.uc.reg_write(UC_ARM_REG_PC, self.reset_vec)
        self.uc.reg_write(UC_ARM_REG_LR, 0xFFFFFFFF)
        self.uc.reg_write(UC_ARM_REG_XPSR, 0x01000000)

    def _install_hooks(self):
        self.uc.hook_add(UC_HOOK_MEM_READ, self._on_rcc_read, begin=RCC_BASE, end=RCC_BASE + 0x10)
        self.uc.hook_add(UC_HOOK_MEM_WRITE, self._on_rcc_write, begin=RCC_BASE, end=RCC_BASE + 0x10)
        self.uc.hook_add(UC_HOOK_MEM_READ, self._on_flash_reg_read, begin=FLASH_REG_BASE, end=FLASH_REG_BASE + 0x18)
        self.uc.hook_add(UC_HOOK_MEM_WRITE, self._on_flash_reg_write, begin=FLASH_REG_BASE, end=FLASH_REG_BASE + 0x18)
        self.uc.hook_add(UC_HOOK_MEM_WRITE, self._on_protected_flash_write, begin=FLASH_BASE, end=CFG_BASE - 1)
        self.uc.hook_add(UC_HOOK_MEM_WRITE, self._on_cfg_flash_write, begin=CFG_BASE, end=CFG_BASE + CFG_SIZE - 1)
        self.uc.hook_add(UC_HOOK_MEM_WRITE, self._on_adc_write, begin=ADC1_BASE, end=ADC1_BASE + 0x10)
        self.uc.hook_add(UC_HOOK_MEM_READ, self._on_dma_read, begin=DMA2_BASE + 0x14, end=DMA2_BASE + 0x17)
        self.uc.hook_add(UC_HOOK_MEM_READ, self._on_dwt_read, begin=DWT_CYCCNT_ADDR, end=DWT_CYCCNT_ADDR + 3)
        self.uc.hook_add(UC_HOOK_MEM_WRITE, self._on_dwt_write, begin=DWT_CYCCNT_ADDR, end=DWT_CYCCNT_ADDR + 3)
        self.uc.hook_add(UC_HOOK_MEM_READ, self._on_usb_read, begin=USB_BASE, end=USB_BASE + 0x4000)
        self.uc.hook_add(UC_HOOK_MEM_WRITE, self._on_usb_write, begin=USB_BASE, end=USB_BASE + 0x4000)

        self.uc.hook_add(UC_HOOK_CODE, self._on_boot_entry, begin=BOOT_ENTRY, end=BOOT_ENTRY + 2)
        self.uc.hook_add(UC_HOOK_CODE, self._on_fault, begin=self.fault_vec & ~1, end=(self.fault_vec & ~1) + 2)
        self.uc.hook_add(UC_HOOK_CODE, self._on_fault, begin=self.default_vec & ~1, end=(self.default_vec & ~1) + 2)

    def _on_boot_entry(self, uc, addr, size, user_data):
        self.boot_jumped = True
        uc.emu_stop()

    def _on_fault(self, uc, addr, size, user_data):
        self.faulted = (addr, uc.reg_read(UC_ARM_REG_LR))
        uc.emu_stop()

    def _on_rcc_read(self, uc, access, addr, size, value, user_data):
        off = addr - RCC_BASE
        if off == 0x00:
            self._w32(addr, self.rcc_cr)
        elif off == 0x08:
            self._w32(addr, self.rcc_cfgr)

    def _on_rcc_write(self, uc, access, addr, size, value, user_data):
        off = addr - RCC_BASE
        if off == 0x00:
            v = value
            if v & (1 << 0):
                v |= (1 << 1)
            if v & (1 << 16):
                v |= (1 << 17)
            if v & (1 << 24):
                v |= (1 << 25)
            else:
                v &= ~(1 << 25)
            self.rcc_cr = v
        elif off == 0x08:
            sw = value & 0x3
            self.rcc_cfgr = (value & ~0xC) | (sw << 2)

    def _on_flash_reg_read(self, uc, access, addr, size, value, user_data):
        off = addr - FLASH_REG_BASE
        if off == 0x0C:  # SR (never busy)
            self._w32(addr, 0)
        elif off == 0x10:  # CR
            self._w32(addr, self.flash_cr)

    def _on_flash_reg_write(self, uc, access, addr, size, value, user_data):
        off = addr - FLASH_REG_BASE
        if off == 0x04:  # KEYR
            if value == 0x45670123:
                self.flash_key_step = 1
            elif value == 0xCDEF89AB and self.flash_key_step == 1:
                self.flash_cr &= ~(1 << 31)
                self.flash_key_step = 0
            else:
                self.flash_key_step = 0
        elif off == 0x10:  # CR
            locked = bool(self.flash_cr & (1 << 31))
            if locked:
                self.flash_cr = (1 << 31)
                return
            if (value & (1 << 1)) and (value & (1 << 16)):
                snb = (value >> 3) & 0xF
                self.erased_sectors.append(snb)
                if snb != 7:
                    raise RuntimeError(f"Forbidden flash sector erase: SNB={snb}")
                self.sector7[:] = b"\xff" * CFG_SIZE
                uc.mem_write(CFG_BASE, bytes(self.sector7))
                self.flash_erases += 1
                self._sector7_dirty = False
                value &= ~(1 << 16)
            if self._sector7_dirty and not (value & 1):
                uc.mem_write(CFG_BASE, bytes(self.sector7))
                self._sector7_dirty = False
            self.flash_cr = value
        elif off == 0x14:  # OPTCR
            self.optcr_writes += 1
            raise RuntimeError(f"Forbidden write to FLASH->OPTCR (0x{value:08x})")

    def _on_protected_flash_write(self, uc, access, addr, size, value, user_data):
        raise RuntimeError(f"Forbidden write to protected flash 0x{addr:08x} (val=0x{value:08x})")

    def _on_cfg_flash_write(self, uc, access, addr, size, value, user_data):
        if (self.flash_cr & (1 << 31)) or not (self.flash_cr & 1):
            raise RuntimeError(f"Flash write to 0x{addr:08x} while locked/PG=0 (CR=0x{self.flash_cr:08x})")
        off = addr - CFG_BASE
        old = struct.unpack_from("<I", self.sector7, off)[0]
        struct.pack_into("<I", self.sector7, off, old & (value & 0xFFFFFFFF))
        self.flash_writes += 1
        self._sector7_dirty = True

    def _on_adc_write(self, uc, access, addr, size, value, user_data):
        if addr == ADC1_BASE + 0x08 and (value & (1 << 30)):
            ch = self._r32(ADC1_BASE + 0x34) & 0x1F
            dr = self.vref_adc if ch == 17 else (self.temp_adc if ch == 16 else 2048)
            self._w32(ADC1_BASE + 0x4C, dr)
            self._w32(ADC1_BASE + 0x00, 1 << 1)

    def _sample_adc(self, r, c):
        v = self.adc_matrix[r][c]
        if self.noise_amp:
            v += self.rng.randint(-self.noise_amp, self.noise_amp)
        return max(0, min(4095, v))

    def _advance_dma_col(self):
        ndtr0 = self._r32(DMA2_BASE + 0x14)
        if ndtr0 == 0 or ndtr0 > ADC_RING_LEN:
            ndtr0 = ADC_RING_LEN
        col = (ADC_RING_LEN - ndtr0) // ADC_DMA_LEN
        if col >= MATRIX_COLS:
            col = 0
        m0ar = self._r32(DMA2_BASE + 0x1C)
        slots = (
            self._sample_adc(4, col),
            self._sample_adc(1, col),
            self._sample_adc(2, col),
            self._sample_adc(0, col),
            self._sample_adc(3, col),
            self._sample_adc(2, col),
        )
        self.uc.mem_write(m0ar + col * ADC_DMA_LEN * 2, struct.pack("<6H", *slots))

        next_ndtr0 = ndtr0 - ADC_DMA_LEN
        if next_ndtr0 <= 0:
            next_ndtr0 = ADC_RING_LEN
        self._w32(DMA2_BASE + 0x14, next_ndtr0)

        ndtr5 = self._r32(DMA2_BASE + 0x10 + 5 * 0x18 + 0x04)
        next_ndtr5 = ndtr5 - 1 if ndtr5 > 1 else MATRIX_COLS
        self._w32(DMA2_BASE + 0x10 + 5 * 0x18 + 0x04, next_ndtr5)

        period = (self._r32(TIM1_BASE + 0x2C) & 0xFFFF) + 1
        if period < 100:
            period = 500
        self.cyccnt = (self.cyccnt + period) & 0xFFFFFFFF
        self.scan_cols_done += 1

    def _on_dma_read(self, uc, access, addr, size, value, user_data):
        if not (self._r32(TIM1_BASE + 0x00) & 1) or not (self._r32(DMA2_BASE + 0x10) & 1):
            return
        self.ndtr_reads += 1
        if self.ndtr_reads >= 2:
            self.ndtr_reads = 0
            self._advance_dma_col()

    def _on_dwt_read(self, uc, access, addr, size, value, user_data):
        self.cyccnt = (self.cyccnt + 200) & 0xFFFFFFFF
        self._w32(DWT_CYCCNT_ADDR, self.cyccnt)

    def _on_dwt_write(self, uc, access, addr, size, value, user_data):
        self.cyccnt = value & 0xFFFFFFFF

    def _on_usb_read(self, uc, access, addr, size, value, user_data):
        off = addr - USB_BASE
        if off == 0x010:
            self._w32(addr, 1 << 31)
        elif off == 0x014:
            self._w32(addr, self.gintsts)
        elif off == 0x020:
            if self.usb_rx_queue:
                ep, pktsts, data = self.usb_rx_queue.popleft()
                st = (ep & 0xF) | ((len(data) & 0x7FF) << 4) | ((pktsts & 0xF) << 17)
                self._w32(addr, st)
                padded = data + b"\x00" * ((4 - len(data) % 4) % 4)
                for i in range(0, len(padded), 4):
                    self.usb_rx_words.append(struct.unpack_from("<I", padded, i)[0])
                if not self.usb_rx_queue:
                    self.gintsts &= ~(1 << 4)
        elif off in (0x908, 0x928, 0x948):
            ep = (off - 0x908) // 0x20
            self._w32(addr, self.diepint[ep])
        elif off in (0xB08, 0xB28, 0xB48):
            ep = (off - 0xB08) // 0x20
            self._w32(addr, self.doepint[ep])
        elif off == 0x1000:
            w = self.usb_rx_words.popleft() if self.usb_rx_words else 0
            self._w32(addr, w)

    def _on_usb_write(self, uc, access, addr, size, value, user_data):
        off = addr - USB_BASE
        if off == 0x014:
            self.gintsts &= ~value
        elif off in (0x908, 0x928, 0x948):
            ep = (off - 0x908) // 0x20
            self.diepint[ep] &= ~value
        elif off in (0xB08, 0xB28, 0xB48):
            ep = (off - 0xB08) // 0x20
            self.doepint[ep] &= ~value
        elif off in (0x910, 0x930, 0x950):
            ep = (off - 0x910) // 0x20
            xfrsiz = value & 0x7FFFF
            self._tx_want[ep] = xfrsiz
            self._tx_buf[ep] = bytearray()
            if xfrsiz == 0 and (value & (1 << 19)):
                self.usb_ep_tx[ep].append(b"")
        elif off in (0x1000, 0x2000, 0x3000):
            ep = (off - 0x1000) // 0x1000
            self._tx_buf[ep].extend(struct.pack("<I", value & 0xFFFFFFFF))
            want = self._tx_want[ep]
            if len(self._tx_buf[ep]) >= want:
                self.usb_ep_tx[ep].append(bytes(self._tx_buf[ep][:want]))
                self._tx_buf[ep] = bytearray()
                self._tx_want[ep] = 0

    def run_irq(self):
        saved = {r: self.uc.reg_read(r) for r in SAVE_REGS}
        self.uc.reg_write(UC_ARM_REG_LR, IRQ_RET_ADDR | 1)
        self.uc.reg_write(UC_ARM_REG_PC, self.otg_hs_vec)
        self.uc.emu_start(self.otg_hs_vec, IRQ_RET_ADDR, count=80_000)
        if self.faulted:
            raise AssertionError(f"CPU fault during OTG_HS_IRQHandler: pc=0x{self.faulted[0]:08x} lr=0x{self.faulted[1]:08x}")
        for r, v in saved.items():
            self.uc.reg_write(r, v)

    def boot(self, max_insns=15_000_000):
        target_cols = 160 * MATRIX_COLS + 14
        while self.scan_cols_done < target_cols:
            pc = self.uc.reg_read(UC_ARM_REG_PC)
            self.uc.emu_start(pc | 1, 0, count=250_000)
            if self.faulted:
                raise AssertionError(f"CPU fault during boot: pc=0x{self.faulted[0]:08x} lr=0x{self.faulted[1]:08x}")
            if self.boot_jumped:
                return
            max_insns -= 250_000
            if max_insns <= 0:
                raise TimeoutError(f"Boot did not finish (cols={self.scan_cols_done}, pc=0x{pc:08x})")

    def step_scans(self, n_scans=1, auto_xfrc_ep1=True):
        target = self.scan_cols_done + n_scans * MATRIX_COLS
        budget = max(300_000, n_scans * 100_000)
        while self.scan_cols_done < target:
            pc = self.uc.reg_read(UC_ARM_REG_PC)
            chunk = min(6000, budget)
            self.uc.emu_start(pc | 1, 0, count=chunk)
            if self.faulted:
                raise AssertionError(f"CPU fault: pc=0x{self.faulted[0]:08x} lr=0x{self.faulted[1]:08x}")
            if self.boot_jumped:
                return
            if auto_xfrc_ep1 and self.usb_ep_tx[1]:
                self.usb_ep_in_xfrc(1)
            budget -= chunk
            if budget <= 0:
                raise TimeoutError(f"step_scans stalled at cols={self.scan_cols_done}/{target}, pc=0x{pc:08x}")

    def usb_reset_and_enumerate(self):
        self.gintsts |= (1 << 12) | (1 << 13)
        self.run_irq()
        self.usb_setup(0x00, 0x05, 7, 0, 0)
        self.usb_setup(0x00, 0x09, 1, 0, 0)
        self.usb_ep_tx[0].clear()
        self.usb_ep_tx[1].clear()
        self.usb_ep_tx[2].clear()

    def usb_setup(self, bm_req, b_req, w_val, w_idx, w_len):
        pkt = struct.pack("<BBHHH", bm_req, b_req, w_val, w_idx, w_len)
        self.usb_ep_tx[0].clear()
        self.usb_rx_queue.append((0, 6, pkt))
        self.gintsts |= (1 << 4) | (1 << 19)
        self._w32(USB_BASE + 0x818, 1 << 16)
        self.doepint[0] |= (1 << 3)
        self.run_irq()
        for _ in range(4):
            if self.usb_ep_tx[0] and len(self.usb_ep_tx[0][-1]) == 64:
                self.usb_ep_in_xfrc(0)
            else:
                break
        return b"".join(self.usb_ep_tx[0])

    def usb_ep_in_xfrc(self, ep):
        self.gintsts |= (1 << 18)
        self._w32(USB_BASE + 0x818, 1 << ep)
        self.diepint[ep] |= (1 << 0)
        self.run_irq()

    def usb_sof(self, tim1_cnt=None):
        if tim1_cnt is not None:
            self._w32(TIM1_BASE + 0x24, tim1_cnt)
        self.gintsts |= (1 << 3)
        self.run_irq()

    def vendor_cmd(self, payload, expect_reply=True, max_scans=220):
        pkt = bytes(payload) + b"\x00" * (32 - len(payload))
        self.usb_ep_tx[2].clear()
        self.usb_rx_queue.append((2, 2, pkt))
        self.gintsts |= (1 << 4) | (1 << 19)
        self._w32(USB_BASE + 0x818, 1 << 18)
        self.doepint[2] |= (1 << 0)
        self.run_irq()

        for _ in range(max_scans):
            self.step_scans(1)
            if self.boot_jumped:
                return None
            if self.usb_ep_tx[2]:
                rep = self.usb_ep_tx[2].pop(0)
                self.usb_ep_in_xfrc(2)
                return rep
        if not expect_reply:
            return None
        raise TimeoutError(f"No vendor reply for cmd 0x{payload[0]:02x}")

    def set_key_adc(self, idx, val):
        self.adc_matrix[idx // MATRIX_COLS][idx % MATRIX_COLS] = val

    def get_sector7(self):
        return bytes(self.sector7)

    def drain_nkro(self):
        reps = list(self.usb_ep_tx[1])
        self.usb_ep_tx[1].clear()
        return reps


def nkro_keys(report):
    out = set()
    mods = report[0]
    for b in range(8):
        if mods & (1 << b):
            out.add(0xE0 + b)
    for byte_i in range(1, 16):
        v = report[byte_i]
        if v:
            base = (byte_i - 1) * 8
            for b in range(8):
                if v & (1 << b):
                    out.add(base + b)
    return out
