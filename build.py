#!/usr/bin/env python3
"""
Builds the true bare-metal C firmware for MADLIONS MAD60 HE Standard (STM32F405-compat).

Outputs:
  build/mad60_open_sandbox.bin  - Compiled with SANDBOX_DEFAULT=1 (zero USB keystrokes on boot)
  build/mad60_open.bin          - Compiled with SANDBOX_DEFAULT=0 (live 8000 Hz keyboard)
"""
import glob
import os
import struct
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / "tools"))
from flash import build_iap_file, parse_iap_file

# Locate arm-none-eabi-gcc (local .toolchain first, then PATH)
tc_bins = sorted(glob.glob(str(ROOT / ".toolchain" / "*" / "bin")))
BIN_DIR = Path(tc_bins[0]) if tc_bins else None

def tool(name: str) -> str:
    if BIN_DIR:
        p = BIN_DIR / f"arm-none-eabi-{name}.exe"
        if p.exists():
            return str(p)
    return f"arm-none-eabi-{name}"

SRCS = [
    "src/startup.c",
    "src/board.c",
    "src/usb_hs.c",
    "src/scanner.c",
    "src/flash_store.c",
    "src/main.c",
]

CFLAGS = [
    "-mcpu=cortex-m4",
    "-mthumb",
    "-mfpu=fpv4-sp-d16",
    "-mfloat-abi=hard",
    "-O3",
    "-flto",
    "-ffreestanding",
    "-fno-builtin",
    "-fno-tree-loop-distribute-patterns",
    "-fdata-sections",
    "-ffunction-sections",
    "-Wall",
    "-Wextra",
    "-Werror",
    "-Isrc",
]

LDFLAGS = [
    "-mcpu=cortex-m4",
    "-mthumb",
    "-mfpu=fpv4-sp-d16",
    "-mfloat-abi=hard",
    "-O3",
    "-flto",
    "-nostdlib",
    "-nostartfiles",
    "-Wl,--gc-sections",
    "-T", "src/linker.ld",
]


def build_variant(name: str, sandbox_default: int):
    out_dir = ROOT / "build" / f"obj_{name}"
    out_dir.mkdir(parents=True, exist_ok=True)
    objs = []
    for s in SRCS:
        obj = out_dir / (Path(s).stem + ".o")
        cmd = [tool("gcc")] + CFLAGS + [f"-DSANDBOX_DEFAULT={sandbox_default}", "-c", str(ROOT / s), "-o", str(obj)]
        subprocess.run(cmd, check=True, cwd=str(ROOT))
        objs.append(str(obj))

    elf = out_dir / f"{name}.elf"
    raw_bin = out_dir / f"{name}.raw.bin"
    subprocess.run([tool("gcc")] + objs + LDFLAGS + ["-o", str(elf)], check=True, cwd=str(ROOT))
    subprocess.run([tool("objcopy"), "-O", "binary", str(elf), str(raw_bin)], check=True, cwd=str(ROOT))
    subprocess.run([tool("size"), str(elf)], check=True, cwd=str(ROOT))

    fw = raw_bin.read_bytes()
    # Pad to 4-byte multiple
    if len(fw) % 4:
        fw += b"\xff" * (4 - (len(fw) % 4))

    # Sanity-check ARM Cortex-M4 vector table
    msp, reset_vec = struct.unpack_from("<II", fw, 0)
    otg_hs_vec = struct.unpack_from("<I", fw, (16 + 77) * 4)[0]
    assert msp == 0x2001FFF0, f"Unexpected MSP: 0x{msp:08x}"
    assert 0x08020000 < reset_vec < 0x08040000 and (reset_vec & 1) == 1, f"Bad Reset_Handler: 0x{reset_vec:08x}"
    assert 0x08020000 < otg_hs_vec < 0x08040000 and (otg_hs_vec & 1) == 1, f"Bad OTG_HS_IRQHandler: 0x{otg_hs_vec:08x}"

    iap = build_iap_file(fw, ver_maj=2, ver_min=0)
    info = parse_iap_file(iap)
    iap_path = ROOT / "build" / f"{name}.bin"
    iap_path.write_bytes(iap)
    print(f"OK -> {iap_path} ({len(fw)} B raw, chk=0x{info['checksum']:08x}, MSP=0x{msp:08x}, Reset=0x{reset_vec:08x}, OTG_HS=0x{otg_hs_vec:08x})\n")


def main():
    build_variant("mad60_open_sandbox", sandbox_default=1)
    build_variant("mad60_open", sandbox_default=0)


if __name__ == "__main__":
    main()
