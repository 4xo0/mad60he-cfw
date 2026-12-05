#!/usr/bin/env python3
"""
CLI flasher for MADLIONS MAD60 HE Standard (0x373B:0x1053 -> boot 0x373B:0x201F).

Implements the exact DuckBread sector-mode IAP protocol (0x08020000, 128 KB sectors,
2 KB pages, 54-byte chunks, byte-63 OR checksum).

Usage:
  python tools/flash.py stock/MAD60HE_V105.bin --verify-only
  python tools/flash.py build/mad60_cfw.bin
"""
import argparse
import struct
import sys
import time
import hid

APP_VID, APP_PID = 0x373B, 0x1053
BOOT_VID, BOOT_PID = 0x373B, 0x201F
APP_BASE = 0x08020000
PAGE_SIZE = 0x800
SECTOR_SIZE = 0x20000
CHUNK_SIZE = 0x36  # 54 bytes per HID packet


def parse_iap_file(raw: bytes):
    if len(raw) < 18:
        raise ValueError("File too small")
    app_vid, app_pid, boot_vid, boot_pid, ver_maj, ver_min, fw_len = struct.unpack_from(">HHHHBBI", raw, 0)
    if 18 + fw_len != len(raw):
        raise ValueError(f"Length mismatch: header says {fw_len} + 18 = {fw_len + 18}, file is {len(raw)}")
    fw = raw[14 : 14 + fw_len]
    stored_sum = struct.unpack_from(">I", raw, 14 + fw_len)[0]
    calc_sum = (0x55555555 - (sum(fw) & 0xFFFFFFFF)) & 0xFFFFFFFF
    if stored_sum != calc_sum:
        raise ValueError(f"Checksum mismatch: stored=0x{stored_sum:08x}, calc=0x{calc_sum:08x}")
    return {
        "app_vid": app_vid,
        "app_pid": app_pid,
        "boot_vid": boot_vid,
        "boot_pid": boot_pid,
        "version": f"{ver_maj:x}.{ver_min:02x}",
        "fw": fw,
        "checksum": stored_sum,
    }


def build_iap_file(fw: bytes, ver_maj=1, ver_min=5) -> bytes:
    chk = (0x55555555 - (sum(fw) & 0xFFFFFFFF)) & 0xFFFFFFFF
    hdr = struct.pack(">HHHHBBI", APP_VID, APP_PID, BOOT_VID, BOOT_PID, ver_maj, ver_min, len(fw))
    return hdr + fw + struct.pack(">I", chk)


def make_iap_pkt(payload: bytes) -> bytes:
    assert len(payload) <= 63
    buf = bytearray(64)
    buf[: len(payload)] = payload
    or_val = 0
    for b in buf[:63]:
        or_val |= b
    buf[63] = or_val
    return bytes(buf)


def find_hid_path(vid, pid, usage_page, usage):
    for d in hid.enumerate(vid, pid):
        if d.get("usage_page") == usage_page and d.get("usage") == usage:
            return d["path"]
    return None


def reboot_to_bootloader():
    path = find_hid_path(APP_VID, APP_PID, 0xFF60, 0x61)
    if not path:
        return False
    dev = hid.device()
    dev.open_path(path)
    try:
        pkt = bytearray(33)
        pkt[0] = 0x00
        # NOTE: [0x96, 0x96, 0x96, 0x96] wipes EEPROM (FUN_080280ec + FUN_08024614)!
        # [0x96, 0x96, 0x00, 0x96] jumps cleanly to bootloader WITHOUT wiping calibration.
        pkt[1:5] = bytes([0x96, 0x96, 0x00, 0x96])
        dev.write(bytes(pkt))
    finally:
        dev.close()
    return True


def wait_for_bootloader(timeout=10.0):
    t0 = time.monotonic()
    while time.monotonic() - t0 < timeout:
        p = find_hid_path(BOOT_VID, BOOT_PID, 0x00FF, 0x0001)
        if p:
            return p
        time.sleep(0.15)
    return None


def xfer(dev, payload: bytes, timeout_ms=2000) -> bytes:
    pkt = make_iap_pkt(payload)
    dev.write(b"\x00" + pkt)
    rep = dev.read(64, timeout_ms)
    if not rep:
        raise RuntimeError(f"Timeout waiting for bootloader reply to cmd 0x{payload[1]:02x}")
    return bytes(rep), pkt


def flash(info):
    fw = info["fw"]
    if info["app_vid"] != APP_VID or info["app_pid"] != APP_PID:
        raise ValueError(f"Wrong target VID:PID {info['app_vid']:04x}:{info['app_pid']:04x} (expected {APP_VID:04x}:{APP_PID:04x})")

    boot_path = find_hid_path(BOOT_VID, BOOT_PID, 0x00FF, 0x0001)
    if not boot_path:
        print("Keyboard in app mode, jumping to bootloader...")
        if not reboot_to_bootloader():
            raise RuntimeError("MAD60 HE not found in app mode or bootloader mode (hold ESC on plug-in for recovery).")
        boot_path = wait_for_bootloader(10.0)
        if not boot_path:
            raise RuntimeError("Timed out waiting for 0x373B:0x201F bootloader.")

    print("Connected to MAD60 bootloader (373B:201F).")
    dev = hid.device()
    dev.open_path(boot_path)
    try:
        pages = (len(fw) + PAGE_SIZE - 1) // PAGE_SIZE
        sectors = (len(fw) + SECTOR_SIZE - 1) // SECTOR_SIZE

        print(f"Init: {len(fw)} bytes ({pages} pages, {sectors} sectors) @ 0x{APP_BASE:08x}...")
        xfer(dev, bytes([0xAA, 0x01]) + struct.pack(">II", pages, APP_BASE))

        print(f"Erasing {sectors} sector(s)...")
        xfer(dev, bytes([0xAA, 0x02]) + struct.pack(">II", sectors, APP_BASE), timeout_ms=5000)
        time.sleep(0.35 * sectors)

        offset = 0
        total_chunks = 0
        for p in range(pages):
            page = fw[p * PAGE_SIZE : (p + 1) * PAGE_SIZE]
            nchunks = (len(page) + CHUNK_SIZE - 1) // CHUNK_SIZE
            for ci in range(nchunks):
                chunk = page[ci * CHUNK_SIZE : (ci + 1) * CHUNK_SIZE]
                is_last = 1 if ci == nchunks - 1 else 0
                addr = APP_BASE + offset
                offset += len(chunk)
                payload = bytes([0xAA, 0x03]) + struct.pack(">IBBB", addr, ci, len(chunk), is_last) + chunk
                rep, sent = xfer(dev, payload)
                if rep[-1] != sent[-1]:
                    raise RuntimeError(f"Write verify mismatch at 0x{addr:08x}: sent_or=0x{sent[-1]:02x} rep_or=0x{rep[-1]:02x}")
                total_chunks += 1
            if (p + 1) % 8 == 0 or p == pages - 1:
                print(f"  Written {offset}/{len(fw)} bytes ({100 * offset // len(fw)}%)")

        print(f"Flashed {total_chunks} chunks OK. Rebooting into app...")
        try:
            xfer(dev, bytes([0xAA, 0x96]), timeout_ms=500)
        except RuntimeError:
            pass
    finally:
        dev.close()

    t0 = time.monotonic()
    while time.monotonic() - t0 < 8.0:
        if find_hid_path(APP_VID, APP_PID, 0xFF60, 0x61):
            print("Done, keyboard is back in app mode (373B:1053).")
            return
        time.sleep(0.15)
    print("Warning: keyboard did not re-enumerate in app mode within 8s (hold ESC on replug to recover).")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("firmware", help="Path to .bin firmware file")
    ap.add_argument("--verify-only", action="store_true", help="Parse and verify header/checksum without flashing")
    args = ap.parse_args()

    raw = open(args.firmware, "rb").read()
    info = parse_iap_file(raw)
    print(f"Verified {args.firmware}: app={info['app_vid']:04x}:{info['app_pid']:04x} boot={info['boot_vid']:04x}:{info['boot_pid']:04x} v{info['version']} len={len(info['fw'])} chk=0x{info['checksum']:08x}")
    if args.verify_only:
        return
    flash(info)


if __name__ == "__main__":
    main()
