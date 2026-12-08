#!/usr/bin/env python3
"""
Live telemetry, calibration, flash-save, and tuning CLI for MAD60 HE Open CFW v2.1.

Usage:
  python tools/scope.py info
  python tools/scope.py dump
  python tools/scope.py noise [key_idx] [samples]
  python tools/scope.py set --act 1.50 --rt-press 0.15 --rt-rel 0.15 --curve 0 --settle 2 --smp 1
  python tools/scope.py key <idx> --act 0.20 --rt-press 0.10 --rt-rel 0.10
  python tools/scope.py cal
  python tools/scope.py fullcal [seconds]
  python tools/scope.py save
"""
import argparse
import struct
import time
import hid

VID, PID = 0x373B, 0x1053


def open_vendor():
    for d in hid.enumerate(VID, PID):
        if d.get("usage_page") == 0xFF60 and d.get("usage") == 0x61:
            dev = hid.device()
            dev.open_path(d["path"])
            return dev
    raise RuntimeError("MAD60 HE Open CFW vendor HID (373B:1053 0xFF60/0x61) not found.")


def xfer(dev, payload: bytes, timeout_ms=500) -> bytes:
    buf = bytearray(33)
    buf[1 : 1 + len(payload)] = payload
    dev.write(bytes(buf))
    rep = dev.read(32, timeout_ms)
    if not rep:
        raise RuntimeError("Timeout waiting for vendor HID reply")
    return bytes(rep)


def cmd_info(dev):
    r = xfer(dev, bytes([0x01]))
    magic = r[1:4].decode("ascii", errors="replace")
    act = struct.unpack_from("<H", r, 8)[0]
    flash_kb, scan_hz = struct.unpack_from("<HH", r, 16)
    vdda_mv, temp_c10 = struct.unpack_from("<Hh", r, 26)
    curve = "HallLUT" if r[20] == 0 else "Linear"
    smp_map = {0: "3cyc", 1: "15cyc", 2: "28cyc", 3: "56cyc"}
    env_str = f" | VDDA={vdda_mv/1000:.2f}V MCU={temp_c10/10:.1f}C" if vdda_mv > 1000 else ""
    print(
        f"FW: {magic} v{r[4]}.{r[5]:02d} | Flash={flash_kb} KB (saved={r[23]}) | Scan={scan_hz} Hz (settle={r[21]}us, smp={smp_map.get(r[22], r[22])}){env_str}\n"
        f"  sandbox={r[6]}  rt={r[7]}  actuation={act*0.01:.2f}mm  "
        f"rt_press={r[10]*0.01:.2f}mm  rt_rel={r[11]*0.01:.2f}mm  "
        f"rt_cont={r[12]}  socd_ad={r[13]}  snap_rt={r[30]}  ema={r[14]}  top_dz={r[15]*0.01:.2f}mm  curve={curve}  chatter={r[25]*0.5:.1f}ms"
    )
    return r


def cmd_dump(dev):
    max_tr = 0.0
    pressed_cnt = 0
    for start in range(0, 70, 6):
        cnt = min(6, 70 - start)
        r = xfer(dev, bytes([0x02, start, cnt]))
        parts = []
        for i in range(cnt):
            o = 2 + i * 5
            adc, tr, pr = struct.unpack_from("<HHB", r, o)
            tr_mm = tr * 0.01
            if tr_mm > max_tr:
                max_tr = tr_mm
            pressed_cnt += pr
            parts.append(f"{start+i:2d}:{adc:4d}/{tr_mm:.2f}{'*' if pr else ' '}")
        print("  ".join(parts))
    print(f"MAX TRAVEL: {max_tr:.2f} mm | PRESSED KEYS: {pressed_cnt}")


def cmd_noise(dev, key_idx: int, n: int):
    vals = []
    trs = []
    t0 = time.perf_counter()
    for _ in range(n):
        r = xfer(dev, bytes([0x02, key_idx, 1]))
        adc, tr, _ = struct.unpack_from("<HHB", r, 2)
        vals.append(adc)
        trs.append(tr * 0.01)
    dt = (time.perf_counter() - t0) * 1000
    mean = sum(vals) / len(vals)
    var = sum((x - mean) ** 2 for x in vals) / len(vals)
    std = var ** 0.5
    p2p = max(vals) - min(vals)
    print(
        f"Key {key_idx} ({n} samples in {dt:.1f} ms, {dt/n:.2f} ms/req):\n"
        f"  raw_adc: mean={mean:.1f} std={std:.2f} p2p={p2p} (min={min(vals)}, max={max(vals)})\n"
        f"  travel:  min={min(trs):.2f} mm max={max(trs):.2f} mm"
    )


def cmd_perf(dev):
    r = xfer(dev, bytes([0x0E]))
    if r[0] != 0x0E:
        print("Perf command (0x0E) not supported by this firmware.")
        return r
    sof_locked = r[1]
    scan_hz, sof_hz, ph_err, cyc_avg, cyc_max, nom_per, rest_dev_q4 = struct.unpack_from("<HHhHHHH", r, 2)
    overruns, ep1_tx, ep1_ch = struct.unpack_from("<III", r, 16)
    in_off_cyc, in_off_valid, pipe24 = struct.unpack_from("<HBB", r, 28)
    cpu_pct = (100.0 * cyc_avg / nom_per) if nom_per else 0.0
    peak_pct = (100.0 * cyc_max / nom_per) if nom_per else 0.0
    in_str = f"{in_off_cyc} cyc ({in_off_cyc/168.0:.1f} us)" if in_off_valid else "unmeasured"
    mode_str = "PIPELINED-24K" if pipe24 else "STD"
    print(
        f"PERF [{mode_str}] | Scan={scan_hz} Hz | USB_SOF={sof_hz} Hz (locked={sof_locked}, phase_err={ph_err:+d} cyc / {ph_err/168.0:+.2f} us)\n"
        f"     | Col CPU: avg={cyc_avg}/{nom_per} cyc ({cpu_pct:.1f}%), peak={cyc_max}/{nom_per} cyc ({peak_pct:.1f}%)\n"
        f"     | DMA overruns={overruns} | Max rest dev={rest_dev_q4/16.0:.2f} LSB (all 61 keys)\n"
        f"     | EP1 tx={ep1_tx} (ISR-chained={ep1_ch}) | xHCI IN offset={in_str}"
    )
    return r


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    sub.add_parser("info")
    sub.add_parser("perf")
    sub.add_parser("dump")
    pn = sub.add_parser("noise")
    pn.add_argument("key", type=int, nargs="?", default=44)
    pn.add_argument("n", type=int, nargs="?", default=200)
    sub.add_parser("cal")
    sub.add_parser("save")
    pf = sub.add_parser("fullcal")
    pf.add_argument("seconds", type=int, nargs="?", default=10)
    pk = sub.add_parser("key")
    pk.add_argument("idx", type=int)
    pk.add_argument("--act", type=float, default=0.0)
    pk.add_argument("--rt-press", type=float, default=0.0)
    pk.add_argument("--rt-rel", type=float, default=0.0)
    ps = sub.add_parser("set")
    ps.add_argument("--sandbox", type=int)
    ps.add_argument("--rt", type=int)
    ps.add_argument("--act", type=float)
    ps.add_argument("--rt-press", type=float)
    ps.add_argument("--rt-rel", type=float)
    ps.add_argument("--rt-cont", type=int)
    ps.add_argument("--socd", type=int)
    ps.add_argument("--ema", type=int)
    ps.add_argument("--top-dz", type=float)
    ps.add_argument("--curve", type=int)
    ps.add_argument("--settle", type=int)
    ps.add_argument("--smp", type=int)
    ps.add_argument("--chatter", type=float)
    ps.add_argument("--snap", type=int)
    args = ap.parse_args()

    dev = open_vendor()
    try:
        if args.cmd == "info":
            cmd_info(dev)
        elif args.cmd == "perf":
            cmd_perf(dev)
        elif args.cmd == "dump":
            cmd_dump(dev)
        elif args.cmd == "noise":
            cmd_noise(dev, args.key, args.n)
        elif args.cmd == "cal":
            xfer(dev, bytes([0x04]))
            print("Re-calibrated resting baselines.")
        elif args.cmd == "save":
            r = xfer(dev, bytes([0x05]), timeout_ms=4000)
            print("Saved to Sector 7 Flash:", "OK" if r[1] == 1 else "FAILED")
        elif args.cmd == "fullcal":
            xfer(dev, bytes([0x07, 1]))
            print(f"Calibration mode ON (keys muted), press every key all the way down ({args.seconds}s)...")
            time.sleep(args.seconds)
            xfer(dev, bytes([0x07, 0]))
            r = xfer(dev, bytes([0x05]), timeout_ms=4000)
            print("Calibration finished & saved to Flash:", "OK" if r[1] == 1 else "FAILED")
        elif args.cmd == "key":
            req = struct.pack(
                "<BBHBB",
                0x06,
                args.idx,
                int(round(args.act * 100)),
                int(round(args.rt_press * 100)),
                int(round(args.rt_rel * 100)),
            )
            xfer(dev, req)
            print(f"Key {args.idx} override set: act={args.act:.2f}mm rt_p={args.rt_press:.2f}mm rt_r={args.rt_rel:.2f}mm (run 'save' to persist)")
        elif args.cmd == "set":
            cur = xfer(dev, bytes([0x01]))
            sandbox = cur[6] if args.sandbox is None else args.sandbox
            rt = cur[7] if args.rt is None else args.rt
            act = struct.unpack_from("<H", cur, 8)[0] if args.act is None else int(round(args.act * 100))
            rtp = cur[10] if args.rt_press is None else int(round(args.rt_press * 100))
            rtr = cur[11] if args.rt_rel is None else int(round(args.rt_rel * 100))
            rtc = cur[12] if args.rt_cont is None else args.rt_cont
            socd = cur[13] if args.socd is None else args.socd
            ema = cur[14] if args.ema is None else args.ema
            tdz = cur[15] if args.top_dz is None else int(round(args.top_dz * 100))
            curve = cur[20] if args.curve is None else args.curve
            settle = cur[21] if args.settle is None else args.settle
            smp = cur[22] if args.smp is None else args.smp
            chatter = cur[25] if args.chatter is None else int(round(args.chatter * 2))
            snap = cur[30] if args.snap is None else args.snap
            req = struct.pack("<BBBHBBBBBBBBBBB", 0x03, sandbox, rt, act, rtp, rtr, rtc, socd, ema, tdz, curve, settle, smp, chatter, snap)
            xfer(dev, req)
            cmd_info(dev)
    finally:
        dev.close()


if __name__ == "__main__":
    main()
