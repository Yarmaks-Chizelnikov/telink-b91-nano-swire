#!/usr/bin/env python3
"""
Telink B91 (TLSR9 / MILLER EP5890) SWIRE Diagnostic & Flash Inspector
Reads Chip ID, halts RISC-V CPU, self-tests SRAM, reads Flash JEDEC ID,
and inspects OTA bank headers (0x000000, 0x020000, 0x040000, 0x080000).
"""
import argparse
import sys
import time
import serial


def unpack_160(raw20):
    bits = []
    for b in raw20:
        for k in range(7, -1, -1):
            bits.append((b >> k) & 1)
    return bits


def low_runs(bits):
    runs = []
    cur = 0
    for bit in bits:
        if bit == 0:
            cur += 1
        else:
            if cur > 0:
                runs.append(cur)
                cur = 0
    if cur > 0:
        runs.append(cur)
    return runs


def decode_runs(runs):
    if len(runs) != 9:
        return None
    r_stop = runs[8]
    r_max = max(runs[:8])
    r_min = min(runs)
    thr = r_stop * 2 if r_max <= r_stop * 2 else (r_min + r_max) / 2.0
    val = 0
    for r in runs[:8]:
        val = (val << 1) | (1 if r > thr else 0)
    return val


def la_read1(s, spd, addr):
    hdr = bytes([0x5A, (addr >> 24) & 0xFF, (addr >> 16) & 0xFF, (addr >> 8) & 0xFF, addr & 0xFF, 0x80])
    s.write(bytes([ord("Q"), spd, len(hdr)]) + hdr)
    raw = s.read(20)
    if len(raw) != 20:
        return None, []
    runs = low_runs(unpack_160(raw))
    return decode_runs(runs), runs


def b91_wr(s, spd, addr, data):
    hdr = bytes([0x5A, (addr >> 24) & 0xFF, (addr >> 16) & 0xFF, (addr >> 8) & 0xFF, addr & 0xFF, 0x00]) + bytes(data)
    s.write(bytes([ord("W"), spd, len(hdr)]) + hdr)
    return s.read(1) == b"K"


def rd_retry(s, spd, addr, tries=4):
    for _ in range(tries):
        v, _ = la_read1(s, spd, addr)
        if v is not None:
            return v
    return None


def find_speed(s):
    for spd in (0, 1, 2, 3):
        v, r = la_read1(s, spd, 0x001401FF)
        if v in (0x53, 0x55):
            return spd, v, r
    return None, None, []


def mspi_high(s, spd):
    b91_wr(s, spd, 0x00140101, [0x10])


def mspi_low(s, spd):
    b91_wr(s, spd, 0x00140101, [0x00])


def mspi_tx(s, spd, data):
    for b in data:
        b91_wr(s, spd, 0x00140100, [b])


def mspi_rx_bytes(s, spd, n):
    out = bytearray()
    b91_wr(s, spd, 0x00140101, [0x02])
    for _ in range(n):
        b91_wr(s, spd, 0x00140100, [0x00])
        v = rd_retry(s, spd, 0x00140100)
        out.append(v if v is not None else 0xEE)
    return bytes(out)


def flash_read(s, spd, addr, length):
    b91_wr(s, spd, 0x00100C03, [0x00])
    mspi_high(s, spd)
    mspi_low(s, spd)
    mspi_tx(s, spd, [0x03, (addr >> 16) & 0xFF, (addr >> 8) & 0xFF, addr & 0xFF])
    res = mspi_rx_bytes(s, spd, length)
    mspi_high(s, spd)
    return res


def main():
    ap = argparse.ArgumentParser(description="Telink B91 SWIRE chip & internal flash inspector")
    ap.add_argument("-p", "--port", default="/dev/ttyUSB0", help="Serial port (default: /dev/ttyUSB0)")
    ap.add_argument("-b", "--baud", type=int, default=57600, help="UART baud rate (default: 57600)")
    ap.add_argument("--timeout", type=int, default=180, help="Seconds to wait for SWS lock (default: 180)")
    args = ap.parse_args()

    try:
        s = serial.Serial(args.port, args.baud, timeout=1.0)
    except serial.SerialException as e:
        print(f"ERROR opening {args.port}: {e}", file=sys.stderr)
        print("Hint: check permissions (sudo usermod -aG dialout/uucp $USER or sudo chmod 666 /dev/ttyUSB0)", file=sys.stderr)
        return 1

    time.sleep(0.15)
    s.reset_input_buffer()
    s.write(b"P")
    if s.read(3) != b"OK\n":
        print("ERROR: Arduino Nano did not reply 'OK' to PING! Check 3.3V wiring and TX<->RX.", file=sys.stderr)
        return 1

    print("WAITING FOR SWS (Pin 7 / oval pad) -> looking for B91 Chip ID (0x53 / 0x55)...", flush=True)
    t0 = time.time()
    spd = None
    cyc = 0
    while time.time() - t0 < args.timeout:
        cyc += 1
        if cyc % 15 == 1:
            s.write(b"S")
            s.read(1)
        spd, cid, r = find_speed(s)
        if spd is not None:
            print(f"[{time.time()-t0:5.1f}s] *** LOCKED! spd={spd} ChipID=0x{cid:02x} runs={r} ***", flush=True)
            break
        time.sleep(0.01)
    if spd is None:
        print("TIMEOUT waiting for B91 Chip ID", flush=True)
        return 1

    print("Stopping B91 RISC-V CPU (0x001401E2=0xE7)...", flush=True)
    b91_wr(s, spd, 0x00100C03, [0x00])
    b91_wr(s, spd, 0x00140142, [0x00])
    b91_wr(s, spd, 0x001401E2, [0xE7])
    b91_wr(s, spd, 0x001401D5, [0x00])
    b91_wr(s, spd, 0x001401D6, [0x00])
    b91_wr(s, spd, 0x001401D7, [0x00])
    time.sleep(0.02)

    spd2, cid2, r2 = find_speed(s)
    print(f"After CPU STOP: spd={spd2} ChipID={hex(cid2) if cid2 else None} runs={r2}", flush=True)
    if spd2 is None:
        print("Lost contact after CPU STOP! Keep probe steady.", flush=True)
        return 1
    spd = spd2

    b91_wr(s, spd, 0xC0000004, [0xAB])
    v_sr = rd_retry(s, spd, 0xC0000004)
    print(f"SRAM 0xC0000004 write 0xAB -> read {hex(v_sr) if v_sr is not None else None}", flush=True)

    mb = rd_retry(s, spd, 0x00140104)
    print(f"reg_mspi_set_l (0x140104) = {hex(mb) if mb is not None else None} (0=0k, 1=128k, 2=256k)", flush=True)

    mspi_high(s, spd)
    mspi_low(s, spd)
    mspi_tx(s, spd, [0x9F])
    jid = mspi_rx_bytes(s, spd, 3)
    mspi_high(s, spd)
    print(f"Flash JEDEC ID: {jid.hex()}", flush=True)

    print("Flash OTA bank headers:", flush=True)
    for bank in (0x000000, 0x020000, 0x040000, 0x080000):
        hdr = flash_read(s, spd, bank, 40)
        magic = hdr[0x20:0x24] if len(hdr) >= 0x24 else b""
        print(f"  Bank 0x{bank:06x}: hdr[0x18:0x28]={hdr[0x18:0x28].hex()}  magic={magic!r}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
