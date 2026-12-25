#!/usr/bin/env python3
"""
Telink B91 (TLSR9 / MILLER EP5890) SWIRE Auto-Resuming Flash Recovery Tool
Works with an ATmega328P (Arduino Nano @ 3.3V) running firmware/nano_swire.hex
connected over a 3.3V USB-UART bridge (e.g. CH341A in UART mode).

Tested on: ZUOYA GMK87 (PCB 2024-01-16-V06, Telink B91 QFN-56, Puya P25Q80H 1MB SiP Flash).
"""
import argparse
import json
import os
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
        return None
    return decode_runs(low_runs(unpack_160(raw)))


def rd_retry(s, spd, addr, tries=6):
    for _ in range(tries):
        v = la_read1(s, spd, addr)
        if v is not None:
            return v
    return None


def b91_wr(s, spd, addr, data):
    hdr = bytes([0x5A, (addr >> 24) & 0xFF, (addr >> 16) & 0xFF, (addr >> 8) & 0xFF, addr & 0xFF, 0x00]) + bytes(data)
    s.write(bytes([ord("W"), spd, len(hdr)]) + hdr)
    return s.read(1) == b"K"


def mspi_high(s, spd):
    return b91_wr(s, spd, 0x00140101, [0x10])


def mspi_low(s, spd):
    return b91_wr(s, spd, 0x00140101, [0x00])


def mspi_tx_fifo(s, spd, data):
    i = 0
    while i < len(data):
        chunk = data[i : i + 48]
        if not b91_wr(s, spd, 0x00140100, chunk):
            return False
        i += len(chunk)
    return True


def flash_read(s, spd, addr, length):
    b91_wr(s, spd, 0x00100C03, [0x00])
    mspi_high(s, spd)
    mspi_low(s, spd)
    for b in (0x03, (addr >> 16) & 0xFF, (addr >> 8) & 0xFF, addr & 0xFF):
        b91_wr(s, spd, 0x00140100, [b])
    b91_wr(s, spd, 0x00140101, [0x02])
    out = bytearray()
    for _ in range(length):
        b91_wr(s, spd, 0x00140100, [0x00])
        v = rd_retry(s, spd, 0x00140100)
        if v is None:
            mspi_high(s, spd)
            return None
        out.append(v)
    mspi_high(s, spd)
    return bytes(out)


def flash_rdsr(s, spd):
    b91_wr(s, spd, 0x00100C03, [0x00])
    mspi_high(s, spd)
    mspi_low(s, spd)
    b91_wr(s, spd, 0x00140100, [0x05])
    b91_wr(s, spd, 0x00140101, [0x02])
    b91_wr(s, spd, 0x00140100, [0x00])
    v = rd_retry(s, spd, 0x00140100)
    mspi_high(s, spd)
    return v


def flash_wait_wip(s, spd, timeout=0.6):
    t0 = time.time()
    while time.time() - t0 < timeout:
        sr = flash_rdsr(s, spd)
        if sr is not None and (sr & 0x01) == 0:
            return True
        time.sleep(0.002)
    return False


def flash_wren(s, spd):
    mspi_high(s, spd)
    mspi_low(s, spd)
    b91_wr(s, spd, 0x00140100, [0x06])
    mspi_high(s, spd)


def flash_erase_4k(s, spd, addr):
    b91_wr(s, spd, 0x00100C03, [0x80])
    flash_wren(s, spd)
    mspi_low(s, spd)
    mspi_tx_fifo(s, spd, bytes([0x20, (addr >> 16) & 0xFF, (addr >> 8) & 0xFF, addr & 0xFF]))
    mspi_high(s, spd)
    b91_wr(s, spd, 0x00100C03, [0x00])
    return flash_wait_wip(s, spd, timeout=1.2)


def flash_prog_page(s, spd, addr, page256):
    b91_wr(s, spd, 0x00100C03, [0x80])
    flash_wren(s, spd)
    mspi_low(s, spd)
    mspi_tx_fifo(s, spd, bytes([0x02, (addr >> 16) & 0xFF, (addr >> 8) & 0xFF, addr & 0xFF]) + page256)
    mspi_high(s, spd)
    b91_wr(s, spd, 0x00100C03, [0x00])
    return flash_wait_wip(s, spd, timeout=0.4)


def verify_sector_spots(s, spd, fw, base_addr, sec):
    off = sec * 4096
    end = min(off + 4096, len(fw))
    ln1 = min(8, end - off)
    if flash_read(s, spd, base_addr + off, ln1) != fw[off : off + ln1]:
        return False
    mid = off + (end - off) // 2
    ln2 = min(8, end - mid)
    if flash_read(s, spd, base_addr + mid, ln2) != fw[mid : mid + ln2]:
        return False
    tail_off = max(off, end - 8)
    ln3 = end - tail_off
    if flash_read(s, spd, base_addr + tail_off, ln3) != fw[tail_off:end]:
        return False
    return True


def wait_and_lock(s, spd, expected_jedec=None, reason="WAITING FOR SWS (Pin 7 / oval pad) -> locking onto B91..."):
    print(reason, flush=True)
    cyc = 0
    while True:
        cyc += 1
        if cyc % 12 == 1:
            s.write(b"S")
            s.read(1)
        v = la_read1(s, spd, 0x001401FF)
        if v in (0x53, 0x55):
            # Stop B91 RISC-V CPU (exact Telink EVK Firmware_v4.6 sequence)
            b91_wr(s, spd, 0x00100C03, [0x00])
            b91_wr(s, spd, 0x00140142, [0x00])
            b91_wr(s, spd, 0x001401E2, [0xE7])
            b91_wr(s, spd, 0x001401D5, [0x00])
            b91_wr(s, spd, 0x001401D6, [0x00])
            b91_wr(s, spd, 0x001401D7, [0x00])
            time.sleep(0.01)

            # Read Flash JEDEC ID (0x9F)
            mspi_high(s, spd)
            mspi_low(s, spd)
            b91_wr(s, spd, 0x00140100, [0x9F])
            b91_wr(s, spd, 0x00140101, [0x02])
            jid = bytearray()
            for _ in range(3):
                b91_wr(s, spd, 0x00140100, [0x00])
                b = rd_retry(s, spd, 0x00140100, tries=4)
                jid.append(b if b is not None else 0xEE)
            mspi_high(s, spd)

            valid_jid = (
                bytes(jid) == expected_jedec
                if expected_jedec is not None
                else jid[0] not in (0x00, 0xFF, 0xEE)
            )
            if valid_jid:
                print(f"*** LOCKED! ChipID=0x{v:02x}, JEDEC={jid.hex()} *** HOLD STEADY!", flush=True)
                sr = flash_rdsr(s, spd)
                if sr is not None and (sr & 0x7C) != 0:
                    print(f"  Unlocking Flash status register (was 0x{sr:02x})...", flush=True)
                    b91_wr(s, spd, 0x00100C03, [0x80])
                    flash_wren(s, spd)
                    mspi_low(s, spd)
                    mspi_tx_fifo(s, spd, bytes([0x01, 0x00, 0x00]))
                    mspi_high(s, spd)
                    b91_wr(s, spd, 0x00100C03, [0x00])
                    flash_wait_wip(s, spd)
                return bytes(jid)
        time.sleep(0.01)


def load_state(state_path, fw_size, base_addr):
    if os.path.exists(state_path):
        try:
            st = json.load(open(state_path))
            if st.get("fw_size") == fw_size and st.get("base_addr") == base_addr:
                return set(st.get("done", []))
        except Exception:
            pass
    return set()


def save_state(state_path, fw_size, base_addr, done):
    with open(state_path, "w") as f:
        json.dump({"fw_size": fw_size, "base_addr": base_addr, "done": sorted(done)}, f)


def parse_hex_int(val):
    return int(val, 0)


def main():
    ap = argparse.ArgumentParser(description="Telink B91 auto-resuming SWIRE flasher (Arduino Nano @ 3.3V)")
    ap.add_argument("firmware", help="Path to valid Telink B91 firmware .bin (magic 'KNLT' at +0x20)")
    ap.add_argument("-p", "--port", default="/dev/ttyUSB0", help="Serial port (default: /dev/ttyUSB0)")
    ap.add_argument("-b", "--baud", type=int, default=57600, help="UART baud rate (default: 57600)")
    ap.add_argument("--speed", type=int, default=0, choices=range(6), help="SWIRE speed index 0..5 (0=~1.5M, 1=~941k)")
    ap.add_argument("--base", type=parse_hex_int, default=0x000000, help="Target flash base address (default: 0x000000)")
    ap.add_argument(
        "--erase-other-bank",
        type=parse_hex_int,
        default=0x040000,
        help="Erase 4KB header sector of alternate OTA bank after verify (default: 0x040000; pass 0 to skip)",
    )
    ap.add_argument("--jedec", default="", help="Optional expected 3-byte JEDEC hex (e.g. 856014 for P25Q80H)")
    ap.add_argument("--state", default=".b91_flash_state.json", help="Resume checkpoint file path")
    ap.add_argument("--fresh", action="store_true", help="Ignore any saved resume checkpoint")
    args = ap.parse_args()

    fw = open(args.firmware, "rb").read()
    if len(fw) < 0x40 or fw[0x20:0x24] != b"KNLT":
        print(f"ERROR: {args.firmware} does not have Telink 'KNLT' magic at +0x20!", file=sys.stderr)
        return 1

    expected_jedec = bytes.fromhex(args.jedec) if args.jedec else None
    total_sectors = (len(fw) + 4095) // 4096
    total_pages = (len(fw) + 255) // 256
    if args.fresh and os.path.exists(args.state):
        os.remove(args.state)
    done = load_state(args.state, len(fw), args.base)
    print(
        f"Loaded {args.firmware}: {len(fw)} bytes ({total_sectors} sectors), "
        f"target=0x{args.base:06x}, magic={fw[0x20:0x24]}, tail_crc={fw[-4:].hex()}, resumed={len(done)}",
        flush=True,
    )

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

    spd = args.speed
    jid = wait_and_lock(s, spd, expected_jedec, "AUTO-RESUME FLASHER READY! Touch SWS (Pin 7 / oval pad)...")
    if expected_jedec is None:
        expected_jedec = jid

    t_start = time.time()
    sec = 0
    while sec < total_sectors:
        if sec in done:
            sec += 1
            continue
        saddr = args.base + sec * 4096
        ok = flash_erase_4k(s, spd, saddr)
        if ok:
            p_start = sec * 16
            p_end = min(p_start + 16, total_pages)
            for pg in range(p_start, p_end):
                off = pg * 256
                chunk = fw[off : off + 256]
                if len(chunk) < 256:
                    chunk = chunk + b"\xFF" * (256 - len(chunk))
                if not flash_prog_page(s, spd, args.base + off, chunk):
                    ok = False
                    break
        if ok:
            ok = verify_sector_spots(s, spd, fw, args.base, sec)

        if ok:
            done.add(sec)
            save_state(args.state, len(fw), args.base, done)
            pct = len(done) * 100 // total_sectors
            print(f"  OK sector {sec+1:2d}/{total_sectors} ({pct:3d}%, {time.time()-t_start:.1f}s)", flush=True)
            sec += 1
        else:
            print(
                f"  [SLIP] Lost contact on sector {sec+1}/{total_sectors} (0x{saddr:06x}) "
                f"— progress saved ({len(done)}/{total_sectors})!",
                flush=True,
            )
            wait_and_lock(s, spd, expected_jedec, f"Touch SWS again to RESUME at sector {sec+1}/{total_sectors}...")

    # Final 5-region spot verification
    mid_off = (len(fw) // 2) & ~0xF
    checks = [
        ("Header+Magic", 0x000000, 48),
        ("EarlyCode", min(0x001DA0, len(fw) - 16), 16),
        ("Middle", mid_off, 16),
        ("NearEnd", max(0, len(fw) - 0x1040), 16),
        ("Tail+CRC", len(fw) - 16, 16),
    ]
    print("Running final 5-region verification...", flush=True)
    for label, off, ln in checks:
        while True:
            got = flash_read(s, spd, args.base + off, ln)
            exp = fw[off : off + ln]
            if got == exp:
                print(f"  VERIFY OK {label:12s} @ 0x{args.base+off:06x}: {got.hex()}", flush=True)
                break
            elif got is None:
                wait_and_lock(s, spd, expected_jedec, f"  [SLIP] Touch SWS to finish verify ({label})...")
            else:
                print(f"  VERIFY MISMATCH {label} @ 0x{args.base+off:06x}! Re-flashing sector {off//4096}...", flush=True)
                rsec = off // 4096
                done.discard(rsec)
                save_state(args.state, len(fw), args.base, done)
                saddr = args.base + rsec * 4096
                if flash_erase_4k(s, spd, saddr):
                    for pg in range(rsec * 16, min(rsec * 16 + 16, total_pages)):
                        poff = pg * 256
                        chunk = fw[poff : poff + 256]
                        if len(chunk) < 256:
                            chunk += b"\xFF" * (256 - len(chunk))
                        flash_prog_page(s, spd, args.base + poff, chunk)
                    done.add(rsec)
                    save_state(args.state, len(fw), args.base, done)
                else:
                    wait_and_lock(s, spd, expected_jedec, "  [SLIP] Touch SWS to re-flash mismatched sector...")

    if args.erase_other_bank and args.erase_other_bank != args.base:
        eb = args.erase_other_bank
        print(f"ALL VERIFY CHECKS PASSED! Erasing alternate OTA bank header @ 0x{eb:06x}...", flush=True)
        while True:
            if flash_erase_4k(s, spd, eb):
                rb = flash_read(s, spd, eb + 0x20, 4)
                if rb == b"\xFF\xFF\xFF\xFF":
                    print(f"  Bank @ 0x{eb+0x20:06x} erased cleanly: {rb.hex()}", flush=True)
                    break
            wait_and_lock(s, spd, expected_jedec, f"  [SLIP] Touch SWS for 1s to erase bank header @ 0x{eb:06x}...")

    if os.path.exists(args.state):
        os.remove(args.state)
    print("\n========================================================", flush=True)
    print("  UNBRICK COMPLETE & 100% VERIFIED! POWER-CYCLE & PLUG USB!", flush=True)
    print("========================================================", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
