# Telink B91 DIY SWIRE Unbricker — Arduino Nano (3.3V) + CH341A

Unbrick a **ZUOYA GMK87** (or other **Telink B91 / TLSR9518 / MILLER EP5890** RISC-V boards with internal SPI flash) using a **$2 Arduino Nano (ATmega328P)** and a **CH341A** USB-UART adapter — **no Telink Burning EVK and no IC test hooks required**.

Tested live on a hard-bricked **ZUOYA GMK87** (`PCB 2024-01-16-V06`, `U6 = MILLER EP5890` QFN-56, internal **Puya `P25Q80H` 1 MB** SiP Flash, `JEDEC = 856014`) — flashed all 36 sectors (143,604 bytes) byte-for-byte over a single hand-held `SWS` wire and brought USB, 2.4G dongle, BT, OLED, and VIA back to 100% life.

> Companion recovery tool for [gmk87-custom-firmware](https://github.com/Yarmaks-Chizelnikov/gmk87-custom-firmware).

---

## Wiring Diagram

![Wiring Diagram](docs/wiring-diagram.svg)

### Critical Electrical Notes
1. **Power the Arduino Nano at 3.3V (NOT 5V!):**
   - Put the **CH341A** jumper in **SERIAL / UART** mode (3.3V logic).
   - Wire `CH341A 3V3` → `Nano +5V`, `GND ↔ GND`, `TXD ↔ RX0`, `RXD ↔ TX1`.
   - **Do NOT plug Mini-USB into the Arduino Nano** while powered at 3.3V.
   - *Why?* Telink B91 I/O is 3.3V, and at 5V an ATmega328P requires `V_IH ≥ 3.0V` (causing missed pulses on weak 3.3V pull-ups). Running the Nano at 3.3V lowers `V_IH` to `~1.98V` and makes `D2` native 3.3V push-pull.
2. **Board Power:**
   - Keep the **GMK87 battery connected** so internal flash erase/program never browns out.
   - Keep the keyboard's **USB-C cable unplugged** during SWIRE flashing.
3. **Common Ground:**
   - Solder `Nano GND` to any `GND` pad on the GMK87 PCB.

---

## ZUOYA GMK87 `U6` Pinout & `SWS` Test Pad

![GMK87 U6 Pinout](docs/gmk87-u6-pinout.svg)

- **`U6` (`MILLER EP5890`)** is a **Telink B91 QFN-56** (14 pins per side), *not* the QFN-80 package (where SWS is on Pin 3).
- **`Pin 5` & `Pin 6`** are USB `D-` (`PA5`) and `D+` (`PA6`).
- **`Pin 7` (`PA7 / SWS`)** is right next to `D+` and routes directly to the **large oval tinned test pad right above `U6`** (and onward via `ND10/RA2` to `QP1`). You can either hold a sharp probe on Pin 7 or tack-solder `Nano D2` to that oval pad for zero slips.

---

## How It Works (Why Standard Bit-Bang Fails on B91)

Telink B91's `SWS` bus runs at **~1.5 Mbps** (`48 MHz` HCLK) where a `0`-bit low pulse is only **`~210 ns`** wide. A normal C `while (PIND & mask)` loop on a 16 MHz AVR takes ~625 ns per iteration and sleeps right through every `0`-bit.

`firmware/nano_swire.c` solves this on a bare 16 MHz ATmega328P with:
- **Cycle-exact inline AVR assembly TX** for `~1.5 Mbps` (`spd=0`) and `~941 kbps` (`spd=1`).
- **5.33 MHz unrolled logic analyzer RX (`la_capture_160`):** immediately after the read start pulse, 160 unrolled `in r16, PIND; st X+, r16` instructions capture a `30 µs` window at **3 cycles (`187.5 ns`) per sample**, streamed back to Python for pulse-width decoding.
- **Exact Telink EVK `Firmware_v4.6.bin` B91 protocol** (reverse-engineered from official Telink BDT Linux):
  - `swire_sync`: `10 ms` LOW + 10× (`8 ms` HIGH, `2 ms` LOW)
  - 4-byte Big-Endian B91 frame: `0xFF (CMD)` → `0x5A (CMD)` → `addr[31:0]` → `0x80` (RD) / `0x00` (WR) → data → `0xFF (CMD)`
  - B91 RISC-V CPU Halt: `0x00140142=0x00`, **`0x001401E2=0xE7`**, `0x001401D5..D7=0x00`
  - B91 MSPI Flash controller: `0x00140100` (data), `0x00140101` (`0x10`=CS HIGH, `0x00`=CS LOW WR, `0x02`=CS LOW RD), `0x00140104` (multiboot offset), `0x00100C03=0x80` (SWIRE FIFO burst mode).

---

## Quick Start

### 1. Requirements (Linux)
```bash
# Python serial library:
pip install pyserial

# AVR toolchain (only needed if rebuilding nano_swire.hex):
# Arch/CachyOS: sudo pacman -S avr-gcc avr-libc avrdude
# Debian/Ubuntu: sudo apt install gcc-avr avr-libc avrdude
```

### 2. Flash the Arduino Nano (once)
A precompiled binary is already included in `firmware/nano_swire.hex`. To rebuild and/or flash over CH341A:
```bash
cd firmware
make            # optional: rebuild nano_swire.hex from nano_swire.c
make flash PORT=/dev/ttyUSB0
```
*(When flashing via CH341A without DTR auto-reset, tap the Nano's `RESET` button right as `avrdude` starts.)*

### 3. Inspect Chip & Flash Banks (Read-Only Sanity Check)
```bash
python3 -u b91_inspect_flash.py --port /dev/ttyUSB0
```
Hold `D2` on **Pin 7 / oval pad**. Expected output on a healthy GMK87:
```text
*** LOCKED! spd=0 ChipID=0x55 runs=[1, 4, 1, 4, 1, 4, 1, 4, 1] ***
After CPU STOP: spd=0 ChipID=0x55
SRAM 0xC0000004 write 0xAB -> read 0xab
reg_mspi_set_l (0x140104) = 0x2 (0=0k, 1=128k, 2=256k)
Flash JEDEC ID: 856014
Flash OTA bank headers:
  Bank 0x000000: ... magic=b'\xff\xff\xff\xff'
  Bank 0x040000: ... magic=b'KNLT'
```

### 4. Unbrick / Flash Firmware (Auto-Resuming & Verified)
Provide your known-good stock `V0112` or custom firmware `.bin` (must have `KNLT` magic at `+0x20` — stock firmware is not bundled for copyright reasons):
```bash
python3 -u b91_flash_recover.py /path/to/good_fw.bin --port /dev/ttyUSB0
```
What `b91_flash_recover.py` does:
1. Locks onto `ChipID=0x55`, halts the RISC-V CPU, verifies the Flash JEDEC ID, and unlocks write-protect bits if set.
2. Erases & programs each 4 KB sector into **Bank 0 (`0x000000`)** via MSPI FIFO bursts, spot-verifies start/middle/end of **every sector**, and saves progress to `.b91_flash_state.json`.
3. **Slip-proof:** if your hand slips off Pin 7 mid-flash, it does **not** abort — it pauses and automatically resumes at the exact failed sector as soon as you touch Pin 7 again.
4. Runs a final 5-region verification (`Header+Magic`, `EarlyCode`, `Middle`, `NearEnd`, `Tail+CRC`).
5. **Only after 100% verification passes**, erases Sector 0 of the bricked **Bank 1 (`0x040000`)** so the B91 ROM bootloader boots cleanly from Bank 0. *(Never touches RF calibration / MAC / BLE/2.4G pairing data at the top of the 1 MB flash `0x0FE000+`!)*

### 5. Final Reboot
1. Remove the `D2` wire from Pin 7 / oval pad.
2. **Power-cycle the GMK87** (disconnect & reconnect the battery for 1 second so the MCU exits `CPU STOP`).
3. Switch to wired mode and plug in USB-C → `320f:5055 RDR ZUOYA GMK87` is back!

---

## License

MIT — see [LICENSE](LICENSE).
