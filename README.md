# ITE EC KBS/EPP Programmer (RP2040)

An open-source RP2040-based programmer and native GTK4/Libadwaita desktop GUI for dumping and flashing ITE Embedded Controllers (`IT85xx` / `IT89xx` / `IT83xx` / `IT55xx`) over the **DBGR/KBS (IEEE-1284 EPP)** keyboard matrix interface.

## Features
- **Dynamic Runtime GPIO Mapping:** No device pinouts are hardcoded. Map any RP2040 GPIO (`GP0`–`GP29`) to any of the 15 ITE KBS/EPP signals (`KSO0–KSO7`, `KSO9`, `KSI0–KSI5`) right in the GUI and save/load per-board JSON profiles.
- **Safe Power-On:** On boot, all RP2040 GPIOs remain Hi-Z inputs until you apply & arm a pin mapping.
- **3.3 V Native Logic:** Matches ITE's 3.3 V CMOS KBS interface directly (ensure a short common **GND** connection between the RP2040 and target board).
- **Firmware Dump & Upload:**
  - Probe chip ID (`CHIPIDH`/`CHIPIDL`/`CHIPVER`) and SPI Flash JEDEC ID (`0x9F`).
  - Dump internal e-flash (`0x7FFF_FExx`) or external SPI flash (`0xFFFF_FExx`).
  - Erase (`0xD7` 1 KiB sector, `0x20` 4 KiB sector, or `0x60`/`0xC7` chip erase), program (firmware-accelerated `0xAD` AAI Word Program or `0x02` Page Program), auto-backup, and post-flash byte-for-byte verification.
- **Live Pin Level Inspector & Hardware Timeouts:** Every EPP `nWait` poll is bounded by a hardware timer so wiring mistakes report a clear diagnostic error instead of hanging.
- **Zero-Dependency Host App on Linux:** Uses system Python 3 + GTK4/Libadwaita (`python-gobject`) + POSIX `termios` (no pip/virtualenv needed).

---

## Project Layout
```
ite_programmer/
├── firmware/                  # RP2040 Rust firmware (compiles to ite-programmer-rp2040.uf2)
├── tools/elf2uf2.py           # Pure-Python ARM ELF -> RP2040 UF2 converter
├── host/
│   ├── main.py                # GUI entry point
│   └── ite_prog/
│       ├── pinmap.py          # Dynamic GPIO <-> ITE signal mapping & JSON profiles
│       ├── protocol.py        # USB-CDC framed binary protocol client (POSIX termios / pyserial)
│       ├── dbgr.py            # ITE DBGR registers, Follow Mode, JEDEC dump/erase/program/verify
│       ├── cli.py             # Scriptable CLI
│       └── gui.py             # Native GTK4 / Libadwaita GUI
├── ite-programmer             # Convenience launcher for the GUI
└── 99-ite-programmer.rules    # Optional Linux udev rule for non-root /dev/ttyACM* access
```

---

## 1. Building & Flashing the RP2040 Firmware

Pre-built UF2 output location: `firmware/ite-programmer-rp2040.uf2`.

To rebuild from source:
```bash
rustup target add thumbv6m-none-eabi
cd firmware
cargo build --release
python3 ../tools/elf2uf2.py target/thumbv6m-none-eabi/release/ite-programmer-rp2040 ite-programmer-rp2040.uf2
```

To flash the RP2040:
1. Hold **BOOT** and press **RESET** (or plug in while holding **BOOT**) so the `RPI-RP2` USB drive appears.
2. Mount it and copy `firmware/ite-programmer-rp2040.uf2` onto `RPI-RP2`. The board reboots automatically and enumerates as `2e8a:f001` (`RP2040 ITE KBS Programmer`, `/dev/ttyACM0`).

*(Once flashed, you can also trigger BOOTSEL from the GUI or CLI `bootsel` command without pressing buttons.)*

### Linux Serial Permissions (One-Time Setup)
If opening `/dev/ttyACM0` fails with *Permission denied*:
```bash
sudo cp 99-ite-programmer.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
```
(Alternatively, add your user to the `uucp` or `dialout` group and re-login.)

---

## 2. Running the GUI

```bash
./ite-programmer
```

### Workflow
1. **Unpowered target board:** Wire the 15 KBS signals + **GND** between the RP2040 and target board.
2. Open `./ite-programmer`, select the RP2040 serial port, and click **Connect**.
3. Assign each connected `GPIO` to its corresponding ITE signal (or click **Load Profile…** to reuse a saved JSON profile).
4. Click **Apply & Arm ISP Pins** (drives `KSI4=0`, `KSI5=0`, and `KSI0..3=1` for the `KSI[5,4,2,1]=0011b` entry strap).
5. Apply **VSTBY (3.3 V standby)** power to the target board.
6. Click **Probe / Identify Chip** to verify communication.
7. Use **Dump Existing Firmware…** or **Choose Firmware…** → **Upload Fresh Firmware**.
8. When finished, power off the target board (or power-cycle `VSTBY`), then click **Release (Hi-Z)** before disconnecting cables.

---

## 3. CLI Usage

```bash
# List serial ports
PYTHONPATH=host python3 -m ite_prog.cli list-ports

# Probe using a saved JSON profile
PYTHONPATH=host python3 -m ite_prog.cli -m my_board.json probe

# Dump 128 KiB firmware
PYTHONPATH=host python3 -m ite_prog.cli -m my_board.json dump backup.bin

# Flash and verify
PYTHONPATH=host python3 -m ite_prog.cli -m my_board.json flash new_ec.bin
```
