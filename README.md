# ITE EC & PD Programmer (RP2040)

An open-source RP2040-based programmer and native GTK4/Libadwaita desktop GUI for dumping and flashing:
1. **ITE Embedded Controllers** (`IT85xx` / `IT89xx` / `IT83xx` / `IT55xx` / `IT51xx`) via **either**:
   - **DBGR/EPP (15-pin KBS)** over the keyboard matrix connector (IEEE-1284 EPP), **or**
   - **DBGR/SMB (2-wire I2C/SMBus + GND)** over any exposed EC SMBus debug pins (commonly on the battery connector), using open-drain bit-bang on **any two RP2040 GPIOs (`GP0`–`GP29`)** with the ITE 100/200 kHz activation waveform.
2. **ITE USB-PD Controllers** (`IT8856` / `IT885x` / `IT52xx`) over the connected **ITE EC's hardware SMBus/I2C master** (bridged through DBGR ECMS — works over both DBGR/EPP and DBGR/SMB).

## Features
- **Dual DBGR Transports (`DBGR/EPP` & `DBGR/SMB`):**
  - **DBGR/EPP (15-Pin KBS):** Map any RP2040 GPIOs (`GP0`–`GP29`) to the 15 ITE KBS signals (`KSO0–KSO7`, `KSO9`, `KSI0–KSI5`) and save/load per-board JSON profiles.
  - **DBGR/SMB (2-Wire I2C):** Map **any two RP2040 GPIOs (`GP0`–`GP29`)** to `SCL` and `SDA` (no fixed hardware I2C pin requirement). Pure open-drain engine generates the ITE non-I2C wake waveform (100 kHz `SCL` / 200 kHz `SDA`), supports clock stretching and bus recovery, and has toggleable internal weak pull-ups (uncheck for 1.8 V buses).
- **Safe Power-On:** On boot, all RP2040 GPIOs remain Hi-Z inputs until armed. While idle, EPP control lines use weak internal pull-ups and SMB lines are open-drain so unpowered boards are never back-powered.
- **3.3 V Native Logic:** Matches ITE's 3.3 V CMOS KBS interface directly (ensure a short common **GND** connection between the RP2040 and target board).
- **ITE EC Firmware Dump & Upload:**
  - Probe chip ID (`CHIPIDH`/`CHIPIDL`/`CHIPVER`) and SPI Flash JEDEC ID (`0x9F`).
  - Dump internal e-flash (`0x7FFF_FExx`) or external SPI flash (`0xFFFF_FExx`).
  - Erase (`0xD7` 1 KiB sector, `0x20` 4 KiB sector, or `0x60`/`0xC7` chip erase), program (firmware-accelerated `0xAD` AAI Word Program or `0x02` Page Program), auto-backup, and post-flash byte-for-byte verification.
- **ITE USB-PD IC Dump & Upload (via EC I2C Bridge):**
  - Firmware-accelerated (`ITE-RP2040-V2`) I2C Write / Read / Repeated-START Write-to-Read over EC SMBus channels 0–5 (`Design A–F`), with automatic 16-bit vs 24-bit ECMS detection and fallback for V1 firmware.
  - Non-destructive EC I2C bus scanner across channels 0–5 showing live `SDA`/`SCL` levels, clock speed, and likely ITE PD addresses (`0x80`, `0x84`, `0x98`, `0x9C`).
  - Probe PD chip ID (`0xFFC0`), auto-detect flash size (`32`/`64`/`128`/`256 KiB`), access code (`0xFFF7` / `0x0000` / `0xDEBF`), address format, and flash signature (`0x40..0x4F`).
  - Dump existing PD firmware, auto-backup before flashing, erase (full chip `0x07` or 1 KiB sector `0x06`), program, verify, commit the 16-byte signature at `0x40` last for power-loss safety, and reset via WDT.
- **Live Pin Level Inspector & Hardware Timeouts:** Every EPP `nWait` poll and EC I2C byte transfer is bounded by a hardware timer so wiring mistakes report a clear diagnostic error instead of hanging.
- **Zero-Dependency Host App on Linux:** Uses system Python 3 + GTK4/Libadwaita (`python-gobject`) + POSIX `termios` (no pip/virtualenv needed).

---

## Project Layout
```
ite_programmer/
├── firmware/                  # RP2040 Rust firmware (compiles to firmware/ite-programmer-rp2040.uf2)
├── tools/elf2uf2.py           # Pure-Python ARM ELF -> RP2040 UF2 converter
├── host/
│   ├── main.py                # GUI entry point
│   └── ite_prog/
│       ├── pinmap.py          # Dynamic GPIO <-> ITE signal mapping & JSON profiles
│       ├── protocol.py        # USB-CDC framed binary protocol client (POSIX termios / pyserial)
│       ├── dbgr.py            # ITE DBGR registers, Follow Mode, JEDEC dump/erase/program/verify
│       ├── pd.py              # EC SMBus/I2C master bridge & ITE 885x/52xx USB-PD programmer
│       ├── cli.py             # Scriptable CLI (EC & PD commands)
│       └── gui.py             # Native GTK4 / Libadwaita GUI (EC & PD tabs)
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

# Flash and verify EC firmware
PYTHONPATH=host python3 -m ite_prog.cli -m my_board.json flash new_ec.bin

# --- DBGR/SMB (2-wire I2C/SMBus, e.g. via battery connector) ---
# Any two RP2040 GPIOs work for SCL/SDA (no fixed hardware I2C pins required)

# Probe EC over DBGR/SMB (automatically sends 50 ms wake waveform)
PYTHONPATH=host python3 -m ite_prog.cli --smb-scl GP16 --smb-sda GP17 probe

# Dump EC firmware over DBGR/SMB
PYTHONPATH=host python3 -m ite_prog.cli --smb-scl GP16 --smb-sda GP17 dump ec_smb_backup.bin

# Scan & dump an ITE PD IC bridged through the EC over DBGR/SMB
PYTHONPATH=host python3 -m ite_prog.cli --smb-scl GP16 --smb-sda GP17 pd-scan
PYTHONPATH=host python3 -m ite_prog.cli --smb-scl GP16 --smb-sda GP17 pd-dump pd_backup.bin --i2c-ch 3 --i2c-addr 0x80

# --- ITE USB-PD IC (via EC I2C bridge over DBGR/EPP) ---

# Scan all 6 EC SMBus/I2C channels (0..5) for connected I2C devices
PYTHONPATH=host python3 -m ite_prog.cli -m my_board.json pd-scan

# Probe an ITE PD IC (e.g. EC channel 3, 8-bit I2C address 0x80)
PYTHONPATH=host python3 -m ite_prog.cli -m my_board.json pd-probe --i2c-ch 3 --i2c-addr 0x80

# Dump existing PD firmware (size auto-detected from PD chip ID)
PYTHONPATH=host python3 -m ite_prog.cli -m my_board.json pd-dump pd_backup.bin --i2c-ch 3 --i2c-addr 0x80

# Erase, program, verify, commit signature, and WDT-reset PD IC
PYTHONPATH=host python3 -m ite_prog.cli -m my_board.json pd-flash new_pd.bin --i2c-ch 3 --i2c-addr 0x80
```
