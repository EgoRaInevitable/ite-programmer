"""High-level ITE EC DBGR & Follow Mode SPI flash operations (dump, erase, flash, verify)."""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Callable, Optional, Tuple

from .protocol import ProtocolError, Rp2040Client

# Verified DBGR register map (IT5570 / IT85xx / system76 ecflash / i2ite)
REG_CHIPIDH = 0x00
REG_CHIPIDL = 0x01
REG_CHIPVER = 0x02
REG_ECINDAR0 = 0x04
REG_ECINDAR1 = 0x05
REG_ECINDAR2 = 0x06
REG_ECINDAR3 = 0x07
REG_ECINDDR = 0x08
REG_BREAK = 0x27
REG_ECMSADDR0 = 0x2E
REG_ECMSADDR1 = 0x2F
REG_ECMSDATA = 0x30
REG_ECMSADDR2 = 0x80

# Informational table of common ITE EC Chip IDs and typical internal flash sizes
KNOWN_CHIPS: dict[int, Tuple[str, int]] = {
    0x5121: ("IT5121E", 128 * 1024),
    0x5125: ("IT5125E", 256 * 1024),
    0x5126: ("IT5126E", 256 * 1024),
    0x5570: ("IT5570E", 128 * 1024),
    0x5571: ("IT5571E", 128 * 1024),
    0x8226: ("IT8226E", 128 * 1024),
    0x8227: ("IT8227E", 128 * 1024),
    0x8386: ("IT8386E", 192 * 1024),
    0x8512: ("IT8512E/F (Ext SPI)", 128 * 1024),
    0x8518: ("IT8518E (Ext SPI)", 128 * 1024),
    0x8528: ("IT8528E (Ext SPI)", 128 * 1024),
    0x8580: ("IT8580E", 128 * 1024),
    0x8585: ("IT8585E", 128 * 1024),
    0x8586: ("IT8586E", 128 * 1024),
    0x8587: ("IT8587E", 128 * 1024),
    0x8886: ("IT8886E", 128 * 1024),
    0x8985: ("IT8985E", 128 * 1024),
    0x8987: ("IT8987E", 128 * 1024),
    0x8995: ("IT8995E", 128 * 1024),
}

ProgressCallback = Callable[[str, int, int], None]
LogCallback = Callable[[str], None]


@dataclass
class ChipInfo:
    chip_id: int
    chip_ver_raw: int
    jedec_id: bytes
    chip_name: str
    default_size: int

    @property
    def revision_nibble(self) -> int:
        return self.chip_ver_raw & 0x0F

    @property
    def flash_size_code(self) -> int:
        return (self.chip_ver_raw >> 4) & 0x0F


class IteDbgr:
    """High-level ITE DBGR/EPP flash controller built over Rp2040Client."""

    def __init__(self, client: Rp2040Client):
        self.client = client
        self._follow_active = False
        self._follow_cs_low = False

    def read_chip_id(self) -> Tuple[int, int]:
        id_h = self.client.dbgr_read_reg(REG_CHIPIDH)
        id_l = self.client.dbgr_read_reg(REG_CHIPIDL)
        ver = self.client.dbgr_read_reg(REG_CHIPVER)
        return ((id_h << 8) | id_l), ver

    def detect_ecms_3byte(self) -> bool:
        """Auto-detect whether ECMS peripheral access (0x2000) requires 24-bit addr2=0xF0."""
        chip_id, _ = self.read_chip_id()
        exp_h = (chip_id >> 8) & 0xFF
        exp_l = chip_id & 0xFF
        if self.read_xram_byte(0x2000) == exp_h and self.read_xram_byte(0x2001) == exp_l:
            return False
        self.client.dbgr_write_reg(REG_ECMSADDR2, 0xF0)
        if self.read_xram_byte(0x2000) == exp_h and self.read_xram_byte(0x2001) == exp_l:
            return True
        return False

    def read_xram_byte(self, addr: int, ecms_3byte: bool = False) -> int:
        if ecms_3byte:
            self.client.dbgr_write_reg(REG_ECMSADDR2, ((addr >> 16) & 0xFF) or 0xF0)
        self.client.dbgr_write_reg(REG_ECMSADDR1, (addr >> 8) & 0xFF)
        self.client.dbgr_write_reg(REG_ECMSADDR0, addr & 0xFF)
        return self.client.dbgr_read_reg(REG_ECMSDATA)

    def write_xram_byte(self, addr: int, val: int, ecms_3byte: bool = False) -> None:
        if ecms_3byte:
            self.client.dbgr_write_reg(REG_ECMSADDR2, ((addr >> 16) & 0xFF) or 0xF0)
        self.client.dbgr_write_reg(REG_ECMSADDR1, (addr >> 8) & 0xFF)
        self.client.dbgr_write_reg(REG_ECMSADDR0, addr & 0xFF)
        self.client.dbgr_write_reg(REG_ECMSDATA, val & 0xFF)

    def ec_reset(self) -> None:
        self.client.dbgr_write_reg(REG_BREAK, 0x80)

    def disable_watchdog(self) -> None:
        """Disable the EC internal watchdog timer (ETWCTRL 0x1F05 = 0x30) for hot-plug safety."""
        ecms_3byte = self.detect_ecms_3byte()
        self.write_xram_byte(0x1F05, 0x30, ecms_3byte=ecms_3byte)

    # --- Follow Mode SPI Bus ---

    def _set_ecindar(self, addr32: int) -> None:
        self.client.dbgr_write_reg(REG_ECINDAR3, (addr32 >> 24) & 0xFF)
        self.client.dbgr_write_reg(REG_ECINDAR2, (addr32 >> 16) & 0xFF)
        self.client.dbgr_write_reg(REG_ECINDAR1, (addr32 >> 8) & 0xFF)
        self.client.dbgr_write_reg(REG_ECINDAR0, addr32 & 0xFF)

    def enter_follow_mode(self, external_spi: bool = False) -> None:
        if external_spi:
            # Ensure external SPI interface isn't tri-stated (matches i2ite.py FLHCTRL3R)
            try:
                flhctrl3 = self.read_xram_byte(0x1063)
                flhctrl3 = (flhctrl3 & ~0x01) | 0x08
                self.write_xram_byte(0x1063, flhctrl3)
            except ProtocolError:
                pass
        base = 0xFFFF_FE00 if external_spi else 0x7FFF_FE00
        self._set_ecindar(base)
        self.client.dbgr_write_reg(REG_ECINDDR, 0x00)
        self._follow_active = True
        self._follow_cs_low = False

    def exit_follow_mode(self) -> None:
        if self._follow_active:
            try:
                self.spi_cs_high()
                self._set_ecindar(0x0000_0000)
            finally:
                self._follow_active = False
                self._follow_cs_low = False

    def spi_cs_high(self) -> None:
        if self._follow_cs_low:
            self.client.dbgr_write_reg(REG_ECINDAR1, 0xFE)
            self._follow_cs_low = False
        self.client.dbgr_write_reg(REG_ECINDDR, 0x00)

    def spi_write(self, data: bytes) -> None:
        if not self._follow_cs_low:
            self.client.dbgr_write_reg(REG_ECINDAR1, 0xFD)
            self._follow_cs_low = True
        self.client.epp_addr_write(REG_ECINDDR)
        self.client.epp_data_write(data)

    def spi_read(self, length: int) -> bytes:
        if not self._follow_cs_low:
            self.client.dbgr_write_reg(REG_ECINDAR1, 0xFD)
            self._follow_cs_low = True
        self.client.epp_addr_write(REG_ECINDDR)
        return self.client.epp_data_read(length)

    def spi_read_status(self) -> int:
        self.spi_cs_high()
        self.spi_write(b"\x05")
        return self.spi_read(1)[0]

    def spi_wait_ready(self, timeout_s: float = 10.0) -> int:
        deadline = time.monotonic() + timeout_s
        while True:
            sr = self.spi_read_status()
            if (sr & 0x01) == 0:
                return sr
            if time.monotonic() > deadline:
                raise ProtocolError(f"SPI flash busy timeout (RDSR=0x{sr:02X})")
            time.sleep(0.002)

    def spi_write_enable(self) -> None:
        self.spi_cs_high()
        self.spi_write(b"\x06")
        deadline = time.monotonic() + 2.0
        while True:
            sr = self.spi_read_status()
            if (sr & 0x03) == 0x02:
                return
            if time.monotonic() > deadline:
                raise ProtocolError(f"SPI WREN failed (RDSR=0x{sr:02X})")

    def spi_write_disable(self) -> None:
        self.spi_cs_high()
        self.spi_write(b"\x04")
        deadline = time.monotonic() + 2.0
        while True:
            sr = self.spi_read_status()
            if (sr & 0x03) == 0x00:
                return
            if time.monotonic() > deadline:
                raise ProtocolError(f"SPI WRDI failed (RDSR=0x{sr:02X})")

    def spi_read_jedec_id(self) -> bytes:
        self.spi_cs_high()
        self.spi_write(b"\x9F")
        jedec = self.spi_read(3)
        self.spi_cs_high()
        return jedec

    def probe(self, external_spi: bool = False) -> ChipInfo:
        chip_id, ver = self.read_chip_id()
        if chip_id in (0x0000, 0xFFFF):
            raise ProtocolError(
                f"Invalid ITE Chip ID 0x{chip_id:04X} — check wiring, GND, VSTBY power, and strap pins"
            )

        self.enter_follow_mode(external_spi=external_spi)
        try:
            jedec = self.spi_read_jedec_id()
        finally:
            self.exit_follow_mode()

        name, default_size = KNOWN_CHIPS.get(chip_id, (f"ITE IT{chip_id:04X}", 128 * 1024))
        # IT5570/5571 often encode 256 KiB in CHIPVER high nibble or JEDEC
        if chip_id in (0x5570, 0x5571) and ((ver >> 4) & 0x0F) >= 2:
            default_size = 256 * 1024
        if external_spi and jedec[0] not in (0x00, 0xFF) and 0x10 <= jedec[2] <= 0x19:
            default_size = 1 << jedec[2]

        return ChipInfo(
            chip_id=chip_id,
            chip_ver_raw=ver,
            jedec_id=jedec,
            chip_name=name,
            default_size=default_size,
        )

    def dump_flash(
        self,
        size: int,
        start_addr: int = 0,
        external_spi: bool = False,
        progress: Optional[ProgressCallback] = None,
        cancel_check: Optional[Callable[[], bool]] = None,
    ) -> bytes:
        if size <= 0:
            raise ValueError("Dump size must be positive")
        self.enter_follow_mode(external_spi=external_spi)
        try:
            self.spi_cs_high()
            cmd = bytes([
                0x0B,
                (start_addr >> 16) & 0xFF,
                (start_addr >> 8) & 0xFF,
                start_addr & 0xFF,
                0x00,  # Fast Read dummy byte
            ])
            self.spi_write(cmd)

            out = bytearray()
            chunk_size = min(1024, self.client.max_chunk)
            while len(out) < size:
                if cancel_check and cancel_check():
                    raise InterruptedError("Dump cancelled by user")
                take = min(chunk_size, size - len(out))
                out.extend(self.spi_read(take))
                if progress:
                    progress("Reading flash", len(out), size)
            return bytes(out)
        finally:
            self.exit_follow_mode()

    def _erase_sector(self, opcode: int, addr: int) -> None:
        self.spi_write_enable()
        self.spi_cs_high()
        self.spi_write(bytes([opcode, (addr >> 16) & 0xFF, (addr >> 8) & 0xFF, addr & 0xFF]))
        self.spi_cs_high()
        self.spi_wait_ready(timeout_s=5.0)
        self.spi_write_disable()

    def _erase_chip(self, opcode: int) -> None:
        self.spi_write_enable()
        self.spi_cs_high()
        self.spi_write(bytes([opcode]))
        self.spi_cs_high()
        self.spi_wait_ready(timeout_s=30.0)
        self.spi_write_disable()

    def flash_firmware(
        self,
        image: bytes,
        external_spi: bool = False,
        erase_mode: str = "sector_1k",
        prog_mode: str = "auto",
        verify: bool = True,
        progress: Optional[ProgressCallback] = None,
        log: Optional[LogCallback] = None,
        cancel_check: Optional[Callable[[], bool]] = None,
    ) -> None:
        """Erase, program, and optionally verify firmware image onto ITE EC flash.

        erase_mode: 'sector_1k' (0xD7), 'sector_4k' (0x20), 'chip_60' (0x60), 'chip_c7' (0xC7)
        prog_mode:  'auto', 'aai' (0xAD), 'page' (0x02)
        """
        def _log(msg: str) -> None:
            if log:
                log(msg)

        if not image:
            raise ValueError("Firmware image is empty")

        if prog_mode == "auto":
            use_aai = not external_spi
        elif prog_mode == "aai":
            use_aai = True
        elif prog_mode == "page":
            use_aai = False
        else:
            raise ValueError(f"Unknown prog_mode: {prog_mode}")

        rom_len = len(image)
        if use_aai and (rom_len % 2 != 0):
            image = image + b"\xFF"
            rom_len = len(image)

        # Disable EC internal watchdog so hot-plugged DBGR/SMB flashing cannot be interrupted
        try:
            self.disable_watchdog()
        except ProtocolError:
            pass

        # Read existing flash first so we can skip unchanged/erased sectors
        _log(f"Reading current flash ({rom_len} bytes) before erase...")
        current = self.dump_flash(
            rom_len,
            external_spi=external_spi,
            progress=lambda _s, cur, tot: progress("Pre-read", cur, tot) if progress else None,
            cancel_check=cancel_check,
        )
        if current == image:
            _log("Flash contents already match firmware image identically; nothing to write.")
            return

        self.enter_follow_mode(external_spi=external_spi)
        try:
            # --- 1. Erase ---
            if erase_mode in ("chip_60", "chip_c7"):
                op = 0x60 if erase_mode == "chip_60" else 0xC7
                _log(f"Issuing Chip Erase (0x{op:02X})...")
                if progress:
                    progress("Chip erase", 0, 1)
                self._erase_chip(op)
                if progress:
                    progress("Chip erase", 1, 1)
                # After full chip erase, everything is 0xFF
                erased_state = bytearray(b"\xFF" * rom_len)
            else:
                sec_size = 1024 if erase_mode == "sector_1k" else 4096
                opcode = 0xD7 if erase_mode == "sector_1k" else 0x20
                _log(f"Erasing sectors ({sec_size} B, cmd 0x{opcode:02X})...")
                erased_state = bytearray(current)
                erased_count = 0
                for addr in range(0, rom_len, sec_size):
                    if cancel_check and cancel_check():
                        raise InterruptedError("Flash cancelled during erase")
                    end = min(addr + sec_size, rom_len)
                    cur_slice = current[addr:end]
                    tgt_slice = image[addr:end]
                    if cur_slice == tgt_slice:
                        # Sector already matches target!
                        pass
                    elif all(b == 0xFF for b in cur_slice):
                        # Already blank
                        pass
                    else:
                        self._erase_sector(opcode, addr)
                        erased_state[addr:end] = b"\xFF" * (end - addr)
                        erased_count += 1
                    if progress:
                        progress("Erasing", end, rom_len)
                _log(f"Erased {erased_count} sector(s).")

            # --- 2. Program ---
            if use_aai:
                _log("Programming via accelerated AAI Word Program (0xAD)...")
                # Program only spans that differ from erased_state (skipping 0xFF runs)
                chunk_max = min(512, self.client.max_chunk - 4)
                chunk_max &= ~1  # even length

                # Find contiguous dirty regions (aligned to 2-byte words)
                pos = 0
                written_bytes = 0
                while pos < rom_len:
                    if cancel_check and cancel_check():
                        raise InterruptedError("Flash cancelled during program")
                    # Skip words that already match
                    if erased_state[pos] == image[pos] and erased_state[pos + 1] == image[pos + 1]:
                        pos += 2
                        if progress and (pos % 1024 == 0 or pos == rom_len):
                            progress("Programming (AAI)", pos, rom_len)
                        continue

                    # Start a new AAI run at `pos`
                    run_start = pos
                    run_end = pos
                    while run_end < rom_len:
                        if (
                            erased_state[run_end] == image[run_end]
                            and erased_state[run_end + 1] == image[run_end + 1]
                        ):
                            # Check if at least 16 matching bytes ahead before breaking AAI run
                            look = min(run_end + 16, rom_len)
                            if erased_state[run_end:look] == image[run_end:look]:
                                break
                        run_end += 2

                    self.spi_write_enable()
                    # Ensure host-side shadow state knows firmware will toggle CS directly
                    self._follow_cs_low = True
                    first = True
                    cur = run_start
                    while cur < run_end:
                        if cancel_check and cancel_check():
                            self.spi_write_disable()
                            raise InterruptedError("Flash cancelled during program")
                        end = min(cur + chunk_max, run_end)
                        self.client.spi_follow_aai_program(first, cur, image[cur:end])
                        first = False
                        written_bytes += end - cur
                        cur = end
                        if progress:
                            progress("Programming (AAI)", cur, rom_len)
                    self.spi_write_disable()
                    pos = run_end
                _log(f"Programmed {written_bytes} bytes via AAI.")
            else:
                _log("Programming via accelerated Page Program (0x02)...")
                written_bytes = 0
                for addr in range(0, rom_len, 256):
                    if cancel_check and cancel_check():
                        raise InterruptedError("Flash cancelled during program")
                    end = min(addr + 256, rom_len)
                    page_data = image[addr:end]
                    if erased_state[addr:end] == page_data:
                        if progress:
                            progress("Programming (Page)", end, rom_len)
                        continue
                    self._follow_cs_low = True
                    self.client.spi_follow_page_program(addr, page_data)
                    written_bytes += len(page_data)
                    if progress:
                        progress("Programming (Page)", end, rom_len)
                _log(f"Programmed {written_bytes} bytes via Page Program.")
        finally:
            self.exit_follow_mode()

        # --- 3. Verify ---
        if verify:
            _log("Verifying flash contents...")
            readback = self.dump_flash(
                rom_len,
                external_spi=external_spi,
                progress=lambda _s, cur, tot: progress("Verifying", cur, tot) if progress else None,
                cancel_check=cancel_check,
            )
            if readback != image:
                for i in range(rom_len):
                    if readback[i] != image[i]:
                        raise ProtocolError(
                            f"Verification mismatch at 0x{i:06X}: expected 0x{image[i]:02X}, got 0x{readback[i]:02X}"
                        )
            _log("Verification PASSED (100% match).")
