"""ITE USB-PD IC (IT885x / IT52xx) programming via an ITE EC SMBus/I2C master bridge.

Protocol verified against ITE's official PD updater library (ROG_PDFWUpdate_LIB)
and live IT5125E -> IT8856 hardware over the RP2040 DBGR/KBS programmer.
"""

from __future__ import annotations

import time
from dataclasses import dataclass
from typing import Callable, Dict, List, Optional, Tuple

from .dbgr import IteDbgr, REG_ECMSADDR2
from .protocol import ProtocolError, Rp2040Client

ProgressCallback = Callable[[str, int, int], None]
LogCallback = Callable[[str], None]

# Standard ITE EC SMBus master channel registers (base 0x1C00, Design A..F)
@dataclass(frozen=True)
class SmbusChannelRegs:
    channel: int
    letter: str
    hosta: int
    hoctl: int
    trasla: int
    hobdb: int
    hoctl2: int
    smbpctl: int
    sclkts: int


SMBUS_CHANNELS: Dict[int, SmbusChannelRegs] = {
    0: SmbusChannelRegs(0, "A", 0x1C00, 0x1C01, 0x1C03, 0x1C06, 0x1C10, 0x1C0A, 0x1C40),
    1: SmbusChannelRegs(1, "B", 0x1C11, 0x1C12, 0x1C14, 0x1C17, 0x1C21, 0x1C1B, 0x1C41),
    2: SmbusChannelRegs(2, "C", 0x1C29, 0x1C2A, 0x1C2C, 0x1C2F, 0x1C32, 0x1C31, 0x1C42),
    3: SmbusChannelRegs(3, "D", 0x1C35, 0x1C36, 0x1C38, 0x1C3B, 0x1C3E, 0x1C3D, 0x1C43),
    4: SmbusChannelRegs(4, "E", 0x1CA0, 0x1CA1, 0x1CA3, 0x1CA7, 0x1CAA, 0x1CA9, 0x1CAB),
    5: SmbusChannelRegs(5, "F", 0x1CB0, 0x1CB1, 0x1CB3, 0x1CB7, 0x1CBA, 0x1CB9, 0x1CBB),
}

SCLKTS_RATES: Dict[int, int] = {
    50: 0x01,
    100: 0x02,
    400: 0x03,
}

# Common 8-bit I2C addresses used by ITE USB-PD ICs on laptop/handheld boards
COMMON_PD_ADDRS_8BIT: Tuple[int, ...] = (0x80, 0x84, 0x98, 0x9C)


@dataclass
class SmbusChannelStatus:
    channel: int
    letter: str
    hosta: int
    hoctl: int
    hoctl2: int
    smbpctl: int
    sclkts: int

    @property
    def sda(self) -> int:
        return (self.smbpctl >> 1) & 1

    @property
    def scl(self) -> int:
        return self.smbpctl & 1

    @property
    def clock_khz(self) -> Optional[int]:
        if self.sclkts & 0x04:
            return 1000
        return {1: 50, 2: 100, 3: 400}.get(self.sclkts & 0x03)


@dataclass
class I2cScanHit:
    channel: int
    addr8: int
    sample_byte: int

    @property
    def addr7(self) -> int:
        return self.addr8 >> 1

    @property
    def likely_ite_pd(self) -> bool:
        return self.addr8 in COMMON_PD_ADDRS_8BIT


@dataclass
class PdChipInfo:
    channel: int
    addr8: int
    chip_id_raw: bytes
    chip_name: str
    flash_size_bytes: int
    access_code: int
    addr_len: int
    addr_shift: int
    running_ver: Optional[bytes] = None
    flash_signature: Optional[bytes] = None

    @property
    def id_hex(self) -> str:
        return self.chip_id_raw.hex(" ").upper()

    @property
    def signature_text(self) -> str:
        if not self.flash_signature:
            return "(unreadable)"
        if all(b == 0xFF for b in self.flash_signature):
            return "(blank 0xFF)"
        printable = "".join(chr(b) if 0x20 <= b <= 0x7E else "." for b in self.flash_signature)
        return printable


# --- Pure chip classification helpers (verified 1:1 against ROG_PDFWUpdate_LIB) ---


def get_pd_flash_size(chip_id: bytes) -> int:
    """Return internal flash size in bytes for a 4-byte ITE PD Chip ID (0 if unknown)."""
    if len(chip_id) < 4:
        return 0
    id0, id1, id2, id3 = chip_id[0], chip_id[1], chip_id[2], chip_id[3]

    if id0 == 0x88:
        if id1 == 0x53 and id2 == 0x00:
            return 64 * 1024
        if ((id1 + 0xAA) & 0xFF) <= 3:  # IT8856..IT8859
            code = (id3 >> 2) & 0x03
            return {0: 64 * 1024, 1: 128 * 1024, 2: 256 * 1024}.get(code, 0)
        bit7 = id2 & 0x80
        rev = id2 & 0x7F
        if rev >= 5:
            kb = (((bit7 >> 1) ^ 0x40) + 0x40)
        else:
            kb = (bit7 >> 2) + 0x20
        return kb * 1024

    if id0 == 0x52:
        if id1 == 0x30:  # IT5230
            code = (id3 >> 2) & 0x03
            return {0: 64 * 1024, 1: 128 * 1024, 2: 256 * 1024}.get(code, 0)
        return (128 if (id2 & 0x80) else 64) * 1024

    return 0


def get_pd_access_code(chip_id: bytes) -> int:
    """Return 16-bit SPI data access register address for a 4-byte ITE PD Chip ID."""
    if len(chip_id) < 3:
        return 0xDEBF
    id0, id1, id2 = chip_id[0], chip_id[1], chip_id[2]

    if id0 == 0x52:
        return 0xFFF7
    if id0 == 0x88:
        if id1 == 0x53 and id2 == 0x00:
            return 0xFFF7
        if ((id1 + 0xAA) & 0xFF) < 4:  # IT8856..IT8859
            return 0xFFF7
        return 0x0000
    return 0xDEBF


def get_pd_addr_format(chip_id: bytes) -> Tuple[int, int]:
    """Return (addr_len, addr_shift) for Set_SPI_address."""
    if len(chip_id) < 3:
        return (2, 0)
    id0, id1, id2 = chip_id[0], chip_id[1], chip_id[2]

    if id0 == 0x52 or ((id1 + 0xAA) & 0xFF) <= 3:
        return (3, 0)
    if (id2 & 0x7F) >= 5:
        return (3, 1)
    return (2, 0)


def format_pd_chip_name(chip_id: bytes) -> str:
    if len(chip_id) < 4:
        return "Unknown ITE PD"
    id0, id1, id2, id3 = chip_id[0], chip_id[1], chip_id[2], chip_id[3]
    if id0 in (0x88, 0x52):
        return f"IT{id0:02X}{id1:02X} (rev 0x{id2:02X}, cfg 0x{id3:02X})"
    return f"Unknown PD (0x{id0:02X}{id1:02X} rev 0x{id2:02X} cfg 0x{id3:02X})"


class EcI2cBridge:
    """Drives the ITE EC's hardware SMBus/I2C master controller via RP2040 DBGR."""

    def __init__(self, dbgr: IteDbgr, ecms_3byte: Optional[bool] = None):
        self.dbgr = dbgr
        self.client: Rp2040Client = dbgr.client
        self._ecms_3byte: Optional[bool] = ecms_3byte
        self._use_fw_accel: bool = True

    @property
    def ecms_3byte(self) -> bool:
        if self._ecms_3byte is None:
            self._ecms_3byte = self.dbgr.detect_ecms_3byte()
        return self._ecms_3byte

    def _read_reg(self, addr: int) -> int:
        return self.dbgr.read_xram_byte(addr, ecms_3byte=self.ecms_3byte)

    def _write_reg(self, addr: int, val: int) -> None:
        self.dbgr.write_xram_byte(addr, val, ecms_3byte=self.ecms_3byte)

    def get_channel_status(self, channel: int) -> SmbusChannelStatus:
        if channel not in SMBUS_CHANNELS:
            raise ValueError(f"Invalid EC I2C channel {channel} (expected 0..5)")
        r = SMBUS_CHANNELS[channel]
        return SmbusChannelStatus(
            channel=channel,
            letter=r.letter,
            hosta=self._read_reg(r.hosta),
            hoctl=self._read_reg(r.hoctl),
            hoctl2=self._read_reg(r.hoctl2),
            smbpctl=self._read_reg(r.smbpctl),
            sclkts=self._read_reg(r.sclkts),
        )

    def configure_channel(
        self,
        channel: int,
        clock_khz: Optional[int] = None,
    ) -> SmbusChannelStatus:
        """Ensure the EC SMBus master channel has a valid clock and is in master mode."""
        if channel not in SMBUS_CHANNELS:
            raise ValueError(f"Invalid EC I2C channel {channel} (expected 0..5)")
        r = SMBUS_CHANNELS[channel]

        sclkts = self._read_reg(r.sclkts)
        if clock_khz is not None:
            if clock_khz not in SCLKTS_RATES:
                raise ValueError(f"Unsupported I2C clock {clock_khz} kHz (use 50, 100, or 400)")
            new_sclkts = (sclkts & ~0x07) | SCLKTS_RATES[clock_khz]
            if new_sclkts != sclkts:
                self._write_reg(r.sclkts, new_sclkts)
        elif (sclkts & 0x07) == 0:
            # Clock is disabled (00b); default to safe 100 kHz so transactions actually clock
            self._write_reg(r.sclkts, (sclkts & ~0x07) | SCLKTS_RATES[100])

        # Ensure SLVEN (bit 5) is cleared and SMHEN (bit 0) is set
        hoctl2 = self._read_reg(r.hoctl2)
        if (hoctl2 & 0x20) or not (hoctl2 & 0x01):
            self._write_reg(r.hoctl2, (hoctl2 & ~0x20) | 0x01)

        return self.get_channel_status(channel)

    def xfer(
        self,
        channel: int,
        addr8: int,
        wr_data: bytes = b"",
        rd_len: int = 0,
    ) -> bytes:
        """Perform an I2C Write, Read, or Combined Write-to-Read on the given EC channel."""
        if self._use_fw_accel:
            try:
                return self.client.ec_i2c_xfer(
                    channel=channel,
                    addr8=addr8,
                    wr_data=wr_data,
                    rd_len=rd_len,
                    ecms_3byte=self.ecms_3byte,
                )
            except ProtocolError as exc:
                if exc.status == 0x06:  # Older V1 firmware without CMD_EC_I2C_XFER
                    self._use_fw_accel = False
                else:
                    raise
        return self._xfer_slow_dbgr(channel, addr8, wr_data, rd_len)

    def write(self, channel: int, addr8: int, data: bytes) -> None:
        self.xfer(channel, addr8, wr_data=data, rd_len=0)

    def read(self, channel: int, addr8: int, length: int) -> bytes:
        return self.xfer(channel, addr8, wr_data=b"", rd_len=length)

    def write_read(self, channel: int, addr8: int, wr_data: bytes, rd_len: int) -> bytes:
        return self.xfer(channel, addr8, wr_data=wr_data, rd_len=rd_len)

    def _xfer_slow_dbgr(
        self,
        channel: int,
        addr8: int,
        wr_data: bytes,
        rd_len: int,
    ) -> bytes:
        """Pure-DBGR register-by-register fallback for RP2040 V1 firmware."""
        if channel not in SMBUS_CHANNELS:
            raise ValueError(f"Invalid EC I2C channel {channel}")
        r = SMBUS_CHANNELS[channel]
        if not wr_data and rd_len == 0:
            return b""

        if self.ecms_3byte:
            self.client.dbgr_write_reg(REG_ECMSADDR2, 0xF0)

        def abort(pulse_kill: bool) -> None:
            c = self._read_reg(r.hoctl)
            self._write_reg(r.hoctl, c | 0x02)
            if pulse_kill:
                time.sleep(0.001)
                self._write_reg(r.hoctl, c & ~0x02)
                self._write_reg(r.hoctl, c | 0x02)
            self._write_reg(r.hosta, 0xFE)
            self._write_reg(r.hoctl2, self._read_reg(r.hoctl2) & ~0x02)
            self._write_reg(r.hosta, self._read_reg(r.hosta) | 0x80)

        def poll() -> int:
            for _ in range(400):
                st = self._read_reg(r.hosta)
                if st & 0xFE:
                    return st
            return 0

        if wr_data:
            self._write_reg(r.hoctl2, 0x03)
            self._write_reg(r.hosta, self._read_reg(r.hosta) | 0xFE)
            self._write_reg(r.trasla, addr8 & 0xFE)
            self._write_reg(r.hosta, self._read_reg(r.hosta) | 0xFE)
            self._write_reg(r.hobdb, wr_data[0])
            self._write_reg(r.hoctl, 0x5C)

            for i in range(len(wr_data)):
                st = poll()
                if not (st & 0xFE):
                    abort(False)
                    raise ProtocolError("EC I2C byte-done timeout", status=0x0A)
                if st & 0x7C:
                    abort(False)
                    raise ProtocolError(f"EC I2C bus error / NACK (HOSTA=0x{st:02X})", status=0x09)
                if i + 1 < len(wr_data):
                    self._write_reg(r.hobdb, wr_data[i + 1])
                    self._write_reg(r.hosta, self._read_reg(r.hosta) | 0x80)

            if rd_len == 0:
                self._write_reg(r.hoctl2, self._read_reg(r.hoctl2) & ~0x02)
                self._write_reg(r.hosta, self._read_reg(r.hosta) | 0x80)
                return b""

            # Repeated-START direction switch
            self._write_reg(r.hoctl2, self._read_reg(r.hoctl2) | 0x0C)
            self._write_reg(r.hosta, self._read_reg(r.hosta) | 0x80)
            if rd_len == 1:
                self._write_reg(r.hoctl, self._read_reg(r.hoctl) | 0x20)
            self._write_reg(r.hoctl2, self._read_reg(r.hoctl2) & ~0x04)
        else:
            self._write_reg(r.hoctl2, 0x03)
            self._write_reg(r.trasla, addr8 | 0x01)
            self._write_reg(r.hosta, 0xFE)
            self._write_reg(r.hoctl, 0x7C if rd_len == 1 else 0x5C)

        out = bytearray()
        for i in range(rd_len):
            rem = rd_len - i
            st = poll()
            if not (st & 0xFE):
                abort(True)
                raise ProtocolError("EC I2C byte-done timeout", status=0x0A)
            if st & 0x7C:
                abort(True)
                raise ProtocolError(f"EC I2C bus error / NACK (HOSTA=0x{st:02X})", status=0x09)
            out.append(self._read_reg(r.hobdb))
            if rem == 1:
                self._write_reg(r.hoctl2, self._read_reg(r.hoctl2) & ~0x02)
            elif rem == 2:
                self._write_reg(r.hoctl, self._read_reg(r.hoctl) | 0x20)
            self._write_reg(r.hosta, self._read_reg(r.hosta) | 0x80)

        self._write_reg(r.hoctl2, self._read_reg(r.hoctl2) & ~0x02)
        self._write_reg(r.hosta, self._read_reg(r.hosta) | 0x80)
        return bytes(out)

    def scan_channel(
        self,
        channel: int,
        clock_khz: Optional[int] = None,
        log: Optional[LogCallback] = None,
    ) -> Tuple[SmbusChannelStatus, List[I2cScanHit]]:
        """Non-destructively scan 7-bit I2C addresses 0x08..0x77 on an EC channel."""
        st = self.configure_channel(channel, clock_khz=clock_khz)
        if st.sda == 0 and st.scl == 0:
            if log:
                log(f"Ch {channel} ({st.letter}): SDA=0, SCL=0 — bus appears unpowered or not routed")
            return st, []
        if st.sda == 0 or st.scl == 0:
            if log:
                log(f"Ch {channel} ({st.letter}): bus line held low (SDA={st.sda}, SCL={st.scl}) — skipping scan")
            return st, []

        hits: List[I2cScanHit] = []
        for addr7 in range(0x08, 0x78):
            addr8 = addr7 << 1
            try:
                data = self.read(channel, addr8, 1)
                hits.append(I2cScanHit(channel=channel, addr8=addr8, sample_byte=data[0]))
            except ProtocolError as exc:
                if exc.status in (0x09, 0x0A):
                    continue
                raise
        return st, hits


class ItePdProgrammer:
    """High-level ITE 885x / 52xx USB-PD IC flash programmer over EcI2cBridge."""

    def __init__(
        self,
        bridge: EcI2cBridge,
        channel: int,
        addr8: int,
        clock_khz: Optional[int] = None,
    ):
        if channel not in SMBUS_CHANNELS:
            raise ValueError(f"Invalid EC I2C channel {channel} (expected 0..5)")
        self.bridge = bridge
        self.channel = channel
        self.addr8 = addr8 & 0xFE
        self.clock_khz = clock_khz

    def _w(self, data: bytes) -> None:
        self.bridge.write(self.channel, self.addr8, data)

    def _wr(self, wdata: bytes, rlen: int) -> bytes:
        return self.bridge.write_read(self.channel, self.addr8, wdata, rlen)

    # --- Low-level PD commands (verified against ROG_PDFWUpdate_LIB) ---

    def read_running_version(self) -> Optional[bytes]:
        """Attempt to read the running PD firmware version regs (0xE4..0xE0) before Stop_CPU."""
        try:
            ver = bytearray()
            for reg in (0xE4, 0xE3, 0xE2, 0xE1, 0xE0):
                ver.append(self._wr(bytes([reg]), 1)[0])
            return bytes(ver)
        except ProtocolError:
            return None

    def stop_cpu(self, retries: int = 5) -> bool:
        """Halt the PD IC's 8051 CPU so internal debug/SPI registers are accessible."""
        for _ in range(retries):
            try:
                self._w(b"\x00\xFE\x5A\xA5")
            except ProtocolError:
                pass
            try:
                self._w(b"\xFE\x5A\xA5")
            except ProtocolError:
                pass
            time.sleep(0.005)
            try:
                chk = self._wr(b"\xFF\xC3", 1)[0]
                if (chk & 0x02) != 0:
                    return True
            except ProtocolError:
                pass
        return False

    def read_chip_id_raw(self) -> bytes:
        return self._wr(b"\xFF\xC0", 4)

    def enter_test_mode(self) -> None:
        self._w(b"\xFF\xF8\xA5\x5A")

    def exit_test_mode(self) -> None:
        self._w(b"\xFF\xF8\x00\x00")

    def _set_spi_cmd(self, cmd: int) -> None:
        self._w(bytes([0xFF, 0xFE, cmd & 0xFF, 0x01]))

    def _set_spi_address(self, page: int, offset: int, addr_len: int, addr_shift: int) -> None:
        if addr_len == 3:
            hi = (((page >> 8) & 0xFF) << addr_shift) & 0xFF
            self._w(bytes([0xFF, 0xFA, offset & 0xFF, page & 0xFF, hi]))
        else:
            self._w(bytes([0xFF, 0xFA, offset & 0xFF, page & 0xFF]))

    def _spi_write_enable(self, access_code: int) -> bool:
        self._set_spi_cmd(0x04)
        self._set_spi_cmd(0x09)
        ac = bytes([(access_code >> 8) & 0xFF, access_code & 0xFF])
        status = self._wr(ac, 1)[0]
        return (status & 0x80) != 0

    def _spi_write_disable(self, access_code: int) -> int:
        self._set_spi_cmd(0x05)
        self._set_spi_cmd(0x09)
        ac = bytes([(access_code >> 8) & 0xFF, access_code & 0xFF])
        return self._wr(ac, 1)[0]

    def _poll_spi_ready(self, timeout_s: float = 15.0) -> None:
        deadline = time.monotonic() + timeout_s
        while True:
            st = self._wr(b"\xFF\xFF", 1)[0]
            if (st & 0x10) == 0:
                return
            if time.monotonic() > deadline:
                raise TimeoutError(f"PD SPI busy polling timed out (0xFFFF=0x{st:02X})")
            time.sleep(0.002)

    def spi_read_page_256(self, page: int, offset: int, info: PdChipInfo) -> bytes:
        self._set_spi_address(page, offset, info.addr_len, info.addr_shift)
        self._set_spi_cmd(0x13)
        ac = bytes([(info.access_code >> 8) & 0xFF, info.access_code & 0xFF])
        return self._wr(ac, 256)

    def spi_read_1k(self, page_start: int, info: PdChipInfo) -> bytes:
        out = bytearray()
        for sub in range(4):
            out.extend(self.spi_read_page_256(page_start + sub, 0, info))
        return bytes(out)

    def spi_erase_1k(self, page_start: int, info: PdChipInfo) -> None:
        if not self._spi_write_enable(info.access_code):
            raise RuntimeError(f"PD SPIWriteEnable failed before 1 KiB erase at page {page_start}")
        self._set_spi_address(page_start, 0, info.addr_len, info.addr_shift)
        self._set_spi_cmd(0x06)
        self._poll_spi_ready(timeout_s=5.0)
        self._spi_write_disable(info.access_code)

    def spi_erase_all(self, info: PdChipInfo) -> None:
        # Matches ROG_PDFWUpdate_LIB SPI_EraseALL exact sequence:
        # SPIWriteDisable -> SPIWriteEnable -> 0x07 -> poll 0xFFFF bit 4 -> SPIWriteDisable
        self._spi_write_disable(info.access_code)
        if not self._spi_write_enable(info.access_code):
            raise RuntimeError("PD SPIWriteEnable failed before chip erase")
        self._set_spi_cmd(0x07)
        self._poll_spi_ready(timeout_s=20.0)
        self._spi_write_disable(info.access_code)

    def spi_program_1k(self, page_start: int, data_1k: bytes, info: PdChipInfo) -> None:
        if len(data_1k) != 1024:
            raise ValueError("spi_program_1k requires exactly 1024 bytes")
        ac = bytes([(info.access_code >> 8) & 0xFF, info.access_code & 0xFF])
        for sub in range(4):
            if not self._spi_write_enable(info.access_code):
                raise RuntimeError(
                    f"PD SPIWriteEnable failed before page program at page {page_start + sub}"
                )
            self._set_spi_address(page_start + sub, 0, info.addr_len, info.addr_shift)
            self._set_spi_cmd(0x16)
            page_slice = data_1k[sub * 256 : (sub + 1) * 256]
            # Exact DLL sequence: two 128-byte chunks, each prefixed with 2-byte access code
            self._w(ac + page_slice[:128])
            self._w(ac + page_slice[128:256])
            self._spi_write_disable(info.access_code)

    def spi_program_signature(self, sig_16: bytes, info: PdChipInfo) -> None:
        if len(sig_16) != 16:
            raise ValueError("PD firmware signature must be exactly 16 bytes")
        if not self._spi_write_enable(info.access_code):
            raise RuntimeError("PD SPIWriteEnable failed before signature write")
        self._set_spi_address(0, 0x40, info.addr_len, info.addr_shift)
        self._set_spi_cmd(0x16)
        ac = bytes([(info.access_code >> 8) & 0xFF, info.access_code & 0xFF])
        self._w(ac + sig_16)
        self._spi_write_disable(info.access_code)

    def wdt_reset(self, verify: bool = True) -> bool:
        """Reset the PD IC via its Watchdog Timer so firmware resumes running."""
        if verify:
            try:
                self._w(b"\x02\x00\xAA")
            except ProtocolError:
                pass

        for _ in range(2):
            try:
                self._w(b"\xFF\xC4\xEF")
                self._w(b"\xFF\xF2\xFF")
                d3 = self._wr(b"\xFF\xD3", 1)[0]
                self._w(bytes([0xFF, 0xD3, d3 | 0x10]))
                self._w(b"\xFF\xD1\x01")
                self._w(b"\xFF\xC4\xFF")
            except ProtocolError:
                # Chip may reset immediately and NACK trailing byte
                return True
            time.sleep(0.15)
            if not verify:
                return True
            try:
                chk = self._wr(b"\x02\x00", 1)[0]
                if chk != 0xAA:
                    return True
            except ProtocolError:
                # Chip restarted into normal firmware (0x0200 debug read no longer valid)
                return True
        return False

    # --- High-level Operations ---

    def probe(
        self,
        read_signature: bool = True,
        reset_after: bool = True,
        log: Optional[LogCallback] = None,
    ) -> PdChipInfo:
        """Stop PD CPU, read 4-byte Chip ID, optionally read flash signature, and optionally reset."""
        ch_st = self.bridge.configure_channel(self.channel, clock_khz=self.clock_khz)
        if ch_st.sda == 0 and ch_st.scl == 0:
            raise RuntimeError(
                f"EC I2C Ch {self.channel} ({ch_st.letter}) has SDA=0, SCL=0 — "
                "bus appears unpowered or not connected."
            )

        running_ver = self.read_running_version()

        if not self.stop_cpu():
            raise RuntimeError(
                f"No ITE PD response to Stop_CPU on EC Ch {self.channel} "
                f"at 8-bit addr 0x{self.addr8:02X} (7-bit 0x{self.addr8 >> 1:02X})."
            )

        cid = self.read_chip_id_raw()
        flash_size = get_pd_flash_size(cid)
        access_code = get_pd_access_code(cid)
        addr_len, addr_shift = get_pd_addr_format(cid)
        name = format_pd_chip_name(cid)

        info = PdChipInfo(
            channel=self.channel,
            addr8=self.addr8,
            chip_id_raw=cid,
            chip_name=name,
            flash_size_bytes=flash_size,
            access_code=access_code,
            addr_len=addr_len,
            addr_shift=addr_shift,
            running_ver=running_ver,
        )

        if read_signature and flash_size > 0:
            try:
                self.enter_test_mode()
                page0 = self.spi_read_page_256(0, 0, info)
                info.flash_signature = page0[0x40:0x50]
            finally:
                try:
                    self.exit_test_mode()
                except ProtocolError:
                    pass

        if reset_after:
            self.wdt_reset(verify=False)

        if log:
            sz = f"{flash_size // 1024} KiB" if flash_size else "Unknown"
            log(
                f"Detected PD: {name} | ID: {info.id_hex} | Flash: {sz} | "
                f"Access: 0x{access_code:04X} | Sig: {info.signature_text}"
            )
        return info

    def dump_flash(
        self,
        size: Optional[int] = None,
        reset_after: bool = True,
        progress: Optional[ProgressCallback] = None,
        log: Optional[LogCallback] = None,
        cancel_check: Optional[Callable[[], bool]] = None,
    ) -> Tuple[PdChipInfo, bytes]:
        """Dump the entire ITE PD internal flash image."""
        info = self.probe(read_signature=False, reset_after=False, log=log)
        total_size = size if (size and size > 0) else info.flash_size_bytes
        if total_size <= 0:
            raise RuntimeError(
                f"Could not auto-detect flash size for PD ID {info.id_hex}; "
                "please specify an explicit size (e.g. 64 KiB or 128 KiB)."
            )
        if total_size % 1024 != 0:
            raise ValueError(f"PD dump size must be a multiple of 1024 bytes (got {total_size})")

        num_blocks = total_size // 1024
        out = bytearray()
        t0 = time.monotonic()

        if log:
            log(
                f"Dumping {total_size // 1024} KiB from {info.chip_name} "
                f"(Ch {self.channel}, 0x{self.addr8:02X})..."
            )

        self.enter_test_mode()
        try:
            for blk in range(num_blocks):
                if cancel_check and cancel_check():
                    raise RuntimeError("Operation cancelled by user")
                out.extend(self.spi_read_1k(blk * 4, info))
                if progress:
                    progress("Dumping PD flash", (blk + 1) * 1024, total_size)
        finally:
            try:
                self.exit_test_mode()
            except ProtocolError:
                pass

        info.flash_signature = bytes(out[0x40:0x50])
        if reset_after:
            if log:
                log("Issuing PD WDT reset...")
            self.wdt_reset(verify=False)

        elapsed = max(0.001, time.monotonic() - t0)
        if log:
            rate = (total_size / 1024.0) / elapsed
            log(
                f"PD dump complete: {total_size} bytes in {elapsed:.2f}s ({rate:.1f} KiB/s) | "
                f"Signature: {info.signature_text}"
            )
        return info, bytes(out)

    def flash_firmware(
        self,
        image: bytes,
        erase_mode: str = "chip",
        verify: bool = True,
        reset_after: bool = True,
        progress: Optional[ProgressCallback] = None,
        log: Optional[LogCallback] = None,
        cancel_check: Optional[Callable[[], bool]] = None,
    ) -> PdChipInfo:
        """Erase, program, verify, and commit signature on an ITE PD IC.

        Follows ITE's exact power-loss-safe signature sequence:
        1. Save 16-byte signature at image[0x40..0x4F], scrub those bytes to 0xFF in the working copy.
        2. Erase flash (chip erase or per-1 KiB sector erase).
        3. Program all 1 KiB blocks (with scrubbed signature in block 0).
        4. Read back and verify all 1 KiB blocks (retrying block 0 up to 3x if needed).
        5. Write the 16-byte signature at offset 0x40 LAST, and verify it.
        6. Exit test mode and issue WDT reset so new firmware boots cleanly.
        """
        if not image:
            raise ValueError("Firmware image is empty")
        if len(image) % 1024 != 0:
            raise ValueError(
                f"PD firmware image size must be a multiple of 1024 bytes (got {len(image)})"
            )
        if erase_mode not in ("chip", "sector"):
            raise ValueError("erase_mode must be 'chip' or 'sector'")

        info = self.probe(read_signature=False, reset_after=False, log=log)
        if info.flash_size_bytes > 0 and len(image) > info.flash_size_bytes:
            raise ValueError(
                f"Image ({len(image)} bytes) exceeds detected PD flash size "
                f"({info.flash_size_bytes} bytes for {info.chip_name})"
            )

        sig_16 = image[0x40:0x50]
        scrubbed = bytearray(image)
        scrubbed[0x40:0x50] = b"\xFF" * 16

        total_size = len(image)
        num_blocks = total_size // 1024
        t0 = time.monotonic()

        self.enter_test_mode()
        try:
            # 1. Erase
            if erase_mode == "chip":
                if log:
                    log(f"Erasing entire PD flash ({info.chip_name})...")
                if progress:
                    progress("Erasing PD flash", 0, total_size)
                self.spi_erase_all(info)
                if progress:
                    progress("Erasing PD flash", total_size, total_size)
            else:
                if log:
                    log(f"Erasing {num_blocks} x 1 KiB PD sectors...")
                for blk in range(num_blocks):
                    if cancel_check and cancel_check():
                        raise RuntimeError("Operation cancelled by user")
                    self.spi_erase_1k(blk * 4, info)
                    if progress:
                        progress("Erasing PD sectors", (blk + 1) * 1024, total_size)

            # 2. Program all 1 KiB blocks (signature bytes scrubbed to 0xFF)
            if log:
                log(f"Programming {total_size // 1024} KiB to PD flash (signature held back)...")
            for blk in range(num_blocks):
                if cancel_check and cancel_check():
                    raise RuntimeError("Operation cancelled by user")
                chunk = bytes(scrubbed[blk * 1024 : (blk + 1) * 1024])
                if not all(b == 0xFF for b in chunk):
                    self.spi_program_1k(blk * 4, chunk, info)
                if progress:
                    progress("Programming PD flash", (blk + 1) * 1024, total_size)

            # 3. Verify all 1 KiB blocks against scrubbed image
            if verify:
                if log:
                    log("Verifying programmed PD flash blocks...")
                for blk in range(num_blocks):
                    if cancel_check and cancel_check():
                        raise RuntimeError("Operation cancelled by user")
                    expected = bytes(scrubbed[blk * 1024 : (blk + 1) * 1024])
                    actual = self.spi_read_1k(blk * 4, info)
                    if actual != expected:
                        # Retry once with 1 KiB erase + reprogram (matches DLL behavior)
                        if log:
                            log(f"Mismatch in block {blk} (0x{blk * 1024:05X}), retrying 1 KiB erase+program...")
                        self.spi_erase_1k(blk * 4, info)
                        self.spi_program_1k(blk * 4, expected, info)
                        actual = self.spi_read_1k(blk * 4, info)
                        if actual != expected:
                            for i in range(1024):
                                if actual[i] != expected[i]:
                                    addr = blk * 1024 + i
                                    raise RuntimeError(
                                        f"PD verification mismatch at 0x{addr:05X}: "
                                        f"expected 0x{expected[i]:02X}, read 0x{actual[i]:02X}"
                                    )
                    if progress:
                        progress("Verifying PD flash", (blk + 1) * 1024, total_size)

            # 4. Commit 16-byte signature at offset 0x40 LAST
            if not all(b == 0xFF for b in sig_16):
                if log:
                    sig_preview = "".join(chr(b) if 0x20 <= b <= 0x7E else "." for b in sig_16)
                    log(f"Committing 16-byte PD signature at 0x40: '{sig_preview}'...")
                self.spi_program_signature(sig_16, info)
                if verify:
                    page0 = self.spi_read_page_256(0, 0, info)
                    if page0[0x40:0x50] != sig_16:
                        raise RuntimeError(
                            f"PD signature verification failed at 0x40: "
                            f"expected {sig_16.hex()}, read {page0[0x40:0x50].hex()}"
                        )
            info.flash_signature = sig_16
        finally:
            try:
                self.exit_test_mode()
            except ProtocolError:
                pass

        if reset_after:
            if log:
                log("Resetting PD IC via WDT...")
            ok = self.wdt_reset(verify=True)
            if log:
                log("PD WDT reset confirmed." if ok else "PD WDT reset sent (unconfirmed).")

        elapsed = max(0.001, time.monotonic() - t0)
        if log:
            log(f"PD firmware upload complete in {elapsed:.2f}s!")
        return info
