"""USB-CDC framed binary protocol client for the RP2040 ITE KBS Programmer.

Uses pure Python stdlib POSIX termios + select + sysfs on Linux (zero external
dependencies), with automatic fallback to pyserial if available on other OSes.
"""

from __future__ import annotations

import errno
import os
import select
import struct
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

try:
    import fcntl
    import termios

    _HAS_TERMIOS = True
except ImportError:
    _HAS_TERMIOS = False

try:
    import serial as _pyserial  # type: ignore
    from serial.tools import list_ports as _pyserial_list_ports  # type: ignore
except ImportError:
    _pyserial = None
    _pyserial_list_ports = None

from .pinmap import PIN_UNUSED, SIGNAL_NAMES, PinMap

REQ_MAGIC = b"\x55\xAA"
RESP_MAGIC = b"\xAA\x55"

RP2040_VID = 0x2E8A
RP2040_PID = 0xF001

# Command IDs (must match firmware/src/main.rs)
CMD_PING = 0x01
CMD_SET_PINMAP = 0x02
CMD_RELEASE_PINS = 0x03
CMD_PULSE_INIT = 0x04
CMD_GET_PIN_STATES = 0x05
CMD_SET_SMB_PINS = 0x06
CMD_SMB_WAKE = 0x07
CMD_SMB_SCAN = 0x08
CMD_DBGR_READ_REG = 0x10
CMD_DBGR_WRITE_REG = 0x11
CMD_EPP_ADDR_WRITE = 0x12
CMD_EPP_DATA_READ = 0x13
CMD_EPP_DATA_WRITE = 0x14
CMD_SPI_FOLLOW_AAI_PROG = 0x20
CMD_SPI_FOLLOW_PAGE_PROG = 0x21
CMD_EC_I2C_XFER = 0x22
CMD_ENTER_BOOTSEL = 0x30

TRANSPORT_NONE = 0
TRANSPORT_EPP = 1
TRANSPORT_SMB = 2
TRANSPORT_NAMES: Dict[int, str] = {
    TRANSPORT_NONE: "none",
    TRANSPORT_EPP: "epp",
    TRANSPORT_SMB: "smb",
}

STATUS_MESSAGES: Dict[int, str] = {
    0x00: "OK",
    0x01: "Programmer pins are not armed (apply a pin mapping or SMB pins first)",
    0x02: "Invalid or duplicate GPIO pin mapping",
    0x03: "EPP timeout waiting for nWait (KSO9) LOW before cycle — check VSTBY power, GND, KSI4/KSI5 strap, and KSO9 wiring",
    0x04: "EPP timeout waiting for nWait (KSO9) HIGH ack — EC did not acknowledge strobe",
    0x05: "EPP timeout waiting for nWait (KSO9) LOW after strobe release",
    0x06: "Unknown firmware command (update RP2040 to latest UF2)",
    0x07: "Invalid command payload length",
    0x08: "SPI flash busy (WIP) polling timed out",
    0x09: "EC I2C bus error / NACK",
    0x0A: "EC I2C byte-done timeout",
    0x0B: "Invalid EC I2C channel (must be 0..5)",
    0x0C: "DBGR/SMB address NACK — EC did not respond at 0x5A/0x35 (check SDA/SCL/GND, VSTBY power, run Wake waveform, and ensure connected to EC SMBus debug channel)",
    0x0D: "DBGR/SMB data byte NACK from EC",
    0x0E: "DBGR/SMB clock-stretch timeout — SCL held low (check power, GND, or shorted SCL line)",
    0x0F: "DBGR/SMB bus stuck — SDA held low (check wiring, pull-ups, and target power)",
}


class ProtocolError(RuntimeError):
    def __init__(self, message: str, status: Optional[int] = None, payload: bytes = b""):
        super().__init__(message)
        self.status = status
        self.payload = payload


@dataclass
class DeviceInfo:
    port: str
    description: str
    vid: Optional[int]
    pid: Optional[int]
    is_ite_programmer: bool


@dataclass
class PingInfo:
    firmware_id: str
    max_chunk: int
    armed: bool
    transport: int = TRANSPORT_NONE

    @property
    def transport_name(self) -> str:
        return TRANSPORT_NAMES.get(self.transport, "unknown")


@dataclass
class PinStates:
    gpio_mask: int
    armed: bool
    raw_pinmap: bytes
    transport: int = TRANSPORT_NONE

    def signal_levels(self) -> Dict[str, Optional[int]]:
        levels: Dict[str, Optional[int]] = {}
        for idx, name in enumerate(SIGNAL_NAMES):
            pin = self.raw_pinmap[idx]
            if pin == PIN_UNUSED or pin > 29:
                levels[name] = None
            else:
                levels[name] = (self.gpio_mask >> pin) & 1
        return levels

    def smb_levels(self) -> Dict[str, Tuple[Optional[int], Optional[int]]]:
        """Return {'SCL': (gpio, level), 'SDA': (gpio, level)} when in SMB mode."""
        out: Dict[str, Tuple[Optional[int], Optional[int]]] = {}
        for idx, name in ((0, "SCL"), (1, "SDA")):
            pin = self.raw_pinmap[idx]
            if pin == PIN_UNUSED or pin > 29:
                out[name] = (None, None)
            else:
                out[name] = (pin, (self.gpio_mask >> pin) & 1)
        return out


def _read_sysfs_text(path: Path) -> Optional[str]:
    try:
        return path.read_text(encoding="utf-8", errors="replace").strip()
    except OSError:
        return None


def _list_linux_serial_devices() -> List[DeviceInfo]:
    devices: List[DeviceInfo] = []
    tty_root = Path("/sys/class/tty")
    if not tty_root.exists():
        return devices

    for entry in sorted(tty_root.iterdir()):
        name = entry.name
        if not (name.startswith("ttyACM") or name.startswith("ttyUSB")):
            continue
        dev_node = f"/dev/{name}"
        if not os.path.exists(dev_node):
            continue

        vid: Optional[int] = None
        pid: Optional[int] = None
        product: Optional[str] = None
        manufacturer: Optional[str] = None

        # Walk up sysfs tree from /sys/class/tty/ttyACM0/device to find USB device node
        dev_link = entry / "device"
        if dev_link.exists():
            cur = dev_link.resolve()
            for _ in range(5):
                v_str = _read_sysfs_text(cur / "idVendor")
                p_str = _read_sysfs_text(cur / "idProduct")
                if v_str and p_str:
                    try:
                        vid = int(v_str, 16)
                        pid = int(p_str, 16)
                    except ValueError:
                        pass
                    product = _read_sysfs_text(cur / "product")
                    manufacturer = _read_sysfs_text(cur / "manufacturer")
                    break
                if cur.parent == cur:
                    break
                cur = cur.parent

        desc_parts = [p for p in (manufacturer, product) if p]
        desc = " - ".join(desc_parts) if desc_parts else dev_node
        is_prog = (vid == RP2040_VID and pid == RP2040_PID) or ("ITE KBS" in desc)
        devices.append(
            DeviceInfo(
                port=dev_node,
                description=desc,
                vid=vid,
                pid=pid,
                is_ite_programmer=is_prog,
            )
        )
    return devices


def list_serial_devices() -> List[DeviceInfo]:
    if _pyserial_list_ports is not None:
        devices: List[DeviceInfo] = []
        for p in _pyserial_list_ports.comports():
            is_prog = (p.vid == RP2040_VID and p.pid == RP2040_PID) or (
                "ITE KBS" in (p.description or "")
            )
            devices.append(
                DeviceInfo(
                    port=p.device,
                    description=p.description or p.device,
                    vid=p.vid,
                    pid=p.pid,
                    is_ite_programmer=is_prog,
                )
            )
    else:
        devices = _list_linux_serial_devices()

    devices.sort(key=lambda d: (not d.is_ite_programmer, d.port))
    return devices


class _PosixSerialPort:
    """Minimal raw USB-CDC serial wrapper using POSIX termios + select."""

    def __init__(self, port: str, timeout: float = 2.0):
        self.port = port
        self.timeout = timeout
        self.fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
        try:
            attrs = termios.tcgetattr(self.fd)
            # Raw 8N1 mode
            attrs[0] &= ~(
                termios.IGNBRK
                | termios.BRKINT
                | termios.PARMRK
                | termios.ISTRIP
                | termios.INLCR
                | termios.IGNCR
                | termios.ICRNL
                | termios.IXON
                | termios.IXOFF
                | termios.IXANY
            )
            attrs[1] &= ~termios.OPOST
            attrs[2] = (
                attrs[2] & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)
            ) | termios.CS8 | termios.CREAD | termios.CLOCAL
            if hasattr(termios, "CRTSCTS"):
                attrs[2] &= ~termios.CRTSCTS
            attrs[3] &= ~(
                termios.ECHO
                | termios.ECHONL
                | termios.ICANON
                | termios.ISIG
                | termios.IEXTEN
            )
            attrs[4] = termios.B115200
            attrs[5] = termios.B115200
            attrs[6][termios.VMIN] = 0
            attrs[6][termios.VTIME] = 0
            termios.tcsetattr(self.fd, termios.TCSANOW, attrs)

            # Assert DTR + RTS (helps USB-CDCACM stacks detect host ready)
            if hasattr(termios, "TIOCMBIS"):
                bits = struct.pack("I", termios.TIOCM_DTR | termios.TIOCM_RTS)
                try:
                    fcntl.ioctl(self.fd, termios.TIOCMBIS, bits)
                except OSError:
                    pass
            termios.tcflush(self.fd, termios.TCIOFLUSH)
        except Exception:
            os.close(self.fd)
            self.fd = -1
            raise

    @property
    def is_open(self) -> bool:
        return self.fd >= 0

    def close(self) -> None:
        if self.fd >= 0:
            try:
                os.close(self.fd)
            finally:
                self.fd = -1

    def write_all(self, data: bytes) -> None:
        view = memoryview(data)
        sent = 0
        deadline = time.monotonic() + self.timeout
        while sent < len(view):
            rem = deadline - time.monotonic()
            if rem <= 0:
                raise ProtocolError(f"USB serial write timeout on {self.port}")
            _, wlist, _ = select.select([], [self.fd], [], rem)
            if not wlist:
                raise ProtocolError(f"USB serial write timeout on {self.port}")
            try:
                n = os.write(self.fd, view[sent:])
                sent += n
            except BlockingIOError:
                continue
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    continue
                raise ProtocolError(f"USB serial write error on {self.port}: {exc}") from exc

    def read_exact(self, n: int) -> bytes:
        buf = bytearray()
        deadline = time.monotonic() + self.timeout
        while len(buf) < n:
            rem = deadline - time.monotonic()
            if rem <= 0:
                raise ProtocolError(
                    f"USB serial timeout (received {len(buf)}/{n} bytes from {self.port})"
                )
            rlist, _, _ = select.select([self.fd], [], [], rem)
            if not rlist:
                raise ProtocolError(
                    f"USB serial timeout (received {len(buf)}/{n} bytes from {self.port})"
                )
            try:
                chunk = os.read(self.fd, n - len(buf))
            except BlockingIOError:
                continue
            except OSError as exc:
                if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                    continue
                raise ProtocolError(f"USB serial read error on {self.port}: {exc}") from exc
            if not chunk:
                raise ProtocolError(f"USB serial device {self.port} disconnected")
            buf.extend(chunk)
        return bytes(buf)


class Rp2040Client:
    """Thread-confined USB-CDC client for communicating with the RP2040 firmware."""

    def __init__(self, port: str, timeout: float = 2.0):
        self.port_name = port
        self._timeout = timeout
        self._posix: Optional[_PosixSerialPort] = None
        self._pyser = None

        if _HAS_TERMIOS:
            self._posix = _PosixSerialPort(port, timeout=timeout)
        elif _pyserial is not None:
            self._pyser = _pyserial.Serial(
                port=port,
                baudrate=115200,
                timeout=timeout,
                write_timeout=timeout,
            )
            self._pyser.reset_input_buffer()
            self._pyser.reset_output_buffer()
        else:
            raise RuntimeError("No serial backend available (need POSIX termios or pyserial)")

        self.max_chunk = 1024

    def close(self) -> None:
        if self._posix is not None:
            self._posix.close()
        if self._pyser is not None and self._pyser.is_open:
            self._pyser.close()

    def __enter__(self) -> "Rp2040Client":
        return self

    def __exit__(self, exc_type, exc, tb) -> None:
        self.close()

    def _write_all(self, data: bytes) -> None:
        if self._posix is not None:
            self._posix.write_all(data)
        else:
            assert self._pyser is not None
            self._pyser.write(data)
            self._pyser.flush()

    def _read_exact(self, n: int) -> bytes:
        if self._posix is not None:
            return self._posix.read_exact(n)
        assert self._pyser is not None
        buf = bytearray()
        while len(buf) < n:
            chunk = self._pyser.read(n - len(buf))
            if not chunk:
                raise ProtocolError(
                    f"USB serial timeout (received {len(buf)}/{n} bytes from {self.port_name})"
                )
            buf.extend(chunk)
        return bytes(buf)

    def _transact(self, cmd: int, payload: bytes = b"") -> bytes:
        hdr = REQ_MAGIC + struct.pack("<BH", cmd, len(payload))
        self._write_all(hdr + payload)

        # Sync to RESP_MAGIC (0xAA 0x55)
        while True:
            b0 = self._read_exact(1)
            if b0 != RESP_MAGIC[0:1]:
                continue
            b1 = self._read_exact(1)
            if b1 == RESP_MAGIC[1:2]:
                break

        meta = self._read_exact(3)
        status, resp_len = struct.unpack("<BH", meta)
        resp_payload = self._read_exact(resp_len) if resp_len > 0 else b""

        if status != 0x00:
            msg = STATUS_MESSAGES.get(status, f"Firmware error 0x{status:02X}")
            if status == 0x09 and resp_payload:
                msg = f"{msg} (HOSTA=0x{resp_payload[0]:02X})"
            raise ProtocolError(msg, status=status, payload=resp_payload)

        return resp_payload

    def ping(self) -> PingInfo:
        data = self._transact(CMD_PING)
        if len(data) < 16:
            raise ProtocolError(f"Unexpected PING payload length: {len(data)}")
        fw_id = data[:13].decode("ascii", errors="replace")
        max_chunk, armed = struct.unpack("<HB", data[13:16])
        transport = data[16] if len(data) >= 17 else (TRANSPORT_EPP if armed else TRANSPORT_NONE)
        self.max_chunk = max_chunk
        return PingInfo(firmware_id=fw_id, max_chunk=max_chunk, armed=bool(armed), transport=transport)

    def set_pinmap(self, pinmap: PinMap) -> None:
        wire = pinmap.to_wire_bytes()
        extra = struct.pack(
            "<BH",
            max(0, min(255, pinmap.delay_us)),
            max(1, min(5000, pinmap.timeout_ms)),
        )
        self._transact(CMD_SET_PINMAP, wire + extra)

    def set_smb_pins(
        self,
        scl_gpio: int,
        sda_gpio: int,
        freq_khz: int = 400,
        timeout_ms: int = 50,
        internal_pullup: bool = True,
    ) -> None:
        if not (0 <= scl_gpio <= 29 and 0 <= sda_gpio <= 29) or scl_gpio == sda_gpio:
            raise ValueError(f"Invalid SMBus GPIO pair: SCL=GP{scl_gpio}, SDA=GP{sda_gpio}")
        flags = 0x01 if internal_pullup else 0x00
        payload = struct.pack(
            "<BBHHB",
            scl_gpio,
            sda_gpio,
            max(10, min(1000, freq_khz)),
            max(5, min(5000, timeout_ms)),
            flags,
        )
        self._transact(CMD_SET_SMB_PINS, payload)

    def smb_wake(
        self,
        duration_ms: int = 50,
        step_qtr_us: int = 5,
        push_pull: Optional[bool] = None,
    ) -> None:
        dur = max(15, min(500, duration_ms))
        if push_pull is None:
            self._transact(CMD_SMB_WAKE, struct.pack("<HB", dur, max(3, min(40, step_qtr_us))))
        else:
            flags = 0x01 if push_pull else 0x00
            self._transact(CMD_SMB_WAKE, struct.pack("<HBB", dur, max(3, min(40, step_qtr_us)), flags))

    def smb_scan(self) -> List[int]:
        """Scan 7-bit I2C addresses 0x08..0x77 on the armed RP2040 SMB pins."""
        return list(self._transact(CMD_SMB_SCAN))

    def release_pins(self) -> None:
        self._transact(CMD_RELEASE_PINS)

    def pulse_init(self, duration_us: int = 10) -> None:
        self._transact(CMD_PULSE_INIT, struct.pack("<H", max(1, min(65535, duration_us))))

    def get_pin_states(self) -> PinStates:
        data = self._transact(CMD_GET_PIN_STATES)
        if len(data) < 20:
            raise ProtocolError("Short GET_PIN_STATES reply")
        gpio_mask, armed = struct.unpack("<IB", data[:5])
        transport = data[20] if len(data) >= 21 else (TRANSPORT_EPP if armed else TRANSPORT_NONE)
        return PinStates(
            gpio_mask=gpio_mask,
            armed=bool(armed),
            raw_pinmap=data[5:20],
            transport=transport,
        )

    def dbgr_read_reg(self, reg: int) -> int:
        return self._transact(CMD_DBGR_READ_REG, bytes([reg & 0xFF]))[0]

    def dbgr_write_reg(self, reg: int, val: int) -> None:
        self._transact(CMD_DBGR_WRITE_REG, bytes([reg & 0xFF, val & 0xFF]))

    def epp_addr_write(self, addr: int) -> None:
        self._transact(CMD_EPP_ADDR_WRITE, bytes([addr & 0xFF]))

    def epp_data_read(self, length: int) -> bytes:
        out = bytearray()
        remaining = length
        while remaining > 0:
            n = min(remaining, self.max_chunk)
            out.extend(self._transact(CMD_EPP_DATA_READ, struct.pack("<H", n)))
            remaining -= n
        return bytes(out)

    def epp_data_write(self, data: bytes) -> None:
        off = 0
        while off < len(data):
            chunk = data[off : off + self.max_chunk]
            self._transact(CMD_EPP_DATA_WRITE, chunk)
            off += len(chunk)

    def spi_follow_aai_program(self, send_addr: bool, addr: int, data: bytes) -> None:
        if len(data) % 2 != 0 or len(data) < 2:
            raise ValueError("AAI data chunk must be non-empty and even length")
        flags = 0x01 if send_addr else 0x00
        hdr = bytes([flags, (addr >> 16) & 0xFF, (addr >> 8) & 0xFF, addr & 0xFF])
        self._transact(CMD_SPI_FOLLOW_AAI_PROG, hdr + data)

    def spi_follow_page_program(self, addr: int, data: bytes) -> None:
        if not (1 <= len(data) <= 256):
            raise ValueError("Page program data length must be 1..256 bytes")
        hdr = bytes([(addr >> 16) & 0xFF, (addr >> 8) & 0xFF, addr & 0xFF])
        self._transact(CMD_SPI_FOLLOW_PAGE_PROG, hdr + data)

    def ec_i2c_xfer(
        self,
        channel: int,
        addr8: int,
        wr_data: bytes = b"",
        rd_len: int = 0,
        ecms_3byte: bool = False,
    ) -> bytes:
        if not (0 <= channel <= 5):
            raise ValueError(f"Invalid EC I2C channel {channel} (expected 0..5)")
        if len(wr_data) > self.max_chunk or rd_len > self.max_chunk:
            raise ValueError(f"EC I2C transfer length exceeds {self.max_chunk} bytes")
        flags = 0x01 if ecms_3byte else 0x00
        hdr = struct.pack("<BBBH", channel & 0xFF, addr8 & 0xFF, flags, rd_len)
        return self._transact(CMD_EC_I2C_XFER, hdr + wr_data)

    def enter_bootsel(self) -> None:
        self._transact(CMD_ENTER_BOOTSEL)
