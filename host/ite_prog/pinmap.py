"""Dynamic RP2040 GPIO <-> ITE KBS/EPP signal mapping model and JSON profile I/O.

No device-specific pinout is hardcoded here. Users assign any RP2040 GPIO (0-29)
to any of the 15 ITE DBGR/EPP signals and can save/load named JSON profiles.
"""

from __future__ import annotations

import json
from dataclasses import dataclass
from pathlib import Path
from typing import Dict, List, Optional, Tuple

PIN_UNUSED = 0xFF
MAX_GPIO = 29

# Ordered list matching the RP2040 firmware CMD_SET_PINMAP wire layout (15 bytes):
# [d0..d7, wait_n, write_n, data_n, init_n, addr_n, strap0, strap1]
SIGNAL_DEFS: List[Tuple[str, str, bool]] = [
    ("KSO0", "AD0 / PD0 (Data 0)", True),
    ("KSO1", "AD1 / PD1 (Data 1)", True),
    ("KSO2", "AD2 / PD2 (Data 2)", True),
    ("KSO3", "AD3 / PD3 (Data 3)", True),
    ("KSO4", "AD4 / PD4 (Data 4)", True),
    ("KSO5", "AD5 / PD5 (Data 5)", True),
    ("KSO6", "AD6 / PD6 (Data 6)", True),
    ("KSO7", "AD7 / PD7 (Data 7)", True),
    ("KSO9", "nWait / BUSY (Handshake)", True),
    ("KSI0", "nWrite / STB# (R/W)", True),
    ("KSI1", "nDataStrobe / AFD# (Strap 1)", True),
    ("KSI2", "nInit / INIT# (Strap 1)", False),
    ("KSI3", "nAddrStrobe / SLIN#", True),
    ("KSI4", "Strap 0 (Driven Low)", False),
    ("KSI5", "Strap 1 (Driven Low)", False),
]

SIGNAL_NAMES: List[str] = [s[0] for s in SIGNAL_DEFS]
REQUIRED_SIGNALS: List[str] = [s[0] for s in SIGNAL_DEFS if s[2]]
SIGNAL_DESCRIPTIONS: Dict[str, str] = {s[0]: s[1] for s in SIGNAL_DEFS}

# Friendly aliases accepted in CLI / JSON imports
SIGNAL_ALIASES: Dict[str, str] = {
    "PD0": "KSO0", "AD0": "KSO0", "D0": "KSO0",
    "PD1": "KSO1", "AD1": "KSO1", "D1": "KSO1",
    "PD2": "KSO2", "AD2": "KSO2", "D2": "KSO2",
    "PD3": "KSO3", "AD3": "KSO3", "D3": "KSO3",
    "PD4": "KSO4", "AD4": "KSO4", "D4": "KSO4",
    "PD5": "KSO5", "AD5": "KSO5", "D5": "KSO5",
    "PD6": "KSO6", "AD6": "KSO6", "D6": "KSO6",
    "PD7": "KSO7", "AD7": "KSO7", "D7": "KSO7",
    "BUSY": "KSO9", "NWAIT": "KSO9", "WAIT": "KSO9", "WAIT#": "KSO9",
    "STB": "KSI0", "STB#": "KSI0", "NWRITE": "KSI0", "WRITE#": "KSI0",
    "AFD": "KSI1", "AFD#": "KSI1", "NDATASTROBE": "KSI1", "DATA#": "KSI1",
    "INIT": "KSI2", "INIT#": "KSI2", "NINIT": "KSI2", "RESET#": "KSI2",
    "SLIN": "KSI3", "SLIN#": "KSI3", "NADDRSTROBE": "KSI3", "ADDR#": "KSI3",
    "STRAP0": "KSI4",
    "STRAP1": "KSI5",
}


def normalize_signal(name: str) -> str:
    clean = name.strip().upper().removesuffix("_EC")
    if clean in SIGNAL_DESCRIPTIONS:
        return clean
    if clean in SIGNAL_ALIASES:
        return SIGNAL_ALIASES[clean]
    raise ValueError(f"Unknown ITE signal name: {name!r}")


@dataclass
class PinMap:
    """Mapping from ITE signal name (e.g. 'KSO0', 'KSI3') to RP2040 GPIO number (0-29)."""

    signal_to_gpio: Dict[str, int]
    name: str = ""
    delay_us: int = 1
    timeout_ms: int = 50

    @classmethod
    def empty(cls) -> "PinMap":
        return cls(signal_to_gpio={})

    @classmethod
    def from_gpio_to_signal(
        cls,
        gpio_to_signal: Dict[int, str],
        name: str = "",
        delay_us: int = 1,
        timeout_ms: int = 50,
    ) -> "PinMap":
        sig_to_gpio: Dict[str, int] = {}
        for gpio, sig_raw in gpio_to_signal.items():
            if not sig_raw or sig_raw.strip().lower() in ("none", "unassigned", "-"):
                continue
            sig = normalize_signal(sig_raw)
            if sig in sig_to_gpio:
                raise ValueError(
                    f"Signal {sig} is assigned to multiple GPIOs (GP{sig_to_gpio[sig]} and GP{gpio})"
                )
            sig_to_gpio[sig] = int(gpio)
        return cls(
            signal_to_gpio=sig_to_gpio,
            name=name,
            delay_us=delay_us,
            timeout_ms=timeout_ms,
        )

    def to_gpio_to_signal(self) -> Dict[int, str]:
        return {gpio: sig for sig, gpio in self.signal_to_gpio.items()}

    def validate(self) -> List[str]:
        """Return a list of validation error messages (empty list means valid)."""
        errors: List[str] = []
        used_gpios: Dict[int, str] = {}

        for sig, gpio in self.signal_to_gpio.items():
            if sig not in SIGNAL_DESCRIPTIONS:
                errors.append(f"Unknown signal: {sig}")
                continue
            if not (0 <= gpio <= MAX_GPIO):
                errors.append(f"{sig}: invalid GPIO {gpio} (must be 0..{MAX_GPIO})")
                continue
            if gpio in used_gpios:
                errors.append(f"GP{gpio} is assigned to both {used_gpios[gpio]} and {sig}")
            else:
                used_gpios[gpio] = sig

        for req in REQUIRED_SIGNALS:
            if req not in self.signal_to_gpio:
                errors.append(f"Missing required signal: {req} ({SIGNAL_DESCRIPTIONS[req]})")

        return errors

    def to_wire_bytes(self) -> bytes:
        errs = self.validate()
        if errs:
            raise ValueError("; ".join(errs))
        return bytes(self.signal_to_gpio.get(sig, PIN_UNUSED) for sig in SIGNAL_NAMES)

    def to_dict(self) -> dict:
        return {
            "name": self.name,
            "delay_us": self.delay_us,
            "timeout_ms": self.timeout_ms,
            "gpio_to_signal": {
                f"GP{gpio}": sig
                for gpio, sig in sorted(self.to_gpio_to_signal().items())
            },
        }

    @classmethod
    def from_dict(cls, data: dict) -> "PinMap":
        name = str(data.get("name", ""))
        delay_us = int(data.get("delay_us", 1))
        timeout_ms = int(data.get("timeout_ms", 50))

        if "gpio_to_signal" in data:
            g2s: Dict[int, str] = {}
            for k, v in data["gpio_to_signal"].items():
                k_clean = str(k).strip().upper().removeprefix("GPIO").removeprefix("GP")
                g2s[int(k_clean)] = str(v)
            return cls.from_gpio_to_signal(g2s, name=name, delay_us=delay_us, timeout_ms=timeout_ms)

        if "signal_to_gpio" in data:
            s2g: Dict[str, int] = {}
            for k, v in data["signal_to_gpio"].items():
                sig = normalize_signal(str(k))
                v_clean = str(v).strip().upper().removeprefix("GPIO").removeprefix("GP")
                s2g[sig] = int(v_clean)
            return cls(signal_to_gpio=s2g, name=name, delay_us=delay_us, timeout_ms=timeout_ms)

        raise ValueError("Profile JSON must contain 'gpio_to_signal' or 'signal_to_gpio'")

    def save_json(self, path: str | Path) -> None:
        Path(path).write_text(json.dumps(self.to_dict(), indent=2) + "\n", encoding="utf-8")

    @classmethod
    def load_json(cls, path: str | Path) -> "PinMap":
        return cls.from_dict(json.loads(Path(path).read_text(encoding="utf-8")))
