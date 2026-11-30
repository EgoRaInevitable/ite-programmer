"""Command-line interface for the RP2040 ITE EC KBS/EPP programmer."""

from __future__ import annotations

import argparse
import hashlib
import sys
import time
from pathlib import Path
from typing import Dict

from .dbgr import IteDbgr
from .pinmap import PinMap, SIGNAL_NAMES
from .protocol import Rp2040Client, list_serial_devices


def _parse_pinmap(args: argparse.Namespace) -> PinMap:
    if args.pinmap:
        pm = PinMap.load_json(args.pinmap)
    else:
        g2s: Dict[int, str] = {}
        for item in args.pin or []:
            if "=" not in item:
                raise SystemExit(f"Invalid --pin format {item!r}; expected GPx=SIG (e.g. GP1=KSO6)")
            k, v = item.split("=", 1)
            k_clean = k.strip().upper().removeprefix("GPIO").removeprefix("GP")
            g2s[int(k_clean)] = v.strip()
        pm = PinMap.from_gpio_to_signal(g2s)

    if args.delay_us is not None:
        pm.delay_us = args.delay_us
    if args.timeout_ms is not None:
        pm.timeout_ms = args.timeout_ms

    errs = pm.validate()
    if errs:
        raise SystemExit("Invalid pinmap:\n  - " + "\n  - ".join(errs))
    return pm


def _resolve_port(port_arg: str | None) -> str:
    if port_arg:
        return port_arg
    devs = list_serial_devices()
    for d in devs:
        if d.is_ite_programmer:
            return d.port
    if len(devs) == 1:
        return devs[0].port
    raise SystemExit(
        "Could not auto-detect RP2040 ITE programmer. Specify --port explicitly (run 'list-ports')."
    )


def _progress_printer(phase: str, cur: int, tot: int) -> None:
    pct = (cur * 100.0 / tot) if tot else 100.0
    print(f"\r  {phase}: {cur}/{tot} bytes ({pct:5.1f}%)", end="", flush=True)
    if cur >= tot:
        print()


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(
        prog="ite-prog-cli",
        description="RP2040 ITE EC DBGR/KBS (EPP) Programmer CLI",
    )
    parser.add_argument("-p", "--port", help="Serial port (auto-detected if omitted)")
    parser.add_argument("-m", "--pinmap", help="Path to JSON pinmap profile")
    parser.add_argument(
        "--pin",
        action="append",
        help="Inline GPIO mapping GPx=SIGNAL (repeatable, e.g. --pin GP1=KSO6)",
    )
    parser.add_argument("--delay-us", type=int, help="EPP setup/hold delay in microseconds")
    parser.add_argument("--timeout-ms", type=int, help="EPP nWait timeout in milliseconds")
    parser.add_argument(
        "--external-spi",
        action="store_true",
        help="Target external SPI flash (0xFFFF_FExx) instead of internal e-flash (0x7FFF_FExx)",
    )

    sub = parser.add_subparsers(dest="cmd", required=True)
    sub.add_parser("list-ports", help="List available serial ports")
    sub.add_parser("ping", help="Ping the RP2040 programmer")
    sub.add_parser("arm", help="Apply pinmap and leave pins armed (asserts KSI4/KSI5 strap)")
    sub.add_parser("release", help="Release all mapped RP2040 GPIOs back to Hi-Z")
    sub.add_parser("pins", help="Arm pinmap (if provided) and print live logic levels")
    sub.add_parser("probe", help="Arm pinmap and identify connected ITE EC & flash JEDEC ID")

    p_dump = sub.add_parser("dump", help="Dump firmware from ITE EC flash")
    p_dump.add_argument("output", help="Output binary file path")
    p_dump.add_argument(
        "-s",
        "--size",
        type=lambda x: int(x, 0),
        help="Bytes to read (e.g. 0x20000 or 131072; auto-detected from chip ID if omitted)",
    )

    p_flash = sub.add_parser("flash", help="Erase, program, and verify firmware onto ITE EC flash")
    p_flash.add_argument("input", help="Input firmware binary path")
    p_flash.add_argument(
        "--erase",
        choices=["sector_1k", "sector_4k", "chip_60", "chip_c7"],
        default="sector_1k",
        help="Erase strategy (default: sector_1k / 0xD7)",
    )
    p_flash.add_argument(
        "--prog-mode",
        choices=["auto", "aai", "page"],
        default="auto",
        help="Programming command mode (default: auto)",
    )
    p_flash.add_argument("--no-verify", action="store_true", help="Skip post-flash verification")

    sub.add_parser("bootsel", help="Reboot RP2040 into USB BOOTSEL mode for firmware updates")

    args = parser.parse_args(argv)

    if args.cmd == "list-ports":
        for d in list_serial_devices():
            tag = " [ITE-RP2040]" if d.is_ite_programmer else ""
            vidpid = f"{d.vid:04X}:{d.pid:04X}" if d.vid is not None else "----:----"
            print(f"{d.port:16s} {vidpid}  {d.description}{tag}")
        return 0

    port = _resolve_port(args.port)
    with Rp2040Client(port) as client:
        info = client.ping()
        if args.cmd == "ping":
            print(f"Connected to {port}: {info.firmware_id} (max_chunk={info.max_chunk}, armed={info.armed})")
            return 0

        if args.cmd == "release":
            client.release_pins()
            print("Released all pins to Hi-Z.")
            return 0

        if args.cmd == "bootsel":
            client.enter_bootsel()
            print("RP2040 rebooting into BOOTSEL mode.")
            return 0

        if args.cmd == "arm":
            pm = _parse_pinmap(args)
            client.set_pinmap(pm)
            print("Pinmap applied and ISP strap asserted (KSI4=0, KSI5=0, KSI0..3=1).")
            return 0

        if args.cmd == "pins":
            if args.pinmap or args.pin:
                client.set_pinmap(_parse_pinmap(args))
            st = client.get_pin_states()
            print(f"Armed: {st.armed} | GPIO_IN=0x{st.gpio_mask:08X}")
            levels = st.signal_levels()
            for idx, sig in enumerate(SIGNAL_NAMES):
                pin = st.raw_pinmap[idx]
                if pin <= 29:
                    print(f"  {sig:5s} (GP{pin:02d}): {levels[sig]}")
                else:
                    print(f"  {sig:5s} (----): unassigned")
            return 0

        # Commands requiring armed pinmap
        if args.pinmap or args.pin:
            pm = _parse_pinmap(args)
            client.set_pinmap(pm)

        dbgr = IteDbgr(client)

        if args.cmd == "probe":
            chip = dbgr.probe(external_spi=args.external_spi)
            print(f"Chip ID:       0x{chip.chip_id:04X} ({chip.chip_name})")
            print(f"Chip Version:  0x{chip.chip_ver_raw:02X} (rev=0x{chip.revision_nibble:X}, size_code=0x{chip.flash_size_code:X})")
            print(f"Flash JEDEC:   {chip.jedec_id.hex(' ').upper()}")
            print(f"Default Size:  {chip.default_size} bytes ({chip.default_size // 1024} KiB)")
            return 0

        if args.cmd == "dump":
            chip = dbgr.probe(external_spi=args.external_spi)
            size = args.size or chip.default_size
            print(f"Detected {chip.chip_name} (0x{chip.chip_id:04X}, JEDEC {chip.jedec_id.hex(' ').upper()})")
            print(f"Dumping {size} bytes ({size // 1024} KiB)...")
            t0 = time.monotonic()
            data = dbgr.dump_flash(size, external_spi=args.external_spi, progress=_progress_printer)
            dt = time.monotonic() - t0
            Path(args.output).write_bytes(data)
            sha = hashlib.sha256(data).hexdigest()
            print(f"Saved {len(data)} bytes to {args.output} in {dt:.2f}s ({len(data)/1024/max(dt,0.001):.1f} KiB/s)")
            print(f"SHA-256: {sha}")
            return 0

        if args.cmd == "flash":
            image = Path(args.input).read_bytes()
            chip = dbgr.probe(external_spi=args.external_spi)
            print(f"Detected {chip.chip_name} (0x{chip.chip_id:04X}, JEDEC {chip.jedec_id.hex(' ').upper()})")
            print(f"Flashing {args.input} ({len(image)} bytes, SHA-256 {hashlib.sha256(image).hexdigest()[:16]}...)...")
            t0 = time.monotonic()
            dbgr.flash_firmware(
                image,
                external_spi=args.external_spi,
                erase_mode=args.erase,
                prog_mode=args.prog_mode,
                verify=not args.no_verify,
                progress=_progress_printer,
                log=lambda m: print(f"  [info] {m}"),
            )
            dt = time.monotonic() - t0
            print(f"Flash complete in {dt:.2f}s.")
            return 0

    return 0


if __name__ == "__main__":
    sys.exit(main())
