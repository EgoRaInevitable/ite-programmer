"""Native GTK4 + Libadwaita Desktop GUI for the RP2040 ITE EC KBS/EPP Programmer.

Runs directly on system Python 3 with PyGObject (GTK4 + Adwaita) and zero pip packages.
"""

from __future__ import annotations

import hashlib
import json
import sys
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Callable, Dict, List, Optional, Tuple

import gi

gi.require_version("Gtk", "4.0")
gi.require_version("Adw", "1")
from gi.repository import Adw, Gdk, Gio, GLib, Gtk, Pango  # noqa: E402

from .dbgr import ChipInfo, IteDbgr  # noqa: E402
from .pd import (  # noqa: E402
    COMMON_PD_ADDRS_8BIT,
    SMBUS_CHANNELS,
    EcI2cBridge,
    ItePdProgrammer,
    PdChipInfo,
)
from .pinmap import (  # noqa: E402
    MAX_GPIO,
    REQUIRED_SIGNALS,
    SIGNAL_DEFS,
    SIGNAL_NAMES,
    PinMap,
)
from .protocol import (  # noqa: E402
    DeviceInfo,
    ProtocolError,
    Rp2040Client,
    TRANSPORT_SMB,
    list_serial_devices,
)

CONFIG_DIR = Path.home() / ".config" / "ite_programmer"
STATE_FILE = CONFIG_DIR / "state.json"

FLASH_SIZES: List[Tuple[str, int]] = [
    ("Auto (from Chip ID)", 0),
    ("64 KiB", 64 * 1024),
    ("128 KiB", 128 * 1024),
    ("192 KiB", 192 * 1024),
    ("256 KiB", 256 * 1024),
    ("512 KiB", 512 * 1024),
    ("1 MiB", 1024 * 1024),
    ("2 MiB", 2 * 1024 * 1024),
    ("4 MiB", 4 * 1024 * 1024),
    ("8 MiB", 8 * 1024 * 1024),
    ("16 MiB", 16 * 1024 * 1024),
]

ERASE_MODES: List[Tuple[str, str]] = [
    ("Smart 1 KiB Sector Erase (0xD7 — ITE e-flash)", "sector_1k"),
    ("Smart 4 KiB Sector Erase (0x20 — Standard SPI)", "sector_4k"),
    ("Full Chip Erase (0x60)", "chip_60"),
    ("Full Chip Erase (0xC7)", "chip_c7"),
]

PROG_MODES: List[Tuple[str, str]] = [
    ("Auto (AAI 0xAD for e-flash, Page 0x02 for ext SPI)", "auto"),
    ("AAI Word Program (0xAD)", "aai"),
    ("Page Program (0x02)", "page"),
]

TARGET_MODES: List[Tuple[str, bool]] = [
    ("Internal e-flash (0x7FFF_FExx)", False),
    ("External SPI Flash (0xFFFF_FExx)", True),
]

PD_CHANNELS: List[Tuple[str, int]] = [
    (f"Channel {ch} (Design {regs.letter})", ch) for ch, regs in SMBUS_CHANNELS.items()
]

PD_ADDR_PRESETS: List[Tuple[str, Optional[int]]] = [
    ("0x80 (7-bit 0x40)", 0x80),
    ("0x84 (7-bit 0x42)", 0x84),
    ("0x98 (7-bit 0x4C)", 0x98),
    ("0x9C (7-bit 0x4E)", 0x9C),
    ("Custom hex…", None),
]

PD_CLOCKS: List[Tuple[str, Optional[int]]] = [
    ("Auto (keep EC / 100 kHz)", None),
    ("50 kHz", 50),
    ("100 kHz", 100),
    ("400 kHz", 400),
]

PD_FLASH_SIZES: List[Tuple[str, int]] = [
    ("Auto (from PD Chip ID)", 0),
    ("32 KiB", 32 * 1024),
    ("64 KiB", 64 * 1024),
    ("128 KiB", 128 * 1024),
    ("256 KiB", 256 * 1024),
]

PD_ERASE_MODES: List[Tuple[str, str]] = [
    ("Full Chip Erase (0x07 — Recommended)", "chip"),
    ("1 KiB Sector Erase (0x06)", "sector"),
]

SMB_FREQS: List[Tuple[str, int]] = [
    ("400 kHz (Fast — Recommended)", 400),
    ("100 kHz (Standard)", 100),
    ("50 kHz (Slow / Long Wires)", 50),
]

SMB_GPIO_CHOICES: List[Tuple[str, Optional[int]]] = [("Unassigned", None)] + [
    (f"GPIO {g:2d} (GP{g})", g) for g in range(0, MAX_GPIO + 1)
]

CUSTOM_CSS = b"""
.badge-ok {
    background-color: rgba(34, 197, 94, 0.18);
    color: #4ade80;
    border: 1px solid rgba(34, 197, 94, 0.45);
    border-radius: 5px;
    padding: 3px 6px;
    font-family: monospace;
    font-size: 11px;
    font-weight: 600;
}
.badge-missing {
    background-color: rgba(239, 68, 68, 0.18);
    color: #f87171;
    border: 1px solid rgba(239, 68, 68, 0.45);
    border-radius: 5px;
    padding: 3px 6px;
    font-family: monospace;
    font-size: 11px;
    font-weight: 600;
}
.badge-opt {
    background-color: rgba(245, 158, 11, 0.18);
    color: #fbbf24;
    border: 1px solid rgba(245, 158, 11, 0.45);
    border-radius: 5px;
    padding: 3px 6px;
    font-family: monospace;
    font-size: 11px;
    font-weight: 600;
}
.pill-connected {
    background-color: rgba(34, 197, 94, 0.20);
    color: #4ade80;
    border-radius: 999px;
    padding: 4px 12px;
    font-weight: 700;
}
.pill-disconnected {
    background-color: rgba(239, 68, 68, 0.20);
    color: #f87171;
    border-radius: 999px;
    padding: 4px 12px;
    font-weight: 700;
}
.mono {
    font-family: monospace;
}
.card-box {
    background-color: alpha(@window_fg_color, 0.04);
    border: 1px solid alpha(@window_fg_color, 0.12);
    border-radius: 10px;
    padding: 12px;
}
.section-title {
    font-weight: 700;
    font-size: 14px;
}
.dim-note {
    opacity: 0.75;
    font-size: 12px;
}
textview.logview {
    font-family: monospace;
    font-size: 12px;
}
"""


class MainWindow(Adw.ApplicationWindow):
    def __init__(self, app: Adw.Application) -> None:
        super().__init__(application=app)
        self.set_title("ITE EC & PD Programmer (RP2040)")
        self.set_default_size(1220, 820)

        self.client: Optional[Rp2040Client] = None
        self._busy = False
        self._cancel_event = threading.Event()
        self.last_chip: Optional[ChipInfo] = None
        self.last_pd_chip: Optional[PdChipInfo] = None
        self.selected_firmware_path: Optional[Path] = None
        self.selected_pd_firmware_path: Optional[Path] = None
        self.current_profile_path: Optional[Path] = None
        self._updating_dropdowns = False
        self._updating_pd_addr = False
        self._updating_smb_pins = False

        self._ports: List[DeviceInfo] = []
        self._signal_choices: List[Tuple[str, str]] = [("Unassigned", "")] + [
            (f"{sig} — {desc}", sig) for sig, desc, _req in SIGNAL_DEFS
        ]
        self._signal_index_by_code: Dict[str, int] = {
            code: idx for idx, (_label, code) in enumerate(self._signal_choices)
        }

        self.gpio_dropdowns: Dict[int, Gtk.DropDown] = {}
        self.gpio_rows: Dict[int, Gtk.Widget] = {}
        self.signal_badges: Dict[str, Gtk.Label] = {}

        self._build_ui()
        self._refresh_ports()
        self._restore_last_state()
        self._update_pinmap_status()
        self._update_smb_status()
        self._update_controls()

        self.connect("close-request", self._on_close_request)

    # --- UI Construction ---

    def _build_ui(self) -> None:
        toolbar_view = Adw.ToolbarView()
        self.set_content(toolbar_view)

        header = Adw.HeaderBar()
        title_w = Adw.WindowTitle(
            title="ITE EC & PD Programmer",
            subtitle="RP2040 DBGR/EPP (KBS) + DBGR/SMB (I2C) + EC I2C Bridge Flasher",
        )
        header.set_title_widget(title_w)

        self.conn_pill = Gtk.Label(label="Disconnected")
        self.conn_pill.add_css_class("pill-disconnected")
        header.pack_end(self.conn_pill)
        toolbar_view.add_top_bar(header)

        root_box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=10)
        root_box.set_margin_top(10)
        root_box.set_margin_bottom(10)
        root_box.set_margin_start(12)
        root_box.set_margin_end(12)
        toolbar_view.set_content(root_box)

        root_box.append(self._build_connection_bar())

        paned = Gtk.Paned(orientation=Gtk.Orientation.HORIZONTAL)
        paned.set_vexpand(True)
        paned.set_position(520)
        paned.set_start_child(self._build_pinmap_panel())
        paned.set_end_child(self._build_operations_panel())
        paned.set_resize_start_child(True)
        paned.set_resize_end_child(True)
        paned.set_shrink_start_child(False)
        paned.set_shrink_end_child(False)
        root_box.append(paned)

    def _build_connection_bar(self) -> Gtk.Widget:
        card = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=8)
        card.add_css_class("card-box")

        lbl = Gtk.Label(label="Serial Port:")
        lbl.add_css_class("section-title")
        card.append(lbl)

        self.port_model = Gtk.StringList()
        self.port_dropdown = Gtk.DropDown(model=self.port_model)
        self.port_dropdown.set_hexpand(True)
        card.append(self.port_dropdown)

        self.refresh_btn = Gtk.Button(label="Refresh")
        self.refresh_btn.connect("clicked", lambda _b: self._refresh_ports())
        card.append(self.refresh_btn)

        self.connect_btn = Gtk.Button(label="Connect")
        self.connect_btn.add_css_class("suggested-action")
        self.connect_btn.connect("clicked", lambda _b: self._toggle_connect())
        card.append(self.connect_btn)

        self.bootsel_btn = Gtk.Button(label="RP2040 BOOTSEL")
        self.bootsel_btn.set_tooltip_text("Reboot RP2040 into USB BOOTSEL mode for firmware updates")
        self.bootsel_btn.connect("clicked", lambda _b: self._enter_bootsel())
        card.append(self.bootsel_btn)

        return card

    def _build_pinmap_panel(self) -> Gtk.Widget:
        outer = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=8)
        outer.set_margin_end(6)

        self.transport_stack = Adw.ViewStack()
        self.transport_stack.add_titled(self._build_epp_transport_tab(), "epp", "DBGR/EPP (KBS)")
        self.transport_stack.add_titled(self._build_smb_transport_tab(), "smb", "DBGR/SMB (I2C)")
        self.transport_stack.connect("notify::visible-child-name", lambda _s, _p: self._on_transport_changed())

        t_switcher = Adw.ViewSwitcher()
        t_switcher.set_stack(self.transport_stack)
        t_switcher.set_policy(Adw.ViewSwitcherPolicy.WIDE)
        outer.append(t_switcher)
        outer.append(self.transport_stack)
        return outer

    def _build_epp_transport_tab(self) -> Gtk.Widget:
        card = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=8)
        card.add_css_class("card-box")
        card.set_vexpand(True)

        hdr = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=8)
        title = Gtk.Label(label="GPIO Pin Mapping (RP2040 → ITE KBS)")
        title.add_css_class("section-title")
        title.set_halign(Gtk.Align.START)
        title.set_hexpand(True)
        hdr.append(title)

        self.show_all_chk = Gtk.CheckButton(label="Show GP0–GP29")
        self.show_all_chk.set_tooltip_text("Unchecked shows GP1–GP15; checked shows all GP0–GP29")
        self.show_all_chk.connect("toggled", lambda _c: self._update_gpio_visibility())
        hdr.append(self.show_all_chk)
        card.append(hdr)

        prof_row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
        self.load_prof_btn = Gtk.Button(label="Load Profile…")
        self.load_prof_btn.connect("clicked", lambda _b: self._load_profile())
        prof_row.append(self.load_prof_btn)

        self.save_prof_btn = Gtk.Button(label="Save Profile…")
        self.save_prof_btn.connect("clicked", lambda _b: self._save_profile())
        prof_row.append(self.save_prof_btn)

        self.clear_prof_btn = Gtk.Button(label="Clear All")
        self.clear_prof_btn.connect("clicked", lambda _b: self._clear_pinmap())
        prof_row.append(self.clear_prof_btn)

        self.profile_lbl = Gtk.Label(label="Profile: (unsaved)")
        self.profile_lbl.add_css_class("dim-note")
        self.profile_lbl.set_halign(Gtk.Align.END)
        self.profile_lbl.set_hexpand(True)
        prof_row.append(self.profile_lbl)
        card.append(prof_row)

        # Scrollable GPIO -> Signal selector rows
        scroll = Gtk.ScrolledWindow()
        scroll.set_vexpand(True)
        scroll.set_policy(Gtk.PolicyType.NEVER, Gtk.PolicyType.AUTOMATIC)

        list_box = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=4)
        labels = [lbl for lbl, _code in self._signal_choices]

        for gpio in range(0, MAX_GPIO + 1):
            row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=8)
            glbl = Gtk.Label(label=f"GPIO {gpio:2d}")
            glbl.add_css_class("mono")
            glbl.set_width_chars(8)
            glbl.set_xalign(0.0)
            row.append(glbl)

            dd = Gtk.DropDown.new_from_strings(labels)
            dd.set_hexpand(True)
            dd.connect("notify::selected", self._on_gpio_dropdown_changed, gpio)
            row.append(dd)

            self.gpio_dropdowns[gpio] = dd
            self.gpio_rows[gpio] = row
            list_box.append(row)

        scroll.set_child(list_box)
        card.append(scroll)
        self._update_gpio_visibility()

        # Live 15-signal status checklist
        sig_grid = Gtk.Grid(column_spacing=4, row_spacing=4)
        sig_grid.set_column_homogeneous(True)
        for idx, (sig, desc, req) in enumerate(SIGNAL_DEFS):
            badge = Gtk.Label(label=sig)
            badge.set_tooltip_text(f"{sig}: {desc} ({'required' if req else 'optional/strap'})")
            self.signal_badges[sig] = badge
            sig_grid.attach(badge, idx % 5, idx // 5, 1, 1)
        card.append(sig_grid)

        self.pinmap_status_lbl = Gtk.Label(label="")
        self.pinmap_status_lbl.add_css_class("dim-note")
        self.pinmap_status_lbl.set_wrap(True)
        self.pinmap_status_lbl.set_xalign(0.0)
        card.append(self.pinmap_status_lbl)

        # Timing settings
        timing_row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=8)
        timing_row.append(Gtk.Label(label="Setup delay (µs):"))
        self.delay_spin = Gtk.SpinButton.new_with_range(0, 50, 1)
        self.delay_spin.set_value(1)
        timing_row.append(self.delay_spin)

        timing_row.append(Gtk.Label(label="nWait timeout (ms):"))
        self.timeout_spin = Gtk.SpinButton.new_with_range(5, 2000, 5)
        self.timeout_spin.set_value(50)
        timing_row.append(self.timeout_spin)
        card.append(timing_row)

        # Arm / Release / Inspect buttons
        arm_row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
        self.arm_btn = Gtk.Button(label="Apply & Arm ISP Pins")
        self.arm_btn.add_css_class("suggested-action")
        self.arm_btn.set_tooltip_text(
            "Configure RP2040 GPIOs and assert KSI4=0, KSI5=0, KSI0..3=1 before powering target"
        )
        self.arm_btn.connect("clicked", lambda _b: self._arm_pins())
        arm_row.append(self.arm_btn)

        self.release_btn = Gtk.Button(label="Release (Hi-Z)")
        self.release_btn.connect("clicked", lambda _b: self._release_pins())
        arm_row.append(self.release_btn)

        self.inspect_btn = Gtk.Button(label="Read Pin Levels")
        self.inspect_btn.connect("clicked", lambda _b: self._inspect_pins())
        arm_row.append(self.inspect_btn)
        card.append(arm_row)

        return card

    def _build_smb_transport_tab(self) -> Gtk.Widget:
        card = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=10)
        card.add_css_class("card-box")
        card.set_vexpand(True)

        title = Gtk.Label(label="2-Wire DBGR/SMB (Open-Drain I2C)", xalign=0.0)
        title.add_css_class("section-title")
        card.append(title)

        note = Gtk.Label(
            label=(
                "Connect ANY two free RP2040 GPIOs (GP0–GP29) to the target EC's "
                "SMBus debug SCL & SDA pins (commonly exposed on the battery connector) "
                "plus common GND. Pure open-drain bit-bang supports the ITE 100/200 kHz "
                "wake waveform and clock stretching—no fixed hardware I2C pins required.\n\n"
                "Note: If a 15-pin KBS cable is still attached, arming SMB automatically "
                "releases all KBS pins to Hi-Z."
            ),
            xalign=0.0,
        )
        note.add_css_class("dim-note")
        note.set_wrap(True)
        card.append(note)

        gpio_labels = [lbl for lbl, _g in SMB_GPIO_CHOICES]
        grid = Gtk.Grid(column_spacing=10, row_spacing=8)

        self.smb_scl_dd = Gtk.DropDown.new_from_strings(gpio_labels)
        self.smb_scl_dd.set_hexpand(True)
        self.smb_scl_dd.connect("notify::selected", self._on_smb_pin_changed, "scl")

        self.smb_sda_dd = Gtk.DropDown.new_from_strings(gpio_labels)
        self.smb_sda_dd.set_hexpand(True)
        self.smb_sda_dd.connect("notify::selected", self._on_smb_pin_changed, "sda")

        self.smb_freq_dd = Gtk.DropDown.new_from_strings([f[0] for f in SMB_FREQS])
        self.smb_freq_dd.set_hexpand(True)

        self.smb_wake_spin = Gtk.SpinButton.new_with_range(15, 500, 5)
        self.smb_wake_spin.set_value(50)

        self.smb_timeout_spin = Gtk.SpinButton.new_with_range(10, 2000, 10)
        self.smb_timeout_spin.set_value(50)

        for r, (label, widget) in enumerate(
            [
                ("SCL (SMCLK) GPIO:", self.smb_scl_dd),
                ("SDA (SMDAT) GPIO:", self.smb_sda_dd),
                ("I2C Clock Rate:", self.smb_freq_dd),
                ("Wake Waveform (ms):", self.smb_wake_spin),
                ("Stretch Timeout (ms):", self.smb_timeout_spin),
            ]
        ):
            kl = Gtk.Label(label=label, xalign=0.0)
            grid.attach(kl, 0, r, 1, 1)
            grid.attach(widget, 1, r, 1, 1)
        card.append(grid)

        self.smb_pullup_chk = Gtk.CheckButton(
            label="Enable weak RP2040 internal pull-ups (uncheck for 1.8 V buses)"
        )
        self.smb_pullup_chk.set_active(True)
        card.append(self.smb_pullup_chk)

        self.smb_autowake_chk = Gtk.CheckButton(
            label="Auto-send DBGR/SMB wake waveform before probe/dump/flash"
        )
        self.smb_autowake_chk.set_active(True)
        card.append(self.smb_autowake_chk)

        badge_row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
        self.smb_scl_badge = Gtk.Label(label="SCL: —")
        self.smb_scl_badge.set_hexpand(True)
        self.smb_sda_badge = Gtk.Label(label="SDA: —")
        self.smb_sda_badge.set_hexpand(True)
        badge_row.append(self.smb_scl_badge)
        badge_row.append(self.smb_sda_badge)
        card.append(badge_row)

        self.smb_status_lbl = Gtk.Label(label="", xalign=0.0)
        self.smb_status_lbl.add_css_class("dim-note")
        self.smb_status_lbl.set_wrap(True)
        card.append(self.smb_status_lbl)

        spacer = Gtk.Box()
        spacer.set_vexpand(True)
        card.append(spacer)

        btn_row1 = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
        self.smb_arm_btn = Gtk.Button(label="Arm SMB Pins")
        self.smb_arm_btn.add_css_class("suggested-action")
        self.smb_arm_btn.connect("clicked", lambda _b: self._arm_smb_pins())
        btn_row1.append(self.smb_arm_btn)

        self.smb_wake_btn = Gtk.Button(label="Send Wake Waveform")
        self.smb_wake_btn.set_tooltip_text("Emit 100 kHz SCL / 200 kHz SDA ITE DBGR/SMB activation waveform")
        self.smb_wake_btn.connect("clicked", lambda _b: self._smb_wake_only())
        btn_row1.append(self.smb_wake_btn)
        card.append(btn_row1)

        btn_row2 = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
        self.smb_release_btn = Gtk.Button(label="Release (Hi-Z)")
        self.smb_release_btn.connect("clicked", lambda _b: self._release_pins())
        btn_row2.append(self.smb_release_btn)

        self.smb_inspect_btn = Gtk.Button(label="Read Pin Levels")
        self.smb_inspect_btn.connect("clicked", lambda _b: self._inspect_pins())
        btn_row2.append(self.smb_inspect_btn)

        self.smb_scan_btn = Gtk.Button(label="Scan SMB Bus")
        self.smb_scan_btn.set_tooltip_text("Scan 7-bit I2C addresses (0x08–0x77) directly on SCL/SDA")
        self.smb_scan_btn.connect("clicked", lambda _b: self._smb_scan_bus())
        btn_row2.append(self.smb_scan_btn)
        card.append(btn_row2)

        return card

    def _build_operations_panel(self) -> Gtk.Widget:
        col = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=10)
        col.set_margin_start(6)

        # Mode switcher: ITE EC Flash vs ITE PD IC (via EC I2C)
        self.mode_stack = Adw.ViewStack()
        self.mode_stack.add_titled(self._build_ec_tab(), "ec", "ITE EC Flash")
        self.mode_stack.add_titled(self._build_pd_tab(), "pd", "ITE PD IC (via EC I2C)")

        switcher = Adw.ViewSwitcher()
        switcher.set_stack(self.mode_stack)
        switcher.set_policy(Adw.ViewSwitcherPolicy.WIDE)
        col.append(switcher)
        col.append(self.mode_stack)

        # Shared progress card
        prog_card = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=6)
        prog_card.add_css_class("card-box")

        prog_hdr = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=8)
        self.progress_lbl = Gtk.Label(label="Idle", xalign=0.0)
        self.progress_lbl.add_css_class("dim-note")
        self.progress_lbl.set_hexpand(True)
        prog_hdr.append(self.progress_lbl)

        self.cancel_btn = Gtk.Button(label="Cancel")
        self.cancel_btn.connect("clicked", lambda _b: self._cancel_operation())
        prog_hdr.append(self.cancel_btn)
        prog_card.append(prog_hdr)

        self.progress_bar = Gtk.ProgressBar()
        self.progress_bar.set_show_text(True)
        self.progress_bar.set_fraction(0.0)
        self.progress_bar.set_text("0%")
        prog_card.append(self.progress_bar)
        col.append(prog_card)

        # Shared Activity Log card
        log_card = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=6)
        log_card.add_css_class("card-box")
        log_card.set_vexpand(True)

        log_hdr = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=8)
        lt = Gtk.Label(label="Activity Log", xalign=0.0)
        lt.add_css_class("section-title")
        lt.set_hexpand(True)
        log_hdr.append(lt)

        clr_log = Gtk.Button(label="Clear")
        clr_log.connect("clicked", lambda _b: self.log_buf.set_text(""))
        log_hdr.append(clr_log)
        log_card.append(log_hdr)

        log_scroll = Gtk.ScrolledWindow()
        log_scroll.set_vexpand(True)
        self.log_view = Gtk.TextView()
        self.log_view.set_editable(False)
        self.log_view.set_cursor_visible(False)
        self.log_view.set_wrap_mode(Gtk.WrapMode.WORD_CHAR)
        self.log_view.add_css_class("logview")
        self.log_buf = self.log_view.get_buffer()
        log_scroll.set_child(self.log_view)
        log_card.append(log_scroll)
        col.append(log_card)

        return col

    def _build_ec_tab(self) -> Gtk.Widget:
        tab = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=10)

        # 1. Target Identification card
        id_card = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=8)
        id_card.add_css_class("card-box")

        id_hdr = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=8)
        id_title = Gtk.Label(label="Target ITE Embedded Controller")
        id_title.add_css_class("section-title")
        id_title.set_halign(Gtk.Align.START)
        id_title.set_hexpand(True)
        id_hdr.append(id_title)

        self.probe_btn = Gtk.Button(label="Probe / Identify Chip")
        self.probe_btn.add_css_class("suggested-action")
        self.probe_btn.connect("clicked", lambda _b: self._probe_chip())
        id_hdr.append(self.probe_btn)

        self.pulse_init_btn = Gtk.Button(label="Pulse nInit")
        self.pulse_init_btn.set_tooltip_text("Pulse KSI2/INIT# low for 10 µs")
        self.pulse_init_btn.connect("clicked", lambda _b: self._pulse_init())
        id_hdr.append(self.pulse_init_btn)
        id_card.append(id_hdr)

        info_grid = Gtk.Grid(column_spacing=12, row_spacing=4)
        self.chip_id_lbl = Gtk.Label(label="—", xalign=0.0)
        self.chip_ver_lbl = Gtk.Label(label="—", xalign=0.0)
        self.jedec_lbl = Gtk.Label(label="—", xalign=0.0)
        for r, (k, w) in enumerate(
            [
                ("Detected EC:", self.chip_id_lbl),
                ("Version / Size:", self.chip_ver_lbl),
                ("Flash JEDEC ID:", self.jedec_lbl),
            ]
        ):
            kl = Gtk.Label(label=k, xalign=0.0)
            kl.add_css_class("dim-note")
            w.add_css_class("mono")
            w.set_hexpand(True)
            info_grid.attach(kl, 0, r, 1, 1)
            info_grid.attach(w, 1, r, 1, 1)
        id_card.append(info_grid)
        tab.append(id_card)

        # 2. Flash Operations card
        op_card = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=8)
        op_card.add_css_class("card-box")

        op_title = Gtk.Label(label="EC Firmware Dump & Upload", xalign=0.0)
        op_title.add_css_class("section-title")
        op_card.append(op_title)

        cfg_grid = Gtk.Grid(column_spacing=10, row_spacing=6)
        self.target_dd = Gtk.DropDown.new_from_strings([t[0] for t in TARGET_MODES])
        self.size_dd = Gtk.DropDown.new_from_strings([s[0] for s in FLASH_SIZES])
        self.erase_dd = Gtk.DropDown.new_from_strings([e[0] for e in ERASE_MODES])
        self.prog_dd = Gtk.DropDown.new_from_strings([p[0] for p in PROG_MODES])

        for r, (label, dd) in enumerate(
            [
                ("Flash Target:", self.target_dd),
                ("Dump Size:", self.size_dd),
                ("Erase Mode:", self.erase_dd),
                ("Program Mode:", self.prog_dd),
            ]
        ):
            kl = Gtk.Label(label=label, xalign=0.0)
            dd.set_hexpand(True)
            cfg_grid.attach(kl, 0, r, 1, 1)
            cfg_grid.attach(dd, 1, r, 1, 1)
        op_card.append(cfg_grid)

        fw_row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=8)
        self.fw_lbl = Gtk.Label(label="No firmware file selected", xalign=0.0)
        self.fw_lbl.add_css_class("mono")
        self.fw_lbl.add_css_class("dim-note")
        self.fw_lbl.set_hexpand(True)
        self.fw_lbl.set_ellipsize(Pango.EllipsizeMode.MIDDLE)
        fw_row.append(self.fw_lbl)

        self.choose_fw_btn = Gtk.Button(label="Choose Firmware…")
        self.choose_fw_btn.connect("clicked", lambda _b: self._choose_firmware())
        fw_row.append(self.choose_fw_btn)
        op_card.append(fw_row)

        opts_row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=14)
        self.verify_chk = Gtk.CheckButton(label="Verify after upload")
        self.verify_chk.set_active(True)
        opts_row.append(self.verify_chk)

        self.backup_chk = Gtk.CheckButton(label="Auto-backup existing flash before upload")
        self.backup_chk.set_active(True)
        opts_row.append(self.backup_chk)
        op_card.append(opts_row)

        act_row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=8)
        self.dump_btn = Gtk.Button(label="Dump Existing Firmware…")
        self.dump_btn.add_css_class("suggested-action")
        self.dump_btn.connect("clicked", lambda _b: self._dump_firmware())
        act_row.append(self.dump_btn)

        self.flash_btn = Gtk.Button(label="Upload Fresh Firmware")
        self.flash_btn.add_css_class("destructive-action")
        self.flash_btn.connect("clicked", lambda _b: self._flash_firmware())
        act_row.append(self.flash_btn)
        op_card.append(act_row)
        tab.append(op_card)

        return tab

    def _build_pd_tab(self) -> Gtk.Widget:
        tab = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=10)

        # 1. EC I2C Bridge & PD Target card
        pd_id_card = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=8)
        pd_id_card.add_css_class("card-box")

        pd_hdr = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=8)
        pd_title = Gtk.Label(label="Target ITE USB-PD IC (IT885x / IT52xx via EC I2C)")
        pd_title.add_css_class("section-title")
        pd_title.set_halign(Gtk.Align.START)
        pd_title.set_hexpand(True)
        pd_hdr.append(pd_title)

        self.pd_scan_btn = Gtk.Button(label="Scan EC I2C")
        self.pd_scan_btn.set_tooltip_text("Scan all 6 EC SMBus/I2C channels (0–5) for connected devices")
        self.pd_scan_btn.connect("clicked", lambda _b: self._pd_scan_bus())
        pd_hdr.append(self.pd_scan_btn)

        self.pd_probe_btn = Gtk.Button(label="Probe PD Chip")
        self.pd_probe_btn.add_css_class("suggested-action")
        self.pd_probe_btn.connect("clicked", lambda _b: self._pd_probe())
        pd_hdr.append(self.pd_probe_btn)
        pd_id_card.append(pd_hdr)

        bus_grid = Gtk.Grid(column_spacing=10, row_spacing=6)
        self.pd_ch_dd = Gtk.DropDown.new_from_strings([c[0] for c in PD_CHANNELS])
        self.pd_ch_dd.set_hexpand(True)

        addr_box = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=6)
        self.pd_addr_dd = Gtk.DropDown.new_from_strings([a[0] for a in PD_ADDR_PRESETS])
        self.pd_addr_dd.connect("notify::selected", self._on_pd_addr_preset_changed)
        addr_box.append(self.pd_addr_dd)

        self.pd_addr_entry = Gtk.Entry()
        self.pd_addr_entry.set_text("0x80")
        self.pd_addr_entry.set_width_chars(8)
        self.pd_addr_entry.add_css_class("mono")
        self.pd_addr_entry.set_tooltip_text("8-bit I2C slave address in hex (e.g. 0x80, 0x84, 0x98, 0x9C)")
        self.pd_addr_entry.connect("changed", self._on_pd_addr_entry_changed)
        addr_box.append(self.pd_addr_entry)

        self.pd_clk_dd = Gtk.DropDown.new_from_strings([c[0] for c in PD_CLOCKS])
        self.pd_clk_dd.set_hexpand(True)

        for r, (label, widget) in enumerate(
            [
                ("EC I2C Channel:", self.pd_ch_dd),
                ("PD 8-bit Address:", addr_box),
                ("I2C Clock Rate:", self.pd_clk_dd),
            ]
        ):
            kl = Gtk.Label(label=label, xalign=0.0)
            bus_grid.attach(kl, 0, r, 1, 1)
            bus_grid.attach(widget, 1, r, 1, 1)
        pd_id_card.append(bus_grid)

        pd_info_grid = Gtk.Grid(column_spacing=12, row_spacing=4)
        self.pd_chip_lbl = Gtk.Label(label="—", xalign=0.0)
        self.pd_size_lbl = Gtk.Label(label="—", xalign=0.0)
        self.pd_sig_lbl = Gtk.Label(label="—", xalign=0.0)
        for r, (k, w) in enumerate(
            [
                ("Detected PD:", self.pd_chip_lbl),
                ("Chip ID / Flash:", self.pd_size_lbl),
                ("Flash Signature:", self.pd_sig_lbl),
            ]
        ):
            kl = Gtk.Label(label=k, xalign=0.0)
            kl.add_css_class("dim-note")
            w.add_css_class("mono")
            w.set_hexpand(True)
            pd_info_grid.attach(kl, 0, r, 1, 1)
            pd_info_grid.attach(w, 1, r, 1, 1)
        pd_id_card.append(pd_info_grid)
        tab.append(pd_id_card)

        # 2. PD Firmware Dump & Upload card
        pd_op_card = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=8)
        pd_op_card.add_css_class("card-box")

        pd_op_title = Gtk.Label(label="PD Firmware Dump & Upload", xalign=0.0)
        pd_op_title.add_css_class("section-title")
        pd_op_card.append(pd_op_title)

        pd_cfg_grid = Gtk.Grid(column_spacing=10, row_spacing=6)
        self.pd_size_dd = Gtk.DropDown.new_from_strings([s[0] for s in PD_FLASH_SIZES])
        self.pd_size_dd.set_hexpand(True)
        self.pd_erase_dd = Gtk.DropDown.new_from_strings([e[0] for e in PD_ERASE_MODES])
        self.pd_erase_dd.set_hexpand(True)

        for r, (label, dd) in enumerate(
            [
                ("Dump Size:", self.pd_size_dd),
                ("Erase Mode:", self.pd_erase_dd),
            ]
        ):
            kl = Gtk.Label(label=label, xalign=0.0)
            pd_cfg_grid.attach(kl, 0, r, 1, 1)
            pd_cfg_grid.attach(dd, 1, r, 1, 1)
        pd_op_card.append(pd_cfg_grid)

        pd_fw_row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=8)
        self.pd_fw_lbl = Gtk.Label(label="No PD firmware file selected", xalign=0.0)
        self.pd_fw_lbl.add_css_class("mono")
        self.pd_fw_lbl.add_css_class("dim-note")
        self.pd_fw_lbl.set_hexpand(True)
        self.pd_fw_lbl.set_ellipsize(Pango.EllipsizeMode.MIDDLE)
        pd_fw_row.append(self.pd_fw_lbl)

        self.pd_choose_fw_btn = Gtk.Button(label="Choose PD Firmware…")
        self.pd_choose_fw_btn.connect("clicked", lambda _b: self._choose_pd_firmware())
        pd_fw_row.append(self.pd_choose_fw_btn)
        pd_op_card.append(pd_fw_row)

        pd_opts_row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=14)
        self.pd_verify_chk = Gtk.CheckButton(label="Verify after upload")
        self.pd_verify_chk.set_active(True)
        pd_opts_row.append(self.pd_verify_chk)

        self.pd_backup_chk = Gtk.CheckButton(label="Auto-backup PD flash")
        self.pd_backup_chk.set_active(True)
        pd_opts_row.append(self.pd_backup_chk)

        self.pd_reset_chk = Gtk.CheckButton(label="WDT Reset after op")
        self.pd_reset_chk.set_active(True)
        pd_opts_row.append(self.pd_reset_chk)
        pd_op_card.append(pd_opts_row)

        pd_act_row = Gtk.Box(orientation=Gtk.Orientation.HORIZONTAL, spacing=8)
        self.pd_dump_btn = Gtk.Button(label="Dump Existing PD Firmware…")
        self.pd_dump_btn.add_css_class("suggested-action")
        self.pd_dump_btn.connect("clicked", lambda _b: self._pd_dump_firmware())
        pd_act_row.append(self.pd_dump_btn)

        self.pd_flash_btn = Gtk.Button(label="Upload Fresh PD Firmware")
        self.pd_flash_btn.add_css_class("destructive-action")
        self.pd_flash_btn.connect("clicked", lambda _b: self._pd_flash_firmware())
        pd_act_row.append(self.pd_flash_btn)
        pd_op_card.append(pd_act_row)
        tab.append(pd_op_card)

        return tab

    # --- Dialog & Logging Helpers ---

    def _log(self, msg: str) -> None:
        ts = datetime.now().strftime("%H:%M:%S")
        end_iter = self.log_buf.get_end_iter()
        self.log_buf.insert(end_iter, f"[{ts}] {msg}\n")
        mark = self.log_buf.create_mark(None, self.log_buf.get_end_iter(), False)
        self.log_view.scroll_to_mark(mark, 0.0, False, 0.0, 1.0)

    def _show_alert(self, heading: str, body: str) -> None:
        dlg = Adw.AlertDialog(heading=heading, body=body)
        dlg.add_response("ok", "OK")
        dlg.set_default_response("ok")
        dlg.present(self)

    def _show_confirm(self, heading: str, body: str, ok_label: str, on_confirm: Callable[[], None], destructive: bool = False) -> None:
        dlg = Adw.AlertDialog(heading=heading, body=body)
        dlg.add_response("cancel", "Cancel")
        dlg.add_response("ok", ok_label)
        if destructive:
            dlg.set_response_appearance("ok", Adw.ResponseAppearance.DESTRUCTIVE)
        else:
            dlg.set_response_appearance("ok", Adw.ResponseAppearance.SUGGESTED)
        dlg.set_default_response("cancel")
        dlg.set_close_response("cancel")

        def _cb(d, res):
            if d.choose_finish(res) == "ok":
                on_confirm()

        dlg.choose(self, None, _cb)

    # --- State Persistence ---

    def _save_last_state(self) -> None:
        try:
            CONFIG_DIR.mkdir(parents=True, exist_ok=True)
            scl = SMB_GPIO_CHOICES[self.smb_scl_dd.get_selected()][1]
            sda = SMB_GPIO_CHOICES[self.smb_sda_dd.get_selected()][1]
            STATE_FILE.write_text(
                json.dumps(
                    {
                        "last_profile": str(self.current_profile_path) if self.current_profile_path else None,
                        "transport": self.transport_stack.get_visible_child_name() or "epp",
                        "smb_scl": scl,
                        "smb_sda": sda,
                        "smb_freq_idx": self.smb_freq_dd.get_selected(),
                        "smb_wake_ms": int(self.smb_wake_spin.get_value()),
                        "smb_pullup": self.smb_pullup_chk.get_active(),
                    },
                    indent=2,
                )
                + "\n",
                encoding="utf-8",
            )
        except Exception:
            pass

    def _restore_last_state(self) -> None:
        if not STATE_FILE.exists():
            return
        try:
            data = json.loads(STATE_FILE.read_text(encoding="utf-8"))
            prof = data.get("last_profile")
            if prof and Path(prof).exists():
                self._apply_pinmap_to_ui(PinMap.load_json(prof), Path(prof))
                self._log(f"Loaded last profile: {prof}")
            self._updating_smb_pins = True
            try:
                scl = data.get("smb_scl")
                sda = data.get("smb_sda")
                if isinstance(scl, int) and 0 <= scl <= MAX_GPIO:
                    self.smb_scl_dd.set_selected(scl + 1)
                if isinstance(sda, int) and 0 <= sda <= MAX_GPIO:
                    self.smb_sda_dd.set_selected(sda + 1)
                freq_idx = data.get("smb_freq_idx")
                if isinstance(freq_idx, int) and 0 <= freq_idx < len(SMB_FREQS):
                    self.smb_freq_dd.set_selected(freq_idx)
                wake_ms = data.get("smb_wake_ms")
                if isinstance(wake_ms, int) and 15 <= wake_ms <= 500:
                    self.smb_wake_spin.set_value(wake_ms)
                if isinstance(data.get("smb_pullup"), bool):
                    self.smb_pullup_chk.set_active(data["smb_pullup"])
            finally:
                self._updating_smb_pins = False
            tr = data.get("transport")
            if tr in ("epp", "smb"):
                self.transport_stack.set_visible_child_name(tr)
        except Exception as exc:
            self._log(f"Could not restore last profile: {exc}")

    # --- DBGR/SMB Transport UI Logic ---

    def _active_transport_name(self) -> str:
        return self.transport_stack.get_visible_child_name() or "epp"

    def _on_transport_changed(self) -> None:
        self._update_smb_status()
        self._update_controls()
        self._save_last_state()

    def _on_smb_pin_changed(self, dd: Gtk.DropDown, _pspec, which: str) -> None:
        if self._updating_smb_pins:
            return
        sel = dd.get_selected()
        if sel > 0:
            other = self.smb_sda_dd if which == "scl" else self.smb_scl_dd
            if other.get_selected() == sel:
                self._updating_smb_pins = True
                try:
                    other.set_selected(0)
                finally:
                    self._updating_smb_pins = False
        self._update_smb_status()
        self._update_controls()
        self._save_last_state()

    def _get_smb_pins(self) -> Tuple[Optional[int], Optional[int]]:
        scl = SMB_GPIO_CHOICES[self.smb_scl_dd.get_selected()][1]
        sda = SMB_GPIO_CHOICES[self.smb_sda_dd.get_selected()][1]
        return scl, sda

    def _update_smb_status(self) -> bool:
        scl, sda = self._get_smb_pins()
        for badge, name, pin in (
            (self.smb_scl_badge, "SCL", scl),
            (self.smb_sda_badge, "SDA", sda),
        ):
            for cls in ("badge-ok", "badge-missing"):
                badge.remove_css_class(cls)
            if pin is not None:
                badge.set_label(f"{name}: GP{pin}")
                badge.add_css_class("badge-ok")
            else:
                badge.set_label(f"{name}: —")
                badge.add_css_class("badge-missing")

        if scl is None or sda is None:
            self.smb_status_lbl.set_label("Select two distinct RP2040 GPIOs for SCL and SDA.")
            return False
        if scl == sda:
            self.smb_status_lbl.set_label("SCL and SDA cannot use the same GPIO pin.")
            return False
        freq = SMB_FREQS[self.smb_freq_dd.get_selected()][1]
        self.smb_status_lbl.set_label(f"Ready: DBGR/SMB open-drain on GP{scl} (SCL) & GP{sda} (SDA) @ {freq} kHz.")
        return True

    def _snapshot_transport(self) -> Tuple[str, object]:
        """Capture active transport configuration on the GTK main thread for background workers."""
        if self._active_transport_name() == "smb":
            scl, sda = self._get_smb_pins()
            if scl is None or sda is None or scl == sda:
                raise ValueError("Select two distinct GPIOs for DBGR/SMB SCL and SDA.")
            return (
                "smb",
                (
                    scl,
                    sda,
                    SMB_FREQS[self.smb_freq_dd.get_selected()][1],
                    int(self.smb_timeout_spin.get_value()),
                    self.smb_pullup_chk.get_active(),
                    self.smb_autowake_chk.get_active(),
                    int(self.smb_wake_spin.get_value()),
                ),
            )
        return ("epp", self._build_pinmap_from_ui())

    def _prepare_transport(self, client: Rp2040Client, transport_cfg: Tuple[str, object]) -> None:
        """Arm the selected transport (EPP or SMB + optional wake) from a background thread."""
        mode, payload = transport_cfg
        if mode == "epp":
            assert isinstance(payload, PinMap)
            client.set_pinmap(payload)
            return

        scl, sda, freq_khz, timeout_ms, pullup, auto_wake, wake_ms = payload  # type: ignore[misc]
        client.set_smb_pins(scl, sda, freq_khz=freq_khz, timeout_ms=timeout_ms, internal_pullup=pullup)
        if auto_wake:
            already_awake = False
            try:
                cid, _ = IteDbgr(client).read_chip_id()
                if cid not in (0x0000, 0xFFFF):
                    already_awake = True
            except ProtocolError:
                pass
            if not already_awake:
                for step_qtr, label in ((5, "100/200 kHz"), (10, "50/100 kHz")):
                    self._emit_log(
                        f"Sending DBGR/SMB wake waveform ({wake_ms} ms @ {label}) on GP{scl}/GP{sda}…"
                    )
                    client.smb_wake(wake_ms, step_qtr_us=step_qtr)
                    try:
                        cid, _ = IteDbgr(client).read_chip_id()
                        if cid not in (0x0000, 0xFFFF):
                            break
                    except ProtocolError:
                        continue

    # --- Pin Mapping Logic ---

    def _update_gpio_visibility(self) -> None:
        show_all = self.show_all_chk.get_active()
        for gpio, row in self.gpio_rows.items():
            assigned = self.gpio_dropdowns[gpio].get_selected() != 0
            row.set_visible(show_all or (1 <= gpio <= 15) or assigned)

    def _on_gpio_dropdown_changed(self, dd: Gtk.DropDown, _pspec, changed_gpio: int) -> None:
        if self._updating_dropdowns:
            return
        sel = dd.get_selected()
        if sel > 0:
            self._updating_dropdowns = True
            try:
                for g, other_dd in self.gpio_dropdowns.items():
                    if g != changed_gpio and other_dd.get_selected() == sel:
                        other_dd.set_selected(0)
            finally:
                self._updating_dropdowns = False
        self._update_pinmap_status()
        self._update_controls()

    def _build_pinmap_from_ui(self) -> PinMap:
        g2s: Dict[int, str] = {}
        for gpio, dd in self.gpio_dropdowns.items():
            idx = dd.get_selected()
            if 0 < idx < len(self._signal_choices):
                g2s[gpio] = self._signal_choices[idx][1]
        return PinMap.from_gpio_to_signal(
            g2s,
            name=self.current_profile_path.stem if self.current_profile_path else "",
            delay_us=int(self.delay_spin.get_value()),
            timeout_ms=int(self.timeout_spin.get_value()),
        )

    def _apply_pinmap_to_ui(self, pm: PinMap, path: Optional[Path] = None) -> None:
        self._updating_dropdowns = True
        try:
            g2s = pm.to_gpio_to_signal()
            for gpio, dd in self.gpio_dropdowns.items():
                sig = g2s.get(gpio, "")
                dd.set_selected(self._signal_index_by_code.get(sig, 0))
            self.delay_spin.set_value(pm.delay_us)
            self.timeout_spin.set_value(pm.timeout_ms)
        finally:
            self._updating_dropdowns = False

        self.current_profile_path = path
        self.profile_lbl.set_label(f"Profile: {path.name}" if path else "Profile: (unsaved)")
        self._update_gpio_visibility()
        self._update_pinmap_status()
        self._update_controls()

    def _update_pinmap_status(self) -> bool:
        try:
            pm = self._build_pinmap_from_ui()
            errs = pm.validate()
        except ValueError as exc:
            pm = PinMap.empty()
            errs = [str(exc)]

        for sig, badge in self.signal_badges.items():
            for cls in ("badge-ok", "badge-missing", "badge-opt"):
                badge.remove_css_class(cls)
            if sig in pm.signal_to_gpio:
                badge.set_label(f"{sig}: GP{pm.signal_to_gpio[sig]}")
                badge.add_css_class("badge-ok")
            elif sig in REQUIRED_SIGNALS:
                badge.set_label(f"{sig}: —")
                badge.add_css_class("badge-missing")
            else:
                badge.set_label(f"{sig}: ext")
                badge.add_css_class("badge-opt")

        if errs:
            extra = f" (+{len(errs) - 1} more)" if len(errs) > 1 else ""
            self.pinmap_status_lbl.set_label(f"Missing/invalid: {errs[0]}{extra}")
            return False

        opt_missing = [s for s in ("KSI2", "KSI4", "KSI5") if s not in pm.signal_to_gpio]
        if opt_missing:
            self.pinmap_status_lbl.set_label(
                f"Valid (note: {', '.join(opt_missing)} unassigned — assuming external pull-up/pull-down)"
            )
        else:
            self.pinmap_status_lbl.set_label("All 15 ITE KBS/EPP signals assigned.")
        return True

    def _clear_pinmap(self) -> None:
        self._apply_pinmap_to_ui(PinMap.empty(), None)
        self._log("Cleared all GPIO pin assignments.")

    def _load_profile(self) -> None:
        dlg = Gtk.FileDialog(title="Load GPIO Pinmap Profile")
        filt = Gtk.FileFilter()
        filt.set_name("JSON Profiles (*.json)")
        filt.add_pattern("*.json")
        store = Gio.ListStore.new(Gtk.FileFilter)
        store.append(filt)
        dlg.set_filters(store)

        def _done(d, res):
            try:
                gfile = d.open_finish(res)
            except GLib.Error:
                return
            if not gfile or not gfile.get_path():
                return
            try:
                p = Path(gfile.get_path())
                pm = PinMap.load_json(p)
                self._apply_pinmap_to_ui(pm, p)
                self._save_last_state()
                self._log(f"Loaded pinmap profile: {p}")
            except Exception as exc:
                self._show_alert("Failed to Load Profile", str(exc))

        dlg.open(self, None, _done)

    def _save_profile(self) -> None:
        dlg = Gtk.FileDialog(title="Save GPIO Pinmap Profile")
        dlg.set_initial_name(self.current_profile_path.name if self.current_profile_path else "pinmap.json")

        def _done(d, res):
            try:
                gfile = d.save_finish(res)
            except GLib.Error:
                return
            if not gfile or not gfile.get_path():
                return
            try:
                p = Path(gfile.get_path())
                if p.suffix.lower() != ".json":
                    p = p.with_suffix(".json")
                pm = self._build_pinmap_from_ui()
                pm.name = p.stem
                pm.save_json(p)
                self.current_profile_path = p
                self.profile_lbl.set_label(f"Profile: {p.name}")
                self._save_last_state()
                self._log(f"Saved pinmap profile: {p}")
            except Exception as exc:
                self._show_alert("Failed to Save Profile", str(exc))

        dlg.save(self, None, _done)

    # --- Serial Connection ---

    def _refresh_ports(self) -> None:
        prev_port = self._selected_port()
        self._ports = list_serial_devices()
        self.port_model.splice(0, self.port_model.get_n_items(), [])
        sel_idx = 0
        for idx, d in enumerate(self._ports):
            star = "★ " if d.is_ite_programmer else ""
            self.port_model.append(f"{star}{d.port} — {d.description}")
            if prev_port and d.port == prev_port:
                sel_idx = idx
        if self._ports:
            self.port_dropdown.set_selected(sel_idx)

    def _selected_port(self) -> Optional[str]:
        idx = self.port_dropdown.get_selected()
        if 0 <= idx < len(self._ports):
            return self._ports[idx].port
        return None

    def _toggle_connect(self) -> None:
        if self.client is not None:
            self._disconnect()
            return
        port = self._selected_port()
        if not port:
            self._show_alert("No Serial Port", "No serial port detected. Plug in the RP2040 and click Refresh.")
            return
        try:
            client = Rp2040Client(port)
            info = client.ping()
            self.client = client
            self.conn_pill.set_label(f"Connected ({info.firmware_id})")
            self.conn_pill.remove_css_class("pill-disconnected")
            self.conn_pill.add_css_class("pill-connected")
            self.connect_btn.set_label("Disconnect")
            self._log(f"Connected to {port}: {info.firmware_id} (max_chunk={info.max_chunk}, armed={info.armed})")
        except Exception as exc:
            self._show_alert(
                "Connection Failed",
                f"Could not connect to {port}:\n\n{exc}\n\n"
                "On Linux, ensure you have permission to open /dev/ttyACM* "
                "(install 99-ite-programmer.rules or add your user to the uucp/dialout group).",
            )
        self._update_controls()

    def _disconnect(self) -> None:
        if self.client is not None:
            try:
                self.client.close()
            except Exception:
                pass
            self.client = None
        self.conn_pill.set_label("Disconnected")
        self.conn_pill.remove_css_class("pill-connected")
        self.conn_pill.add_css_class("pill-disconnected")
        self.connect_btn.set_label("Connect")
        self._log("Disconnected from RP2040.")
        self._update_controls()

    def _enter_bootsel(self) -> None:
        if not self.client:
            return

        def _do():
            try:
                assert self.client is not None
                self.client.enter_bootsel()
                self._log("RP2040 rebooting into BOOTSEL mode.")
            except Exception as exc:
                self._log(f"BOOTSEL error: {exc}")
            self._disconnect()

        self._show_confirm(
            "Reboot to BOOTSEL?",
            "Reboot the RP2040 into USB mass-storage bootloader mode to flash new programmer firmware?",
            "Reboot",
            _do,
        )

    def _update_controls(self) -> None:
        connected = self.client is not None
        busy = self._busy
        pinmap_ok = not self._build_pinmap_from_ui().validate()
        scl, sda = self._get_smb_pins()
        smb_ok = scl is not None and sda is not None and scl != sda
        is_smb = self._active_transport_name() == "smb"
        transport_ok = smb_ok if is_smb else pinmap_ok

        self.port_dropdown.set_sensitive(not connected and not busy)
        self.refresh_btn.set_sensitive(not connected and not busy)
        self.connect_btn.set_sensitive(not busy)
        self.bootsel_btn.set_sensitive(connected and not busy)

        self.arm_btn.set_sensitive(connected and not busy and pinmap_ok)
        self.release_btn.set_sensitive(connected and not busy)
        self.inspect_btn.set_sensitive(connected and not busy)

        self.smb_arm_btn.set_sensitive(connected and not busy and smb_ok)
        self.smb_wake_btn.set_sensitive(connected and not busy and smb_ok)
        self.smb_scan_btn.set_sensitive(connected and not busy and smb_ok)
        self.smb_release_btn.set_sensitive(connected and not busy)
        self.smb_inspect_btn.set_sensitive(connected and not busy)

        self.probe_btn.set_sensitive(connected and not busy and transport_ok)
        self.pulse_init_btn.set_sensitive(connected and not busy and (not is_smb) and pinmap_ok)
        self.dump_btn.set_sensitive(connected and not busy and transport_ok)
        self.flash_btn.set_sensitive(
            connected and not busy and transport_ok and self.selected_firmware_path is not None
        )

        pd_addr_ok = self._parse_pd_addr8() is not None
        self.pd_scan_btn.set_sensitive(connected and not busy and transport_ok)
        self.pd_probe_btn.set_sensitive(connected and not busy and transport_ok and pd_addr_ok)
        self.pd_dump_btn.set_sensitive(connected and not busy and transport_ok and pd_addr_ok)
        self.pd_flash_btn.set_sensitive(
            connected
            and not busy
            and transport_ok
            and pd_addr_ok
            and self.selected_pd_firmware_path is not None
        )
        self.cancel_btn.set_sensitive(busy)

    # --- Background Worker Helpers ---

    def _run_bg(self, fn: Callable[[], object], on_ok: Callable[[object], None]) -> None:
        if self._busy:
            return
        self._busy = True
        self._cancel_event.clear()
        self.progress_bar.set_fraction(0.0)
        self.progress_bar.set_text("0%")
        self._update_controls()

        def _thread_main():
            try:
                res = fn()
                GLib.idle_add(self._on_bg_ok, res, on_ok)
            except Exception as exc:
                GLib.idle_add(self._on_bg_err, str(exc))

        threading.Thread(target=_thread_main, daemon=True).start()

    def _emit_progress(self, phase: str, cur: int, tot: int) -> None:
        def _upd():
            frac = (cur / tot) if tot > 0 else 1.0
            self.progress_bar.set_fraction(max(0.0, min(1.0, frac)))
            self.progress_bar.set_text(f"{int(frac * 100)}%")
            self.progress_lbl.set_label(f"{phase}: {cur:,} / {tot:,} bytes")
            return False

        GLib.idle_add(_upd)

    def _emit_log(self, msg: str) -> None:
        GLib.idle_add(lambda: (self._log(msg), False)[1])

    def _on_bg_ok(self, res, on_ok) -> bool:
        self._busy = False
        self.progress_bar.set_fraction(1.0)
        self.progress_bar.set_text("100%")
        self.progress_lbl.set_label("Done")
        self._update_controls()
        on_ok(res)
        return False

    def _on_bg_err(self, err: str) -> bool:
        self._busy = False
        self.progress_lbl.set_label("Failed / Cancelled")
        self._log(f"ERROR: {err}")
        self._update_controls()
        self._show_alert("Operation Failed", err)
        return False

    def _cancel_operation(self) -> None:
        if self._busy:
            self._cancel_event.set()
            self._log("Cancelling operation…")

    # --- Hardware Actions ---

    def _arm_pins(self) -> None:
        if not self.client:
            return
        try:
            pm = self._build_pinmap_from_ui()
            self.client.set_pinmap(pm)
            self._log(
                "Pins armed! KSI4=0, KSI5=0, KSI0..3=1 asserted. "
                "Power on (or power-cycle VSTBY on) the target board, then click Probe."
            )
        except Exception as exc:
            self._show_alert("Arm Pins Failed", str(exc))

    def _release_pins(self) -> None:
        if not self.client:
            return
        try:
            self.client.release_pins()
            self._log("All RP2040 GPIOs released to Hi-Z.")
        except Exception as exc:
            self._show_alert("Release Pins Failed", str(exc))

    def _pulse_init(self) -> None:
        if not self.client:
            return
        try:
            self.client.set_pinmap(self._build_pinmap_from_ui())
            self.client.pulse_init(10)
            self._log("Pulsed nInit (KSI2) low for 10 µs.")
        except Exception as exc:
            self._show_alert("Pulse nInit Failed", str(exc))

    def _arm_smb_pins(self) -> None:
        if not self.client:
            return
        scl, sda = self._get_smb_pins()
        if scl is None or sda is None or scl == sda:
            self._show_alert("Invalid SMBus Pins", "Select two distinct RP2040 GPIOs for SCL and SDA.")
            return
        freq = SMB_FREQS[self.smb_freq_dd.get_selected()][1]
        timeout_ms = int(self.smb_timeout_spin.get_value())
        pullup = self.smb_pullup_chk.get_active()
        try:
            self.client.set_smb_pins(scl, sda, freq_khz=freq, timeout_ms=timeout_ms, internal_pullup=pullup)
            self._save_last_state()
            self._log(
                f"DBGR/SMB armed on GP{scl} (SCL) & GP{sda} (SDA) @ {freq} kHz "
                f"(internal pull-ups={'ON' if pullup else 'OFF'}). Click 'Send Wake Waveform' or 'Probe'."
            )
        except Exception as exc:
            self._show_alert("Arm SMB Pins Failed", str(exc))

    def _smb_wake_only(self) -> None:
        if not self.client:
            return
        scl, sda = self._get_smb_pins()
        if scl is None or sda is None or scl == sda:
            self._show_alert("Invalid SMBus Pins", "Select two distinct RP2040 GPIOs for SCL and SDA.")
            return
        freq = SMB_FREQS[self.smb_freq_dd.get_selected()][1]
        timeout_ms = int(self.smb_timeout_spin.get_value())
        pullup = self.smb_pullup_chk.get_active()
        wake_ms = int(self.smb_wake_spin.get_value())
        try:
            self.client.set_smb_pins(scl, sda, freq_khz=freq, timeout_ms=timeout_ms, internal_pullup=pullup)
            self.client.smb_wake(wake_ms)
            self._log(
                f"Sent DBGR/SMB wake waveform ({wake_ms} ms) on GP{scl} (SCL) & GP{sda} (SDA). "
                "Click 'Probe / Identify Chip' to verify EC response."
            )
        except Exception as exc:
            self._show_alert("DBGR/SMB Wake Failed", str(exc))

    def _smb_scan_bus(self) -> None:
        if not self.client:
            return
        scl, sda = self._get_smb_pins()
        if scl is None or sda is None or scl == sda:
            self._show_alert("Invalid SMBus Pins", "Select two distinct RP2040 GPIOs for SCL and SDA.")
            return
        freq = SMB_FREQS[self.smb_freq_dd.get_selected()][1]
        timeout_ms = int(self.smb_timeout_spin.get_value())
        pullup = self.smb_pullup_chk.get_active()
        client = self.client

        def job():
            client.set_smb_pins(scl, sda, freq_khz=freq, timeout_ms=timeout_ms, internal_pullup=pullup)
            return client.smb_scan()

        def done(hits) -> None:
            if not hits:
                self._log(f"SMB scan on GP{scl}/GP{sda}: no I2C devices responded (0x08–0x77).")
            else:
                parts = []
                for a7 in hits:
                    tag = " [DBGR]" if a7 in (0x5A, 0x35, 0x79) else ""
                    parts.append(f"0x{a7:02X}(8b:0x{a7 << 1:02X}){tag}")
                self._log(f"SMB scan on GP{scl}/GP{sda}: " + ", ".join(parts))

        self._run_bg(job, done)

    def _inspect_pins(self) -> None:
        if not self.client:
            return
        try:
            st = self.client.get_pin_states()
            if st.transport == TRANSPORT_SMB:
                smb_lvls = st.smb_levels()
                parts = [
                    f"{sig}(GP{pin})={lvl}"
                    for sig, (pin, lvl) in smb_lvls.items()
                    if pin is not None
                ]
                self._log(f"SMB pin levels (armed={st.armed}): " + ("  ".join(parts) if parts else "unassigned"))
                return
            levels = st.signal_levels()
            parts = []
            for idx, sig in enumerate(SIGNAL_NAMES):
                pin = st.raw_pinmap[idx]
                if pin <= MAX_GPIO:
                    parts.append(f"{sig}(GP{pin})={levels[sig]}")
            if not parts:
                self._log(f"Pin state: armed={st.armed}, GPIO_IN=0x{st.gpio_mask:08X} (no pins armed yet)")
            else:
                self._log(f"Pin levels (armed={st.armed}): " + "  ".join(parts))
        except Exception as exc:
            self._show_alert("Read Pin Levels Failed", str(exc))

    def _probe_chip(self) -> None:
        if not self.client:
            return
        tcfg = self._snapshot_transport()
        ext_spi = TARGET_MODES[self.target_dd.get_selected()][1]
        client = self.client

        def job() -> ChipInfo:
            self._emit_log(f"Probing ITE EC via DBGR/{tcfg[0].upper()}…")
            self._prepare_transport(client, tcfg)
            return IteDbgr(client).probe(external_spi=ext_spi)

        def done(chip: ChipInfo) -> None:
            self.last_chip = chip
            self.chip_id_lbl.set_label(f"0x{chip.chip_id:04X} ({chip.chip_name})")
            self.chip_ver_lbl.set_label(
                f"0x{chip.chip_ver_raw:02X} (rev=0x{chip.revision_nibble:X}, default={chip.default_size // 1024} KiB)"
            )
            self.jedec_lbl.set_label(chip.jedec_id.hex(" ").upper())
            self._log(
                f"Detected {chip.chip_name} (ID=0x{chip.chip_id:04X}, VER=0x{chip.chip_ver_raw:02X}, "
                f"JEDEC={chip.jedec_id.hex(' ').upper()}, default size={chip.default_size // 1024} KiB)"
            )

        self._run_bg(job, done)

    def _choose_firmware(self) -> None:
        dlg = Gtk.FileDialog(title="Select Firmware Binary to Upload")
        filt = Gtk.FileFilter()
        filt.set_name("Firmware Images (*.bin, *.rom, *.ec)")
        filt.add_pattern("*.bin")
        filt.add_pattern("*.rom")
        filt.add_pattern("*.ec")
        all_filt = Gtk.FileFilter()
        all_filt.set_name("All Files")
        all_filt.add_pattern("*")
        store = Gio.ListStore.new(Gtk.FileFilter)
        store.append(filt)
        store.append(all_filt)
        dlg.set_filters(store)

        def _done(d, res):
            try:
                gfile = d.open_finish(res)
            except GLib.Error:
                return
            if not gfile or not gfile.get_path():
                return
            p = Path(gfile.get_path())
            raw = p.read_bytes()
            sha = hashlib.sha256(raw).hexdigest()[:16]
            self.selected_firmware_path = p
            self.fw_lbl.set_label(f"{p.name} ({len(raw):,} B, sha256:{sha}…)")
            self.fw_lbl.remove_css_class("dim-note")
            self._log(f"Selected firmware: {p} ({len(raw):,} bytes)")
            self._update_controls()

        dlg.open(self, None, _done)

    def _dump_firmware(self) -> None:
        if not self.client:
            return
        dlg = Gtk.FileDialog(title="Save Dumped Firmware")
        dlg.set_initial_name(f"ec_dump_{datetime.now().strftime('%Y%m%d_%H%M%S')}.bin")

        def _chosen(d, res):
            try:
                gfile = d.save_finish(res)
            except GLib.Error:
                return
            if not gfile or not gfile.get_path():
                return
            out_path = Path(gfile.get_path())
            tcfg = self._snapshot_transport()
            ext_spi = TARGET_MODES[self.target_dd.get_selected()][1]
            req_size = FLASH_SIZES[self.size_dd.get_selected()][1]
            client = self.client
            assert client is not None

            def job():
                self._prepare_transport(client, tcfg)
                dbgr = IteDbgr(client)
                chip = dbgr.probe(external_spi=ext_spi)
                size = req_size if req_size > 0 else chip.default_size
                self._emit_log(f"Dumping {size:,} bytes ({size // 1024} KiB) from {chip.chip_name}…")
                t0 = time.monotonic()
                data = dbgr.dump_flash(
                    size,
                    external_spi=ext_spi,
                    progress=self._emit_progress,
                    cancel_check=self._cancel_event.is_set,
                )
                dt = time.monotonic() - t0
                out_path.write_bytes(data)
                return out_path, data, dt, chip

            def done(result):
                p, data, dt, chip = result
                self.last_chip = chip
                self.chip_id_lbl.set_label(f"0x{chip.chip_id:04X} ({chip.chip_name})")
                self.jedec_lbl.set_label(chip.jedec_id.hex(" ").upper())
                sha = hashlib.sha256(data).hexdigest()
                rate = len(data) / 1024.0 / max(dt, 0.001)
                self._log(f"Dump saved: {p} ({len(data):,} B in {dt:.2f}s, {rate:.1f} KiB/s)")
                self._log(f"SHA-256: {sha}")
                self._show_alert("Dump Complete", f"Saved {len(data):,} bytes to:\n{p}\n\nSHA-256:\n{sha}")

            self._run_bg(job, done)

        dlg.save(self, None, _chosen)

    def _flash_firmware(self) -> None:
        if not self.client or not self.selected_firmware_path:
            return
        fw_path = self.selected_firmware_path
        image = fw_path.read_bytes()
        target_lbl, ext_spi = TARGET_MODES[self.target_dd.get_selected()]
        erase_lbl, erase_mode = ERASE_MODES[self.erase_dd.get_selected()]
        _prog_lbl, prog_mode = PROG_MODES[self.prog_dd.get_selected()]
        verify = self.verify_chk.get_active()
        do_backup = self.backup_chk.get_active()

        def _confirmed():
            tcfg = self._snapshot_transport()
            client = self.client
            assert client is not None

            def job():
                self._prepare_transport(client, tcfg)
                dbgr = IteDbgr(client)
                chip = dbgr.probe(external_spi=ext_spi)
                self._emit_log(
                    f"Target confirmed: {chip.chip_name} (0x{chip.chip_id:04X}, JEDEC {chip.jedec_id.hex(' ').upper()})"
                )

                backup_path: Optional[Path] = None
                if do_backup:
                    bkp_size = max(len(image), chip.default_size)
                    self._emit_log(f"Backing up existing flash ({bkp_size:,} B)…")
                    old = dbgr.dump_flash(
                        bkp_size,
                        external_spi=ext_spi,
                        progress=lambda _ph, c, t: self._emit_progress("Backing up", c, t),
                        cancel_check=self._cancel_event.is_set,
                    )
                    backup_path = fw_path.with_name(
                        f"backup_{chip.chip_id:04X}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.bin"
                    )
                    backup_path.write_bytes(old)
                    self._emit_log(f"Backup saved to {backup_path}")

                t0 = time.monotonic()
                dbgr.flash_firmware(
                    image,
                    external_spi=ext_spi,
                    erase_mode=erase_mode,
                    prog_mode=prog_mode,
                    verify=verify,
                    progress=self._emit_progress,
                    log=self._emit_log,
                    cancel_check=self._cancel_event.is_set,
                )
                return time.monotonic() - t0, backup_path, chip

            def done(result):
                dt, backup_path, chip = result
                self.last_chip = chip
                msg = f"Successfully uploaded {fw_path.name} ({len(image):,} bytes) in {dt:.2f}s."
                if backup_path:
                    msg += f"\n\nPre-flash backup saved to:\n{backup_path}"
                msg += "\n\nPower-cycle VSTBY on the target board before disconnecting the cable."
                self._log(f"Upload complete in {dt:.2f}s.")
                self._show_alert("Firmware Upload Complete", msg)

            self._run_bg(job, done)

        self._show_confirm(
            "Confirm Firmware Upload",
            f"Upload {fw_path.name} ({len(image):,} bytes) to the target ITE EC?\n\n"
            f"Target: {target_lbl}\n"
            f"Erase:  {erase_lbl}\n"
            f"Verify: {'Yes' if verify else 'No'}",
            "Upload Firmware",
            _confirmed,
            destructive=True,
        )

    # --- ITE PD IC Actions (via EC I2C Bridge) ---

    def _on_pd_addr_preset_changed(self, dd: Gtk.DropDown, _pspec) -> None:
        if self._updating_pd_addr:
            return
        idx = dd.get_selected()
        if 0 <= idx < len(PD_ADDR_PRESETS):
            addr = PD_ADDR_PRESETS[idx][1]
            if addr is not None:
                self._updating_pd_addr = True
                try:
                    self.pd_addr_entry.set_text(f"0x{addr:02X}")
                finally:
                    self._updating_pd_addr = False
        self._update_controls()

    def _on_pd_addr_entry_changed(self, _entry: Gtk.Entry) -> None:
        if self._updating_pd_addr:
            return
        parsed = self._parse_pd_addr8()
        self._updating_pd_addr = True
        try:
            matched = len(PD_ADDR_PRESETS) - 1  # Custom
            if parsed is not None:
                for idx, (_lbl, val) in enumerate(PD_ADDR_PRESETS):
                    if val == parsed:
                        matched = idx
                        break
            self.pd_addr_dd.set_selected(matched)
        finally:
            self._updating_pd_addr = False
        self._update_controls()

    def _parse_pd_addr8(self) -> Optional[int]:
        txt = self.pd_addr_entry.get_text().strip()
        if not txt:
            return None
        try:
            val = int(txt, 16) if txt.lower().startswith("0x") else int(txt, 0)
        except ValueError:
            return None
        if 0x10 <= val <= 0xEE and (val & 1) == 0:
            return val
        return None

    def _update_pd_labels(self, info: PdChipInfo) -> None:
        self.last_pd_chip = info
        self.pd_chip_lbl.set_label(
            f"{info.chip_name} (Ch {info.channel}, 0x{info.addr8:02X})"
        )
        sz = f"{info.flash_size_bytes // 1024} KiB" if info.flash_size_bytes else "Unknown"
        self.pd_size_lbl.set_label(
            f"{info.id_hex}  |  {sz}  (Access 0x{info.access_code:04X})"
        )
        self.pd_sig_lbl.set_label(info.signature_text)

    def _pd_scan_bus(self) -> None:
        if not self.client:
            return
        tcfg = self._snapshot_transport()
        clk = PD_CLOCKS[self.pd_clk_dd.get_selected()][1]
        client = self.client

        def job():
            self._emit_log(f"Scanning EC SMBus/I2C channels 0–5 via DBGR/{tcfg[0].upper()}…")
            self._prepare_transport(client, tcfg)
            dbgr = IteDbgr(client)
            ec_id, _ = dbgr.read_chip_id()
            bridge = EcI2cBridge(dbgr)
            self._emit_log(
                f"EC Bridge 0x{ec_id:04X} (ECMS={'24-bit' if bridge.ecms_3byte else '16-bit'})"
            )
            results = []
            for idx, ch in enumerate(SMBUS_CHANNELS.keys()):
                if self._cancel_event.is_set():
                    raise RuntimeError("Operation cancelled by user")
                self._emit_progress(f"Scanning EC I2C Ch {ch}", idx, len(SMBUS_CHANNELS))
                st, hits = bridge.scan_channel(ch, clock_khz=clk, log=self._emit_log)
                results.append((st, hits))
            self._emit_progress("Scanning EC I2C", len(SMBUS_CHANNELS), len(SMBUS_CHANNELS))
            return results

        def done(results) -> None:
            first_pd = None
            total_hits = 0
            for st, hits in results:
                clk_s = f"{st.clock_khz} kHz" if st.clock_khz else "off"
                if hits:
                    total_hits += len(hits)
                    addrs = ", ".join(
                        f"0x{h.addr8:02X}(7b:0x{h.addr7:02X}){'*' if h.likely_ite_pd else ''}"
                        for h in hits
                    )
                    self._log(
                        f"  Ch {st.channel} ({st.letter}, SDA={st.sda} SCL={st.scl}, {clk_s}): {addrs}"
                    )
                    for h in hits:
                        if h.likely_ite_pd and first_pd is None:
                            first_pd = h
                else:
                    self._log(
                        f"  Ch {st.channel} ({st.letter}, SDA={st.sda} SCL={st.scl}, {clk_s}): no devices"
                    )
            if first_pd is not None:
                self.pd_ch_dd.set_selected(first_pd.channel)
                self.pd_addr_entry.set_text(f"0x{first_pd.addr8:02X}")
                self._log(
                    f"Auto-selected likely ITE PD candidate: Ch {first_pd.channel}, 8-bit 0x{first_pd.addr8:02X}. "
                    "Click 'Probe PD Chip' to identify it."
                )
            elif total_hits == 0:
                self._log("Scan finished: no I2C devices responded on channels 0–5.")

        self._run_bg(job, done)

    def _pd_probe(self) -> None:
        if not self.client:
            return
        addr8 = self._parse_pd_addr8()
        if addr8 is None:
            self._show_alert("Invalid I2C Address", "Enter an even 8-bit hex address (0x10..0xEE), e.g. 0x80.")
            return
        tcfg = self._snapshot_transport()
        ch = PD_CHANNELS[self.pd_ch_dd.get_selected()][1]
        clk = PD_CLOCKS[self.pd_clk_dd.get_selected()][1]
        do_reset = self.pd_reset_chk.get_active()
        client = self.client

        def job() -> PdChipInfo:
            self._emit_log(f"Probing ITE PD IC on EC Ch {ch}, 8-bit addr 0x{addr8:02X}…")
            self._prepare_transport(client, tcfg)
            bridge = EcI2cBridge(IteDbgr(client))
            pd = ItePdProgrammer(bridge, ch, addr8, clock_khz=clk)
            return pd.probe(read_signature=True, reset_after=do_reset, log=self._emit_log)

        def done(info: PdChipInfo) -> None:
            self._update_pd_labels(info)

        self._run_bg(job, done)

    def _choose_pd_firmware(self) -> None:
        dlg = Gtk.FileDialog(title="Select ITE PD Firmware Binary to Upload")
        filt = Gtk.FileFilter()
        filt.set_name("PD Firmware Images (*.bin, *.rom)")
        filt.add_pattern("*.bin")
        filt.add_pattern("*.rom")
        all_filt = Gtk.FileFilter()
        all_filt.set_name("All Files")
        all_filt.add_pattern("*")
        store = Gio.ListStore.new(Gtk.FileFilter)
        store.append(filt)
        store.append(all_filt)
        dlg.set_filters(store)

        def _done(d, res):
            try:
                gfile = d.open_finish(res)
            except GLib.Error:
                return
            if not gfile or not gfile.get_path():
                return
            p = Path(gfile.get_path())
            raw = p.read_bytes()
            sha = hashlib.sha256(raw).hexdigest()[:16]
            sig_note = ""
            if len(raw) >= 0x50:
                sig = "".join(chr(b) if 0x20 <= b <= 0x7E else "." for b in raw[0x40:0x50])
                sig_note = f", sig:'{sig}'"
            self.selected_pd_firmware_path = p
            self.pd_fw_lbl.set_label(f"{p.name} ({len(raw):,} B{sig_note})")
            self.pd_fw_lbl.remove_css_class("dim-note")
            self._log(f"Selected PD firmware: {p} ({len(raw):,} bytes, sha256:{sha}…{sig_note})")
            self._update_controls()

        dlg.open(self, None, _done)

    def _pd_dump_firmware(self) -> None:
        if not self.client:
            return
        addr8 = self._parse_pd_addr8()
        if addr8 is None:
            self._show_alert("Invalid I2C Address", "Enter an even 8-bit hex address (0x10..0xEE), e.g. 0x80.")
            return
        ch = PD_CHANNELS[self.pd_ch_dd.get_selected()][1]
        dlg = Gtk.FileDialog(title="Save Dumped ITE PD Firmware")
        dlg.set_initial_name(f"pd_ch{ch}_0x{addr8:02x}_{datetime.now().strftime('%Y%m%d_%H%M%S')}.bin")

        def _chosen(d, res):
            try:
                gfile = d.save_finish(res)
            except GLib.Error:
                return
            if not gfile or not gfile.get_path():
                return
            out_path = Path(gfile.get_path())
            tcfg = self._snapshot_transport()
            clk = PD_CLOCKS[self.pd_clk_dd.get_selected()][1]
            req_size = PD_FLASH_SIZES[self.pd_size_dd.get_selected()][1]
            do_reset = self.pd_reset_chk.get_active()
            client = self.client
            assert client is not None

            def job():
                self._prepare_transport(client, tcfg)
                bridge = EcI2cBridge(IteDbgr(client))
                pd = ItePdProgrammer(bridge, ch, addr8, clock_khz=clk)
                t0 = time.monotonic()
                info, data = pd.dump_flash(
                    size=req_size if req_size > 0 else None,
                    reset_after=do_reset,
                    progress=self._emit_progress,
                    log=self._emit_log,
                    cancel_check=self._cancel_event.is_set,
                )
                dt = time.monotonic() - t0
                out_path.write_bytes(data)
                return out_path, data, dt, info

            def done(result):
                p, data, dt, info = result
                self._update_pd_labels(info)
                sha = hashlib.sha256(data).hexdigest()
                rate = len(data) / 1024.0 / max(dt, 0.001)
                self._log(f"PD dump saved: {p} ({len(data):,} B in {dt:.2f}s, {rate:.1f} KiB/s)")
                self._log(f"SHA-256: {sha}")
                self._show_alert(
                    "PD Dump Complete",
                    f"Saved {len(data):,} bytes from {info.chip_name} to:\n{p}\n\n"
                    f"Signature: {info.signature_text}\nSHA-256:\n{sha}",
                )

            self._run_bg(job, done)

        dlg.save(self, None, _chosen)

    def _pd_flash_firmware(self) -> None:
        if not self.client or not self.selected_pd_firmware_path:
            return
        addr8 = self._parse_pd_addr8()
        if addr8 is None:
            self._show_alert("Invalid I2C Address", "Enter an even 8-bit hex address (0x10..0xEE), e.g. 0x80.")
            return
        fw_path = self.selected_pd_firmware_path
        image = fw_path.read_bytes()
        if len(image) == 0 or len(image) % 1024 != 0:
            self._show_alert(
                "Invalid PD Firmware Image",
                f"PD firmware size must be a non-zero multiple of 1024 bytes (got {len(image):,} bytes).",
            )
            return

        ch = PD_CHANNELS[self.pd_ch_dd.get_selected()][1]
        clk = PD_CLOCKS[self.pd_clk_dd.get_selected()][1]
        erase_lbl, erase_mode = PD_ERASE_MODES[self.pd_erase_dd.get_selected()]
        verify = self.pd_verify_chk.get_active()
        do_backup = self.pd_backup_chk.get_active()
        do_reset = self.pd_reset_chk.get_active()
        sig_preview = (
            "".join(chr(b) if 0x20 <= b <= 0x7E else "." for b in image[0x40:0x50])
            if len(image) >= 0x50
            else "(none)"
        )

        def _confirmed():
            tcfg = self._snapshot_transport()
            client = self.client
            assert client is not None

            def job():
                self._prepare_transport(client, tcfg)
                bridge = EcI2cBridge(IteDbgr(client))
                pd = ItePdProgrammer(bridge, ch, addr8, clock_khz=clk)

                backup_path: Optional[Path] = None
                if do_backup:
                    self._emit_log("Backing up existing PD flash before upload…")
                    bkp_info, old_data = pd.dump_flash(
                        size=None,
                        reset_after=False,
                        progress=lambda _ph, c, t: self._emit_progress("Backing up PD flash", c, t),
                        log=self._emit_log,
                        cancel_check=self._cancel_event.is_set,
                    )
                    backup_path = fw_path.with_name(
                        f"backup_pd_{bkp_info.chip_id_raw[:2].hex()}_ch{ch}_0x{addr8:02x}_"
                        f"{datetime.now().strftime('%Y%m%d_%H%M%S')}.bin"
                    )
                    backup_path.write_bytes(old_data)
                    self._emit_log(f"PD backup saved to {backup_path}")

                t0 = time.monotonic()
                info = pd.flash_firmware(
                    image,
                    erase_mode=erase_mode,
                    verify=verify,
                    reset_after=do_reset,
                    progress=self._emit_progress,
                    log=self._emit_log,
                    cancel_check=self._cancel_event.is_set,
                )
                return time.monotonic() - t0, backup_path, info

            def done(result):
                dt, backup_path, info = result
                self._update_pd_labels(info)
                msg = (
                    f"Successfully uploaded {fw_path.name} ({len(image):,} bytes) "
                    f"to {info.chip_name} in {dt:.2f}s."
                )
                if backup_path:
                    msg += f"\n\nPre-flash PD backup saved to:\n{backup_path}"
                self._show_alert("PD Firmware Upload Complete", msg)

            self._run_bg(job, done)

        self._show_confirm(
            "Confirm ITE PD Firmware Upload",
            f"Upload {fw_path.name} ({len(image):,} bytes) to the ITE PD IC?\n\n"
            f"EC Channel: Channel {ch} (Design {SMBUS_CHANNELS[ch].letter})\n"
            f"PD Address: 8-bit 0x{addr8:02X} (7-bit 0x{addr8 >> 1:02X})\n"
            f"Signature:  {sig_preview}\n"
            f"Erase:      {erase_lbl}\n"
            f"Verify:     {'Yes' if verify else 'No'}\n\n"
            "The 16-byte signature at 0x40 is written last after verification.",
            "Upload PD Firmware",
            _confirmed,
            destructive=True,
        )

    def _on_close_request(self, _win) -> bool:
        self._cancel_event.set()
        if self.client is not None:
            try:
                self.client.close()
            except Exception:
                pass
        return False


class IteProgApp(Adw.Application):
    def __init__(self) -> None:
        super().__init__(application_id="dev.iteprog.KBSProgrammer")

    def do_activate(self) -> None:
        style_mgr = Adw.StyleManager.get_default()
        style_mgr.set_color_scheme(Adw.ColorScheme.PREFER_DARK)

        css = Gtk.CssProvider()
        css.load_from_data(CUSTOM_CSS)
        display = Gdk.Display.get_default()
        if display is not None:
            Gtk.StyleContext.add_provider_for_display(
                display, css, Gtk.STYLE_PROVIDER_PRIORITY_APPLICATION
            )

        win = self.props.active_window
        if not win:
            win = MainWindow(self)
        win.present()


def main() -> int:
    app = IteProgApp()
    return app.run(sys.argv)


if __name__ == "__main__":
    sys.exit(main())
