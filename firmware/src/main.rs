#![no_std]
#![no_main]

mod epp;
mod smb;

use core::cell::RefCell;
use core::ptr::write_volatile;
use core::sync::atomic::{AtomicBool, Ordering};
use cortex_m::interrupt::{free as cs_free, Mutex};
use epp::{EppEngine, PinMap};
use panic_halt as _;
use rp2040_hal as hal;
use rp2040_hal::{
    clocks::init_clocks_and_plls,
    pac,
    pac::interrupt,
    rom_data,
    watchdog::Watchdog,
};
use usb_device::{class_prelude::*, prelude::*};
use usbd_serial::SerialPort;

/// Generic 03h boot2 works across all RP2040 boards / SPI flash chips (including YD-RP2040).
#[link_section = ".boot2"]
#[used]
pub static BOOT2_FIRMWARE: [u8; 256] = rp2040_boot2::BOOT_LOADER_GENERIC_03H;

// Protocol framing constants
const REQ_MAGIC0: u8 = 0x55;
const REQ_MAGIC1: u8 = 0xAA;
const RESP_MAGIC0: u8 = 0xAA;
const RESP_MAGIC1: u8 = 0x55;

const MAX_PAYLOAD: usize = 1024;
const STATUS_OK: u8 = 0x00;
const STATUS_BAD_CMD: u8 = 0x06;
const STATUS_BAD_LEN: u8 = 0x07;

// Commands
const CMD_PING: u8 = 0x01;
const CMD_SET_PINMAP: u8 = 0x02;
const CMD_RELEASE_PINS: u8 = 0x03;
const CMD_PULSE_INIT: u8 = 0x04;
const CMD_GET_PIN_STATES: u8 = 0x05;
const CMD_SET_SMB_PINS: u8 = 0x06;
const CMD_SMB_WAKE: u8 = 0x07;
const CMD_SMB_SCAN: u8 = 0x08;
const CMD_DBGR_READ_REG: u8 = 0x10;
const CMD_DBGR_WRITE_REG: u8 = 0x11;
const CMD_EPP_ADDR_WRITE: u8 = 0x12;
const CMD_EPP_DATA_READ: u8 = 0x13;
const CMD_EPP_DATA_WRITE: u8 = 0x14;
const CMD_SPI_FOLLOW_AAI_PROG: u8 = 0x20;
const CMD_SPI_FOLLOW_PAGE_PROG: u8 = 0x21;
const CMD_EC_I2C_XFER: u8 = 0x22;
const CMD_ENTER_BOOTSEL: u8 = 0x30;

// YD-RP2040 / Pico onboard LED is GP25; only driven if GP25 is not mapped to target signals.
const STATUS_LED_GPIO: u8 = 25;

// Power-of-two ring buffer for interrupt <-> main loop USB transfers
const RING_CAP: usize = 2048;
const RING_MASK: usize = RING_CAP - 1;

struct RingBuf {
    buf: [u8; RING_CAP],
    head: usize,
    tail: usize,
}

impl RingBuf {
    const fn new() -> Self {
        Self {
            buf: [0; RING_CAP],
            head: 0,
            tail: 0,
        }
    }

    #[inline]
    fn len(&self) -> usize {
        self.head.wrapping_sub(self.tail)
    }

    #[inline]
    fn free(&self) -> usize {
        RING_CAP - self.len()
    }

    #[inline]
    fn push(&mut self, b: u8) -> bool {
        if self.free() == 0 {
            return false;
        }
        self.buf[self.head & RING_MASK] = b;
        self.head = self.head.wrapping_add(1);
        true
    }

    #[inline]
    fn pop(&mut self) -> Option<u8> {
        if self.len() == 0 {
            return None;
        }
        let b = self.buf[self.tail & RING_MASK];
        self.tail = self.tail.wrapping_add(1);
        Some(b)
    }
}

// Static USB state owned exclusively by USBCTRL_IRQ after unmasking
static mut USB_BUS: Option<UsbBusAllocator<hal::usb::UsbBus>> = None;
static mut USB_DEVICE: Option<UsbDevice<'static, hal::usb::UsbBus>> = None;
static mut USB_SERIAL: Option<SerialPort<'static, hal::usb::UsbBus>> = None;
static mut SEEN_1200_DTR: bool = false;

static RX_RING: Mutex<RefCell<RingBuf>> = Mutex::new(RefCell::new(RingBuf::new()));
static TX_RING: Mutex<RefCell<RingBuf>> = Mutex::new(RefCell::new(RingBuf::new()));
static BOOTSEL_REQ: AtomicBool = AtomicBool::new(false);

fn set_status_led(engine: &EppEngine, on: bool) {
    if engine.uses_gpio(STATUS_LED_GPIO) {
        return;
    }
    let mask = 1u32 << STATUS_LED_GPIO;
    let pad_reg = (0x4001_C000usize + 4 + (STATUS_LED_GPIO as usize) * 4) as *mut u32;
    let ctrl_reg = (0x4001_4000usize + (STATUS_LED_GPIO as usize) * 8 + 4) as *mut u32;
    unsafe {
        write_volatile(pad_reg, (1 << 6) | (1 << 4)); // IE | 4mA
        write_volatile(ctrl_reg, 5); // SIO
        write_volatile((0xD000_0000usize + 0x024) as *mut u32, mask); // OE_SET
        if on {
            write_volatile((0xD000_0000usize + 0x014) as *mut u32, mask); // OUT_SET
        } else {
            write_volatile((0xD000_0000usize + 0x018) as *mut u32, mask); // OUT_CLR
        }
    }
}

fn tx_push_all(data: &[u8]) {
    let mut off = 0;
    let start = epp::micros();
    while off < data.len() {
        cs_free(|cs| {
            let mut tx = TX_RING.borrow(cs).borrow_mut();
            while off < data.len() && tx.push(data[off]) {
                off += 1;
            }
        });
        pac::NVIC::pend(pac::Interrupt::USBCTRL_IRQ);
        if off < data.len() && epp::micros().wrapping_sub(start) > 1_000_000 {
            break;
        }
    }
}

fn send_response(status: u8, payload: &[u8]) {
    let len = payload.len() as u16;
    let hdr = [
        RESP_MAGIC0,
        RESP_MAGIC1,
        status,
        (len & 0xFF) as u8,
        (len >> 8) as u8,
    ];
    tx_push_all(&hdr);
    if !payload.is_empty() {
        tx_push_all(payload);
    }
}

fn rx_pop() -> Option<u8> {
    let (byte, kick) = cs_free(|cs| {
        let mut rx = RX_RING.borrow(cs).borrow_mut();
        let was_near_full = rx.free() < 64;
        let b = rx.pop();
        let now_has_room = rx.free() >= 64;
        (b, was_near_full && now_has_room)
    });
    if kick {
        pac::NVIC::pend(pac::Interrupt::USBCTRL_IRQ);
    }
    byte
}

#[allow(non_snake_case, static_mut_refs)]
#[interrupt]
unsafe fn USBCTRL_IRQ() {
    let usb_dev = match USB_DEVICE.as_mut() {
        Some(d) => d,
        None => return,
    };
    let serial = match USB_SERIAL.as_mut() {
        Some(s) => s,
        None => return,
    };

    usb_dev.poll(&mut [serial]);

    if usb_dev.state() != UsbDeviceState::Configured {
        return;
    }

    // Standard 1200-baud DTR-drop BOOTSEL trigger
    if serial.line_coding().data_rate() == 1200 {
        if serial.dtr() {
            SEEN_1200_DTR = true;
        } else if SEEN_1200_DTR {
            BOOTSEL_REQ.store(true, Ordering::Relaxed);
        }
    } else {
        SEEN_1200_DTR = false;
    }

    // Drain USB OUT -> RX_RING (leaving hardware NAK flow-control if ring is nearly full)
    let mut tmp = [0u8; 64];
    loop {
        let has_room = cs_free(|cs| RX_RING.borrow(cs).borrow().free() >= 64);
        if !has_room {
            break;
        }
        match serial.read(&mut tmp) {
            Ok(n) if n > 0 => {
                cs_free(|cs| {
                    let mut rx = RX_RING.borrow(cs).borrow_mut();
                    for &b in &tmp[..n] {
                        let _ = rx.push(b);
                    }
                });
            }
            _ => break,
        }
    }

    // Drain TX_RING -> USB IN
    let mut chunk = [0u8; 64];
    loop {
        let n = cs_free(|cs| {
            let tx = TX_RING.borrow(cs).borrow();
            let avail = tx.len().min(chunk.len());
            for i in 0..avail {
                chunk[i] = tx.buf[tx.tail.wrapping_add(i) & RING_MASK];
            }
            avail
        });
        if n == 0 {
            let _ = serial.flush();
            break;
        }
        match serial.write(&chunk[..n]) {
            Ok(written) if written > 0 => {
                cs_free(|cs| {
                    let mut tx = TX_RING.borrow(cs).borrow_mut();
                    tx.tail = tx.tail.wrapping_add(written);
                });
            }
            _ => {
                let _ = serial.flush();
                break;
            }
        }
    }
}

enum RxState {
    WaitMagic0,
    WaitMagic1,
    ReadCmd,
    ReadLenLo,
    ReadLenHi,
    ReadPayload,
}

#[hal::entry]
fn main() -> ! {
    let mut pac = pac::Peripherals::take().unwrap();
    let mut watchdog = Watchdog::new(pac.WATCHDOG);

    // Configure clocks at 125 MHz (standard 12 MHz crystal on Pico / YD-RP2040)
    let clocks = init_clocks_and_plls(
        12_000_000u32,
        pac.XOSC,
        pac.CLOCKS,
        pac.PLL_SYS,
        pac.PLL_USB,
        &mut pac.RESETS,
        &mut watchdog,
    )
    .ok()
    .unwrap();

    // Bring up Timer (used by epp::micros()) and IO_BANK0 / PADS_BANK0 out of reset
    let _timer = hal::Timer::new(pac.TIMER, &mut pac.RESETS, &clocks);
    let _sio = hal::Sio::new(pac.SIO);
    let _pins = hal::gpio::Pins::new(
        pac.IO_BANK0,
        pac.PADS_BANK0,
        _sio.gpio_bank0,
        &mut pac.RESETS,
    );

    // Initialize USB CDC-ACM in static storage and hand off to USBCTRL_IRQ
    let bus_alloc = UsbBusAllocator::new(hal::usb::UsbBus::new(
        pac.USBCTRL_REGS,
        pac.USBCTRL_DPRAM,
        clocks.usb_clock,
        true,
        &mut pac.RESETS,
    ));

    #[allow(static_mut_refs)]
    unsafe {
        USB_BUS = Some(bus_alloc);
        let bus_ref = USB_BUS.as_ref().unwrap();
        USB_SERIAL = Some(SerialPort::new(bus_ref));
        USB_DEVICE = Some(
            UsbDeviceBuilder::new(bus_ref, UsbVidPid(0x2E8A, 0xF001))
                .strings(&[StringDescriptors::default()
                    .manufacturer("ITE-Prog")
                    .product("RP2040 ITE KBS Programmer")
                    .serial_number("ITEKBS01")])
                .unwrap()
                .max_packet_size_0(64)
                .unwrap()
                .device_class(usbd_serial::USB_CLASS_CDC)
                .build(),
        );
        pac::NVIC::unmask(pac::Interrupt::USBCTRL_IRQ);
    }

    let mut engine = EppEngine::new();
    let mut led_on = false;
    let mut last_blink = epp::micros();
    set_status_led(&engine, false);

    let mut rx_state = RxState::WaitMagic0;
    let mut rx_cmd: u8 = 0;
    let mut rx_len: usize = 0;
    let mut rx_pos: usize = 0;
    let mut rx_buf = [0u8; MAX_PAYLOAD + 16];
    let mut tx_buf = [0u8; MAX_PAYLOAD + 32];

    loop {
        if BOOTSEL_REQ.load(Ordering::Relaxed) {
            engine.release_all();
            set_status_led(&engine, false);
            epp::delay_us(50_000);
            rom_data::reset_to_usb_boot(0, 0);
        }

        // Visual heartbeat: slow 2 Hz blink while idle/disarmed, solid ON while armed
        if !engine.armed {
            let now = epp::micros();
            if now.wrapping_sub(last_blink) >= 250_000 {
                last_blink = now;
                led_on = !led_on;
                set_status_led(&engine, led_on);
            }
        }

        let Some(b) = rx_pop() else {
            // Re-pend IRQ briefly if RX ring freed up after being full
            continue;
        };

        match rx_state {
            RxState::WaitMagic0 => {
                if b == REQ_MAGIC0 {
                    rx_state = RxState::WaitMagic1;
                }
            }
            RxState::WaitMagic1 => {
                if b == REQ_MAGIC1 {
                    rx_state = RxState::ReadCmd;
                } else if b == REQ_MAGIC0 {
                    rx_state = RxState::WaitMagic1;
                } else {
                    rx_state = RxState::WaitMagic0;
                }
            }
            RxState::ReadCmd => {
                rx_cmd = b;
                rx_state = RxState::ReadLenLo;
            }
            RxState::ReadLenLo => {
                rx_len = b as usize;
                rx_state = RxState::ReadLenHi;
            }
            RxState::ReadLenHi => {
                rx_len |= (b as usize) << 8;
                rx_pos = 0;
                if rx_len == 0 {
                    handle_command(rx_cmd, &[], &mut engine, &mut tx_buf);
                    rx_state = RxState::WaitMagic0;
                } else if rx_len > rx_buf.len() {
                    send_response(STATUS_BAD_LEN, &[]);
                    rx_state = RxState::WaitMagic0;
                } else {
                    rx_state = RxState::ReadPayload;
                }
            }
            RxState::ReadPayload => {
                rx_buf[rx_pos] = b;
                rx_pos += 1;
                if rx_pos == rx_len {
                    handle_command(rx_cmd, &rx_buf[..rx_len], &mut engine, &mut tx_buf);
                    rx_state = RxState::WaitMagic0;
                }
            }
        }
    }
}

fn handle_command(cmd: u8, payload: &[u8], engine: &mut EppEngine, tx_buf: &mut [u8]) {
    match cmd {
        CMD_PING => {
            // Reply: "ITE-RP2040-V3" (13B) + max_chunk (u16 LE) + armed (u8) + transport (u8)
            let sig = b"ITE-RP2040-V3";
            tx_buf[..13].copy_from_slice(sig);
            tx_buf[13] = (MAX_PAYLOAD & 0xFF) as u8;
            tx_buf[14] = (MAX_PAYLOAD >> 8) as u8;
            tx_buf[15] = if engine.armed { 1 } else { 0 };
            tx_buf[16] = engine.transport as u8;
            send_response(STATUS_OK, &tx_buf[..17]);
        }

        CMD_SET_PINMAP => {
            if payload.len() != 15 && payload.len() != 18 {
                send_response(STATUS_BAD_LEN, &[]);
                return;
            }
            let mut raw = [0u8; 15];
            raw.copy_from_slice(&payload[..15]);
            let delay_us = if payload.len() == 18 { payload[15] } else { 1 };
            let timeout_ms = if payload.len() == 18 {
                u16::from_le_bytes([payload[16], payload[17]])
            } else {
                50
            };
            match engine.arm(PinMap::from_bytes(&raw), delay_us, timeout_ms) {
                Ok(()) => {
                    set_status_led(engine, true);
                    send_response(STATUS_OK, &[]);
                }
                Err(e) => {
                    set_status_led(engine, false);
                    send_response(e as u8, &[]);
                }
            }
        }

        CMD_RELEASE_PINS => {
            engine.release_all();
            set_status_led(engine, false);
            send_response(STATUS_OK, &[]);
        }

        CMD_PULSE_INIT => {
            let dur = if payload.len() >= 2 {
                u16::from_le_bytes([payload[0], payload[1]])
            } else {
                10
            };
            match engine.pulse_init(dur) {
                Ok(()) => send_response(STATUS_OK, &[]),
                Err(e) => send_response(e as u8, &[]),
            }
        }

        CMD_GET_PIN_STATES => {
            let gpio_in = engine.read_all_gpios().to_le_bytes();
            tx_buf[0..4].copy_from_slice(&gpio_in);
            tx_buf[4] = if engine.armed { 1 } else { 0 };
            tx_buf[5..20].copy_from_slice(&engine.pin_state_bytes());
            tx_buf[20] = engine.transport as u8;
            send_response(STATUS_OK, &tx_buf[..21]);
        }

        CMD_SET_SMB_PINS => {
            // [scl_gpio: u8, sda_gpio: u8, freq_khz: u16 LE, timeout_ms: u16 LE, flags: u8]
            if payload.len() != 2 && payload.len() != 7 {
                send_response(STATUS_BAD_LEN, &[]);
                return;
            }
            let scl = payload[0];
            let sda = payload[1];
            let freq_khz = if payload.len() == 7 {
                u16::from_le_bytes([payload[2], payload[3]])
            } else {
                400
            };
            let timeout_ms = if payload.len() == 7 {
                u16::from_le_bytes([payload[4], payload[5]])
            } else {
                50
            };
            let pullup = if payload.len() == 7 {
                (payload[6] & 0x01) != 0
            } else {
                true
            };
            match engine.arm_smb(scl, sda, freq_khz, timeout_ms, pullup) {
                Ok(()) => {
                    set_status_led(engine, true);
                    send_response(STATUS_OK, &[]);
                }
                Err(e) => {
                    set_status_led(engine, false);
                    send_response(e as u8, &[]);
                }
            }
        }

        CMD_SMB_WAKE => {
            // Optional payload: [dur_ms: u16 LE] or [dur_ms: u16 LE, step_qtr_us: u8, flags: u8]
            let dur_ms = if payload.len() >= 2 {
                u16::from_le_bytes([payload[0], payload[1]])
            } else {
                50
            };
            let step_qtr_us = if payload.len() >= 3 && payload[2] > 0 {
                payload[2]
            } else {
                5 // 1.25 us/step = 100 kHz SCL / 200 kHz SDA
            };
            let push_pull = if payload.len() >= 4 {
                (payload[3] & 0x01) != 0
            } else {
                engine.smb.internal_pullup // Push-pull in 3.3V mode, open-drain in 1.8V mode
            };
            match engine.smb_wake(dur_ms, step_qtr_us, push_pull) {
                Ok(()) => send_response(STATUS_OK, &[]),
                Err(e) => send_response(e as u8, &[]),
            }
        }

        CMD_SMB_SCAN => {
            match engine.smb_scan(&mut tx_buf[..112]) {
                Ok(n) => send_response(STATUS_OK, &tx_buf[..n]),
                Err(e) => send_response(e as u8, &[]),
            }
        }

        CMD_DBGR_READ_REG => {
            if payload.len() != 1 {
                send_response(STATUS_BAD_LEN, &[]);
                return;
            }
            match engine.dbgr_read_reg(payload[0]) {
                Ok(v) => send_response(STATUS_OK, &[v]),
                Err(e) => send_response(e as u8, &[]),
            }
        }

        CMD_DBGR_WRITE_REG => {
            if payload.len() != 2 {
                send_response(STATUS_BAD_LEN, &[]);
                return;
            }
            match engine.dbgr_write_reg(payload[0], payload[1]) {
                Ok(()) => send_response(STATUS_OK, &[]),
                Err(e) => send_response(e as u8, &[]),
            }
        }

        CMD_EPP_ADDR_WRITE => {
            if payload.len() != 1 {
                send_response(STATUS_BAD_LEN, &[]);
                return;
            }
            match engine.dbgr_addr_write(payload[0]) {
                Ok(()) => send_response(STATUS_OK, &[]),
                Err(e) => send_response(e as u8, &[]),
            }
        }

        CMD_EPP_DATA_READ => {
            if payload.len() != 2 {
                send_response(STATUS_BAD_LEN, &[]);
                return;
            }
            let len = u16::from_le_bytes([payload[0], payload[1]]) as usize;
            if len == 0 || len > MAX_PAYLOAD {
                send_response(STATUS_BAD_LEN, &[]);
                return;
            }
            match engine.dbgr_data_read(&mut tx_buf[..len]) {
                Ok(()) => send_response(STATUS_OK, &tx_buf[..len]),
                Err(e) => send_response(e as u8, &[]),
            }
        }

        CMD_EPP_DATA_WRITE => {
            if payload.is_empty() || payload.len() > MAX_PAYLOAD {
                send_response(STATUS_BAD_LEN, &[]);
                return;
            }
            match engine.dbgr_data_write(payload) {
                Ok(()) => send_response(STATUS_OK, &[]),
                Err(e) => send_response(e as u8, &[]),
            }
        }

        CMD_SPI_FOLLOW_AAI_PROG => {
            // [flags, addr2, addr1, addr0, data...]
            if payload.len() < 6 || (payload.len() - 4) % 2 != 0 {
                send_response(STATUS_BAD_LEN, &[]);
                return;
            }
            let send_addr = (payload[0] & 1) != 0;
            let addr = [payload[1], payload[2], payload[3]];
            match engine.spi_follow_aai_program(send_addr, addr, &payload[4..]) {
                Ok(()) => send_response(STATUS_OK, &[]),
                Err(e) => send_response(e as u8, &[]),
            }
        }

        CMD_SPI_FOLLOW_PAGE_PROG => {
            // [addr2, addr1, addr0, data...] (1..=256 data bytes)
            if payload.len() < 4 || (payload.len() - 3) > 256 {
                send_response(STATUS_BAD_LEN, &[]);
                return;
            }
            let addr = [payload[0], payload[1], payload[2]];
            match engine.spi_follow_page_program(addr, &payload[3..]) {
                Ok(()) => send_response(STATUS_OK, &[]),
                Err(e) => send_response(e as u8, &[]),
            }
        }

        CMD_EC_I2C_XFER => {
            // [ch: u8, addr8: u8, flags: u8, rd_len_lo: u8, rd_len_hi: u8, wr_data...]
            if payload.len() < 5 {
                send_response(STATUS_BAD_LEN, &[]);
                return;
            }
            let ch = payload[0];
            let addr8 = payload[1];
            let ecms_3byte = (payload[2] & 0x01) != 0;
            let rd_len = u16::from_le_bytes([payload[3], payload[4]]) as usize;
            let wr_data = &payload[5..];
            if rd_len > MAX_PAYLOAD || wr_data.len() > MAX_PAYLOAD {
                send_response(STATUS_BAD_LEN, &[]);
                return;
            }
            match engine.ec_i2c_xfer(ch, addr8, ecms_3byte, wr_data, &mut tx_buf[..rd_len]) {
                Ok(()) => send_response(STATUS_OK, &tx_buf[..rd_len]),
                Err((e, hosta)) => {
                    if e == epp::EppError::I2cBusError {
                        send_response(e as u8, &[hosta]);
                    } else {
                        send_response(e as u8, &[]);
                    }
                }
            }
        }

        CMD_ENTER_BOOTSEL => {
            engine.release_all();
            set_status_led(engine, false);
            send_response(STATUS_OK, &[]);
            epp::delay_us(50_000);
            rom_data::reset_to_usb_boot(0, 0);
        }

        _ => {
            send_response(STATUS_BAD_CMD, &[]);
        }
    }
}
