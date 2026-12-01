//! Dynamic 2-pin open-drain I2C / ITE DBGR/SMB bit-bang engine for RP2040.
//!
//! Works on ANY two RP2040 GPIOs (GP0..GP29) — no hardware I2C pin restriction.
//! Supports the non-I2C ITE DBGR/SMB activation waveform (100 kHz SCL / 200 kHz SDA)
//! followed by standard open-drain I2C communication with clock-stretching support
//! to the ITE DBGR slave addresses (CMD=0x5A, DATA=0x35).

use core::ptr::{read_volatile, write_volatile};

use crate::epp::{delay_us, micros, EppError, MAX_GPIO, PIN_UNUSED};

// RP2040 register addresses
const SIO_BASE: usize = 0xD000_0000;
const SIO_GPIO_IN: *const u32 = (SIO_BASE + 0x004) as *const u32;
const SIO_GPIO_OUT_SET: *mut u32 = (SIO_BASE + 0x014) as *mut u32;
const SIO_GPIO_OUT_CLR: *mut u32 = (SIO_BASE + 0x018) as *mut u32;
const SIO_GPIO_OE_SET: *mut u32 = (SIO_BASE + 0x024) as *mut u32;
const SIO_GPIO_OE_CLR: *mut u32 = (SIO_BASE + 0x028) as *mut u32;

/// Delay approximately `cycles` CPU cycles on RP2040 (Cortex-M0+ `subs; bne` = 3 cycles/iter).
#[inline(always)]
fn delay_cycles(cycles: u32) {
    let iters = cycles / 3;
    if iters > 0 {
        cortex_m::asm::delay(iters);
    }
}

const IO_BANK0_BASE: usize = 0x4001_4000;
const PADS_BANK0_BASE: usize = 0x4001_C000;

const FUNCSEL_SIO: u32 = 5;
const FUNCSEL_NULL: u32 = 0x1F;

const PAD_IE: u32 = 1 << 6;
const PAD_DRIVE_4MA: u32 = 1 << 4;
const PAD_PUE: u32 = 1 << 3;
const PAD_SCHMITT: u32 = 1 << 1;

// ITE DBGR/SMB 7-bit I2C slave addresses (verified against i2ite & ChromiumOS iteflash)
pub const DBGR_SMB_CMD_ADDR: u8 = 0x5A;
pub const DBGR_SMB_DATA_ADDR: u8 = 0x35;

/// Exact 8-step quadrature wake waveform (SCL=100 kHz, SDA=200 kHz at 1.25 us/step).
/// Produces repeated zero-data START+STOP pairs recognized by ITE's SMBus DBGR detector.
const WAKE_STEPS: [(bool, bool); 8] = [
    (false, false), // 0x00: SCL=0, SDA=0
    (false, false), // 0x00: SCL=0, SDA=0
    (false, true),  // 0x02: SCL=0, SDA=1
    (true, true),   // 0x03: SCL=1, SDA=1
    (true, false),  // 0x01: SCL=1, SDA=0 (START)
    (true, false),  // 0x01: SCL=1, SDA=0
    (true, true),   // 0x03: SCL=1, SDA=1 (STOP)
    (false, true),  // 0x02: SCL=0, SDA=1
];

#[inline(always)]
fn gpio_in() -> u32 {
    unsafe { read_volatile(SIO_GPIO_IN) }
}

#[inline(always)]
fn drive_low(mask: u32) {
    // OUT is permanently 0 for open-drain pins; enabling OE pulls the line LOW.
    unsafe { write_volatile(SIO_GPIO_OE_SET, mask) }
}

#[inline(always)]
fn release_high(mask: u32) {
    // Disabling OE releases the line to external pull-up (and optional weak internal PUE).
    unsafe { write_volatile(SIO_GPIO_OE_CLR, mask) }
}

fn configure_open_drain(pin: u8, internal_pullup: bool) {
    if pin > MAX_GPIO {
        return;
    }
    let mask = 1u32 << pin;
    let pad_reg = (PADS_BANK0_BASE + 4 + (pin as usize) * 4) as *mut u32;
    let ctrl_reg = (IO_BANK0_BASE + (pin as usize) * 8 + 4) as *mut u32;
    let pad_cfg = PAD_IE | PAD_DRIVE_4MA | PAD_SCHMITT | if internal_pullup { PAD_PUE } else { 0 };
    unsafe {
        write_volatile(SIO_GPIO_OE_CLR, mask);
        write_volatile(SIO_GPIO_OUT_CLR, mask);
        write_volatile(pad_reg, pad_cfg);
        write_volatile(ctrl_reg, FUNCSEL_SIO);
    }
}

fn release_pin_hiz(pin: u8) {
    if pin > MAX_GPIO {
        return;
    }
    let mask = 1u32 << pin;
    let pad_reg = (PADS_BANK0_BASE + 4 + (pin as usize) * 4) as *mut u32;
    let ctrl_reg = (IO_BANK0_BASE + (pin as usize) * 8 + 4) as *mut u32;
    unsafe {
        write_volatile(SIO_GPIO_OE_CLR, mask);
        write_volatile(SIO_GPIO_OUT_CLR, mask);
        write_volatile(pad_reg, PAD_IE | PAD_SCHMITT | (1 << 7));
        write_volatile(ctrl_reg, FUNCSEL_NULL);
    }
}

pub struct SmbEngine {
    pub armed: bool,
    pub scl_gpio: u8,
    pub sda_gpio: u8,
    pub freq_khz: u16,
    pub internal_pullup: bool,
    scl_mask: u32,
    sda_mask: u32,
    half_cycles: u32,
    qtr_cycles: u32,
    timeout_us: u32,
}

impl SmbEngine {
    pub const fn new() -> Self {
        Self {
            armed: false,
            scl_gpio: PIN_UNUSED,
            sda_gpio: PIN_UNUSED,
            freq_khz: 400,
            internal_pullup: true,
            scl_mask: 0,
            sda_mask: 0,
            half_cycles: 140,
            qtr_cycles: 70,
            timeout_us: 50_000,
        }
    }

    pub fn release(&mut self) {
        if self.armed {
            if self.scl_gpio != PIN_UNUSED {
                release_pin_hiz(self.scl_gpio);
            }
            if self.sda_gpio != PIN_UNUSED {
                release_pin_hiz(self.sda_gpio);
            }
        }
        self.armed = false;
        self.scl_gpio = PIN_UNUSED;
        self.sda_gpio = PIN_UNUSED;
        self.scl_mask = 0;
        self.sda_mask = 0;
    }

    pub fn uses_gpio(&self, gpio: u8) -> bool {
        self.armed && (self.scl_gpio == gpio || self.sda_gpio == gpio)
    }

    pub fn arm(
        &mut self,
        scl_gpio: u8,
        sda_gpio: u8,
        freq_khz: u16,
        timeout_ms: u16,
        internal_pullup: bool,
    ) -> Result<(), EppError> {
        if scl_gpio > MAX_GPIO || sda_gpio > MAX_GPIO || scl_gpio == sda_gpio {
            return Err(EppError::BadPinmap);
        }
        self.release();

        let clamped_khz = freq_khz.clamp(10, 1000);
        // At 125 MHz sysclk, 1 half-period = 62_500 / freq_khz cycles
        let half = (62_500u32 / (clamped_khz as u32)).saturating_sub(18).max(32);
        let qtr = (half / 2).max(16);

        self.scl_gpio = scl_gpio;
        self.sda_gpio = sda_gpio;
        self.freq_khz = clamped_khz;
        self.internal_pullup = internal_pullup;
        self.scl_mask = 1u32 << scl_gpio;
        self.sda_mask = 1u32 << sda_gpio;
        self.half_cycles = half;
        self.qtr_cycles = qtr;
        self.timeout_us = (timeout_ms.max(5) as u32) * 1000;

        configure_open_drain(scl_gpio, internal_pullup);
        configure_open_drain(sda_gpio, internal_pullup);

        self.armed = true;
        Ok(())
    }

    #[inline(always)]
    fn wait_half(&self) {
        delay_cycles(self.half_cycles);
    }

    #[inline(always)]
    fn wait_qtr(&self) {
        delay_cycles(self.qtr_cycles);
    }

    #[inline(always)]
    fn scl_high_wait(&self) -> Result<(), EppError> {
        release_high(self.scl_mask);
        // Fast path: most cycles SCL rises within <1 us
        if (gpio_in() & self.scl_mask) != 0 {
            return Ok(());
        }
        let start = micros();
        while (gpio_in() & self.scl_mask) == 0 {
            if micros().wrapping_sub(start) >= self.timeout_us {
                return Err(EppError::SmbClockStretchTimeout);
            }
        }
        Ok(())
    }

    /// Emit the ITE DBGR/SMB non-I2C activation waveform for `duration_ms` ms.
    /// `step_qtr_us`: step duration in quarter-microseconds (5 = 1.25 us = 100/200 kHz,
    /// 10 = 2.5 us = 50/100 kHz).
    /// `push_pull`: if true, actively drives HIGH and LOW during the wake waveform
    /// (matching FTDI / Pi Pico tools so high-capacitance/10k pull-up lines keep crisp edges),
    /// then immediately switches back to pure open-drain afterwards.
    pub fn send_wake_waveform(
        &self,
        duration_ms: u16,
        step_qtr_us: u8,
        push_pull: bool,
    ) -> Result<(), EppError> {
        if !self.armed {
            return Err(EppError::NotArmed);
        }
        let dur_us = (duration_ms.clamp(15, 500) as u32) * 1000;
        let qtr = (step_qtr_us as u32).clamp(3, 40);
        // 125 MHz * (qtr / 4) us = 125 * qtr / 4 cycles (~156 cycles for qtr=5, ~312 for qtr=10)
        let step_cycles = ((125u32 * qtr) / 4).saturating_sub(20).max(12);
        let both_mask = self.scl_mask | self.sda_mask;

        if push_pull {
            unsafe {
                write_volatile(SIO_GPIO_OUT_CLR, both_mask);
                write_volatile(SIO_GPIO_OE_SET, both_mask);
            }
        }

        let start = micros();
        while micros().wrapping_sub(start) < dur_us {
            for &(scl_hi, sda_hi) in &WAKE_STEPS {
                if push_pull {
                    let mut set_m = 0u32;
                    let mut clr_m = 0u32;
                    if scl_hi { set_m |= self.scl_mask; } else { clr_m |= self.scl_mask; }
                    if sda_hi { set_m |= self.sda_mask; } else { clr_m |= self.sda_mask; }
                    unsafe {
                        if set_m != 0 { write_volatile(SIO_GPIO_OUT_SET, set_m); }
                        if clr_m != 0 { write_volatile(SIO_GPIO_OUT_CLR, clr_m); }
                    }
                } else {
                    let mut oe_set = 0u32;
                    let mut oe_clr = 0u32;
                    if scl_hi { oe_clr |= self.scl_mask; } else { oe_set |= self.scl_mask; }
                    if sda_hi { oe_clr |= self.sda_mask; } else { oe_set |= self.sda_mask; }
                    if oe_clr != 0 { release_high(oe_clr); }
                    if oe_set != 0 { drive_low(oe_set); }
                }
                delay_cycles(step_cycles);
            }
        }

        // Immediately restore pure open-drain idle HIGH (OE=0, OUT=0)
        unsafe {
            write_volatile(SIO_GPIO_OE_CLR, both_mask);
            write_volatile(SIO_GPIO_OUT_CLR, both_mask);
        }
        delay_us(2_000);
        Ok(())
    }

    /// Non-destructively scan 7-bit I2C addresses 0x08..=0x77 on the armed SMB pins.
    /// Writes responding 7-bit addresses into `out` and returns the count found.
    pub fn scan_bus(&self, out: &mut [u8]) -> Result<usize, EppError> {
        if !self.armed {
            return Err(EppError::NotArmed);
        }
        let mut count = 0usize;
        for addr7 in 0x08u8..=0x77u8 {
            if self.start().is_err() {
                return Err(EppError::SmbBusStuck);
            }
            let ack = self.write_byte((addr7 << 1) | 0x01).unwrap_or(false);
            if ack {
                // Read 1 byte with NACK so slave cleanly releases SDA before STOP
                let _ = self.read_byte(false);
                if count < out.len() {
                    out[count] = addr7;
                    count += 1;
                }
            }
            self.stop();
        }
        Ok(count)
    }

    fn bus_recover(&self) {
        release_high(self.sda_mask);
        for _ in 0..9 {
            if (gpio_in() & self.sda_mask) != 0 {
                break;
            }
            drive_low(self.scl_mask);
            delay_us(5);
            release_high(self.scl_mask);
            delay_us(5);
        }
        // Emit STOP
        drive_low(self.sda_mask);
        delay_us(5);
        release_high(self.scl_mask);
        delay_us(5);
        release_high(self.sda_mask);
        delay_us(5);
    }

    fn start(&self) -> Result<(), EppError> {
        release_high(self.sda_mask);
        self.scl_high_wait()?;
        if (gpio_in() & self.sda_mask) == 0 {
            self.bus_recover();
            self.scl_high_wait()?;
            if (gpio_in() & self.sda_mask) == 0 {
                return Err(EppError::SmbBusStuck);
            }
        }
        self.wait_qtr();
        drive_low(self.sda_mask);
        self.wait_half();
        drive_low(self.scl_mask);
        self.wait_qtr();
        Ok(())
    }

    fn stop(&self) {
        drive_low(self.sda_mask);
        self.wait_qtr();
        let _ = self.scl_high_wait();
        self.wait_half();
        release_high(self.sda_mask);
        self.wait_half();
    }

    fn write_byte(&self, mut byte: u8) -> Result<bool, EppError> {
        for _ in 0..8 {
            if (byte & 0x80) != 0 {
                release_high(self.sda_mask);
            } else {
                drive_low(self.sda_mask);
            }
            byte <<= 1;
            self.wait_qtr();
            self.scl_high_wait()?;
            self.wait_half();
            drive_low(self.scl_mask);
            self.wait_qtr();
        }

        // Release SDA and sample 9th-clock ACK (LOW = ACK, HIGH = NACK)
        release_high(self.sda_mask);
        self.wait_qtr();
        self.scl_high_wait()?;
        self.wait_qtr();
        let ack = (gpio_in() & self.sda_mask) == 0;
        self.wait_qtr();
        drive_low(self.scl_mask);
        self.wait_qtr();
        Ok(ack)
    }

    fn read_byte(&self, send_ack: bool) -> Result<u8, EppError> {
        release_high(self.sda_mask);
        let mut byte = 0u8;
        for _ in 0..8 {
            byte <<= 1;
            self.wait_qtr();
            self.scl_high_wait()?;
            self.wait_qtr();
            if (gpio_in() & self.sda_mask) != 0 {
                byte |= 1;
            }
            self.wait_qtr();
            drive_low(self.scl_mask);
            self.wait_qtr();
        }

        // Drive ACK (low) or NACK (high) on 9th clock
        if send_ack {
            drive_low(self.sda_mask);
        } else {
            release_high(self.sda_mask);
        }
        self.wait_qtr();
        self.scl_high_wait()?;
        self.wait_half();
        drive_low(self.scl_mask);
        release_high(self.sda_mask);
        self.wait_qtr();
        Ok(byte)
    }

    pub fn i2c_write(&self, addr7: u8, data: &[u8]) -> Result<(), EppError> {
        if !self.armed {
            return Err(EppError::NotArmed);
        }
        self.start()?;
        match self.write_byte((addr7 << 1) & 0xFE) {
            Ok(true) => {}
            Ok(false) => {
                self.stop();
                return Err(EppError::SmbAddrNack);
            }
            Err(e) => {
                self.stop();
                return Err(e);
            }
        }
        for &b in data {
            match self.write_byte(b) {
                Ok(true) => {}
                Ok(false) => {
                    self.stop();
                    return Err(EppError::SmbDataNack);
                }
                Err(e) => {
                    self.stop();
                    return Err(e);
                }
            }
        }
        self.stop();
        Ok(())
    }

    pub fn i2c_read(&self, addr7: u8, out: &mut [u8]) -> Result<(), EppError> {
        if !self.armed {
            return Err(EppError::NotArmed);
        }
        self.start()?;
        match self.write_byte((addr7 << 1) | 0x01) {
            Ok(true) => {}
            Ok(false) => {
                self.stop();
                return Err(EppError::SmbAddrNack);
            }
            Err(e) => {
                self.stop();
                return Err(e);
            }
        }
        let n = out.len();
        for (i, slot) in out.iter_mut().enumerate() {
            match self.read_byte(i + 1 < n) {
                Ok(v) => *slot = v,
                Err(e) => {
                    self.stop();
                    return Err(e);
                }
            }
        }
        self.stop();
        Ok(())
    }
}
