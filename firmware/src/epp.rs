//! Dynamic 15-pin IEEE-1284 EPP / ITE DBGR KBS bit-bang engine for RP2040.
//!
//! All GPIOs start unconfigured / Hi-Z on boot. No pin assignments are hardcoded;
//! the host configures the GPIO mapping at runtime via `set_pinmap`.

use core::ptr::{read_volatile, write_volatile};

use crate::smb::{SmbEngine, DBGR_SMB_CMD_ADDR, DBGR_SMB_DATA_ADDR};

// RP2040 peripheral register addresses
const SIO_BASE: usize = 0xD000_0000;
const SIO_GPIO_IN: *const u32 = (SIO_BASE + 0x004) as *const u32;
const SIO_GPIO_OUT_SET: *mut u32 = (SIO_BASE + 0x014) as *mut u32;
const SIO_GPIO_OUT_CLR: *mut u32 = (SIO_BASE + 0x018) as *mut u32;
const SIO_GPIO_OE_SET: *mut u32 = (SIO_BASE + 0x024) as *mut u32;
const SIO_GPIO_OE_CLR: *mut u32 = (SIO_BASE + 0x028) as *mut u32;

const IO_BANK0_BASE: usize = 0x4001_4000;
const PADS_BANK0_BASE: usize = 0x4001_C000;
const TIMER_TIMERAWL: *const u32 = 0x4005_4028 as *const u32;

const FUNCSEL_SIO: u32 = 5;
const FUNCSEL_NULL: u32 = 0x1F;

// PADS_BANK0 bit definitions
const PAD_IE: u32 = 1 << 6;
const PAD_DRIVE_2MA: u32 = 0 << 4;
const PAD_PUE: u32 = 1 << 3;
const PAD_SCHMITT: u32 = 1 << 1;

// DBGR register indices used by accelerated SPI Follow Mode and EC I2C bridge routines
const DBGR_ECINDAR1: u8 = 0x05;
const DBGR_ECINDDR: u8 = 0x08;
const DBGR_ECMSADDR0: u8 = 0x2E;
const DBGR_ECMSADDR1: u8 = 0x2F;
const DBGR_ECMSDATA: u8 = 0x30;
const DBGR_ECMSADDR2: u8 = 0x80;
const FOLLOW_SPI_CS_HIGH: u8 = 0xFE;
const FOLLOW_SPI_DATA: u8 = 0xFD;

/// Per-channel register low offsets from EC SMBus base 0x1C00 (Design A..F).
struct SmbChRegs {
    hosta: u8,
    hoctl: u8,
    trasla: u8,
    hobdb: u8,
    hoctl2: u8,
}

const SMB_CHANNELS: [SmbChRegs; 6] = [
    SmbChRegs { hosta: 0x00, hoctl: 0x01, trasla: 0x03, hobdb: 0x06, hoctl2: 0x10 }, // Ch 0 (A)
    SmbChRegs { hosta: 0x11, hoctl: 0x12, trasla: 0x14, hobdb: 0x17, hoctl2: 0x21 }, // Ch 1 (B)
    SmbChRegs { hosta: 0x29, hoctl: 0x2A, trasla: 0x2C, hobdb: 0x2F, hoctl2: 0x32 }, // Ch 2 (C)
    SmbChRegs { hosta: 0x35, hoctl: 0x36, trasla: 0x38, hobdb: 0x3B, hoctl2: 0x3E }, // Ch 3 (D)
    SmbChRegs { hosta: 0xA0, hoctl: 0xA1, trasla: 0xA3, hobdb: 0xA7, hoctl2: 0xAA }, // Ch 4 (E)
    SmbChRegs { hosta: 0xB0, hoctl: 0xB1, trasla: 0xB3, hobdb: 0xB7, hoctl2: 0xBA }, // Ch 5 (F)
];

pub const PIN_UNUSED: u8 = 0xFF;
pub const MAX_GPIO: u8 = 29;

#[repr(u8)]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum EppError {
    NotArmed = 0x01,
    BadPinmap = 0x02,
    TimeoutWaitLowPre = 0x03,
    TimeoutWaitHigh = 0x04,
    TimeoutWaitLowPost = 0x05,
    SpiBusyTimeout = 0x08,
    I2cBusError = 0x09,
    I2cTimeout = 0x0A,
    I2cBadChannel = 0x0B,
    SmbAddrNack = 0x0C,
    SmbDataNack = 0x0D,
    SmbClockStretchTimeout = 0x0E,
    SmbBusStuck = 0x0F,
}

#[repr(u8)]
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Transport {
    None = 0,
    Epp = 1,
    Smb = 2,
}

#[derive(Copy, Clone)]
pub struct PinMap {
    /// AD0..AD7 (KSO0..KSO7)
    pub data: [u8; 8],
    /// nWait (KSO9 / BUSY)
    pub wait_n: u8,
    /// nWrite (KSI0 / STB#)
    pub write_n: u8,
    /// nDataStrobe (KSI1 / AFD#)
    pub data_n: u8,
    /// nInit / nReset (KSI2 / INIT#) - may be PIN_UNUSED if pulled high externally
    pub init_n: u8,
    /// nAddrStrobe (KSI3 / SLIN#)
    pub addr_n: u8,
    /// Strap0 (KSI4) - driven low (2mA) if mapped, or PIN_UNUSED if external 1k pull-down
    pub strap0: u8,
    /// Strap1 (KSI5) - driven low (2mA) if mapped, or PIN_UNUSED if external 1k pull-down
    pub strap1: u8,
}

impl PinMap {
    pub const fn empty() -> Self {
        Self {
            data: [PIN_UNUSED; 8],
            wait_n: PIN_UNUSED,
            write_n: PIN_UNUSED,
            data_n: PIN_UNUSED,
            init_n: PIN_UNUSED,
            addr_n: PIN_UNUSED,
            strap0: PIN_UNUSED,
            strap1: PIN_UNUSED,
        }
    }

    pub fn from_bytes(b: &[u8; 15]) -> Self {
        Self {
            data: [b[0], b[1], b[2], b[3], b[4], b[5], b[6], b[7]],
            wait_n: b[8],
            write_n: b[9],
            data_n: b[10],
            init_n: b[11],
            addr_n: b[12],
            strap0: b[13],
            strap1: b[14],
        }
    }

    pub fn to_bytes(&self) -> [u8; 15] {
        [
            self.data[0],
            self.data[1],
            self.data[2],
            self.data[3],
            self.data[4],
            self.data[5],
            self.data[6],
            self.data[7],
            self.wait_n,
            self.write_n,
            self.data_n,
            self.init_n,
            self.addr_n,
            self.strap0,
            self.strap1,
        ]
    }

    pub fn validate(&self) -> Result<(), EppError> {
        let mut used_mask: u32 = 0;

        // Required pins: data[0..8], wait_n, write_n, data_n, addr_n
        let required = [
            self.data[0],
            self.data[1],
            self.data[2],
            self.data[3],
            self.data[4],
            self.data[5],
            self.data[6],
            self.data[7],
            self.wait_n,
            self.write_n,
            self.data_n,
            self.addr_n,
        ];
        for &pin in &required {
            if pin > MAX_GPIO {
                return Err(EppError::BadPinmap);
            }
            let bit = 1u32 << pin;
            if (used_mask & bit) != 0 {
                return Err(EppError::BadPinmap);
            }
            used_mask |= bit;
        }

        // Optional pins: init_n, strap0, strap1 (either valid 0..=29 or PIN_UNUSED)
        for &pin in &[self.init_n, self.strap0, self.strap1] {
            if pin == PIN_UNUSED {
                continue;
            }
            if pin > MAX_GPIO {
                return Err(EppError::BadPinmap);
            }
            let bit = 1u32 << pin;
            if (used_mask & bit) != 0 {
                return Err(EppError::BadPinmap);
            }
            used_mask |= bit;
        }

        Ok(())
    }

    pub fn uses_gpio(&self, gpio: u8) -> bool {
        self.to_bytes().iter().any(|&p| p == gpio)
    }
}

#[inline(always)]
pub fn micros() -> u32 {
    unsafe { read_volatile(TIMER_TIMERAWL) }
}

#[inline(always)]
pub fn delay_us(us: u32) {
    if us == 0 {
        // Minimal ~120ns settle delay at 125MHz
        cortex_m::asm::delay(16);
        return;
    }
    let start = micros();
    while micros().wrapping_sub(start) < us {}
}

#[inline(always)]
fn gpio_in_all() -> u32 {
    unsafe { read_volatile(SIO_GPIO_IN) }
}

#[inline(always)]
fn gpio_set_mask(mask: u32) {
    unsafe { write_volatile(SIO_GPIO_OUT_SET, mask) }
}

#[inline(always)]
fn gpio_clr_mask(mask: u32) {
    unsafe { write_volatile(SIO_GPIO_OUT_CLR, mask) }
}

#[inline(always)]
fn gpio_oe_set_mask(mask: u32) {
    unsafe { write_volatile(SIO_GPIO_OE_SET, mask) }
}

#[inline(always)]
fn gpio_oe_clr_mask(mask: u32) {
    unsafe { write_volatile(SIO_GPIO_OE_CLR, mask) }
}

fn configure_pad_and_sio(pin: u8, pad_cfg: u32) {
    if pin > MAX_GPIO {
        return;
    }
    let pad_reg = (PADS_BANK0_BASE + 4 + (pin as usize) * 4) as *mut u32;
    let ctrl_reg = (IO_BANK0_BASE + (pin as usize) * 8 + 4) as *mut u32;
    unsafe {
        write_volatile(pad_reg, pad_cfg);
        write_volatile(ctrl_reg, FUNCSEL_SIO);
    }
}

fn release_gpio_hiz(pin: u8) {
    if pin > MAX_GPIO {
        return;
    }
    let mask = 1u32 << pin;
    gpio_oe_clr_mask(mask);
    gpio_clr_mask(mask);
    let pad_reg = (PADS_BANK0_BASE + 4 + (pin as usize) * 4) as *mut u32;
    let ctrl_reg = (IO_BANK0_BASE + (pin as usize) * 8 + 4) as *mut u32;
    unsafe {
        // Input enabled, no pulls, output disabled
        write_volatile(pad_reg, PAD_IE | PAD_SCHMITT | (1 << 7));
        write_volatile(ctrl_reg, FUNCSEL_NULL);
    }
}

pub struct EppEngine {
    pub armed: bool,
    pub transport: Transport,
    pub pinmap: PinMap,
    pub smb: SmbEngine,
    pub delay_us: u8,
    pub timeout_us: u32,
    data_mask: u32,
    data_bits: [u32; 8],
    wait_mask: u32,
    write_mask: u32,
    data_n_mask: u32,
    init_n_mask: u32,
    addr_n_mask: u32,
}

impl EppEngine {
    pub const fn new() -> Self {
        Self {
            armed: false,
            transport: Transport::None,
            pinmap: PinMap::empty(),
            smb: SmbEngine::new(),
            delay_us: 1,
            timeout_us: 50_000,
            data_mask: 0,
            data_bits: [0; 8],
            wait_mask: 0,
            write_mask: 0,
            data_n_mask: 0,
            init_n_mask: 0,
            addr_n_mask: 0,
        }
    }

    pub fn uses_gpio(&self, gpio: u8) -> bool {
        match self.transport {
            Transport::Epp => self.armed && self.pinmap.uses_gpio(gpio),
            Transport::Smb => self.smb.uses_gpio(gpio),
            Transport::None => false,
        }
    }

    pub fn release_all(&mut self) {
        if self.transport == Transport::Epp && self.armed {
            for &pin in &self.pinmap.to_bytes() {
                if pin != PIN_UNUSED {
                    release_gpio_hiz(pin);
                }
            }
        }
        self.smb.release();
        self.armed = false;
        self.transport = Transport::None;
        self.pinmap = PinMap::empty();
        self.data_mask = 0;
        self.data_bits = [0; 8];
        self.wait_mask = 0;
        self.write_mask = 0;
        self.data_n_mask = 0;
        self.init_n_mask = 0;
        self.addr_n_mask = 0;
    }

    /// Arm DBGR/SMB (2-wire open-drain I2C) on any two RP2040 GPIOs (GP0..GP29).
    pub fn arm_smb(
        &mut self,
        scl_gpio: u8,
        sda_gpio: u8,
        freq_khz: u16,
        timeout_ms: u16,
        internal_pullup: bool,
    ) -> Result<(), EppError> {
        self.release_all();
        self.smb
            .arm(scl_gpio, sda_gpio, freq_khz, timeout_ms, internal_pullup)?;
        self.armed = true;
        self.transport = Transport::Smb;
        Ok(())
    }

    pub fn smb_wake(
        &self,
        duration_ms: u16,
        step_qtr_us: u8,
        push_pull: bool,
    ) -> Result<(), EppError> {
        if !self.armed || self.transport != Transport::Smb {
            return Err(EppError::NotArmed);
        }
        self.smb
            .send_wake_waveform(duration_ms, step_qtr_us, push_pull)
    }

    pub fn smb_scan(&self, out: &mut [u8]) -> Result<usize, EppError> {
        if !self.armed || self.transport != Transport::Smb {
            return Err(EppError::NotArmed);
        }
        self.smb.scan_bus(out)
    }

    pub fn pin_state_bytes(&self) -> [u8; 15] {
        match self.transport {
            Transport::Epp => self.pinmap.to_bytes(),
            Transport::Smb => {
                let mut b = [PIN_UNUSED; 15];
                b[0] = self.smb.scl_gpio;
                b[1] = self.smb.sda_gpio;
                b
            }
            Transport::None => [PIN_UNUSED; 15],
        }
    }

    /// Configure and arm all 15 signals, asserting the ITE DBGR/EPP entry strap:
    /// KSI[5,4,2,1] = 0011b (KSI4=0, KSI5=0, KSI2=1, KSI1=1) and KSI0=1, KSI3=1.
    pub fn arm(&mut self, map: PinMap, setup_delay_us: u8, timeout_ms: u16) -> Result<(), EppError> {
        map.validate()?;
        self.release_all();

        self.pinmap = map;
        self.delay_us = setup_delay_us;
        self.timeout_us = (timeout_ms.max(1) as u32) * 1000;

        let mut dmask = 0u32;
        for i in 0..8 {
            let bit = 1u32 << map.data[i];
            self.data_bits[i] = bit;
            dmask |= bit;
        }
        self.data_mask = dmask;
        self.wait_mask = 1u32 << map.wait_n;
        self.write_mask = 1u32 << map.write_n;
        self.data_n_mask = 1u32 << map.data_n;
        self.addr_n_mask = 1u32 << map.addr_n;
        self.init_n_mask = if map.init_n != PIN_UNUSED {
            1u32 << map.init_n
        } else {
            0
        };

        // 1. Configure AD[7:0] as inputs with weak pull-ups (Hi-Z default; safe when target is off)
        gpio_oe_clr_mask(self.data_mask);
        for &p in &map.data {
            configure_pad_and_sio(p, PAD_IE | PAD_DRIVE_2MA | PAD_PUE | PAD_SCHMITT);
        }

        // 2. Configure nWait as input with weak pull-up (so unpowered/disconnected reads 1 -> clean timeout)
        gpio_oe_clr_mask(self.wait_mask);
        configure_pad_and_sio(map.wait_n, PAD_IE | PAD_PUE | PAD_SCHMITT);

        // 3. Configure control lines (nWrite, nDataStrobe, nAddrStrobe, nInit) as INPUTS with weak
        // pull-ups while idle! Driving push-pull HIGH into an unpowered motherboard back-powers
        // VSTBY through the EC's ESD diodes and can brown out/latch up the programmer.
        // Weak pull-ups (~50-80kOhm) safely hold KSI1/KSI2 high once VSTBY rises, and active
        // push-pull driving is enabled only during EPP transactions.
        let ctrl_mask = self.write_mask | self.data_n_mask | self.addr_n_mask | self.init_n_mask;
        gpio_oe_clr_mask(ctrl_mask);
        gpio_set_mask(ctrl_mask);
        for &p in &[map.write_n, map.data_n, map.addr_n, map.init_n] {
            if p != PIN_UNUSED {
                configure_pad_and_sio(p, PAD_IE | PAD_DRIVE_2MA | PAD_PUE | PAD_SCHMITT);
            }
        }

        // 4. Configure strap0 (KSI4) and strap1 (KSI5) LOW with gentle 2mA drive (0V draws 0mA when target is off)
        let mut strap_mask = 0u32;
        for &p in &[map.strap0, map.strap1] {
            if p != PIN_UNUSED {
                strap_mask |= 1u32 << p;
                configure_pad_and_sio(p, PAD_IE | PAD_DRIVE_2MA | PAD_SCHMITT);
            }
        }
        if strap_mask != 0 {
            gpio_clr_mask(strap_mask);
            gpio_oe_set_mask(strap_mask);
        }

        self.armed = true;
        self.transport = Transport::Epp;
        Ok(())
    }

    pub fn pulse_init(&self, duration_us: u16) -> Result<(), EppError> {
        if !self.armed || self.transport != Transport::Epp {
            return Err(EppError::NotArmed);
        }
        if self.init_n_mask != 0 {
            // Open-drain pulse: drive LOW, then release back to pull-up
            gpio_clr_mask(self.init_n_mask);
            gpio_oe_set_mask(self.init_n_mask);
            delay_us(duration_us.max(1) as u32);
            gpio_oe_clr_mask(self.init_n_mask);
            gpio_set_mask(self.init_n_mask);
            delay_us(duration_us.max(1) as u32);
        }
        Ok(())
    }

    pub fn read_all_gpios(&self) -> u32 {
        gpio_in_all()
    }

    #[inline(always)]
    fn wait_for_wait_n(&self, target_high: bool, err: EppError) -> Result<(), EppError> {
        let start = micros();
        loop {
            let is_high = (gpio_in_all() & self.wait_mask) != 0;
            if is_high == target_high {
                return Ok(());
            }
            if micros().wrapping_sub(start) >= self.timeout_us {
                return Err(err);
            }
        }
    }

    #[inline(always)]
    fn drive_data_byte(&self, byte: u8) {
        let mut set_mask = 0u32;
        for i in 0..8 {
            if (byte & (1 << i)) != 0 {
                set_mask |= self.data_bits[i];
            }
        }
        let clr_mask = self.data_mask & !set_mask;
        if set_mask != 0 {
            gpio_set_mask(set_mask);
        }
        if clr_mask != 0 {
            gpio_clr_mask(clr_mask);
        }
    }

    #[inline(always)]
    fn sample_data_byte(&self) -> u8 {
        let raw = gpio_in_all();
        let mut byte = 0u8;
        for i in 0..8 {
            if (raw & self.data_bits[i]) != 0 {
                byte |= 1 << i;
            }
        }
        byte
    }

    #[inline(always)]
    fn bus_idle(&self) {
        let active_ctrl = self.write_mask | self.addr_n_mask | self.data_n_mask;
        gpio_set_mask(active_ctrl);
        gpio_oe_clr_mask(self.data_mask | active_ctrl);
    }

    /// Perform one or more EPP Write cycles (address cycle if `addr == true`, data cycle otherwise).
    pub fn epp_write(&self, addr: bool, data: &[u8]) -> Result<(), EppError> {
        if !self.armed {
            return Err(EppError::NotArmed);
        }
        if data.is_empty() {
            return Ok(());
        }

        let strobe_mask = if addr { self.addr_n_mask } else { self.data_n_mask };
        let active_ctrl = self.write_mask | self.addr_n_mask | self.data_n_mask;
        let dly = self.delay_us as u32;

        // Enable control outputs (strobes high, nWrite low) and data outputs
        gpio_set_mask(self.addr_n_mask | self.data_n_mask);
        gpio_clr_mask(self.write_mask);
        gpio_oe_set_mask(active_ctrl);
        self.drive_data_byte(data[0]);
        gpio_oe_set_mask(self.data_mask);

        for &b in data {
            if let Err(e) = self.wait_for_wait_n(false, EppError::TimeoutWaitLowPre) {
                self.bus_idle();
                return Err(e);
            }

            self.drive_data_byte(b);
            delay_us(dly);

            // Assert strobe low
            gpio_clr_mask(strobe_mask);

            // Wait for EC to acknowledge (nWait -> 1)
            if let Err(e) = self.wait_for_wait_n(true, EppError::TimeoutWaitHigh) {
                self.bus_idle();
                return Err(e);
            }

            // Release strobe high
            gpio_set_mask(strobe_mask);

            // Wait for EC ready for next cycle (nWait -> 0)
            if let Err(e) = self.wait_for_wait_n(false, EppError::TimeoutWaitLowPost) {
                self.bus_idle();
                return Err(e);
            }
        }

        delay_us(dly);
        self.bus_idle();
        Ok(())
    }

    /// Perform one or more EPP Read cycles (address cycle if `addr == true`, data cycle otherwise).
    pub fn epp_read(&self, addr: bool, out: &mut [u8]) -> Result<(), EppError> {
        if !self.armed {
            return Err(EppError::NotArmed);
        }
        if out.is_empty() {
            return Ok(());
        }

        let strobe_mask = if addr { self.addr_n_mask } else { self.data_n_mask };
        let active_ctrl = self.write_mask | self.addr_n_mask | self.data_n_mask;
        let dly = self.delay_us as u32;

        // Ensure bus is in read direction (AD[7:0] inputs, nWrite=1, strobes=1)
        gpio_oe_clr_mask(self.data_mask);
        gpio_set_mask(active_ctrl);
        gpio_oe_set_mask(active_ctrl);
        delay_us(dly);

        for slot in out.iter_mut() {
            if let Err(e) = self.wait_for_wait_n(false, EppError::TimeoutWaitLowPre) {
                self.bus_idle();
                return Err(e);
            }

            // Assert strobe low
            gpio_clr_mask(strobe_mask);

            // Wait for EC to drive valid data (nWait -> 1)
            if let Err(e) = self.wait_for_wait_n(true, EppError::TimeoutWaitHigh) {
                self.bus_idle();
                return Err(e);
            }

            delay_us(dly);
            *slot = self.sample_data_byte();

            // Release strobe high
            gpio_set_mask(strobe_mask);

            // Wait for EC ready for next cycle (nWait -> 0)
            if let Err(e) = self.wait_for_wait_n(false, EppError::TimeoutWaitLowPost) {
                self.bus_idle();
                return Err(e);
            }
        }

        self.bus_idle();
        Ok(())
    }

    // --- Unified DBGR Transport Dispatch (DBGR/EPP or DBGR/SMB) ---

    pub fn dbgr_addr_write(&self, reg: u8) -> Result<(), EppError> {
        match self.transport {
            Transport::Epp => self.epp_write(true, &[reg]),
            Transport::Smb => self.smb.i2c_write(DBGR_SMB_CMD_ADDR, &[reg]),
            Transport::None => Err(EppError::NotArmed),
        }
    }

    pub fn dbgr_data_write(&self, data: &[u8]) -> Result<(), EppError> {
        match self.transport {
            Transport::Epp => self.epp_write(false, data),
            Transport::Smb => {
                // ITE's DBGR/SMB 0x35 slave only latches 1 write byte per I2C transaction
                // (whereas reads from 0x35 support arbitrary multi-byte bursts).
                for &b in data {
                    self.smb.i2c_write(DBGR_SMB_DATA_ADDR, &[b])?;
                }
                Ok(())
            }
            Transport::None => Err(EppError::NotArmed),
        }
    }

    pub fn dbgr_data_read(&self, out: &mut [u8]) -> Result<(), EppError> {
        match self.transport {
            Transport::Epp => self.epp_read(false, out),
            Transport::Smb => self.smb.i2c_read(DBGR_SMB_DATA_ADDR, out),
            Transport::None => Err(EppError::NotArmed),
        }
    }

    pub fn dbgr_read_reg(&self, reg: u8) -> Result<u8, EppError> {
        self.dbgr_addr_write(reg)?;
        let mut val = [0u8; 1];
        self.dbgr_data_read(&mut val)?;
        Ok(val[0])
    }

    pub fn dbgr_write_reg(&self, reg: u8, val: u8) -> Result<(), EppError> {
        self.dbgr_addr_write(reg)?;
        self.dbgr_data_write(&[val])
    }

    // --- Follow-mode SPI helpers (assumes ECINDAR3/2/0 already configured) ---

    fn spi_follow_cs_high(&self) -> Result<(), EppError> {
        self.dbgr_write_reg(DBGR_ECINDAR1, FOLLOW_SPI_CS_HIGH)?;
        self.dbgr_write_reg(DBGR_ECINDDR, 0x00)
    }

    fn spi_follow_write(&self, data: &[u8]) -> Result<(), EppError> {
        self.dbgr_write_reg(DBGR_ECINDAR1, FOLLOW_SPI_DATA)?;
        self.dbgr_addr_write(DBGR_ECINDDR)?;
        self.dbgr_data_write(data)
    }

    fn spi_follow_read(&self, out: &mut [u8]) -> Result<(), EppError> {
        self.dbgr_write_reg(DBGR_ECINDAR1, FOLLOW_SPI_DATA)?;
        self.dbgr_addr_write(DBGR_ECINDDR)?;
        self.dbgr_data_read(out)
    }

    fn spi_follow_poll_busy(&self, max_wait_ms: u32) -> Result<(), EppError> {
        let start = micros();
        let limit_us = max_wait_ms * 1000;
        let mut sr = [0u8; 1];
        loop {
            self.spi_follow_cs_high()?;
            self.spi_follow_write(&[0x05])?;
            self.spi_follow_read(&mut sr)?;
            if (sr[0] & 0x01) == 0 {
                return Ok(());
            }
            if micros().wrapping_sub(start) >= limit_us {
                return Err(EppError::SpiBusyTimeout);
            }
        }
    }

    /// Accelerated ITE e-flash AAI Word Program (0xAD).
    /// Assumes EC is in Follow Mode and WREN (0x06) has already been issued by host.
    /// `send_addr`: true on first chunk of AAI stream, false for continuation chunks.
    pub fn spi_follow_aai_program(
        &self,
        send_addr: bool,
        addr: [u8; 3],
        data: &[u8],
    ) -> Result<(), EppError> {
        if !self.armed {
            return Err(EppError::NotArmed);
        }
        let mut first = send_addr;
        let mut i = 0;
        while i + 1 < data.len() {
            self.spi_follow_cs_high()?;
            if first {
                let cmd = [0xAD, addr[0], addr[1], addr[2], data[i], data[i + 1]];
                self.spi_follow_write(&cmd)?;
                first = false;
            } else {
                let cmd = [0xAD, data[i], data[i + 1]];
                self.spi_follow_write(&cmd)?;
            }
            self.spi_follow_poll_busy(100)?;
            i += 2;
        }
        Ok(())
    }

    /// Accelerated JEDEC Page Program (0x02) for external/standard SPI flashes.
    /// Issues WREN (0x06), Page Program (0x02 + 24-bit addr + data), CS high, and polls WIP.
    pub fn spi_follow_page_program(&self, addr: [u8; 3], data: &[u8]) -> Result<(), EppError> {
        if !self.armed {
            return Err(EppError::NotArmed);
        }
        // WREN (0x06)
        self.spi_follow_cs_high()?;
        self.spi_follow_write(&[0x06])?;
        self.spi_follow_cs_high()?;

        // 0x02 + 24-bit address + payload (streamed while CS stays low)
        let hdr = [0x02, addr[0], addr[1], addr[2]];
        self.spi_follow_write(&hdr)?;
        // Continue writing payload bytes to ECINDDR without toggling CS
        self.dbgr_data_write(data)?;

        // CS high commits the page write
        self.spi_follow_cs_high()?;
        self.spi_follow_poll_busy(500)?;
        Ok(())
    }

    // --- Accelerated EC SMBus/I2C Master Bridge (via DBGR ECMS 0x1C00) ---

    #[inline(always)]
    fn ecms_read_lo(&self, addr_lo: u8) -> Result<u8, EppError> {
        self.dbgr_write_reg(DBGR_ECMSADDR0, addr_lo)?;
        self.dbgr_read_reg(DBGR_ECMSDATA)
    }

    #[inline(always)]
    fn ecms_write_lo(&self, addr_lo: u8, val: u8) -> Result<(), EppError> {
        self.dbgr_write_reg(DBGR_ECMSADDR0, addr_lo)?;
        self.dbgr_write_reg(DBGR_ECMSDATA, val)
    }

    fn ec_i2c_abort(&self, ch: &SmbChRegs, pulse_kill: bool) {
        if let Ok(c) = self.ecms_read_lo(ch.hoctl) {
            let _ = self.ecms_write_lo(ch.hoctl, c | 0x02);
            if pulse_kill {
                delay_us(100);
                let _ = self.ecms_write_lo(ch.hoctl, c & !0x02);
                let _ = self.ecms_write_lo(ch.hoctl, c | 0x02);
            }
        }
        let _ = self.ecms_write_lo(ch.hosta, 0xFE);
        if let Ok(h2) = self.ecms_read_lo(ch.hoctl2) {
            let _ = self.ecms_write_lo(ch.hoctl2, h2 & !0x02);
        }
        if let Ok(st) = self.ecms_read_lo(ch.hosta) {
            let _ = self.ecms_write_lo(ch.hosta, st | 0x80);
        }
    }

    fn ec_i2c_poll_hosta(&self, hosta_lo: u8, timeout_us: u32) -> Result<u8, EppError> {
        let start = micros();
        loop {
            let st = self.ecms_read_lo(hosta_lo)?;
            if (st & 0xFE) != 0 {
                return Ok(st);
            }
            if micros().wrapping_sub(start) >= timeout_us {
                return Err(EppError::I2cTimeout);
            }
        }
    }

    /// Perform an I2C Write, Read, or Combined Write-to-Read (Repeated-START) through
    /// the ITE EC's hardware SMBus master controller (channels 0..=5, base 0x1C00).
    /// Returns `Ok(())` on success, or `Err((EppError, last_hosta))` on failure.
    pub fn ec_i2c_xfer(
        &self,
        channel: u8,
        addr8: u8,
        ecms_3byte: bool,
        wr_data: &[u8],
        rd_out: &mut [u8],
    ) -> Result<(), (EppError, u8)> {
        if !self.armed {
            return Err((EppError::NotArmed, 0));
        }
        if (channel as usize) >= SMB_CHANNELS.len() {
            return Err((EppError::I2cBadChannel, 0));
        }
        if wr_data.is_empty() && rd_out.is_empty() {
            return Ok(());
        }

        let ch = &SMB_CHANNELS[channel as usize];

        if ecms_3byte {
            self.dbgr_write_reg(DBGR_ECMSADDR2, 0xF0)
                .map_err(|e| (e, 0))?;
        }
        self.dbgr_write_reg(DBGR_ECMSADDR1, 0x1C)
            .map_err(|e| (e, 0))?;

        // Wait briefly if previous STOP hasn't cleared HOBY yet
        let busy_start = micros();
        loop {
            let st = self.ecms_read_lo(ch.hosta).map_err(|e| (e, 0))?;
            if (st & 0x01) == 0 {
                break;
            }
            if micros().wrapping_sub(busy_start) >= 10_000 {
                self.ec_i2c_abort(ch, true);
                break;
            }
        }

        const BYTE_TIMEOUT_US: u32 = 50_000;

        if !wr_data.is_empty() {
            // Write phase (standalone Write or first half of Write-to-Read)
            self.ecms_write_lo(ch.hoctl2, 0x03).map_err(|e| (e, 0))?;
            let st0 = self.ecms_read_lo(ch.hosta).map_err(|e| (e, 0))?;
            self.ecms_write_lo(ch.hosta, st0 | 0xFE)
                .map_err(|e| (e, 0))?;
            self.ecms_write_lo(ch.trasla, addr8 & 0xFE)
                .map_err(|e| (e, 0))?;
            let st1 = self.ecms_read_lo(ch.hosta).map_err(|e| (e, 0))?;
            self.ecms_write_lo(ch.hosta, st1 | 0xFE)
                .map_err(|e| (e, 0))?;
            self.ecms_write_lo(ch.hobdb, wr_data[0])
                .map_err(|e| (e, 0))?;
            self.ecms_write_lo(ch.hoctl, 0x5C).map_err(|e| (e, 0))?;

            for i in 0..wr_data.len() {
                let st = match self.ec_i2c_poll_hosta(ch.hosta, BYTE_TIMEOUT_US) {
                    Ok(v) => v,
                    Err(e) => {
                        self.ec_i2c_abort(ch, false);
                        return Err((e, 0));
                    }
                };
                if (st & 0x7C) != 0 {
                    self.ec_i2c_abort(ch, false);
                    return Err((EppError::I2cBusError, st));
                }
                if i + 1 < wr_data.len() {
                    self.ecms_write_lo(ch.hobdb, wr_data[i + 1])
                        .map_err(|e| (e, 0))?;
                    let cur = self.ecms_read_lo(ch.hosta).map_err(|e| (e, 0))?;
                    self.ecms_write_lo(ch.hosta, cur | 0x80)
                        .map_err(|e| (e, 0))?;
                }
            }

            if rd_out.is_empty() {
                // Emit STOP for Write-only
                let h2 = self.ecms_read_lo(ch.hoctl2).map_err(|e| (e, 0))?;
                self.ecms_write_lo(ch.hoctl2, h2 & !0x02)
                    .map_err(|e| (e, 0))?;
                let cur = self.ecms_read_lo(ch.hosta).map_err(|e| (e, 0))?;
                self.ecms_write_lo(ch.hosta, cur | 0x80)
                    .map_err(|e| (e, 0))?;
                return Ok(());
            }

            // Combined Write-to-Read Repeated-START direction switch (IT5570 §7.7.3.4)
            let h2 = self.ecms_read_lo(ch.hoctl2).map_err(|e| (e, 0))?;
            self.ecms_write_lo(ch.hoctl2, h2 | 0x0C)
                .map_err(|e| (e, 0))?;
            let cur = self.ecms_read_lo(ch.hosta).map_err(|e| (e, 0))?;
            self.ecms_write_lo(ch.hosta, cur | 0x80)
                .map_err(|e| (e, 0))?;
            if rd_out.len() == 1 {
                let c = self.ecms_read_lo(ch.hoctl).map_err(|e| (e, 0))?;
                self.ecms_write_lo(ch.hoctl, c | 0x20)
                    .map_err(|e| (e, 0))?;
            }
            let h2b = self.ecms_read_lo(ch.hoctl2).map_err(|e| (e, 0))?;
            self.ecms_write_lo(ch.hoctl2, h2b & !0x04)
                .map_err(|e| (e, 0))?;
        } else {
            // Standalone Read start
            self.ecms_write_lo(ch.hoctl2, 0x03).map_err(|e| (e, 0))?;
            self.ecms_write_lo(ch.trasla, addr8 | 0x01)
                .map_err(|e| (e, 0))?;
            self.ecms_write_lo(ch.hosta, 0xFE).map_err(|e| (e, 0))?;
            let start_cmd = if rd_out.len() == 1 { 0x7C } else { 0x5C };
            self.ecms_write_lo(ch.hoctl, start_cmd)
                .map_err(|e| (e, 0))?;
        }

        // Read phase (shared by standalone Read and Write-to-Read)
        let total = rd_out.len();
        for i in 0..total {
            let rem = total - i;
            let st = match self.ec_i2c_poll_hosta(ch.hosta, BYTE_TIMEOUT_US) {
                Ok(v) => v,
                Err(e) => {
                    self.ec_i2c_abort(ch, true);
                    return Err((e, 0));
                }
            };
            if (st & 0x7C) != 0 {
                self.ec_i2c_abort(ch, true);
                return Err((EppError::I2cBusError, st));
            }
            rd_out[i] = self.ecms_read_lo(ch.hobdb).map_err(|e| (e, 0))?;
            if rem == 1 {
                let h2 = self.ecms_read_lo(ch.hoctl2).map_err(|e| (e, 0))?;
                self.ecms_write_lo(ch.hoctl2, h2 & !0x02)
                    .map_err(|e| (e, 0))?;
            } else if rem == 2 {
                let c = self.ecms_read_lo(ch.hoctl).map_err(|e| (e, 0))?;
                self.ecms_write_lo(ch.hoctl, c | 0x20)
                    .map_err(|e| (e, 0))?;
            }
            let cur = self.ecms_read_lo(ch.hosta).map_err(|e| (e, 0))?;
            self.ecms_write_lo(ch.hosta, cur | 0x80)
                .map_err(|e| (e, 0))?;
        }

        // Final cleanup (clear I2C_EN & BDS)
        let h2 = self.ecms_read_lo(ch.hoctl2).map_err(|e| (e, 0))?;
        self.ecms_write_lo(ch.hoctl2, h2 & !0x02)
            .map_err(|e| (e, 0))?;
        let cur = self.ecms_read_lo(ch.hosta).map_err(|e| (e, 0))?;
        self.ecms_write_lo(ch.hosta, cur | 0x80)
            .map_err(|e| (e, 0))?;
        Ok(())
    }
}
