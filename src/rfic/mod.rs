//! AD9361 RF transceiver driver.
//!
//! The AD9361 is configured entirely through byte-wide registers. Bringing
//! it up is an ordered sequence of several hundred register writes with
//! settling delays, PLL lock waits and self-clearing calibration bits in
//! between; the order matters. This module holds the device state and the
//! top-level sequences; the sub-modules hold the individual steps:
//!
//! * [`spi`]   – register bus abstraction and SPI word format
//! * [`pll`]   – baseband PLL and RF synthesizer programming
//! * [`rates`] – sample-rate dependent filter chain (half-bands, FIR,
//!   analog low-pass filters, ADC setup)
//! * [`gain`]  – receive gain tables, manual gain, transmit attenuation
//! * [`cal`]   – baseband DC, RF DC and quadrature calibrations
//!
//! The driver is generic over [`RegisterBus`], so every sequence can be
//! exercised and compared against the expected register writes without
//! hardware.

pub mod cal;
pub mod gain;
pub mod pll;
pub mod rates;
pub mod spi;
pub(crate) mod tables;

use crate::Error;
pub use spi::RegisterBus;
use std::time::Duration;

/// Signal direction.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Direction {
    /// Receive path.
    Rx,
    /// Transmit path.
    Tx,
}

/// One of the two RF chains of the AD9361.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Chain {
    /// RX1 / TX1.
    One,
    /// RX2 / TX2.
    Two,
}

/// Reference clock routing into the AD9361.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ClockingMode {
    /// External clock driven into XTALN.
    XtalN,
    /// External clock driven into XTALP.
    XtalP,
}

/// Electrical mode of the digital sample interface.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DigitalInterface {
    /// Dual-port full-duplex DDR, LVCMOS levels.
    Cmos,
    /// Full-duplex DDR, LVDS levels.
    Lvds,
}

/// Board-specific parameters of an AD9361 integration.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BoardParams {
    /// Reference clock routing.
    pub clocking: ClockingMode,
    /// Digital sample interface mode.
    pub interface: DigitalInterface,
    /// RX clock delay (register 0x006 bits 7:4).
    pub rx_clk_delay: u8,
    /// RX data delay (register 0x006 bits 3:0).
    pub rx_data_delay: u8,
    /// TX clock delay (register 0x007 bits 7:4).
    pub tx_clk_delay: u8,
    /// TX data delay (register 0x007 bits 3:0).
    pub tx_data_delay: u8,
    /// Below this LO frequency the receiver uses input port C.
    pub rx_band_edge0: f64,
    /// Below this LO frequency (and above `rx_band_edge0`) the receiver uses
    /// input port B; above it, port A.
    pub rx_band_edge1: f64,
    /// Below this LO frequency the transmitter uses output port B; above
    /// it, port A.
    pub tx_band_edge0: f64,
}

/// Timing mode of the digital sample interface.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum TimingMode {
    /// One receive and one transmit channel on the interface.
    OneRxOneTx,
    /// Two receive and two transmit channels on the interface.
    TwoRxTwoTx,
}

/// Highest RX gain index (dB) of the full gain table.
pub const MAX_RX_GAIN: f64 = 76.0;
/// Highest TX gain value; TX gain is expressed as this value minus the
/// programmed attenuation.
pub const MAX_TX_GAIN: f64 = 89.75;
/// Lowest supported interface clock (sample) rate in Hz.
pub const MIN_CLOCK_RATE: f64 = 220e3;
/// Highest supported interface clock (sample) rate in Hz.
pub const MAX_CLOCK_RATE: f64 = 61.44e6;
/// Lowest tunable LO frequency in Hz.
pub const MIN_FREQ: f64 = 50e6;
/// Highest tunable LO frequency in Hz.
pub const MAX_FREQ: f64 = 6e9;
/// Smallest analog RF bandwidth in Hz.
pub const MIN_BW: f64 = 200e3;
/// Largest analog RF bandwidth in Hz.
pub const MAX_BW: f64 = 56e6;
/// Calibrations are re-run when the LO moves further than this from the
/// frequency they were last run at.
pub const CAL_VALID_WINDOW: f64 = 100e6;

const DEFAULT_RX_FREQ: f64 = 800e6;
const DEFAULT_TX_FREQ: f64 = 850e6;

/// ENSM state readback values (register 0x017 bits 3:0).
const ENSM_ALERT: u8 = 0x5;
const ENSM_FDD: u8 = 0xA;
const ENSM_FDD_FLUSH: u8 = 0xB;

/// Shadow copies of registers that are shared between several settings.
#[derive(Debug, Clone, Copy, Default)]
pub(crate) struct Shadow {
    pub vcodivs: u8,
    pub inputsel: u8,
    pub rxfilt: u8,
    pub txfilt: u8,
    pub bbpll: u8,
    pub bbftune_config: u8,
    pub bbftune_mode: u8,
}

/// AD9361 driver state bound to a register bus.
pub struct Ad9361<B: RegisterBus> {
    pub(crate) bus: B,
    pub(crate) params: BoardParams,
    pub(crate) regs: Shadow,
    pub(crate) rx_freq: f64,
    pub(crate) tx_freq: f64,
    pub(crate) req_rx_freq: f64,
    pub(crate) req_tx_freq: f64,
    pub(crate) last_rx_cal_freq: f64,
    pub(crate) last_tx_cal_freq: f64,
    pub(crate) baseband_bw: f64,
    pub(crate) req_clock_rate: f64,
    pub(crate) req_coreclk: f64,
    pub(crate) bbpll_freq: f64,
    pub(crate) adcclock_freq: f64,
    pub(crate) rx_bbf_tunediv: u16,
    pub(crate) curr_gain_table: u8,
    pub(crate) rx_gain: [f64; 2],
    pub(crate) tx_gain: [f64; 2],
    pub(crate) rx_gain_mode: [gain::GainMode; 2],
    pub(crate) tfir_factor: u32,
    pub(crate) rfir_factor: u32,
    pub(crate) rx_bb_lp_bw: f64,
    pub(crate) rx_analog_bw: f64,
    pub(crate) tx_analog_bw: f64,
    pub(crate) dc_offset_tracking: bool,
    pub(crate) iq_balance_tracking: bool,
}

/// True when two frequencies or rates differ by less than 1 Hz.
pub(crate) fn nearly_equal(a: f64, b: f64) -> bool {
    (a - b).abs() < 1.0
}

impl<B: RegisterBus> Ad9361<B> {
    /// Create a driver instance. No register access happens until
    /// [`initialize`](Self::initialize) is called.
    pub fn new(bus: B, params: BoardParams) -> Self {
        Self {
            bus,
            params,
            regs: Shadow::default(),
            rx_freq: DEFAULT_RX_FREQ,
            tx_freq: DEFAULT_TX_FREQ,
            req_rx_freq: 0.0,
            req_tx_freq: 0.0,
            last_rx_cal_freq: 0.0,
            last_tx_cal_freq: 0.0,
            baseband_bw: 0.0,
            req_clock_rate: 0.0,
            req_coreclk: 0.0,
            bbpll_freq: 0.0,
            adcclock_freq: 0.0,
            rx_bbf_tunediv: 0,
            curr_gain_table: 0,
            rx_gain: [0.0; 2],
            rx_gain_mode: [gain::GainMode::Manual; 2],
            tx_gain: [0.0; 2],
            tfir_factor: 0,
            rfir_factor: 0,
            rx_bb_lp_bw: 0.0,
            rx_analog_bw: 0.0,
            tx_analog_bw: 0.0,
            dc_offset_tracking: true,
            iq_balance_tracking: true,
        }
    }

    /// Access the underlying register bus.
    pub fn bus_mut(&mut self) -> &mut B {
        &mut self.bus
    }

    /// Write one register.
    pub fn write(&mut self, addr: u16, value: u8) -> Result<(), Error> {
        self.bus.write(addr, value)
    }

    /// Read one register.
    pub fn read(&mut self, addr: u16) -> Result<u8, Error> {
        self.bus.read(addr)
    }

    pub(crate) fn delay_ms(&mut self, ms: u64) {
        self.bus.delay(Duration::from_millis(ms));
    }

    /// Poll `addr` until `(value & mask) != 0` equals `want_set`. The
    /// register is read, and while the condition is not met the poll sleeps
    /// `interval_ms` and retries, giving up with `err` after `max_polls`
    /// retries.
    pub(crate) fn poll(
        &mut self,
        addr: u16,
        mask: u8,
        want_set: bool,
        max_polls: u32,
        interval_ms: u64,
        err: &'static str,
    ) -> Result<(), Error> {
        let mut count = 0u32;
        loop {
            let set = self.bus.read(addr)? & mask != 0;
            if set == want_set {
                return Ok(());
            }
            if count > max_polls {
                return Err(Error::Rfic(err));
            }
            count += 1;
            self.delay_ms(interval_ms);
        }
    }

    /// Current enable state machine state (register 0x017 bits 3:0).
    pub(crate) fn ensm_state(&mut self) -> Result<u8, Error> {
        Ok(self.bus.read(0x017)? & 0x0F)
    }

    /// Move the state machine from FDD to ALERT (through the FDD flush
    /// state) and wait until it has arrived.
    pub(crate) fn enter_alert(&mut self) -> Result<(), Error> {
        self.write(0x014, 0x01)?;
        for _ in 0..2000 {
            if self.ensm_state()? == ENSM_ALERT {
                return Ok(());
            }
        }
        Err(Error::Rfic("ENSM did not reach ALERT state"))
    }

    /// Move the state machine from ALERT to FDD and wait until it has
    /// arrived, repeating the request if it was not taken.
    pub(crate) fn enter_fdd(&mut self) -> Result<(), Error> {
        for _ in 0..4 {
            self.write(0x014, 0x21)?;
            for _ in 0..500 {
                if self.ensm_state()? == ENSM_FDD {
                    return Ok(());
                }
            }
        }
        Err(Error::Rfic("ENSM did not reach FDD state"))
    }

    /// Run `f` in the ALERT state and return to the FDD state afterwards
    /// if that is where the state machine was.
    pub fn in_alert<T>(
        &mut self,
        f: impl FnOnce(&mut Self) -> Result<T, Error>,
    ) -> Result<T, Error> {
        let was_fdd = self.ensm_state()? != ENSM_ALERT;
        if was_fdd {
            if let Err(e) = self.enter_alert() {
                // Do not leave the chip parked between states.
                let _ = self.enter_fdd();
                return Err(e);
            }
        }
        let result = f(self);
        if was_fdd {
            let back = self.enter_fdd();
            let value = result?;
            back?;
            Ok(value)
        } else {
            result
        }
    }

    /// Read the product ID register (0x037). Bits 7:3 read `0b00001` on an
    /// AD9361; bits 2:0 carry the silicon revision.
    pub fn product_id(&mut self) -> Result<u8, Error> {
        self.bus.read(0x037)
    }

    /// Reset the chip and run the complete bring-up sequence: clocking,
    /// BBPLL at a 50 MS/s interface rate, digital interface, auxiliary
    /// converters, RF synthesizers at their default frequencies, gain
    /// tables, analog filters, ADC and all calibrations. On return the chip
    /// is in the FDD state with RX and TX enabled.
    pub fn initialize(&mut self) -> Result<(), Error> {
        self.regs = Shadow {
            vcodivs: 0x00,
            inputsel: 0x30,
            rxfilt: 0x00,
            txfilt: 0x00,
            bbpll: 0x02,
            bbftune_config: 0x1E,
            bbftune_mode: 0x1E,
        };
        self.rx_freq = DEFAULT_RX_FREQ;
        self.tx_freq = DEFAULT_TX_FREQ;
        self.req_rx_freq = 0.0;
        self.req_tx_freq = 0.0;
        self.baseband_bw = 0.0;
        self.req_clock_rate = 0.0;
        self.req_coreclk = 0.0;
        self.bbpll_freq = 0.0;
        self.adcclock_freq = 0.0;
        self.rx_bbf_tunediv = 0;
        self.curr_gain_table = 0;
        self.rx_gain = [0.0; 2];
        self.rx_gain_mode = [gain::GainMode::Manual; 2];
        self.tx_gain = [0.0; 2];
        self.rx_bb_lp_bw = 0.0;
        self.rx_analog_bw = 0.0;
        self.tx_analog_bw = 0.0;

        // Soft reset.
        self.write(0x000, 0x01)?;
        self.write(0x000, 0x00)?;
        self.delay_ms(20);

        // Confirm the register interface works before going further.
        let id = self.product_id()? & 0xF8;
        if id != 0x08 {
            return Err(Error::Rfic("product ID readback mismatch"));
        }

        self.write(0x3DF, 0x01)?;

        self.write(0x2A6, 0x0E)?; // master bias enable
        self.write(0x2A8, 0x0E)?; // bandgap trim

        // RF PLL reference = REFCLK * 2.
        self.write(0x2AB, 0x07)?;
        self.write(0x2AC, 0xFF)?;

        // Clock enables.
        match self.params.clocking {
            ClockingMode::XtalN => {
                self.write(0x009, 0x17)?;
            }
            ClockingMode::XtalP => {
                self.write(0x009, 0x07)?;
                self.write(0x292, 0x08)?;
                self.write(0x293, 0x80)?;
                self.write(0x294, 0x00)?;
                self.write(0x295, 0x14)?;
            }
        }
        self.delay_ms(20);

        // BBPLL and digital FIR filters at the bring-up rate.
        self.setup_rates(50e6)?;

        // Digital sample interface.
        match self.params.interface {
            DigitalInterface::Cmos => {
                self.write(0x010, 0xC8)?;
                self.write(0x011, 0x00)?;
                self.write(0x012, 0x02)?;
            }
            DigitalInterface::Lvds => {
                self.write(0x010, 0xCC)?;
                self.write(0x011, 0x00)?;
                self.write(0x012, 0x10)?;
                self.write(0x03C, 0x23)?;
                self.write(0x03D, 0xFF)?;
                self.write(0x03E, 0x0F)?;
            }
        }

        // Interface clock/data delays.
        let p = self.params;
        self.write(0x006, ((p.rx_clk_delay & 0xF) << 4) | (p.rx_data_delay & 0xF))?;
        self.write(0x007, ((p.tx_clk_delay & 0xF) << 4) | (p.tx_data_delay & 0xF))?;

        // Auxiliary DACs.
        for (addr, value) in [
            (0x018, 0x00),
            (0x019, 0x00),
            (0x01A, 0x00),
            (0x01B, 0x00),
            (0x023, 0xFF),
            (0x026, 0x00),
            (0x030, 0x00),
            (0x031, 0x00),
            (0x032, 0x00),
            (0x033, 0x00),
        ] {
            self.write(addr, value)?;
        }

        // LNA bypass polarity.
        self.write(0x022, 0x0A)?;

        // Temperature sensor and auxiliary ADC.
        for (addr, value) in [
            (0x00B, 0x00),
            (0x00C, 0x00),
            (0x00D, 0x00),
            (0x00F, 0x04),
            (0x01C, 0x10),
            (0x01D, 0x01),
        ] {
            self.write(addr, value)?;
        }

        // Control outputs.
        self.write(0x035, 0x01)?;
        self.write(0x036, 0xFF)?;

        // General-purpose outputs.
        for (addr, value) in [
            (0x03A, 0x27),
            (0x020, 0x00),
            (0x027, 0x03),
            (0x028, 0x00),
            (0x029, 0x00),
            (0x02A, 0x00),
            (0x02B, 0x00),
            (0x02C, 0x00),
            (0x02D, 0x00),
            (0x02E, 0x00),
            (0x02F, 0x00),
        ] {
            self.write(addr, value)?;
        }

        // Synthesizer LO power, VCO LDOs, calibration lengths, prescaler
        // bias.
        for (addr, value) in [
            (0x261, 0x00),
            (0x2A1, 0x00),
            (0x248, 0x0B),
            (0x288, 0x0B),
            (0x246, 0x02),
            (0x286, 0x02),
            (0x249, 0x8E),
            (0x289, 0x8E),
            (0x23B, 0x80),
            (0x27B, 0x80),
            (0x243, 0x0D),
            (0x283, 0x0D),
            (0x23D, 0x00),
            (0x27D, 0x00),
        ] {
            self.write(addr, value)?;
        }

        // From here on the order of operations is critical.
        self.enter_alert_for_cal()?;
        self.calibrate_synth_charge_pumps()?;

        let (rx, tx) = (self.rx_freq, self.tx_freq);
        self.tune_helper(Direction::Rx, rx)?;
        self.tune_helper(Direction::Tx, tx)?;

        self.program_mixer_gm_subtable()?;
        self.program_gain_table()?;
        self.setup_gain_control()?;

        let bw = self.baseband_bw;
        self.set_bw_filter(Direction::Rx, bw)?;
        self.set_bw_filter(Direction::Tx, bw)?;

        self.setup_adc()?;

        self.run_rx_calibrations()?;
        self.finish_cal_sequence()?;

        // Default TX attenuation words.
        self.write(0x073, 0x00)?;
        self.write(0x074, 0x00)?;
        self.write(0x075, 0x00)?;
        self.write(0x076, 0x00)?;

        // RSSI measurement setup.
        for (addr, value) in [
            (0x150, 0x0E),
            (0x151, 0x00),
            (0x152, 0xFF),
            (0x153, 0x00),
            (0x154, 0x00),
            (0x155, 0x00),
            (0x156, 0x00),
            (0x157, 0x00),
            (0x158, 0x0D),
            (0x15C, 0x67),
        ] {
            self.write(addr, value)?;
        }

        // Default chain selection; runs the TX quadrature calibration.
        self.set_active_chains(true, false, false, false)?;

        // Enter FDD: transmitters and receivers on.
        self.enter_fdd()?;

        // Attenuation updates are applied explicitly, not masked.
        self.write(0x077, 0x00)?;
        Ok(())
    }

    /// Move the state machine to ALERT with both synthesizers enabled, the
    /// state all calibrations are run from.
    fn enter_alert_for_cal(&mut self) -> Result<(), Error> {
        self.write(0x015, 0x04)?; // dual synth mode, synth enable control
        self.write(0x014, 0x05)?; // SPI control of TXNRX, to ALERT, TX on
        self.write(0x013, 0x01)?; // FDD mode
        self.delay_ms(1);
        Ok(())
    }

    /// Baseband DC, RF DC and RX quadrature calibrations followed by
    /// re-enabling the tracking loops.
    fn run_rx_calibrations(&mut self) -> Result<(), Error> {
        self.calibrate_baseband_dc_offset()?;
        self.calibrate_rf_dc_offset()?;
        self.calibrate_rx_quadrature()?;
        if self.dc_offset_tracking {
            self.configure_bb_dc_tracking()?;
        }
        if self.iq_balance_tracking {
            self.configure_rx_iq_tracking()?;
        }
        self.last_rx_cal_freq = self.rx_freq;
        self.last_tx_cal_freq = self.tx_freq;
        Ok(())
    }

    /// Restore the parallel-port configuration and FDD/dual-synth settings
    /// after a calibration pass.
    fn finish_cal_sequence(&mut self) -> Result<(), Error> {
        match self.params.interface {
            DigitalInterface::Cmos => self.write(0x012, 0x02)?,
            DigitalInterface::Lvds => self.write(0x012, 0x10)?,
        }
        self.write(0x013, 0x01)?;
        self.write(0x015, 0x04)?;
        Ok(())
    }

    /// Set the interface clock rate, i.e. the complex sample rate on the
    /// digital interface. Re-tunes the BBPLL, reprograms the decimation /
    /// interpolation chain and FIR filters, and repeats every calibration.
    /// Returns the rate actually achieved.
    pub fn set_clock_rate(&mut self, rate: f64) -> Result<f64, Error> {
        // An achieved rate read back and requested again can be a
        // fraction of a hertz outside the nominal limits.
        if !(MIN_CLOCK_RATE - 1.0..=MAX_CLOCK_RATE + 1.0).contains(&rate) {
            return Err(Error::InvalidArgument("clock rate out of range"));
        }
        // Within that slack, plan for the nominal limit.
        let rate = rate.clamp(MIN_CLOCK_RATE, MAX_CLOCK_RATE);
        if nearly_equal(rate, self.req_clock_rate) {
            return Ok(self.baseband_bw);
        }

        // The rate can only be changed from the SLEEP/WAIT state.
        let entry_state = self.ensm_state()?;
        match entry_state {
            ENSM_ALERT => {
                self.write(0x014, 0x21)?;
                self.delay_ms(5);
                self.write(0x014, 0x00)?;
            }
            ENSM_FDD => {
                self.write(0x014, 0x00)?;
            }
            _ => return Err(Error::Rfic("unexpected ENSM state before rate change")),
        }

        // All chains are enabled during calibration; remember the selection.
        let orig_tx_chains = self.regs.txfilt & 0xC0;
        let orig_rx_chains = self.regs.rxfilt & 0xC0;

        self.setup_rates(rate)?;

        self.enter_alert_for_cal()?;
        self.calibrate_synth_charge_pumps()?;

        let (rx, tx) = (self.rx_freq, self.tx_freq);
        self.tune_helper(Direction::Rx, rx)?;
        self.tune_helper(Direction::Tx, tx)?;

        self.program_mixer_gm_subtable()?;
        self.program_gain_table()?;
        self.setup_gain_control()?;
        self.reprogram_gains()?;

        let bw = self.baseband_bw;
        self.set_bw_filter(Direction::Rx, bw)?;
        self.set_bw_filter(Direction::Tx, bw)?;

        self.setup_adc()?;

        self.run_rx_calibrations()?;
        self.finish_cal_sequence()?;
        // The calibrations run under manual gain control; automatic modes
        // are selected again once they are done.
        self.reapply_gain_modes()?;

        if entry_state == ENSM_FDD {
            // Back to FDD with the original chain selection.
            self.regs.txfilt = (self.regs.txfilt & 0x3F) | orig_tx_chains;
            self.regs.rxfilt = (self.regs.rxfilt & 0x3F) | orig_rx_chains;
            self.write(0x002, self.regs.txfilt)?;
            self.write(0x003, self.regs.rxfilt)?;
            self.enter_fdd()?;
        }

        Ok(self.baseband_bw)
    }

    /// Current interface clock (sample) rate in Hz.
    pub fn clock_rate(&self) -> f64 {
        self.baseband_bw
    }

    /// Select which RX and TX chains are powered. Enabling any TX chain
    /// runs the TX quadrature calibration.
    pub fn set_active_chains(
        &mut self,
        tx1: bool,
        tx2: bool,
        rx1: bool,
        rx2: bool,
    ) -> Result<(), Error> {
        self.set_active_chains_with(tx1, tx2, rx1, rx2, true)
    }

    /// As [`set_active_chains`](Self::set_active_chains), with the TX
    /// quadrature calibration optional. Skipping it is appropriate when a
    /// transmit chain is powered only to carry digital loopback data.
    pub fn set_active_chains_with(
        &mut self,
        tx1: bool,
        tx2: bool,
        rx1: bool,
        rx2: bool,
        tx_calibration: bool,
    ) -> Result<(), Error> {
        self.regs.txfilt &= 0x3F;
        self.regs.rxfilt &= 0x3F;
        if tx1 {
            self.regs.txfilt |= 0x40;
        }
        if tx2 {
            self.regs.txfilt |= 0x80;
        }
        if rx1 {
            self.regs.rxfilt |= 0x40;
        }
        if rx2 {
            self.regs.rxfilt |= 0x80;
        }

        // Chains may only be switched in ALERT; leave FDD through the
        // flush state if needed.
        let mut state = self.ensm_state()?;
        let back_to_fdd = state == ENSM_FDD;
        if back_to_fdd {
            self.write(0x014, 0x01)?;
        }
        let mut polls = 0u32;
        while state == ENSM_FDD || state == ENSM_FDD_FLUSH {
            if polls > 10_000 {
                return Err(Error::Rfic("ENSM did not leave FDD state"));
            }
            polls += 1;
            state = self.ensm_state()?;
        }

        self.write(0x002, self.regs.txfilt)?;
        self.write(0x003, self.regs.rxfilt)?;

        if (tx1 || tx2) && tx_calibration {
            self.calibrate_tx_quadrature()?;
        }

        if back_to_fdd {
            self.enter_fdd()?;
        }
        Ok(())
    }

    /// Select 1R1T or 2R2T timing on the digital sample interface.
    pub fn set_timing_mode(&mut self, mode: TimingMode) -> Result<(), Error> {
        match (self.params.interface, mode) {
            (_, TimingMode::OneRxOneTx) => self.write(0x010, 0xC8),
            (DigitalInterface::Lvds, TimingMode::TwoRxTwoTx) => self.write(0x010, 0xCC),
            (DigitalInterface::Cmos, TimingMode::TwoRxTwoTx) => Err(Error::InvalidArgument(
                "2R2T timing is not available on a CMOS interface",
            )),
        }
    }

    /// Tune the RX or TX LO. Reprograms the gain table when the band
    /// changes and re-runs calibrations when the LO moved more than
    /// [`CAL_VALID_WINDOW`] from the last calibration point. Returns the
    /// LO frequency actually achieved.
    pub fn tune(&mut self, direction: Direction, freq: f64) -> Result<f64, Error> {
        if !(MIN_FREQ..=MAX_FREQ).contains(&freq) {
            return Err(Error::InvalidArgument("LO frequency out of range"));
        }
        let last_cal_freq = match direction {
            Direction::Rx => {
                if nearly_equal(freq, self.req_rx_freq) {
                    return Ok(self.rx_freq);
                }
                self.last_rx_cal_freq
            }
            Direction::Tx => {
                if nearly_equal(freq, self.req_tx_freq) {
                    return Ok(self.tx_freq);
                }
                self.last_tx_cal_freq
            }
        };

        // Tuning happens in ALERT; return to FDD afterwards if we left it.
        self.in_alert(|dev| dev.tune_in_alert(direction, freq, last_cal_freq))
    }

    fn tune_in_alert(
        &mut self,
        direction: Direction,
        freq: f64,
        last_cal_freq: f64,
    ) -> Result<f64, Error> {
        let tuned = self.tune_helper(direction, freq)?;

        if direction == Direction::Rx {
            self.program_gain_table()?;
        }
        self.reprogram_gains()?;

        if (last_cal_freq - tuned).abs() > CAL_VALID_WINDOW {
            match direction {
                Direction::Rx => {
                    // Both RX chains must be on while calibrating.
                    let orig_rxfilt = self.regs.rxfilt;
                    self.write(0x003, orig_rxfilt | 0xC0)?;
                    let result = self.recalibrate_rx_after_tune();
                    let restore = self.write(0x003, orig_rxfilt);
                    result?;
                    restore?;
                    self.last_rx_cal_freq = tuned;
                }
                Direction::Tx => {
                    self.calibrate_tx_quadrature()?;
                    self.last_tx_cal_freq = tuned;
                }
            }
            if self.iq_balance_tracking {
                self.configure_rx_iq_tracking()?;
            }
        }
        Ok(tuned)
    }

    fn recalibrate_rx_after_tune(&mut self) -> Result<(), Error> {
        self.calibrate_rf_dc_offset()?;
        if !self.iq_balance_tracking {
            self.calibrate_rx_quadrature()?;
        }
        if self.dc_offset_tracking {
            self.configure_bb_dc_tracking()?;
        }
        Ok(())
    }

    /// LO frequency currently programmed for `direction`, in Hz.
    pub fn frequency(&self, direction: Direction) -> f64 {
        match direction {
            Direction::Rx => self.rx_freq,
            Direction::Tx => self.tx_freq,
        }
    }

    /// Enable or disable the digital data-port loopback (TX samples are
    /// returned on the RX port inside the chip).
    pub fn set_data_port_loopback(&mut self, enabled: bool) -> Result<(), Error> {
        self.write(0x3F5, u8::from(enabled))
    }

    /// Enable or disable the continuous baseband DC offset tracking loop.
    pub fn set_dc_offset_tracking(&mut self, enabled: bool) -> Result<(), Error> {
        self.dc_offset_tracking = enabled;
        self.configure_bb_dc_tracking()
    }

    /// Enable or disable the continuous RX quadrature tracking loop. This
    /// only switches the loop; it does not run the single-shot quadrature
    /// calibration (see [`calibrate_rx_quadrature`](Self::calibrate_rx_quadrature)).
    pub fn set_iq_balance_tracking(&mut self, enabled: bool) -> Result<(), Error> {
        self.iq_balance_tracking = enabled;
        self.configure_rx_iq_tracking()
    }
}

#[cfg(test)]
mod tests {
    use super::spi::mock::{MockBus, Op};
    use super::*;

    pub(crate) fn b200_params() -> BoardParams {
        BoardParams {
            clocking: ClockingMode::XtalN,
            interface: DigitalInterface::Cmos,
            rx_clk_delay: 0,
            rx_data_delay: 0xF,
            tx_clk_delay: 0,
            tx_data_delay: 0xF,
            rx_band_edge0: 2.2e9,
            rx_band_edge1: 4.0e9,
            tx_band_edge0: 2.5e9,
        }
    }

    pub(crate) fn dev() -> Ad9361<MockBus> {
        Ad9361::new(MockBus::healthy(), b200_params())
    }

    #[test]
    fn initialize_starts_with_reset_id_check_and_clock_enable() {
        let mut d = dev();
        d.initialize().unwrap();
        let ops = &d.bus.ops;
        // Reference prologue: soft reset, 20 ms, ID read, bias, RFPLL
        // reference scaling, clock enable (XTALN), 20 ms, then BBPLL setup.
        let expected = [
            Op::Write(0x000, 0x01),
            Op::Write(0x000, 0x00),
            Op::Delay(Duration::from_millis(20)),
            Op::Read(0x037),
            Op::Write(0x3DF, 0x01),
            Op::Write(0x2A6, 0x0E),
            Op::Write(0x2A8, 0x0E),
            Op::Write(0x2AB, 0x07),
            Op::Write(0x2AC, 0xFF),
            Op::Write(0x009, 0x17),
            Op::Delay(Duration::from_millis(20)),
            Op::Write(0x045, 0x00),
        ];
        assert_eq!(&ops[..expected.len()], &expected);
    }

    #[test]
    fn initialize_ends_in_fdd() {
        let mut d = dev();
        d.initialize().unwrap();
        let w = d.bus.writes();
        // Epilogue: ... chain select, TX quad cal restores 0x004, FDD,
        // attenuation update mask cleared.
        assert_eq!(&w[w.len() - 2..], &[(0x014, 0x21), (0x077, 0x00)]);
        assert_eq!(d.regs.txfilt & 0xC0, 0x40);
        assert_eq!(d.regs.rxfilt & 0xC0, 0x00);
        assert_eq!(d.clock_rate(), 50e6);
        assert_eq!(d.frequency(Direction::Rx), 800e6);
        assert_eq!(d.frequency(Direction::Tx), 850e6);
    }

    #[test]
    fn initialize_rejects_wrong_product_id() {
        let mut d = dev();
        d.bus.sticky.insert(0x037, 0x00);
        assert!(matches!(d.initialize(), Err(Error::Rfic(_))));
        // Nothing beyond reset may be written to an unidentified device.
        assert_eq!(d.bus.writes(), vec![(0x000, 0x01), (0x000, 0x00)]);
    }

    #[test]
    fn initialize_interface_block_cmos() {
        let mut d = dev();
        d.initialize().unwrap();
        let w = d.bus.writes();
        let pos = w.iter().position(|&x| x == (0x010, 0xC8)).unwrap();
        assert_eq!(
            &w[pos..pos + 5],
            &[
                (0x010, 0xC8),
                (0x011, 0x00),
                (0x012, 0x02),
                (0x006, 0x0F),
                (0x007, 0x0F)
            ]
        );
    }

    #[test]
    fn initialize_interface_block_lvds_xtalp() {
        let mut p = b200_params();
        p.clocking = ClockingMode::XtalP;
        p.interface = DigitalInterface::Lvds;
        p.rx_clk_delay = 0;
        p.rx_data_delay = 0xF;
        p.tx_clk_delay = 0;
        p.tx_data_delay = 0xF;
        let mut d = Ad9361::new(MockBus::healthy(), p);
        d.initialize().unwrap();
        let w = d.bus.writes();
        let pos = w.iter().position(|&x| x == (0x009, 0x07)).unwrap();
        assert_eq!(
            &w[pos..pos + 5],
            &[
                (0x009, 0x07),
                (0x292, 0x08),
                (0x293, 0x80),
                (0x294, 0x00),
                (0x295, 0x14)
            ]
        );
        let pos = w.iter().position(|&x| x == (0x010, 0xCC)).unwrap();
        assert_eq!(
            &w[pos..pos + 6],
            &[
                (0x010, 0xCC),
                (0x011, 0x00),
                (0x012, 0x10),
                (0x03C, 0x23),
                (0x03D, 0xFF),
                (0x03E, 0x0F)
            ]
        );
    }

    #[test]
    fn tune_within_cal_window_skips_calibration() {
        let mut d = dev();
        d.initialize().unwrap();
        d.bus.sticky.insert(0x017, 0x0A); // FDD
        d.bus.clear();
        let f = d.tune(Direction::Rx, 850e6).unwrap();
        assert!((f - 850e6).abs() < 10.0);
        let w = d.bus.writes();
        // Leaves FDD first, returns to it last, never starts a calibration.
        assert_eq!(w.first(), Some(&(0x014, 0x01)));
        assert_eq!(w.last(), Some(&(0x014, 0x21)));
        assert!(!w.iter().any(|&(a, _)| a == 0x016));
    }

    #[test]
    fn tune_outside_cal_window_runs_rf_dc_cal_with_both_chains() {
        let mut d = dev();
        d.initialize().unwrap();
        d.bus.clear();
        d.tune(Direction::Rx, 2.4e9).unwrap();
        let w = d.bus.writes();
        let on = w.iter().position(|&x| x == (0x003, d.regs.rxfilt | 0xC0));
        let cal = w.iter().position(|&x| x == (0x016, 0x02));
        let off = w.iter().rposition(|&x| x == (0x003, d.regs.rxfilt));
        assert!(on.unwrap() < cal.unwrap() && cal.unwrap() < off.unwrap());
        // The device was in FDD: the sequence starts by requesting ALERT,
        // and ends by re-enabling RX IQ tracking and returning to FDD.
        assert_eq!(w.first(), Some(&(0x014, 0x01)));
        assert_eq!(&w[w.len() - 2..], &[(0x169, 0xCF), (0x014, 0x21)]);
    }

    #[test]
    fn tune_waits_for_state_transitions() {
        let mut d = dev();
        d.initialize().unwrap();
        // The state machine lingers in FDD flush (0xB) before reaching
        // ALERT, and needs a moment to come back to FDD.
        d.bus.model_ensm = false;
        d.bus.sticky.remove(&0x017);
        d.bus
            .queued
            .insert(0x017, vec![0x0A, 0x0B, 0x0B, 0x05, 0x05, 0x0A]);
        d.bus.clear();
        d.tune(Direction::Rx, 850e6).unwrap();
        let ops = &d.bus.ops;
        // State read, ALERT request, then polling until ALERT is reported
        // before any synthesizer register is touched.
        assert_eq!(
            &ops[..6],
            &[
                Op::Read(0x017),
                Op::Write(0x014, 0x01),
                Op::Read(0x017),
                Op::Read(0x017),
                Op::Read(0x017),
                Op::Write(0x004, 0x70), // RX port C, TX port B
            ]
        );
        // FDD request, then polling until FDD is reported.
        let n = ops.len();
        assert_eq!(
            &ops[n - 3..],
            &[Op::Write(0x014, 0x21), Op::Read(0x017), Op::Read(0x017)]
        );
    }

    #[test]
    fn tune_reports_a_stuck_state_machine() {
        let mut d = dev();
        d.initialize().unwrap();
        d.bus.model_ensm = false;
        d.bus.sticky.insert(0x017, 0x0B);
        assert!(matches!(
            d.tune(Direction::Rx, 850e6),
            Err(Error::Rfic("ENSM did not reach ALERT state"))
        ));
    }

    #[test]
    fn tune_same_frequency_is_a_no_op() {
        let mut d = dev();
        d.initialize().unwrap();
        d.tune(Direction::Tx, 915e6).unwrap();
        d.bus.clear();
        d.tune(Direction::Tx, 915e6).unwrap();
        assert!(d.bus.ops.is_empty());
    }

    #[test]
    fn set_clock_rate_from_fdd_restores_chains() {
        let mut d = dev();
        d.initialize().unwrap();
        d.set_active_chains(true, false, true, false).unwrap();
        // The state machine reports FDD on entry and ALERT once the rate
        // change has moved it there.
        d.bus.queued.insert(0x017, vec![0x0A]);
        d.bus.clear();
        let rate = d.set_clock_rate(10e6).unwrap();
        assert_eq!(rate, 10e6);
        let w = d.bus.writes();
        assert_eq!(w[0], (0x014, 0x00));
        // 10 MS/s: all half-bands on, FIR x2, both chains enabled for cal.
        let n = w.len();
        assert_eq!(
            &w[n - 3..],
            &[(0x002, 0x5E), (0x003, 0x5E), (0x014, 0x21)]
        );
    }

    #[test]
    fn chain_enable_without_tx_calibration() {
        let mut d = dev();
        d.initialize().unwrap();
        d.bus.clear();
        d.set_active_chains_with(true, true, true, true, false).unwrap();
        let w = d.bus.writes();
        // Leave FDD, set both chain enables in each direction, return to
        // FDD; no calibration is started.
        assert_eq!(w.first(), Some(&(0x014, 0x01)));
        assert!(w.contains(&(0x002, 0xE2)) && w.contains(&(0x003, 0xE6)));
        assert!(!w.iter().any(|&(a, _)| a == 0x016));
        assert_eq!(w.last(), Some(&(0x014, 0x21)));
        // With calibration requested it does run.
        d.bus.clear();
        d.set_active_chains(true, true, true, true).unwrap();
        assert!(d.bus.writes().contains(&(0x016, 0x10)));
    }

    #[test]
    fn timing_mode() {
        let mut d = dev();
        d.set_timing_mode(TimingMode::OneRxOneTx).unwrap();
        assert!(d.set_timing_mode(TimingMode::TwoRxTwoTx).is_err());
        assert_eq!(d.bus.writes(), vec![(0x010, 0xC8)]);
    }
}
