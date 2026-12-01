//! Sample-rate dependent configuration: digital decimation/interpolation
//! chain, programmable FIR filters, analog low-pass filters and ADC setup.
//!
//! The receive path is ADC → HB3/DEC3 → HB2 → HB1 → programmable FIR →
//! interface; the transmit path mirrors it. For each interface rate a
//! fixed combination of stages is enabled so that the ADC clock stays in
//! the range the BBPLL can generate. The analog baseband filters (RX BBF
//! and TIA, TX BBF and secondary filter) are tuned from the BBPLL to a
//! corner frequency derived from the requested RF bandwidth.

use super::tables::*;
use super::{Ad9361, Direction, RegisterBus, MAX_BW, MIN_BW};
use crate::Error;
use std::f64::consts::{LN_2, PI};

/// Digital filter-chain selection for one interface rate.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct RatePlan {
    /// Register 0x003 value (RX enables, DEC3/HB3, HB2, HB1, FIR), both
    /// chains enabled.
    pub rxfilt: u8,
    /// Register 0x002 value (TX enables, INT3/HB3, HB2, HB1, FIR), both
    /// chains enabled.
    pub txfilt: u8,
    /// Ratio of ADC clock to interface rate.
    pub divfactor: u32,
    /// TX FIR interpolation factor.
    pub tfir_factor: u32,
    /// RX FIR decimation factor.
    pub rfir_factor: u32,
}

/// Select the filter chain for an interface rate in Hz.
pub fn rate_plan(rate: f64) -> Result<RatePlan, Error> {
    let (rxfilt, txfilt, divfactor, fir) = if rate < 0.33e6 {
        (0b1110_1111, 0b1110_1111, 48, 4) // x3, x2, x2, FIR x4
    } else if rate < 0.66e6 {
        (0b1101_1111, 0b1101_1111, 32, 4) // x2, x2, x2, FIR x4
    } else if rate <= 20e6 {
        (0b1101_1110, 0b1101_1110, 16, 2) // x2, x2, x2, FIR x2
    } else if rate < 23e6 {
        (0b1110_1110, 0b1110_0110, 24, 2)
    } else if rate < 41e6 {
        (0b1101_1110, 0b1100_1110, 16, 2)
    } else if rate <= 58e6 {
        (0b1110_0110, 0b1110_0010, 12, 2)
    } else if rate <= 61.44e6 {
        (0b1100_1110, 0b1101_0010, 8, 2)
    } else {
        return Err(Error::InvalidArgument("interface rate above 61.44 MS/s"));
    };
    Ok(RatePlan {
        rxfilt,
        txfilt,
        divfactor,
        tfir_factor: fir,
        rfir_factor: fir,
    })
}

/// Largest supported FIR length (a multiple of 16 from the set the
/// coefficient tables cover) not exceeding `max_taps`.
pub fn fir_tap_count(max_taps: usize) -> usize {
    const LENGTHS: [usize; 8] = [16, 32, 48, 64, 80, 96, 112, 128];
    for i in 1..LENGTHS.len() {
        if max_taps < LENGTHS[i] {
            return LENGTHS[i - 1];
        }
    }
    128
}

fn fir_coefficients(num_taps: usize, factor: u32) -> Result<&'static [i16], Error> {
    let by4 = factor == 4;
    Ok(match num_taps {
        128 if by4 => &FIR_128_X4_COEFFS,
        128 => &HB127_COEFFS,
        96 if by4 => &FIR_96_X4_COEFFS,
        96 => &HB95_COEFFS,
        64 if by4 => &FIR_64_X4_COEFFS,
        64 => &HB63_COEFFS,
        48 if by4 => &FIR_48_X4_COEFFS,
        48 => &HB47_COEFFS,
        _ => return Err(Error::Rfic("unsupported FIR tap count")),
    })
}

/// Clamp a one-sided baseband bandwidth to `[lo, hi]`.
fn clamp_bbbw(bbbw: f64, lo: f64, hi: f64) -> f64 {
    bbbw.clamp(lo, hi)
}

impl<B: RegisterBus> Ad9361<B> {
    /// Load a coefficient set into the RX or TX programmable FIR for both
    /// chains, using the indirect coefficient-write procedure.
    pub(crate) fn program_fir_filter(
        &mut self,
        direction: Direction,
        coeffs: &[i16],
    ) -> Result<(), Error> {
        let num_taps = coeffs.len();
        let base: u16 = match direction {
            Direction::Rx => 0x0F0,
            Direction::Tx => 0x060,
        };
        let reg_numtaps = ((((num_taps / 16) - 1) & 0x07) << 5) as u8;
        let reg_chain = 0x03 << 3; // both chains

        // Start the filter clock.
        self.write(base + 5, reg_numtaps | reg_chain | 0x02)?;
        self.delay_ms(1);

        // Zero the unused taps so no stale data remains.
        for addr in num_taps..128 {
            self.write(base, addr as u8)?;
            self.write(base + 1, 0x00)?;
            self.write(base + 2, 0x00)?;
            self.write(base + 5, reg_numtaps | reg_chain | 0x02 | 0x04)?;
            self.write(base + 4, 0x00)?;
            self.write(base + 4, 0x00)?;
        }

        for (addr, c) in coeffs.iter().enumerate() {
            let c = *c as u16;
            self.write(base, addr as u8)?;
            self.write(base + 1, (c & 0xFF) as u8)?;
            self.write(base + 2, (c >> 8) as u8)?;
            self.write(base + 5, reg_numtaps | reg_chain | 0x02 | 0x04)?;
            self.write(base + 4, 0x00)?;
            self.write(base + 4, 0x00)?;
        }

        // Clear the write bit with the clock still running, then stop the
        // clock.
        self.write(base + 5, reg_numtaps | reg_chain | 0x02)?;
        self.write(base + 5, reg_numtaps | reg_chain)?;
        if direction == Direction::Rx {
            // -6 dB RX FIR gain to avoid digital overflow in the filter.
            self.write(base + 6, 0x02)?;
        }
        Ok(())
    }

    /// Configure the digital rate chain for an interface rate: select the
    /// half-band stages, tune the BBPLL, pick the DAC clock divider and
    /// load both FIR filters. Enables all four chains (the caller restores
    /// the selection after calibration). Returns the achieved rate.
    pub(crate) fn setup_rates(&mut self, rate: f64) -> Result<f64, Error> {
        self.req_clock_rate = rate;
        let plan = rate_plan(rate)?;
        self.regs.rxfilt = plan.rxfilt;
        self.regs.txfilt = plan.txfilt;
        self.tfir_factor = plan.tfir_factor;
        self.rfir_factor = plan.rfir_factor;

        let adcclk = self.tune_bbvco(rate * f64::from(plan.divfactor))?;
        let mut dacclk = adcclk;

        // Keep the DAC clock at or below 336 MHz by halving it if needed.
        if adcclk > 336e6 {
            self.regs.bbpll |= 0x08;
            dacclk = adcclk / 2.0;
        } else {
            self.regs.bbpll &= 0xF7;
        }

        self.write(0x002, self.regs.txfilt)?;
        self.write(0x003, self.regs.rxfilt)?;
        self.write(0x004, self.regs.inputsel)?;
        self.write(0x00A, self.regs.bbpll)?;

        self.baseband_bw = adcclk / f64::from(plan.divfactor);

        // The FIR computes 16 taps per clock cycle, so the usable length is
        // 16 * (converter clock / interface rate), capped at 128 (64 for a
        // TX FIR without interpolation).
        let tx_cap = if self.tfir_factor == 1 { 64 } else { 128 };
        let max_tx_taps = (16 * ((dacclk / rate) + 0.5) as usize).min(128).min(tx_cap);
        let max_rx_taps = (16 * ((adcclk / rate) + 0.5) as usize).min(128);

        let tx_coeffs = fir_coefficients(fir_tap_count(max_tx_taps), self.tfir_factor)?;
        let rx_coeffs = fir_coefficients(fir_tap_count(max_rx_taps), self.rfir_factor)?;
        self.program_fir_filter(Direction::Tx, tx_coeffs)?;
        self.program_fir_filter(Direction::Rx, rx_coeffs)?;

        Ok(self.baseband_bw)
    }

    /// One-sided baseband bandwidth for an RF bandwidth request, limited to
    /// half the current sample rate.
    fn requested_bbbw(&self, rf_bw: f64) -> f64 {
        let bbbw = rf_bw / 2.0;
        if bbbw > self.baseband_bw / 2.0 {
            tracing::debug!(
                "requested bandwidth exceeds sample rate, limiting to {} Hz",
                self.baseband_bw
            );
            self.baseband_bw / 2.0
        } else {
            bbbw
        }
    }

    /// Tune the RX analog baseband filter. The filter corner is calibrated
    /// to 1.4x the baseband bandwidth. Returns the baseband bandwidth used.
    pub(crate) fn calibrate_baseband_rx_analog_filter(&mut self, rf_bw: f64) -> Result<f64, Error> {
        // Filter corner range 0.2–39.2 MHz -> bandwidth 0.143–28 MHz.
        let bbbw = clamp_bbbw(self.requested_bbbw(rf_bw), 0.143e6, 28e6);

        let rxtune_clk = (1.4 * bbbw * 2.0 * PI) / LN_2;
        self.rx_bbf_tunediv = ((self.bbpll_freq / rxtune_clk).ceil() as u16).min(511);
        self.regs.bbftune_config =
            (self.regs.bbftune_config & 0xFE) | ((self.rx_bbf_tunediv >> 8) & 0x0001) as u8;

        let bbbw_mhz = bbbw / 1e6;
        let temp = ((bbbw_mhz - bbbw_mhz.floor()) * 1000.0) / 7.8125;
        let bbbw_khz = ((temp + 0.5).floor() as u8).min(127);

        // Corner frequency and tune divider.
        self.write(0x1FB, bbbw_mhz as u8)?;
        self.write(0x1FC, bbbw_khz)?;
        self.write(0x1F8, (self.rx_bbf_tunediv & 0x00FF) as u8)?;
        self.write(0x1F9, self.regs.bbftune_config)?;

        // RX mixer voltage settings.
        self.write(0x1D5, 0x3F)?;
        self.write(0x1C0, 0x03)?;

        // Enable the RX1 and RX2 filter tuners.
        self.write(0x1E2, 0x02)?;
        self.write(0x1E3, 0x02)?;

        self.write(0x016, 0x80)?;
        self.poll(0x016, 0x80, false, 100, 1, "RX baseband filter calibration failed")?;

        // Disable the tuners again.
        self.write(0x1E2, 0x03)?;
        self.write(0x1E3, 0x03)?;

        Ok(bbbw)
    }

    /// Tune the TX analog baseband filter. The filter corner is calibrated
    /// to 1.6x the baseband bandwidth. Returns the baseband bandwidth used.
    pub(crate) fn calibrate_baseband_tx_analog_filter(&mut self, rf_bw: f64) -> Result<f64, Error> {
        // Filter corner range 0.625–32 MHz -> bandwidth 0.391–20 MHz.
        let bbbw = clamp_bbbw(self.requested_bbbw(rf_bw), 0.391e6, 20e6);

        let txtune_clk = (1.6 * bbbw * 2.0 * PI) / LN_2;
        let txbbfdiv = ((self.bbpll_freq / txtune_clk).ceil() as u16).min(511);
        self.regs.bbftune_mode =
            (self.regs.bbftune_mode & 0xFE) | ((txbbfdiv >> 8) & 0x0001) as u8;

        self.write(0x0D6, (txbbfdiv & 0x00FF) as u8)?;
        self.write(0x0D7, self.regs.bbftune_mode)?;

        // Enable the filter tuner.
        self.write(0x0CA, 0x22)?;

        self.write(0x016, 0x40)?;
        self.poll(0x016, 0x40, false, 100, 1, "TX baseband filter calibration failed")?;

        // Disable the filter tuner.
        self.write(0x0CA, 0x26)?;

        Ok(bbbw)
    }

    /// Set the TX secondary (post-BBF) filter, a single-pole RC with its
    /// corner at 5x the baseband bandwidth. Returns the baseband bandwidth
    /// used.
    pub(crate) fn calibrate_secondary_tx_filter(&mut self, rf_bw: f64) -> Result<f64, Error> {
        // Filter corner range 2.7–100 MHz -> bandwidth 0.54–20 MHz.
        let bbbw = clamp_bbbw(self.requested_bbbw(rf_bw), 0.54e6, 20e6);
        let bbbw_mhz = bbbw / 1e6;

        let corner_freq = 5.0 * bbbw_mhz * 2.0 * PI;

        // Find the resistor (100/200/400/800 ohm) that brings the capacitor
        // code into range.
        let mut res = 100i32;
        let mut cap = 0i32;
        for _ in 0..=3 {
            cap = (0.5 + ((1.0 / ((corner_freq * f64::from(res)) * 1e6)) * 1e12)).floor() as i32
                - 12;
            if cap <= 63 {
                break;
            }
            res *= 2;
        }
        let cap = cap.min(63);

        let reg0d0 = if bbbw_mhz * 2.0 <= 9.0 {
            0x59
        } else if bbbw_mhz * 2.0 <= 24.0 {
            0x56
        } else {
            0x57
        };

        let reg0d1 = match res {
            100 => 0x0C,
            200 => 0x04,
            400 => 0x03,
            800 => 0x01,
            _ => 0x0C,
        };

        self.write(0x0D2, cap as u8)?;
        self.write(0x0D1, reg0d1)?;
        self.write(0x0D0, reg0d0)?;

        Ok(bbbw)
    }

    /// Set the RX transimpedance amplifier feedback for the bandwidth. The
    /// TIA corner sits at 2.5x the baseband bandwidth; values are derived
    /// from the calibrated RX BBF component codes. Returns the baseband
    /// bandwidth used.
    pub(crate) fn calibrate_rx_tias(&mut self, rf_bw: f64) -> Result<f64, Error> {
        let reg1eb = self.read(0x1EB)? & 0x3F;
        let reg1ec = self.read(0x1EC)? & 0x7F;
        let reg1e6 = self.read(0x1E6)? & 0x07;

        // TIA corner range 1–70 MHz -> bandwidth 0.4–28 MHz.
        let bbbw = clamp_bbbw(self.requested_bbbw(rf_bw), 0.40e6, 28e6);
        let ceil_bbbw_mhz = (bbbw / 1e6).ceil();

        let cbbf = i32::from(reg1eb) * 160 + i32::from(reg1ec) * 10 + 140;
        let r2346 = 18300 * i32::from(reg1e6);
        let ctia_ff = (f64::from(cbbf) * f64::from(r2346) * 0.56) / 3500.0;

        let reg1db = if ceil_bbbw_mhz <= 3.0 {
            0xE0
        } else if ceil_bbbw_mhz <= 10.0 {
            0x60
        } else {
            0x20
        };

        let (reg1dc, reg1dd) = if ctia_ff > 2920.0 {
            let temp = ((0.5 + ((ctia_ff - 400.0) / 320.0)).floor() as u8).min(127);
            (0x40u8, temp)
        } else {
            let temp = ((0.5 + ((ctia_ff - 400.0) / 40.0)).floor() + 64.0) as u8;
            (temp, 0u8)
        };

        self.write(0x1DB, reg1db)?;
        self.write(0x1DD, reg1dd)?;
        self.write(0x1DF, reg1dd)?;
        self.write(0x1DC, reg1dc)?;
        self.write(0x1DE, reg1dc)?;

        Ok(bbbw)
    }

    /// Set the analog filter bandwidth for one direction. `rf_bw` is the
    /// two-sided RF bandwidth in Hz; it is limited to the supported range
    /// and to the current sample rate. Returns the RF bandwidth applied.
    pub fn set_bw_filter(&mut self, direction: Direction, rf_bw: f64) -> Result<f64, Error> {
        let clipped = rf_bw.clamp(MIN_BW, MAX_BW);
        match direction {
            Direction::Rx => {
                self.rx_bb_lp_bw = self.calibrate_baseband_rx_analog_filter(clipped)?;
                self.calibrate_rx_tias(clipped)?;
                self.rx_analog_bw = clipped;
            }
            Direction::Tx => {
                self.calibrate_baseband_tx_analog_filter(clipped)?;
                self.calibrate_secondary_tx_filter(clipped)?;
                self.tx_analog_bw = clipped;
            }
        }
        Ok(clipped)
    }

    /// RF bandwidth last applied to the analog filters of `direction`.
    pub fn bandwidth(&self, direction: Direction) -> f64 {
        match direction {
            Direction::Rx => self.rx_analog_bw,
            Direction::Tx => self.tx_analog_bw,
        }
    }

    /// Program the 40 ADC configuration registers (0x200–0x227). The
    /// values depend on the ADC clock and on the calibrated RX BBF
    /// component codes, and several depend on each other, so the order of
    /// computation matters.
    pub(crate) fn setup_adc(&mut self) -> Result<(), Error> {
        let bbbw_mhz = ((((self.bbpll_freq / 1e6) / f64::from(self.rx_bbf_tunediv)) * LN_2)
            / (1.4 * 2.0 * PI))
            .clamp(0.20, 28.0);

        let rxbbf_c3_msb = f64::from(self.read(0x1EB)? & 0x3F);
        let rxbbf_c3_lsb = f64::from(self.read(0x1EC)? & 0x7F);
        let rxbbf_r2346 = f64::from(self.read(0x1E6)? & 0x07);

        let fsadc = self.adcclock_freq / 1e6;

        // RC time constant of the baseband filter at this bandwidth.
        let mut denom = (1.4 * 2.0 * PI)
            * (18300.0 * rxbbf_r2346)
            * ((160e-15 * rxbbf_c3_msb) + (10e-15 * rxbbf_c3_lsb) + 140e-15)
            * (bbbw_mhz * 1e6);
        if bbbw_mhz >= 18.0 {
            denom *= 1.0 + (0.01 * (bbbw_mhz - 18.0));
        }
        let rc_timeconst = 1.0 / denom;

        let scale_res = (1.0 / rc_timeconst).sqrt();
        let scale_cap = (1.0 / rc_timeconst).sqrt();

        let scale_snr = if self.adcclock_freq < 80e6 { 1.0 } else { 1.584893192 };
        let maxsnr = 4.0f64;

        let sqrt_term = (maxsnr * fsadc / 640.0).sqrt().min(1.0);
        let snr_term = 0.98 + (0.02 * ((640.0 / fsadc) / maxsnr).max(1.0));
        // Results are saturated to the register width.
        let u8f = |x: f64| x.floor() as u8;

        let mut data = [0u8; 40];
        data[3] = 0x24;
        data[4] = 0x24;
        data[7] = u8f(-0.5 + (80.0 * scale_snr * scale_res * sqrt_term)).min(124);
        let data007 = f64::from(data[7]);
        data[8] = u8f(0.5 + ((20.0 * (640.0 / fsadc) * (data007 / 80.0)) / (scale_res * scale_cap)));
        data[10] = u8f(-0.5 + (77.0 * scale_res * sqrt_term)).min(127);
        let data010 = f64::from(data[10]);
        data[9] = u8f(0.8 * data010).min(127);
        data[11] = u8f(0.5 + (20.0 * (640.0 / fsadc) * ((data010 / 77.0) / (scale_res * scale_cap))));
        data[12] = u8f(-0.5 + (80.0 * scale_res * sqrt_term)).min(127);
        let data012 = f64::from(data[12]);
        data[13] = u8f(-1.5 + (20.0 * (640.0 / fsadc) * ((data012 / 80.0) / (scale_res * scale_cap))));
        data[14] = (21u32 * u32::from(u8f(0.1 * 640.0 / fsadc))) as u8;
        data[15] = ((1.025 * data007) as u8).min(127);
        let data015 = f64::from(data[15]);
        data[16] = u8f(data015 * snr_term).min(127);
        data[17] = data[15];
        data[18] = ((0.975 * data010) as u8).min(127);
        let data018 = f64::from(data[18]);
        data[19] = u8f(data018 * snr_term).min(127);
        data[20] = data[18];
        data[21] = ((0.975 * data012) as u8).min(127);
        let data021 = f64::from(data[21]);
        data[22] = u8f(data021 * snr_term).min(127);
        data[23] = data[21];
        data[24] = 0x2E;
        let lin = 63.0 * (fsadc / 640.0);
        let lin_comp = lin * (0.92 + (0.08 * (640.0 / fsadc)));
        let root32 = 32.0 * (fsadc / 640.0).sqrt();
        data[25] = u8f(128.0 + lin.min(63.0));
        data[26] = u8f(lin_comp.min(63.0));
        data[27] = u8f(root32.min(63.0));
        data[28] = u8f(128.0 + lin.min(63.0));
        data[29] = u8f(lin_comp.min(63.0));
        data[30] = u8f(root32.min(63.0));
        data[31] = u8f(128.0 + lin.min(63.0));
        data[32] = u8f(lin_comp.min(63.0));
        data[33] = u8f((63.0 * (fsadc / 640.0).sqrt()).min(63.0));
        data[34] = u8f(64.0 * (fsadc / 640.0).sqrt()).min(127);
        data[35] = 0x40;
        data[36] = 0x40;
        data[37] = 0x2C;
        data[38] = 0x00;
        data[39] = 0x00;

        for (i, value) in data.iter().enumerate() {
            self.write(0x200 + i as u16, *value)?;
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::super::spi::mock::Op;
    use super::super::tests::dev;
    use super::*;
    use std::time::Duration;

    #[test]
    fn rate_plan_table() {
        // (rate, rxfilt, txfilt, ADC clock / rate, FIR factor)
        let cases = [
            (0.25e6, 0xEF, 0xEF, 48, 4),
            (0.5e6, 0xDF, 0xDF, 32, 4),
            (1e6, 0xDE, 0xDE, 16, 2),
            (20e6, 0xDE, 0xDE, 16, 2),
            (22e6, 0xEE, 0xE6, 24, 2),
            (30.72e6, 0xDE, 0xCE, 16, 2),
            (50e6, 0xE6, 0xE2, 12, 2),
            (58e6, 0xE6, 0xE2, 12, 2),
            (61.44e6, 0xCE, 0xD2, 8, 2),
        ];
        for (rate, rx, tx, div, fir) in cases {
            let p = rate_plan(rate).unwrap();
            assert_eq!((p.rxfilt, p.txfilt, p.divfactor), (rx, tx, div), "{rate}");
            assert_eq!((p.rfir_factor, p.tfir_factor), (fir, fir), "{rate}");
        }
        assert!(rate_plan(62e6).is_err());
    }

    #[test]
    fn fir_tap_count_selection() {
        assert_eq!(fir_tap_count(16), 16);
        assert_eq!(fir_tap_count(47), 32);
        assert_eq!(fir_tap_count(48), 48);
        assert_eq!(fir_tap_count(96), 96);
        assert_eq!(fir_tap_count(127), 112);
        assert_eq!(fir_tap_count(128), 128);
        assert_eq!(fir_tap_count(400), 128);
    }

    /// M3d: FIR load procedure for a short synthetic coefficient set, to
    /// pin the indirect-write protocol (address, LSB, MSB, write strobe,
    /// two dummy writes) and the epilogue for each direction.
    #[test]
    fn fir_program_sequence_rx() {
        let mut d = dev();
        let mut coeffs = [0i16; 128];
        coeffs[0] = -2;
        coeffs[1] = 0x1234;
        coeffs[127] = 32767;
        d.program_fir_filter(Direction::Rx, &coeffs).unwrap();
        let ops = &d.bus.ops;
        // 128 taps -> length code 7 << 5 = 0xE0, both chains 0x18.
        assert_eq!(
            &ops[..8],
            &[
                Op::Write(0x0F5, 0xFA),
                Op::Delay(Duration::from_millis(1)),
                Op::Write(0x0F0, 0x00),
                Op::Write(0x0F1, 0xFE),
                Op::Write(0x0F2, 0xFF),
                Op::Write(0x0F5, 0xFE),
                Op::Write(0x0F4, 0x00),
                Op::Write(0x0F4, 0x00),
            ]
        );
        assert_eq!(
            &ops[8..11],
            &[
                Op::Write(0x0F0, 0x01),
                Op::Write(0x0F1, 0x34),
                Op::Write(0x0F2, 0x12)
            ]
        );
        let n = ops.len();
        assert_eq!(n, 2 + 128 * 6 + 3);
        assert_eq!(
            &ops[n - 9..],
            &[
                Op::Write(0x0F0, 0x7F),
                Op::Write(0x0F1, 0xFF),
                Op::Write(0x0F2, 0x7F),
                Op::Write(0x0F5, 0xFE),
                Op::Write(0x0F4, 0x00),
                Op::Write(0x0F4, 0x00),
                Op::Write(0x0F5, 0xFA),
                Op::Write(0x0F5, 0xF8),
                Op::Write(0x0F6, 0x02),
            ]
        );
    }

    #[test]
    fn fir_program_sequence_tx_short_filter_zeroes_unused_taps() {
        let mut d = dev();
        let coeffs = [1i16; 48];
        d.program_fir_filter(Direction::Tx, &coeffs).unwrap();
        let w = d.bus.writes();
        // 48 taps -> length code 2 << 5 = 0x40.
        assert_eq!(w[0], (0x065, 0x5A));
        // Unused taps 48..127 are zeroed first.
        assert_eq!(
            &w[1..7],
            &[
                (0x060, 48),
                (0x061, 0x00),
                (0x062, 0x00),
                (0x065, 0x5E),
                (0x064, 0x00),
                (0x064, 0x00)
            ]
        );
        assert_eq!(w[1 + 80 * 6], (0x060, 0));
        assert_eq!(w[1 + 80 * 6 + 1], (0x061, 0x01));
        assert_eq!(w.len(), 1 + 128 * 6 + 2);
        // TX epilogue has no gain register write.
        assert_eq!(&w[w.len() - 2..], &[(0x065, 0x5A), (0x065, 0x58)]);
    }

    /// M3d: rate setup at 50 MS/s — ADC clock 600 MHz, DAC clock halved,
    /// 128-tap RX FIR (16 * 12 = 192 -> 128) and 96-tap TX FIR
    /// (16 * 6 = 96).
    #[test]
    fn setup_rates_50msps() {
        let mut d = dev();
        d.regs.inputsel = 0x30;
        d.regs.bbpll = 0x02;
        let rate = d.setup_rates(50e6).unwrap();
        assert_eq!(rate, 50e6);
        let w = d.bus.writes();
        // 16 BBPLL writes come first, then the rate registers.
        assert_eq!(
            &w[16..20],
            &[
                (0x002, 0xE2),
                (0x003, 0xE6),
                (0x004, 0x30),
                (0x00A, 0x09) // divider code 1, DAC clock = ADC clock / 2
            ]
        );
        // TX FIR: 96 taps (length code 5 << 5 = 0xA0), then RX FIR 128 taps.
        assert_eq!(w[20], (0x065, 0xBA));
        let rx_start = w.iter().position(|&x| x == (0x0F5, 0xFA)).unwrap();
        assert_eq!(rx_start, 20 + 1 + 128 * 6 + 2);
        assert_eq!(w.len(), rx_start + 1 + 128 * 6 + 3);
        // First non-zero half-band coefficients of each set.
        assert_eq!(&w[rx_start + 1 + 2 * 6..rx_start + 1 + 2 * 6 + 3], &[
            (0x0F0, 0x02),
            (0x0F1, 0x01),
            (0x0F2, 0x00)
        ]);
        assert_eq!(d.tfir_factor, 2);
    }

    /// M3d: at 1 MS/s the ADC clock is 16 MHz, below the DAC halving
    /// threshold; both FIRs get 128 taps.
    #[test]
    fn setup_rates_1msps() {
        let mut d = dev();
        d.regs.bbpll = 0x02;
        d.setup_rates(1e6).unwrap();
        let w = d.bus.writes();
        // ADC clock 16 MHz: VCO 1024 MHz = 16 MHz * 64 (divider code 6),
        // 40 MHz * 25.6 -> N_frac = 0.6 * 2088960 = 1253376 = 0x132000.
        assert_eq!(
            &w[7..11],
            &[(0x043, 0x00), (0x042, 0x20), (0x041, 0x13), (0x044, 0x19)]
        );
        assert_eq!(
            &w[16..20],
            &[(0x002, 0xDE), (0x003, 0xDE), (0x004, 0x00), (0x00A, 0x06)]
        );
        assert_eq!(w[20], (0x065, 0xFA));
    }

    /// M3d: RX analog filter tune at 50 MS/s with a 20 MHz RF bandwidth.
    #[test]
    fn rx_analog_filter_sequence() {
        let mut d = dev();
        d.baseband_bw = 50e6;
        d.bbpll_freq = 1200e6;
        d.regs.bbftune_config = 0x1E;
        let bbbw = d.calibrate_baseband_rx_analog_filter(20e6).unwrap();
        assert_eq!(bbbw, 10e6);
        // Tune clock = 1.4 * 10 MHz * 2pi / ln2 = 126.906 MHz;
        // divider = ceil(1200 / 126.906) = ceil(9.456) = 10.
        assert_eq!(d.rx_bbf_tunediv, 10);
        assert_eq!(
            d.bus.ops,
            vec![
                Op::Write(0x1FB, 10),
                Op::Write(0x1FC, 0),
                Op::Write(0x1F8, 10),
                Op::Write(0x1F9, 0x1E),
                Op::Write(0x1D5, 0x3F),
                Op::Write(0x1C0, 0x03),
                Op::Write(0x1E2, 0x02),
                Op::Write(0x1E3, 0x02),
                Op::Write(0x016, 0x80),
                Op::Read(0x016),
                Op::Write(0x1E2, 0x03),
                Op::Write(0x1E3, 0x03),
            ]
        );
    }

    #[test]
    fn rx_analog_filter_fractional_bandwidth_and_wide_divider() {
        let mut d = dev();
        d.baseband_bw = 5e6;
        d.bbpll_freq = 1280e6;
        d.regs.bbftune_config = 0x1E;
        // 1.5 MHz RF -> 0.75 MHz baseband: 0 MHz + round(750 / 7.8125) = 96.
        // Tune clock = 1.4 * 0.75 MHz * 2pi / ln2 = 9.518 MHz;
        // divider = ceil(1280 / 9.518) = ceil(134.48) = 135.
        d.calibrate_baseband_rx_analog_filter(1.5e6).unwrap();
        let w = d.bus.writes();
        assert_eq!(&w[..4], &[(0x1FB, 0), (0x1FC, 96), (0x1F8, 135), (0x1F9, 0x1E)]);

        // 200 kHz RF -> clamps to 143 kHz: divider = ceil(1280 / 1.8148)
        // = 706 -> limited to 511 = 0x1FF: low byte 0xFF, bit 8 in 0x1F9.
        d.bus.clear();
        d.calibrate_baseband_rx_analog_filter(200e3).unwrap();
        let w = d.bus.writes();
        // 143 kHz / 7.8125 kHz = 18.3 -> 18.
        assert_eq!(&w[..4], &[(0x1FB, 0), (0x1FC, 18), (0x1F8, 0xFF), (0x1F9, 0x1F)]);
    }

    /// M3d: TX analog filter tune at 50 MS/s with a 20 MHz RF bandwidth.
    #[test]
    fn tx_analog_filter_sequence() {
        let mut d = dev();
        d.baseband_bw = 50e6;
        d.bbpll_freq = 1200e6;
        d.regs.bbftune_mode = 0x1E;
        let bbbw = d.calibrate_baseband_tx_analog_filter(20e6).unwrap();
        assert_eq!(bbbw, 10e6);
        // Tune clock = 1.6 * 10 MHz * 2pi / ln2 = 145.036 MHz;
        // divider = ceil(1200 / 145.036) = ceil(8.274) = 9.
        assert_eq!(
            d.bus.ops,
            vec![
                Op::Write(0x0D6, 9),
                Op::Write(0x0D7, 0x1E),
                Op::Write(0x0CA, 0x22),
                Op::Write(0x016, 0x40),
                Op::Read(0x016),
                Op::Write(0x0CA, 0x26),
            ]
        );
    }

    /// M3d: secondary TX filter RC selection.
    #[test]
    fn secondary_tx_filter_values() {
        let mut d = dev();
        d.baseband_bw = 50e6;
        // 10 MHz baseband: corner = 5 * 10 * 2pi = 314.159 Mrad/s.
        // R = 100: C = floor(0.5 + 1e6 / (314.159 * 100)) - 12
        //            = floor(0.5 + 31.83) - 12 = 20.
        d.calibrate_secondary_tx_filter(20e6).unwrap();
        assert_eq!(d.bus.writes(), vec![(0x0D2, 20), (0x0D1, 0x0C), (0x0D0, 0x56)]);

        // 1 MHz baseband: corner = 31.416.
        // R = 100: floor(0.5 + 318.31) - 12 = 306 > 63
        // R = 200: floor(0.5 + 159.15) - 12 = 147 > 63
        // R = 400: floor(0.5 + 79.58) - 12 = 68 > 63
        // R = 800: floor(0.5 + 39.79) - 12 = 28.
        d.bus.clear();
        d.calibrate_secondary_tx_filter(2e6).unwrap();
        assert_eq!(d.bus.writes(), vec![(0x0D2, 28), (0x0D1, 0x01), (0x0D0, 0x59)]);

        // 20 MHz baseband (40 MHz RF): corner = 628.32,
        // R = 100: floor(0.5 + 15.92) - 12 = 4; 2 * bbbw > 24 -> 0x57.
        d.bus.clear();
        d.calibrate_secondary_tx_filter(40e6).unwrap();
        assert_eq!(d.bus.writes(), vec![(0x0D2, 4), (0x0D1, 0x0C), (0x0D0, 0x57)]);
    }

    /// M3d: RX TIA settings from BBF component readback.
    #[test]
    fn rx_tia_values() {
        let mut d = dev();
        d.baseband_bw = 50e6;
        // Mock readback: C3 MSB 0x18 (24), C3 LSB 0x30 (48), R2346 = 1.
        // Cbbf = 24*160 + 48*10 + 140 = 4460; R = 18300;
        // Ctia = 4460 * 18300 * 0.56 / 3500 = 13058.9 fF > 2920:
        // 0x1DC/0x1DE = 0x40, 0x1DD/0x1DF = floor(0.5 + 12658.9/320) = 40.
        d.calibrate_rx_tias(20e6).unwrap();
        assert_eq!(
            d.bus.ops,
            vec![
                Op::Read(0x1EB),
                Op::Read(0x1EC),
                Op::Read(0x1E6),
                Op::Write(0x1DB, 0x60), // ceil(10 MHz) <= 10
                Op::Write(0x1DD, 40),
                Op::Write(0x1DF, 40),
                Op::Write(0x1DC, 0x40),
                Op::Write(0x1DE, 0x40),
            ]
        );

        // Small capacitor case: C3 MSB 2, LSB 0, R = 1:
        // Cbbf = 460; Ctia = 460 * 18300 * 0.56 / 3500 = 1346.88 fF:
        // 0x1DC = floor(0.5 + 946.88/40) + 0x40 = 24 + 64 = 88, 0x1DD = 0.
        d.bus.sticky.insert(0x1EB, 0x02);
        d.bus.sticky.insert(0x1EC, 0x00);
        d.bus.clear();
        d.calibrate_rx_tias(56e6).unwrap();
        assert_eq!(
            d.bus.writes(),
            vec![
                (0x1DB, 0x20), // 25 MHz baseband
                (0x1DD, 0),
                (0x1DF, 0),
                (0x1DC, 88),
                (0x1DE, 88)
            ]
        );
    }

    #[test]
    fn bandwidth_is_limited_to_sample_rate_and_range() {
        let mut d = dev();
        d.baseband_bw = 4e6;
        d.bbpll_freq = 1024e6;
        // 56 MHz requested at 4 MS/s -> baseband limited to 2 MHz.
        assert_eq!(d.set_bw_filter(Direction::Rx, 100e6).unwrap(), 56e6);
        assert_eq!(d.rx_bb_lp_bw, 2e6);
        assert_eq!(d.bus.writes()[0], (0x1FB, 2));
        assert_eq!(d.set_bw_filter(Direction::Tx, 1.0).unwrap(), 200e3);
        assert_eq!(d.bandwidth(Direction::Tx), 200e3);
    }

    /// M3d: ADC setup writes registers 0x200..=0x227 in ascending order.
    /// Expected values were computed separately from the reference
    /// formulas for two operating points, with filter component codes
    /// (C3 MSB 3, R 1) that put the RC scale near unity so no entry is
    /// range-limited.
    #[test]
    fn adc_setup_values() {
        // 50 MS/s: BBPLL 1200 MHz, ADC clock 600 MHz, tune divider 10,
        // C3 LSB 0.
        let mut d = dev();
        d.bus.sticky.insert(0x1EB, 3);
        d.bus.sticky.insert(0x1EC, 0);
        d.bus.sticky.insert(0x1E6, 1);
        d.bbpll_freq = 1200e6;
        d.adcclock_freq = 600e6;
        d.rx_bbf_tunediv = 10;
        d.setup_adc().unwrap();
        let w = d.bus.writes();
        assert_eq!(w.len(), 40);
        for (i, (addr, _)) in w.iter().enumerate() {
            assert_eq!(*addr, 0x200 + i as u16);
        }
        let v: Vec<u8> = w.iter().map(|x| x.1).collect();
        assert_eq!(
            v,
            [
                0, 0, 0, 36, 36, 0, 0, 122, 34, 59, 74, 22, 77, 20, 0, 125, 125, 125, 72, 72,
                72, 75, 75, 75, 46, 187, 59, 30, 187, 59, 30, 187, 59, 60, 61, 64, 64, 44, 0, 0
            ]
        );

        // 30.72 MS/s: BBPLL 983.04 MHz, ADC clock 491.52 MHz, tune
        // divider 9, C3 LSB 8.
        let mut d = dev();
        d.bus.sticky.insert(0x1EB, 3);
        d.bus.sticky.insert(0x1EC, 8);
        d.bus.sticky.insert(0x1E6, 1);
        d.bbpll_freq = 983.04e6;
        d.adcclock_freq = 491.52e6;
        d.rx_bbf_tunediv = 9;
        d.setup_adc().unwrap();
        let v: Vec<u8> = d.bus.writes().iter().map(|x| x.1).collect();
        assert_eq!(
            v,
            [
                0, 0, 0, 36, 36, 0, 0, 124, 42, 60, 75, 26, 78, 24, 0, 127, 127, 127, 73, 73,
                73, 76, 76, 76, 46, 176, 49, 28, 176, 49, 28, 176, 49, 55, 56, 64, 64, 44, 0, 0
            ]
        );
    }
}
