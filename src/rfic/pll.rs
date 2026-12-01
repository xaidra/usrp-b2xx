//! Baseband PLL and RF synthesizer programming.
//!
//! The BBPLL generates the ADC/DAC clocks from the 40 MHz reference:
//! `f_vco = f_ref * (N_int + N_frac / 2088960)`, with the VCO constrained
//! to 672–1430 MHz and a power-of-two output divider.
//!
//! The RX and TX RF synthesizers run from the doubled reference (80 MHz):
//! `f_vco = f_ref * (N_int + N_frac / 8388593)`, VCO range 6–12 GHz, with a
//! power-of-two LO divider. VCO and loop-filter settings are taken from a
//! table indexed by VCO frequency.

use super::tables::{SYNTH_LUT, VCO_INDEX};
use super::{nearly_equal, Ad9361, Direction, RegisterBus};
use crate::Error;

/// BBPLL reference frequency in Hz.
pub const BBPLL_REF: f64 = 40e6;
/// BBPLL fractional modulus.
pub const BBPLL_MODULUS: u32 = 2_088_960;
/// RF PLL reference frequency in Hz (reference doubler enabled).
pub const RFPLL_REF: f64 = 80e6;
/// RF PLL fractional modulus.
pub const RFPLL_MODULUS: u32 = 8_388_593;

/// Integer/fractional divider solution for the BBPLL.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct BbpllSolution {
    /// log2 of the VCO output divider (1..=6), as written to register 0x00A.
    pub div_log2: u8,
    /// Integer feedback divider.
    pub nint: u32,
    /// Fractional feedback word.
    pub nfrac: u32,
    /// Resulting VCO frequency in Hz.
    pub vco_rate: f64,
    /// Resulting ADC clock in Hz.
    pub adc_clock: f64,
    /// Charge-pump current code (register 0x046).
    pub icp: u8,
}

/// Solve the BBPLL dividers for a requested ADC clock.
pub fn solve_bbpll(adc_clock: f64) -> Result<BbpllSolution, Error> {
    const VCO_MAX: f64 = 1430e6;
    const VCO_MIN: f64 = 672e6;
    for i in 1..=6u8 {
        let vcodiv = f64::from(1u32 << i);
        let vcorate = adc_clock * vcodiv;
        if !(VCO_MIN..=VCO_MAX).contains(&vcorate) {
            continue;
        }
        let ratio = vcorate / BBPLL_REF;
        let nint = ratio as u32;
        let nfrac = ((ratio - f64::from(nint)) * f64::from(BBPLL_MODULUS)).round() as u32;
        let actual = BBPLL_REF * (f64::from(nint) + f64::from(nfrac) / f64::from(BBPLL_MODULUS));
        // Charge-pump current scales with VCO frequency: 150 uA at 1280 MHz,
        // in 25 uA steps.
        let icp = 150e-6 * (actual / 1280e6);
        let icp = ((icp / 25e-6) as i32 - 1) as u8 & 0x3F;
        return Ok(BbpllSolution {
            div_log2: i,
            nint,
            nfrac,
            vco_rate: actual,
            adc_clock: actual / vcodiv,
            icp,
        });
    }
    Err(Error::InvalidArgument("no valid BBPLL VCO rate for requested clock"))
}

/// Integer/fractional divider solution for an RF synthesizer.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct RfpllSolution {
    /// LO divider code (0..=6): LO = VCO / 2^(code + 1).
    pub div_code: u8,
    /// Integer feedback divider.
    pub nint: u32,
    /// Fractional feedback word.
    pub nfrac: u32,
    /// Resulting VCO frequency in Hz.
    pub vco_rate: f64,
    /// Resulting LO frequency in Hz.
    pub lo: f64,
}

/// Solve the RF synthesizer dividers for a requested LO frequency.
pub fn solve_rfpll(lo: f64) -> Result<RfpllSolution, Error> {
    const VCO_MAX: f64 = 12e9;
    const VCO_MIN: f64 = 6e9;
    for i in 0..=6u8 {
        let vcodiv = f64::from(2u32 << i);
        let vcorate = lo * vcodiv;
        if !(VCO_MIN..=VCO_MAX).contains(&vcorate) {
            continue;
        }
        let ratio = vcorate / RFPLL_REF;
        let nint = ratio as u32;
        let nfrac = ((ratio - f64::from(nint)) * f64::from(RFPLL_MODULUS)).round() as u32;
        let actual = RFPLL_REF * (f64::from(nint) + f64::from(nfrac) / f64::from(RFPLL_MODULUS));
        return Ok(RfpllSolution {
            div_code: i,
            nint,
            nfrac,
            vco_rate: actual,
            lo: actual / vcodiv,
        });
    }
    Err(Error::InvalidArgument("no valid RF VCO rate for requested LO"))
}

/// Recover the LO frequency from synthesizer register contents.
pub fn lo_from_registers(nint: u32, nfrac: u32, div_code: u8) -> f64 {
    let vco = RFPLL_REF * (f64::from(nint) + f64::from(nfrac) / f64::from(RFPLL_MODULUS));
    vco / f64::from(2u32 << div_code)
}

/// Row of the synthesizer table to use for a VCO frequency.
pub(crate) fn synth_lut_row(vco_rate: f64) -> usize {
    let mut index = 0;
    for (i, lower) in VCO_INDEX.iter().enumerate() {
        index = i;
        if vco_rate > *lower {
            break;
        }
    }
    index
}

impl<B: RegisterBus> Ad9361<B> {
    /// Program the BBPLL for the requested ADC clock, calibrate it and wait
    /// for lock. Returns the ADC clock achieved.
    pub(crate) fn tune_bbvco(&mut self, rate: f64) -> Result<f64, Error> {
        if nearly_equal(rate, self.req_coreclk) {
            return Ok(self.adcclock_freq);
        }
        self.req_coreclk = rate;

        let s = solve_bbpll(rate)?;

        self.write(0x045, 0x00)?; // REFCLK / 1 to BBPLL
        self.write(0x046, s.icp)?; // charge-pump current
        self.write(0x048, 0xE8)?; // loop filter
        self.write(0x049, 0x5B)?;
        self.write(0x04A, 0x35)?;

        self.write(0x04B, 0xE0)?;
        self.write(0x04E, 0x10)?; // maximum accuracy

        self.write(0x043, (s.nfrac & 0xFF) as u8)?;
        self.write(0x042, ((s.nfrac >> 8) & 0xFF) as u8)?;
        self.write(0x041, ((s.nfrac >> 16) & 0xFF) as u8)?;
        self.write(0x044, s.nint as u8)?;

        self.calibrate_lock_bbpll()?;

        self.regs.bbpll = (self.regs.bbpll & 0xF8) | s.div_log2;
        self.bbpll_freq = s.vco_rate;
        self.adcclock_freq = s.adc_clock;
        Ok(self.adcclock_freq)
    }

    /// Run the BBPLL VCO calibration and wait for the lock bit
    /// (register 0x05E bit 7).
    pub(crate) fn calibrate_lock_bbpll(&mut self) -> Result<(), Error> {
        self.write(0x03F, 0x05)?; // start calibration
        self.write(0x03F, 0x01)?; // clear start bit

        // Increase Kv and phase margin.
        self.write(0x04C, 0x86)?;
        self.write(0x04D, 0x01)?;
        self.write(0x04D, 0x05)?;

        self.poll(0x05E, 0x80, true, 1000, 2, "BBPLL not locked")
    }

    /// True when the BBPLL reports lock.
    pub fn bbpll_locked(&mut self) -> Result<bool, Error> {
        Ok(self.read(0x05E)? & 0x80 != 0)
    }

    /// True when the RF synthesizer for `direction` reports lock.
    pub fn rfpll_locked(&mut self, direction: Direction) -> Result<bool, Error> {
        let addr = match direction {
            Direction::Rx => 0x247,
            Direction::Tx => 0x287,
        };
        Ok(self.read(addr)? & 0x02 != 0)
    }

    /// Read the synthesizer divider registers back and compute the LO
    /// frequency they represent.
    pub fn read_lo_frequency(&mut self, direction: Direction) -> Result<f64, Error> {
        let base: u16 = match direction {
            Direction::Rx => 0x231,
            Direction::Tx => 0x271,
        };
        let nint = u32::from(self.read(base)?) | (u32::from(self.read(base + 1)? & 0x07) << 8);
        let nfrac = u32::from(self.read(base + 2)?)
            | (u32::from(self.read(base + 3)?) << 8)
            | (u32::from(self.read(base + 4)? & 0x7F) << 16);
        let divs = self.read(0x005)?;
        let code = match direction {
            Direction::Rx => divs & 0x0F,
            Direction::Tx => divs >> 4,
        };
        Ok(lo_from_registers(nint, nfrac, code))
    }

    /// Calibrate the RX and TX synthesizer charge pumps. Must be called in
    /// the ALERT state.
    pub(crate) fn calibrate_synth_charge_pumps(&mut self) -> Result<(), Error> {
        if self.ensm_state()? != 5 {
            return Err(Error::Rfic("charge pump calibration requires ALERT state"));
        }

        self.write(0x23D, 0x04)?;
        self.poll(0x244, 0x80, true, 5, 1, "RX charge pump calibration failed")?;
        self.write(0x23D, 0x00)?;

        self.write(0x27D, 0x04)?;
        self.poll(0x284, 0x80, true, 5, 1, "TX charge pump calibration failed")?;
        self.write(0x27D, 0x00)?;
        Ok(())
    }

    /// Write the VCO and loop-filter settings for a synthesizer from the
    /// table row matching `vco_rate`.
    pub(crate) fn setup_synth(&mut self, direction: Direction, vco_rate: f64) -> Result<(), Error> {
        let row = SYNTH_LUT[synth_lut_row(vco_rate)];
        let [vco_output_level, vco_varactor, vco_bias_ref, vco_bias_tcf, vco_cal_offset, vco_varactor_ref, charge_pump_curr, loop_filter_c2, loop_filter_c1, loop_filter_r1, loop_filter_c3, loop_filter_r3] =
            row;

        // The TX synthesizer registers mirror the RX ones 0x40 higher.
        let o: u16 = match direction {
            Direction::Rx => 0x000,
            Direction::Tx => 0x040,
        };
        self.write(0x23A + o, 0x40 | vco_output_level)?;
        self.write(0x239 + o, 0xC0 | vco_varactor)?;
        self.write(0x242 + o, vco_bias_ref | (vco_bias_tcf << 3))?;
        self.write(0x238 + o, vco_cal_offset << 3)?;
        self.write(0x245 + o, 0x00)?;
        self.write(0x251 + o, vco_varactor_ref)?;
        self.write(0x250 + o, 0x70)?;
        self.write(0x23B + o, 0x80 | charge_pump_curr)?;
        self.write(0x23E + o, loop_filter_c1 | (loop_filter_c2 << 4))?;
        self.write(0x23F + o, loop_filter_c3 | (loop_filter_r1 << 4))?;
        self.write(0x240 + o, loop_filter_r3)?;
        Ok(())
    }

    /// Program one RF synthesizer for `freq`, select the matching RF port,
    /// and check lock. Returns the LO frequency achieved.
    pub(crate) fn tune_helper(&mut self, direction: Direction, freq: f64) -> Result<f64, Error> {
        let s = solve_rfpll(freq)?;

        match direction {
            Direction::Rx => {
                self.req_rx_freq = freq;

                // RX input port selection by band.
                let port = if freq < self.params.rx_band_edge0 {
                    0x30 // port C, balanced
                } else if freq < self.params.rx_band_edge1 {
                    0x0C // port B, balanced
                } else if freq <= 6e9 {
                    0x03 // port A, balanced
                } else {
                    return Err(Error::InvalidArgument("RX LO frequency out of range"));
                };
                self.regs.inputsel = (self.regs.inputsel & 0xC0) | port;
                self.write(0x004, self.regs.inputsel)?;

                self.regs.vcodivs = (self.regs.vcodivs & 0xF0) | (s.div_code & 0x0F);

                self.setup_synth(Direction::Rx, s.vco_rate)?;

                self.write(0x233, (s.nfrac & 0xFF) as u8)?;
                self.write(0x234, ((s.nfrac >> 8) & 0xFF) as u8)?;
                self.write(0x235, ((s.nfrac >> 16) & 0xFF) as u8)?;
                self.write(0x232, ((s.nint >> 8) & 0xFF) as u8)?;
                self.write(0x231, (s.nint & 0xFF) as u8)?;
                self.write(0x005, self.regs.vcodivs)?;

                self.delay_ms(2);
                if self.read(0x247)? & 0x02 == 0 {
                    return Err(Error::Rfic("RX RF PLL not locked"));
                }
                self.rx_freq = s.lo;
            }
            Direction::Tx => {
                self.req_tx_freq = freq;

                // TX output port selection by band.
                if freq < self.params.tx_band_edge0 {
                    self.regs.inputsel |= 0x40;
                } else if freq <= 6e9 {
                    self.regs.inputsel &= 0xBF;
                } else {
                    return Err(Error::InvalidArgument("TX LO frequency out of range"));
                }
                self.write(0x004, self.regs.inputsel)?;

                self.regs.vcodivs = (self.regs.vcodivs & 0x0F) | ((s.div_code & 0x0F) << 4);

                self.setup_synth(Direction::Tx, s.vco_rate)?;

                self.write(0x273, (s.nfrac & 0xFF) as u8)?;
                self.write(0x274, ((s.nfrac >> 8) & 0xFF) as u8)?;
                self.write(0x275, ((s.nfrac >> 16) & 0xFF) as u8)?;
                self.write(0x272, ((s.nint >> 8) & 0xFF) as u8)?;
                self.write(0x271, (s.nint & 0xFF) as u8)?;
                self.write(0x005, self.regs.vcodivs)?;

                self.delay_ms(2);
                if self.read(0x287)? & 0x02 == 0 {
                    return Err(Error::Rfic("TX RF PLL not locked"));
                }
                self.tx_freq = s.lo;
            }
        }
        Ok(s.lo)
    }
}

#[cfg(test)]
mod tests {
    use super::super::spi::mock::Op;
    use super::super::tests::dev;
    use super::*;
    use std::time::Duration;

    #[test]
    fn bbpll_solution_600mhz_adc_clock() {
        // 600 MHz ADC clock: /2 divider, VCO 1200 MHz = 40 MHz * 30.
        let s = solve_bbpll(600e6).unwrap();
        assert_eq!((s.div_log2, s.nint, s.nfrac), (1, 30, 0));
        assert_eq!(s.adc_clock, 600e6);
        // 150 uA * 1200/1280 = 140.6 uA -> floor(5.625) - 1 = 4.
        assert_eq!(s.icp, 4);
    }

    #[test]
    fn bbpll_solution_fractional() {
        // 16 * 30.72 MHz = 491.52 MHz ADC clock: /2, VCO 983.04 MHz
        // = 40 MHz * 24.576 -> N_frac = 0.576 * 2088960 = 1203240.96 -> 1203241.
        let s = solve_bbpll(491.52e6).unwrap();
        assert_eq!((s.div_log2, s.nint, s.nfrac), (1, 24, 1_203_241));
        assert!((s.adc_clock - 491.52e6).abs() < 10.0);
        // 150 uA * 983.04/1280 = 115.2 uA -> floor(4.608) - 1 = 3.
        assert_eq!(s.icp, 3);
    }

    #[test]
    fn bbpll_solution_out_of_range() {
        assert!(solve_bbpll(5e6).is_err());
        assert!(solve_bbpll(800e6).is_err());
    }

    /// M3b: exact ordered register sequence for a BBPLL tune to a 600 MHz
    /// ADC clock, per the reference programming sequence.
    #[test]
    fn bbpll_register_sequence() {
        let mut d = dev();
        let adc = d.tune_bbvco(600e6).unwrap();
        assert_eq!(adc, 600e6);
        let expected = vec![
            Op::Write(0x045, 0x00),
            Op::Write(0x046, 0x04),
            Op::Write(0x048, 0xE8),
            Op::Write(0x049, 0x5B),
            Op::Write(0x04A, 0x35),
            Op::Write(0x04B, 0xE0),
            Op::Write(0x04E, 0x10),
            Op::Write(0x043, 0x00),
            Op::Write(0x042, 0x00),
            Op::Write(0x041, 0x00),
            Op::Write(0x044, 0x1E),
            Op::Write(0x03F, 0x05),
            Op::Write(0x03F, 0x01),
            Op::Write(0x04C, 0x86),
            Op::Write(0x04D, 0x01),
            Op::Write(0x04D, 0x05),
            Op::Read(0x05E),
        ];
        assert_eq!(d.bus.ops, expected);
        // Divider code lands in the low bits of the 0x00A shadow.
        assert_eq!(d.regs.bbpll & 0x07, 1);
    }

    #[test]
    fn bbpll_fractional_word_byte_order() {
        let mut d = dev();
        d.tune_bbvco(491.52e6).unwrap();
        // N_frac = 1203241 = 0x125C29, N_int = 24.
        let w = d.bus.writes();
        assert_eq!(
            &w[7..11],
            &[(0x043, 0x29), (0x042, 0x5C), (0x041, 0x12), (0x044, 0x18)]
        );
        assert_eq!(w[1], (0x046, 0x03));
    }

    #[test]
    fn bbpll_lock_wait_polls_then_fails() {
        let mut d = dev();
        d.bus.sticky.insert(0x05E, 0x00);
        let err = d.tune_bbvco(600e6).unwrap_err();
        assert!(matches!(err, Error::Rfic("BBPLL not locked")));
        let polls = d.bus.ops.iter().filter(|o| **o == Op::Read(0x05E)).count();
        let sleeps = d
            .bus
            .ops
            .iter()
            .filter(|o| **o == Op::Delay(Duration::from_millis(2)))
            .count();
        assert_eq!(polls, 1002);
        assert_eq!(sleeps, 1001);
    }

    #[test]
    fn bbpll_lock_wait_succeeds_after_a_few_polls() {
        let mut d = dev();
        d.bus.sticky.remove(&0x05E);
        d.bus.queued.insert(0x05E, vec![0x00, 0x00, 0x80]);
        d.tune_bbvco(600e6).unwrap();
        let polls = d.bus.ops.iter().filter(|o| **o == Op::Read(0x05E)).count();
        assert_eq!(polls, 3);
    }

    #[test]
    fn bbpll_same_rate_is_not_reprogrammed() {
        let mut d = dev();
        d.tune_bbvco(600e6).unwrap();
        d.bus.clear();
        assert_eq!(d.tune_bbvco(600e6).unwrap(), 600e6);
        assert!(d.bus.ops.is_empty());
    }

    #[test]
    fn rfpll_solutions() {
        // 800 MHz: /8, VCO 6.4 GHz = 80 MHz * 80.
        let s = solve_rfpll(800e6).unwrap();
        assert_eq!((s.div_code, s.nint, s.nfrac), (2, 80, 0));
        assert_eq!(s.lo, 800e6);
        // 2.4 GHz: /4, VCO 9.6 GHz = 80 MHz * 120.
        let s = solve_rfpll(2.4e9).unwrap();
        assert_eq!((s.div_code, s.nint, s.nfrac), (1, 120, 0));
        // 5.8 GHz: /2, VCO 11.6 GHz = 80 MHz * 145.
        let s = solve_rfpll(5.8e9).unwrap();
        assert_eq!((s.div_code, s.nint, s.nfrac), (0, 145, 0));
        // 100 MHz: /64, VCO 6.4 GHz.
        let s = solve_rfpll(100e6).unwrap();
        assert_eq!((s.div_code, s.nint, s.nfrac), (5, 80, 0));
        // 915 MHz: /8, VCO 7.32 GHz = 80 MHz * 91.5 -> N_frac = 4194296.5,
        // rounded away from zero.
        let s = solve_rfpll(915e6).unwrap();
        assert_eq!((s.div_code, s.nint, s.nfrac), (2, 91, 4_194_297));
        assert!((s.lo - 915e6).abs() < 2.0);
        assert!(solve_rfpll(40e6).is_err());
        assert!(solve_rfpll(7e9).is_err());
    }

    #[test]
    fn synth_table_row_selection() {
        // Rows hold lower bounds in descending order; the first row whose
        // bound is below the VCO rate is used.
        assert_eq!(synth_lut_row(12.7e9), 0);
        assert_eq!(synth_lut_row(12.0e9), 2);
        assert_eq!(synth_lut_row(6.4e9), 44);
        assert_eq!(synth_lut_row(6.8e9), 37);
        assert_eq!(synth_lut_row(5.0e9), 52);
    }

    /// M3c: exact ordered register sequence for an RX tune to 800 MHz.
    #[test]
    fn rx_tune_register_sequence_800mhz() {
        let mut d = dev();
        d.regs.inputsel = 0x30;
        let lo = d.tune_helper(Direction::Rx, 800e6).unwrap();
        assert_eq!(lo, 800e6);
        // VCO 6.4 GHz -> table row 44: {10,3,7,3,15,12,18,13,4,13,15,9}.
        let expected = vec![
            Op::Write(0x004, 0x30), // port C balanced
            Op::Write(0x23A, 0x4A), // 0x40 | output level 10
            Op::Write(0x239, 0xC3), // 0xC0 | varactor 3
            Op::Write(0x242, 0x1F), // bias ref 7 | tcf 3 << 3
            Op::Write(0x238, 0x78), // cal offset 15 << 3
            Op::Write(0x245, 0x00),
            Op::Write(0x251, 0x0C), // varactor reference 12
            Op::Write(0x250, 0x70),
            Op::Write(0x23B, 0x92), // 0x80 | charge pump 18
            Op::Write(0x23E, 0xD4), // C1 4 | C2 13 << 4
            Op::Write(0x23F, 0xDF), // C3 15 | R1 13 << 4
            Op::Write(0x240, 0x09), // R3 9
            Op::Write(0x233, 0x00),
            Op::Write(0x234, 0x00),
            Op::Write(0x235, 0x00),
            Op::Write(0x232, 0x00),
            Op::Write(0x231, 0x50), // N_int 80
            Op::Write(0x005, 0x02), // RX divider /8
            Op::Delay(Duration::from_millis(2)),
            Op::Read(0x247),
        ];
        assert_eq!(d.bus.ops, expected);
    }

    /// M3c: exact ordered register sequence for a TX tune to 2.45 GHz with
    /// the RX divider already set.
    #[test]
    fn tx_tune_register_sequence_2450mhz() {
        let mut d = dev();
        d.regs.inputsel = 0x70; // RX port C, TX port B selected
        d.regs.vcodivs = 0x02;
        let lo = d.tune_helper(Direction::Tx, 2.45e9).unwrap();
        assert!((lo - 2.45e9).abs() < 2.0);
        // /4, VCO 9.8 GHz = 80 MHz * 122.5 -> N_int 122,
        // N_frac = round(0.5 * 8388593) = 4194297 = 0x3FFFF9.
        // 9.8 GHz -> first bound below is 9631.1 MHz, row 11:
        // {10,0,5,1,13,9,16,13,4,13,15,9}.
        let expected = vec![
            Op::Write(0x004, 0x70), // below 2.5 GHz: TX port B bit stays set
            Op::Write(0x27A, 0x4A),
            Op::Write(0x279, 0xC0),
            Op::Write(0x282, 0x0D), // 5 | 1 << 3
            Op::Write(0x278, 0x68), // 13 << 3
            Op::Write(0x285, 0x00),
            Op::Write(0x291, 0x09),
            Op::Write(0x290, 0x70),
            Op::Write(0x27B, 0x90), // 0x80 | 16
            Op::Write(0x27E, 0xD4),
            Op::Write(0x27F, 0xDF),
            Op::Write(0x280, 0x09),
            Op::Write(0x273, 0xF9),
            Op::Write(0x274, 0xFF),
            Op::Write(0x275, 0x3F),
            Op::Write(0x272, 0x00),
            Op::Write(0x271, 0x7A),
            Op::Write(0x005, 0x12), // TX /4 in high nibble, RX /8 kept
            Op::Delay(Duration::from_millis(2)),
            Op::Read(0x287),
        ];
        assert_eq!(d.bus.ops, expected);
    }

    #[test]
    fn rx_port_selection_by_band() {
        let mut d = dev();
        d.regs.inputsel = 0x40;
        d.tune_helper(Direction::Rx, 1.0e9).unwrap();
        assert_eq!(d.regs.inputsel, 0x70);
        d.tune_helper(Direction::Rx, 3.0e9).unwrap();
        assert_eq!(d.regs.inputsel, 0x4C);
        d.tune_helper(Direction::Rx, 5.0e9).unwrap();
        assert_eq!(d.regs.inputsel, 0x43);
        d.tune_helper(Direction::Tx, 3.0e9).unwrap();
        assert_eq!(d.regs.inputsel, 0x03);
    }

    #[test]
    fn unlocked_rf_pll_is_reported() {
        let mut d = dev();
        d.bus.sticky.insert(0x247, 0x00);
        assert!(matches!(
            d.tune_helper(Direction::Rx, 800e6),
            Err(Error::Rfic("RX RF PLL not locked"))
        ));
    }

    #[test]
    fn lo_readback_from_registers() {
        let mut d = dev();
        d.tune_helper(Direction::Rx, 915e6).unwrap();
        d.tune_helper(Direction::Tx, 2.45e9).unwrap();
        d.bus.sticky.clear();
        assert!((d.read_lo_frequency(Direction::Rx).unwrap() - 915e6).abs() < 2.0);
        assert!((d.read_lo_frequency(Direction::Tx).unwrap() - 2.45e9).abs() < 2.0);
        assert_eq!(lo_from_registers(80, 0, 2), 800e6);
    }

    #[test]
    fn charge_pump_cal_sequence() {
        let mut d = dev();
        d.calibrate_synth_charge_pumps().unwrap();
        assert_eq!(
            d.bus.ops,
            vec![
                Op::Read(0x017),
                Op::Write(0x23D, 0x04),
                Op::Read(0x244),
                Op::Write(0x23D, 0x00),
                Op::Write(0x27D, 0x04),
                Op::Read(0x284),
                Op::Write(0x27D, 0x00),
            ]
        );
        let mut d = dev();
        d.bus.sticky.insert(0x017, 0x0A);
        assert!(d.calibrate_synth_charge_pumps().is_err());
    }
}
