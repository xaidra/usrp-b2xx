//! Built-in calibrations: baseband DC offset, RF DC offset, RX quadrature
//! and TX quadrature.
//!
//! Each calibration is started by setting its bit in the calibration
//! control register (0x016); the chip clears the bit when the calibration
//! has finished. All of them are run from the ALERT state.
//!
//! | bit | calibration        |
//! |-----|--------------------|
//! | 0   | baseband DC offset |
//! | 1   | RF DC offset       |
//! | 4   | TX quadrature      |
//! | 5   | RX quadrature      |
//! | 6   | TX baseband filter |
//! | 7   | RX baseband filter |

use super::{Ad9361, Direction, RegisterBus};
use crate::Error;

/// Calibration control register.
pub const CAL_CONTROL: u16 = 0x016;
/// Calibration control bit: baseband DC offset.
pub const CAL_BB_DC: u8 = 0x01;
/// Calibration control bit: RF DC offset.
pub const CAL_RF_DC: u8 = 0x02;
/// Calibration control bit: TX quadrature.
pub const CAL_TX_QUAD: u8 = 0x10;
/// Calibration control bit: RX quadrature.
pub const CAL_RX_QUAD: u8 = 0x20;

impl<B: RegisterBus> Ad9361<B> {
    /// True when none of the calibrations selected by `mask` is still
    /// running.
    pub fn calibrations_done(&mut self, mask: u8) -> Result<bool, Error> {
        Ok(self.read(CAL_CONTROL)? & mask == 0)
    }

    /// Run the baseband DC offset calibration. Leaves tracking disabled.
    pub fn calibrate_baseband_dc_offset(&mut self) -> Result<(), Error> {
        self.write(0x18B, 0x83)?; // reset RF DC tracking flag

        self.write(0x193, 0x3F)?; // calibration settings
        self.write(0x190, 0x0F)?; // tracking coefficient
        self.write(0x194, 0x01)?; // more calibration settings

        self.write(CAL_CONTROL, CAL_BB_DC)?;
        self.poll(
            CAL_CONTROL,
            CAL_BB_DC,
            false,
            100,
            5,
            "baseband DC offset calibration failed",
        )
    }

    /// Run the RF DC offset calibration and enable RF DC tracking.
    pub fn calibrate_rf_dc_offset(&mut self) -> Result<(), Error> {
        // Count and gain settings depend on the RX band.
        if self.rx_freq < 4e9 {
            self.write(0x186, 0x32)?; // RF DC offset count
            self.write(0x187, 0x24)?;
            self.write(0x188, 0x05)?;
        } else {
            self.write(0x186, 0x28)?;
            self.write(0x187, 0x34)?;
            self.write(0x188, 0x06)?;
        }

        self.write(0x185, 0x20)?; // RF DC offset wait count
        self.write(0x18B, 0x83)?; // disable tracking
        self.write(0x189, 0x30)?;

        self.write(CAL_CONTROL, CAL_RF_DC)?;
        self.poll(
            CAL_CONTROL,
            CAL_RF_DC,
            false,
            200,
            50,
            "RF DC offset calibration failed",
        )?;

        self.write(0x18B, 0x8D) // enable RF DC tracking
    }

    /// Apply the baseband DC tracking setting.
    pub(crate) fn configure_bb_dc_tracking(&mut self) -> Result<(), Error> {
        if self.dc_offset_tracking {
            self.write(0x18B, 0xAD)
        } else {
            self.write(0x18B, 0x8D)
        }
    }

    /// Apply the RX quadrature tracking setting.
    pub(crate) fn configure_rx_iq_tracking(&mut self) -> Result<(), Error> {
        if self.iq_balance_tracking {
            self.write(0x169, 0xCF)
        } else {
            self.write(0x169, 0xC0)
        }
    }

    /// Run the single-shot RX quadrature calibration. The TX LO is moved
    /// into the RX passband to serve as the calibration tone and restored
    /// afterwards. Leaves RX quadrature tracking disabled.
    pub fn calibrate_rx_quadrature(&mut self) -> Result<(), Error> {
        self.write(0x168, 0x03)?; // tone level
        self.write(0x16E, 0x25)?; // RX gain index used for calibration
        self.write(0x16A, 0x75)?; // Kexp phase
        self.write(0x16B, 0x95)?; // Kexp amplitude
        self.write(0x057, 0x33)?; // power down TX mixers
        self.write(0x169, 0xC0)?; // disable tracking and free-run mode

        // Place the TX LO inside the RX passband.
        let current_tx_freq = self.tx_freq;
        let cal_lo = self.rx_freq + self.rx_bb_lp_bw / 2.0;
        self.tune_helper(Direction::Tx, cal_lo)?;

        self.write(CAL_CONTROL, CAL_RX_QUAD)?;
        self.poll(
            CAL_CONTROL,
            CAL_RX_QUAD,
            false,
            1000,
            5,
            "RX quadrature calibration failed",
        )?;

        self.write(0x057, 0x30)?; // re-enable TX mixers

        self.tune_helper(Direction::Tx, current_tx_freq)?;
        Ok(())
    }

    /// One TX quadrature calibration pass for the currently selected TX
    /// output port.
    fn tx_quadrature_cal_routine(&mut self) -> Result<(), Error> {
        // Copy the calibrated NCO frequency bits from 0x0A3 into the RX NCO
        // field of 0x0A0, then write them back into the TX NCO field.
        let reg0a3 = self.read(0x0A3)?;
        let nco_freq = reg0a3 & 0xC0;
        self.write(0x0A0, 0x15 | (nco_freq >> 1))?;
        let reg0a3 = self.read(0x0A3)?;
        self.write(0x0A3, (reg0a3 & 0x3F) | nco_freq)?;

        // The two calibration tones must fall inside the RX baseband
        // filter, otherwise the calibration cannot converge.
        let max_cal_freq = (((self.baseband_bw * f64::from(self.tfir_factor))
            * f64::from((nco_freq >> 6) + 1))
            / 32.0)
            * 2.0;
        let bbbw = (self.baseband_bw / 2.0).clamp(0.20e6, 28e6);
        if max_cal_freq > bbbw {
            return Err(Error::Rfic(
                "TX quadrature calibration tone outside RX filter bandwidth",
            ));
        }

        self.write(0x0A1, 0x7B)?; // tracking coefficient
        self.write(0x0A9, 0xFF)?; // calibration count
        self.write(0x0A2, 0x7F)?; // Kexp
        self.write(0x0A5, 0x01)?; // magnitude thresholds
        self.write(0x0A6, 0x01)?;

        // Gain table index giving TIA index 1 and LPF index 0 in the
        // table for the current band.
        if self.rx_freq < 1300e6 {
            self.write(0x0AA, 0x22)?;
        } else {
            self.write(0x0AA, 0x25)?;
        }

        self.write(0x0A4, 0xF0)?; // settle count
        self.write(0x0AE, 0x00)?; // LPF gain index (split table mode)

        self.write(CAL_CONTROL, CAL_TX_QUAD)?;
        self.poll(
            CAL_CONTROL,
            CAL_TX_QUAD,
            false,
            100,
            10,
            "TX quadrature calibration failed",
        )
    }

    /// Run the TX quadrature calibration for both TX output ports. Must be
    /// called in the ALERT state. Leaves RX quadrature tracking disabled.
    pub fn calibrate_tx_quadrature(&mut self) -> Result<(), Error> {
        if self.ensm_state()? != 5 {
            return Err(Error::Rfic("TX quadrature calibration requires ALERT state"));
        }

        // Turn off free-running and continuous calibrations.
        self.write(0x169, 0xC0)?;

        let orig_inputsel = self.regs.inputsel;

        // TX port A.
        self.regs.inputsel &= 0xBF;
        self.write(0x004, self.regs.inputsel)?;
        let first = self.tx_quadrature_cal_routine();

        // TX port B.
        let second = first.and_then(|()| {
            self.regs.inputsel |= 0x40;
            self.write(0x004, self.regs.inputsel)?;
            self.tx_quadrature_cal_routine()
        });

        // Restore the port selection even if a pass failed.
        self.regs.inputsel = orig_inputsel;
        self.write(0x004, orig_inputsel)?;
        second
    }
}

#[cfg(test)]
mod tests {
    use super::super::spi::mock::Op;
    use super::super::tests::dev;
    use super::*;
    use std::time::Duration;

    /// M3f: baseband DC offset calibration, exact reference sequence.
    #[test]
    fn bb_dc_sequence() {
        let mut d = dev();
        d.calibrate_baseband_dc_offset().unwrap();
        assert_eq!(
            d.bus.ops,
            vec![
                Op::Write(0x18B, 0x83),
                Op::Write(0x193, 0x3F),
                Op::Write(0x190, 0x0F),
                Op::Write(0x194, 0x01),
                Op::Write(0x016, 0x01),
                Op::Read(0x016),
            ]
        );
    }

    /// M3f: RF DC offset calibration, both band variants.
    #[test]
    fn rf_dc_sequence() {
        let mut d = dev();
        d.rx_freq = 800e6;
        d.calibrate_rf_dc_offset().unwrap();
        assert_eq!(
            d.bus.ops,
            vec![
                Op::Write(0x186, 0x32),
                Op::Write(0x187, 0x24),
                Op::Write(0x188, 0x05),
                Op::Write(0x185, 0x20),
                Op::Write(0x18B, 0x83),
                Op::Write(0x189, 0x30),
                Op::Write(0x016, 0x02),
                Op::Read(0x016),
                Op::Write(0x18B, 0x8D),
            ]
        );
        d.bus.clear();
        d.rx_freq = 5.2e9;
        d.calibrate_rf_dc_offset().unwrap();
        assert_eq!(
            &d.bus.writes()[..3],
            &[(0x186, 0x28), (0x187, 0x34), (0x188, 0x06)]
        );
    }

    #[test]
    fn calibration_waits_for_self_clearing_bit() {
        let mut d = dev();
        d.bus.sticky.remove(&0x016);
        // Reads fall through to the last written value, so the bit appears
        // stuck until queued values say otherwise.
        d.bus.queued.insert(0x016, vec![0x01, 0x01, 0x00]);
        d.calibrate_baseband_dc_offset().unwrap();
        let n = d.bus.ops.len();
        assert_eq!(
            &d.bus.ops[n - 5..],
            &[
                Op::Read(0x016),
                Op::Delay(Duration::from_millis(5)),
                Op::Read(0x016),
                Op::Delay(Duration::from_millis(5)),
                Op::Read(0x016),
            ]
        );
    }

    #[test]
    fn stuck_calibration_times_out() {
        let mut d = dev();
        d.bus.sticky.insert(0x016, 0x02);
        d.rx_freq = 800e6;
        let err = d.calibrate_rf_dc_offset().unwrap_err();
        assert!(matches!(err, Error::Rfic("RF DC offset calibration failed")));
        // Tracking must not be re-enabled after a failed calibration.
        assert_ne!(d.bus.writes().last(), Some(&(0x18B, 0x8D)));
        assert!(!d.calibrations_done(CAL_RF_DC).unwrap());
        assert!(d.calibrations_done(CAL_BB_DC).unwrap());
    }

    /// M3f: RX quadrature calibration. The TX LO is parked at
    /// RX LO + BW/2 for the calibration and then restored.
    #[test]
    fn rx_quadrature_sequence() {
        let mut d = dev();
        d.rx_freq = 800e6;
        d.tx_freq = 850e6;
        d.rx_bb_lp_bw = 10e6;
        d.calibrate_rx_quadrature().unwrap();
        let w = d.bus.writes();
        assert_eq!(
            &w[..7],
            &[
                (0x168, 0x03),
                (0x16E, 0x25),
                (0x16A, 0x75),
                (0x16B, 0x95),
                (0x057, 0x33),
                (0x169, 0xC0),
                (0x004, 0x40), // TX tune to 805 MHz begins (port B)
            ]
        );
        // 805 MHz: /8, VCO 6.44 GHz = 80 MHz * 80.5 ->
        // N_int 80, N_frac = round(0.5 * 8388593) = 4194297 = 0x3FFFF9.
        let tune = w.iter().position(|&x| x == (0x273, 0xF9)).unwrap();
        assert_eq!(
            &w[tune..tune + 8],
            &[
                (0x273, 0xF9),
                (0x274, 0xFF),
                (0x275, 0x3F),
                (0x272, 0x00),
                (0x271, 0x50),
                (0x005, 0x20),
                (0x016, 0x20),
                (0x057, 0x30),
            ]
        );
        // TX LO restored to 850 MHz: VCO 6.8 GHz = 80 MHz * 85.
        let n = w.len();
        assert_eq!(
            &w[n - 6..],
            &[
                (0x273, 0x00),
                (0x274, 0x00),
                (0x275, 0x00),
                (0x272, 0x00),
                (0x271, 0x55),
                (0x005, 0x20),
            ]
        );
        assert_eq!(d.tx_freq, 850e6);
    }

    /// M3f: TX quadrature calibration runs once per TX port and restores
    /// the port selection.
    #[test]
    fn tx_quadrature_sequence() {
        let mut d = dev();
        d.regs.inputsel = 0x70;
        d.rx_freq = 800e6;
        d.baseband_bw = 50e6;
        d.tfir_factor = 2;
        // Mock 0x0A3 reads 0x40: NCO bits 01.
        d.calibrate_tx_quadrature().unwrap();
        let pass = |inputsel: u8| {
            vec![
                Op::Write(0x004, inputsel),
                Op::Read(0x0A3),
                Op::Write(0x0A0, 0x35), // 0x15 | (0x40 >> 1)
                Op::Read(0x0A3),
                Op::Write(0x0A3, 0x40),
                Op::Write(0x0A1, 0x7B),
                Op::Write(0x0A9, 0xFF),
                Op::Write(0x0A2, 0x7F),
                Op::Write(0x0A5, 0x01),
                Op::Write(0x0A6, 0x01),
                Op::Write(0x0AA, 0x22),
                Op::Write(0x0A4, 0xF0),
                Op::Write(0x0AE, 0x00),
                Op::Write(0x016, 0x10),
                Op::Read(0x016),
            ]
        };
        let mut expected = vec![Op::Read(0x017), Op::Write(0x169, 0xC0)];
        expected.extend(pass(0x30));
        expected.extend(pass(0x70));
        expected.push(Op::Write(0x004, 0x70));
        assert_eq!(d.bus.ops, expected);
        assert_eq!(d.regs.inputsel, 0x70);
    }

    #[test]
    fn tx_quadrature_gain_index_above_1300mhz() {
        let mut d = dev();
        d.rx_freq = 2.4e9;
        d.baseband_bw = 50e6;
        d.tfir_factor = 2;
        d.calibrate_tx_quadrature().unwrap();
        assert!(d.bus.writes().contains(&(0x0AA, 0x25)));
        assert!(!d.bus.writes().contains(&(0x0AA, 0x22)));
    }

    #[test]
    fn tx_quadrature_rejects_tone_outside_filter() {
        let mut d = dev();
        d.regs.inputsel = 0x30;
        d.baseband_bw = 50e6;
        d.tfir_factor = 2;
        // NCO bits 11: tone at 50 MHz * 2 * 4 / 32 * 2 = 25 MHz, at the
        // edge; bits 11 with FIR x4 pushes it outside the 25 MHz filter.
        d.bus.sticky.insert(0x0A3, 0xC0);
        d.tfir_factor = 4;
        assert!(d.calibrate_tx_quadrature().is_err());
        // Port selection is still restored.
        assert_eq!(d.bus.writes().last(), Some(&(0x004, 0x30)));
    }

    #[test]
    fn tx_quadrature_requires_alert() {
        let mut d = dev();
        d.bus.sticky.insert(0x017, 0x0A);
        assert!(d.calibrate_tx_quadrature().is_err());
        assert!(d.bus.writes().is_empty());
    }

    #[test]
    fn tracking_configuration() {
        let mut d = dev();
        d.set_dc_offset_tracking(false).unwrap();
        d.set_dc_offset_tracking(true).unwrap();
        d.set_iq_balance_tracking(false).unwrap();
        d.set_iq_balance_tracking(true).unwrap();
        assert_eq!(
            d.bus.writes(),
            vec![(0x18B, 0x8D), (0x18B, 0xAD), (0x169, 0xC0), (0x169, 0xCF)]
        );
    }
}
