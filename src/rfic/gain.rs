//! Receive gain tables, manual RX gain and TX attenuation.
//!
//! RX gain is set in manual gain control mode as an index into the
//! full gain table (one index per dB, 0–76). Three tables cover the LO
//! ranges below 1.3 GHz, 1.3–4 GHz and 4–6 GHz; the table is reloaded
//! when the RX LO crosses a boundary. TX level is set through the
//! attenuation word in 0.25 dB steps.

use super::tables::*;
use super::{Ad9361, Chain, Direction, RegisterBus, MAX_RX_GAIN, MAX_TX_GAIN};
use crate::Error;

/// Receive gain control mode of one chain.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum GainMode {
    /// Manual: the gain index set by the caller is used.
    #[default]
    Manual,
    /// Automatic, slow attack: for signals whose level changes slowly.
    SlowAgc,
    /// Automatic, fast attack: for bursts that start at unknown levels.
    FastAgc,
}

/// Map a requested RX gain in dB to the gain-table index.
pub fn rx_gain_index(db: f64) -> u8 {
    let index = db as i32;
    index.clamp(0, MAX_RX_GAIN as i32) as u8
}

/// Map a requested TX gain in dB (0 to 89.75) to the 9-bit attenuation
/// word, in 0.25 dB steps.
pub fn tx_attenuation_word(db: f64) -> u16 {
    let db = db.clamp(0.0, MAX_TX_GAIN);
    ((MAX_TX_GAIN - db) * 4.0) as u16
}

impl<B: RegisterBus> Ad9361<B> {
    /// Load the mixer transconductance sub-table (fixed for all bands).
    pub(crate) fn program_mixer_gm_subtable(&mut self) -> Result<(), Error> {
        const GAIN: [u8; 16] = [
            0x78, 0x74, 0x70, 0x6C, 0x68, 0x64, 0x60, 0x5C, 0x58, 0x54, 0x50, 0x4C, 0x48, 0x30,
            0x18, 0x00,
        ];
        const GM: [u8; 16] = [
            0x00, 0x0D, 0x15, 0x1B, 0x21, 0x25, 0x29, 0x2C, 0x2F, 0x31, 0x33, 0x34, 0x35, 0x3A,
            0x3D, 0x3E,
        ];

        // Start the table clock.
        self.write(0x13F, 0x02)?;

        for i in (0..16u8).rev() {
            let k = usize::from(15 - i);
            self.write(0x138, i)?;
            self.write(0x139, GAIN[k])?;
            self.write(0x13A, 0x00)?;
            self.write(0x13B, GM[k])?;
            self.write(0x13F, 0x06)?;
            self.write(0x13C, 0x00)?;
            self.write(0x13C, 0x00)?;
        }

        // Clear the write bit and stop the clock.
        self.write(0x13F, 0x02)?;
        self.write(0x13C, 0x00)?;
        self.write(0x13C, 0x00)?;
        self.write(0x13F, 0x00)?;
        Ok(())
    }

    /// Load the RX gain table for the current RX LO band. Does nothing if
    /// the table for that band is already loaded.
    pub(crate) fn program_gain_table(&mut self) -> Result<(), Error> {
        let (table, id): (&[[u8; 3]; 77], u8) = if self.rx_freq < 1300e6 {
            (&GAIN_TABLE_SUB_1300MHZ, 1)
        } else if self.rx_freq < 4e9 {
            (&GAIN_TABLE_1300_TO_4000MHZ, 2)
        } else if self.rx_freq <= 6e9 {
            (&GAIN_TABLE_4000_TO_6000MHZ, 3)
        } else {
            return Err(Error::Rfic("RX frequency outside gain table range"));
        };

        if self.curr_gain_table == id {
            return Ok(());
        }
        self.curr_gain_table = id;

        // Start the gain table clock.
        self.write(0x137, 0x1A)?;

        for index in 0..91u8 {
            // Entries above the table length are zero.
            let row = table.get(usize::from(index)).copied().unwrap_or([0, 0, 0]);
            self.write(0x130, index)?;
            self.write(0x131, row[0])?;
            self.write(0x132, row[1])?;
            self.write(0x133, row[2])?;
            self.write(0x137, 0x1E)?;
            self.write(0x134, 0x00)?;
            self.write(0x134, 0x00)?;
        }

        // Clear the write bit and stop the clock.
        self.write(0x137, 0x1A)?;
        self.write(0x134, 0x00)?;
        self.write(0x134, 0x00)?;
        self.write(0x137, 0x00)?;
        Ok(())
    }

    /// Configure gain control for manual (MGC) operation on both receivers
    /// using the full gain table.
    pub(crate) fn setup_gain_control(&mut self) -> Result<(), Error> {
        for (addr, value) in [
            (0x0FA, 0xE0), // gain control mode select: manual on RX1 and RX2
            (0x0FB, 0x08), // full table, no digital gain
            (0x0FC, 0x23), // increment step size, ADC overrange size
            (0x0FD, 0x4C), // maximum full-table gain index
            (0x0FE, 0x44), // decrement step size, peak overload time
            (0x100, 0x6F), // maximum digital gain
            (0x104, 0x2F), // ADC small overload threshold
            (0x105, 0x3A), // ADC large overload threshold
            (0x107, 0x31), // large LMT overload threshold
            (0x108, 0x39), // small LMT overload threshold
            (0x109, 0x23), // RX1 full-table gain index
            (0x10A, 0x58), // RX1 LPF gain index
            (0x10B, 0x00), // RX1 digital gain index
            (0x10C, 0x23), // RX2 full-table gain index
            (0x10D, 0x18), // RX2 LPF gain index
            (0x10E, 0x00), // RX2 digital gain index
            (0x114, 0x30), // low power threshold
            (0x11A, 0x27), // initial LMT gain limit
            (0x081, 0x00), // TX symbol gain control
        ] {
            self.write(addr, value)?;
        }
        Ok(())
    }

    /// Load the gain-control settings used when a receiver runs under
    /// automatic gain control. The mode-select register (0x0FA) is not
    /// touched; it is written by [`set_gain_mode`](Self::set_gain_mode).
    pub(crate) fn setup_gain_control_agc(&mut self) -> Result<(), Error> {
        for (addr, value) in [
            (0x0FB, 0x08), // full table, no digital gain
            (0x0FC, 0x23), // increment step size, ADC overrange size
            (0x0FD, 0x4C), // maximum full-table gain index
            (0x0FE, 0x44), // decrement step size, peak overload time
            (0x100, 0x6F), // maximum digital gain
            (0x101, 0x0A),
            (0x103, 0x08),
            (0x104, 0x2F), // ADC small overload threshold
            (0x105, 0x3A), // ADC large overload threshold
            (0x106, 0x22),
            (0x107, 0x2B), // large LMT overload threshold
            (0x108, 0x31), // small LMT overload threshold
            (0x111, 0x0A),
            (0x11A, 0x1C), // initial LMT gain limit
            (0x120, 0x0C),
            (0x121, 0x44),
            (0x122, 0x44),
            (0x123, 0x11),
            (0x124, 0xF5),
            (0x125, 0x3B),
            (0x128, 0x03),
            (0x129, 0x56),
            (0x12A, 0x22),
        ] {
            self.write(addr, value)?;
        }
        Ok(())
    }

    /// Select manual or automatic gain control for one receive chain.
    ///
    /// The mode of each chain is a two-bit field of register 0x0FA. When
    /// the receivers move between "all manual" and "at least one
    /// automatic", the matching set of gain-control thresholds is loaded;
    /// returning to all-manual also restores the manual gain indexes.
    pub fn set_gain_mode(&mut self, chain: Chain, mode: GainMode) -> Result<(), Error> {
        let (index, shift) = match chain {
            Chain::One => (0, 0),
            Chain::Two => (1, 2),
        };
        let current = self.read(0x0FA)?;
        let previous = current & 0x0F;
        let bits = match mode {
            GainMode::Manual => 0x00,
            GainMode::FastAgc => 0x01,
            GainMode::SlowAgc => 0x02,
        };
        self.write(0x0FA, (current & !(0x03 << shift)) | (bits << shift))?;
        let now = self.read(0x0FA)? & 0x0F;
        self.rx_gain_mode[index] = mode;

        if previous == 0 && now != 0 {
            self.setup_gain_control_agc()?;
        } else if previous != 0 && now == 0 {
            // The manual settings include default gain indexes; put the
            // caller's gains back afterwards.
            self.setup_gain_control()?;
            self.reprogram_gains()?;
        }
        Ok(())
    }

    /// Gain control mode last selected for a chain.
    pub fn gain_mode(&self, chain: Chain) -> GainMode {
        self.rx_gain_mode[match chain {
            Chain::One => 0,
            Chain::Two => 1,
        }]
    }

    /// Select again the gain modes of both chains, after a sequence that
    /// reset gain control to manual (such as a sample-rate change).
    pub(crate) fn reapply_gain_modes(&mut self) -> Result<(), Error> {
        let modes = self.rx_gain_mode;
        for (chain, mode) in [(Chain::One, modes[0]), (Chain::Two, modes[1])] {
            if mode != GainMode::Manual {
                self.set_gain_mode(chain, mode)?;
            }
        }
        Ok(())
    }

    /// Gain-table index a receive chain is using right now, as reported by
    /// the chip. Under automatic gain control this follows the signal; in
    /// manual mode it is the index that was set. Only meaningful while the
    /// chain is powered.
    pub fn rx_gain_index_now(&mut self, chain: Chain) -> Result<u8, Error> {
        let addr = match chain {
            Chain::One => 0x2B0,
            Chain::Two => 0x2B5,
        };
        Ok(self.read(addr)? & 0x7F)
    }

    /// Set the gain of one chain. For RX, `db` is the gain-table index
    /// (0–76 dB). For TX, `db` is 0–89.75 and is applied as attenuation
    /// from full scale in 0.25 dB steps. Returns the value applied.
    pub fn set_gain(&mut self, direction: Direction, chain: Chain, db: f64) -> Result<f64, Error> {
        let ch = match chain {
            Chain::One => 0,
            Chain::Two => 1,
        };
        match direction {
            Direction::Rx => {
                let index = rx_gain_index(db);
                self.rx_gain[ch] = db;
                let addr = if ch == 0 { 0x109 } else { 0x10C };
                self.write(addr, index)?;
                Ok(f64::from(index))
            }
            Direction::Tx => {
                let word = tx_attenuation_word(db);
                self.tx_gain[ch] = db;
                let base = if ch == 0 { 0x073 } else { 0x075 };
                self.write(base, (word & 0xFF) as u8)?;
                self.write(base + 1, ((word >> 8) & 0x01) as u8)?;
                // Apply both attenuation bytes at once.
                self.write(0x07C, 0x40)?;
                Ok(MAX_TX_GAIN - f64::from(word) / 4.0)
            }
        }
    }

    /// Last requested gain for a chain, in dB.
    pub fn gain(&self, direction: Direction, chain: Chain) -> f64 {
        let ch = match chain {
            Chain::One => 0,
            Chain::Two => 1,
        };
        match direction {
            Direction::Rx => self.rx_gain[ch],
            Direction::Tx => self.tx_gain[ch],
        }
    }

    /// Re-apply all four gain settings, e.g. after a band change replaced
    /// the gain table.
    pub(crate) fn reprogram_gains(&mut self) -> Result<(), Error> {
        let (rx, tx) = (self.rx_gain, self.tx_gain);
        self.set_gain(Direction::Rx, Chain::One, rx[0])?;
        self.set_gain(Direction::Rx, Chain::Two, rx[1])?;
        self.set_gain(Direction::Tx, Chain::One, tx[0])?;
        self.set_gain(Direction::Tx, Chain::Two, tx[1])?;
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::super::tests::dev;
    use super::*;

    /// Gain mode changes: mode bits per chain in 0x0FA, and the matching
    /// threshold set loaded only when crossing between all-manual and
    /// some-automatic.
    #[test]
    fn gain_mode_sequences() {
        use super::super::spi::mock::Op;
        let mut d = dev();
        d.bus.regs.insert(0x0FA, 0xE0);

        // Chain 1 to slow AGC: bits 1:0 = 10; first automatic chain, so
        // the AGC thresholds are loaded.
        d.set_gain_mode(Chain::One, GainMode::SlowAgc).unwrap();
        let w = d.bus.writes();
        assert_eq!(d.bus.ops[0], Op::Read(0x0FA));
        assert_eq!(w[0], (0x0FA, 0xE2));
        assert_eq!(
            &w[1..],
            &[
                (0x0FB, 0x08), (0x0FC, 0x23), (0x0FD, 0x4C), (0x0FE, 0x44), (0x100, 0x6F),
                (0x101, 0x0A), (0x103, 0x08), (0x104, 0x2F), (0x105, 0x3A), (0x106, 0x22),
                (0x107, 0x2B), (0x108, 0x31), (0x111, 0x0A), (0x11A, 0x1C), (0x120, 0x0C),
                (0x121, 0x44), (0x122, 0x44), (0x123, 0x11), (0x124, 0xF5), (0x125, 0x3B),
                (0x128, 0x03), (0x129, 0x56), (0x12A, 0x22),
            ]
        );

        // Chain 2 to fast AGC: bits 3:2 = 01; already automatic, nothing
        // else is reloaded.
        d.bus.clear();
        d.set_gain_mode(Chain::Two, GainMode::FastAgc).unwrap();
        assert_eq!(d.bus.writes(), vec![(0x0FA, 0xE6)]);
        assert_eq!(d.gain_mode(Chain::Two), GainMode::FastAgc);

        // Chain 1 back to manual while chain 2 is still automatic.
        d.bus.clear();
        d.set_gain_mode(Chain::One, GainMode::Manual).unwrap();
        assert_eq!(d.bus.writes(), vec![(0x0FA, 0xE4)]);

        // Chain 2 back to manual: all manual again, so the manual set is
        // loaded and the caller's gains are written back over its
        // default indexes.
        d.rx_gain = [41.0, 17.0];
        d.bus.clear();
        d.set_gain_mode(Chain::Two, GainMode::Manual).unwrap();
        let w = d.bus.writes();
        assert_eq!(&w[..2], &[(0x0FA, 0xE0), (0x0FA, 0xE0)]);
        assert_eq!(w.len(), 1 + 19 + 8);
        assert!(w.contains(&(0x109, 0x23)) && w.contains(&(0x10C, 0x23)));
        let n = w.len();
        assert_eq!(&w[n - 8..n - 6], &[(0x109, 41), (0x10C, 17)]);
    }

    #[test]
    fn gain_modes_survive_a_rate_change() {
        let mut d = dev();
        d.initialize().unwrap();
        d.set_gain_mode(Chain::Two, GainMode::SlowAgc).unwrap();
        assert_eq!(d.bus.regs[&0x0FA] & 0x0F, 0x08);
        // A rate change reloads manual gain control; the automatic mode
        // is selected again at the end.
        d.set_clock_rate(10e6).unwrap();
        assert_eq!(d.bus.regs[&0x0FA] & 0x0F, 0x08);
        assert_eq!(d.gain_mode(Chain::Two), GainMode::SlowAgc);
        // The AGC threshold set was reloaded after the manual one.
        let w = d.bus.writes();
        let manual = w.iter().rposition(|&x| x == (0x0FA, 0xE0)).unwrap();
        let agc = w.iter().rposition(|&x| x == (0x12A, 0x22)).unwrap();
        assert!(agc > manual);
        // ... and only once the calibrations, which run under manual gain
        // control, were over.
        let last_cal = w.iter().rposition(|&x| x.0 == 0x016).unwrap();
        let agc_first = agc - 22;
        assert_eq!(w[agc_first].0, 0x0FB);
        assert!(agc_first > last_cal, "automatic gain control restored before the calibrations");
    }

    #[test]
    fn gain_index_readback() {
        let mut d = dev();
        d.bus.sticky.insert(0x2B0, 0x25);
        d.bus.sticky.insert(0x2B5, 0xC1);
        assert_eq!(d.rx_gain_index_now(Chain::One).unwrap(), 0x25);
        assert_eq!(d.rx_gain_index_now(Chain::Two).unwrap(), 0x41);
    }

    #[test]
    fn rx_gain_mapping() {
        assert_eq!(rx_gain_index(-5.0), 0);
        assert_eq!(rx_gain_index(0.0), 0);
        assert_eq!(rx_gain_index(30.9), 30);
        assert_eq!(rx_gain_index(76.0), 76);
        assert_eq!(rx_gain_index(100.0), 76);
    }

    #[test]
    fn tx_attenuation_mapping() {
        assert_eq!(tx_attenuation_word(89.75), 0);
        assert_eq!(tx_attenuation_word(89.5), 1);
        assert_eq!(tx_attenuation_word(79.75), 40);
        assert_eq!(tx_attenuation_word(0.0), 359);
        assert_eq!(tx_attenuation_word(-3.0), 359);
        assert_eq!(tx_attenuation_word(200.0), 0);
    }

    /// M3e: register writes for manual RX gain and TX attenuation.
    #[test]
    fn gain_register_writes() {
        let mut d = dev();
        assert_eq!(d.set_gain(Direction::Rx, Chain::One, 40.0).unwrap(), 40.0);
        assert_eq!(d.set_gain(Direction::Rx, Chain::Two, 73.0).unwrap(), 73.0);
        // 60 dB -> 29.75 dB attenuation -> word 119 = 0x077.
        assert_eq!(d.set_gain(Direction::Tx, Chain::One, 60.0).unwrap(), 60.0);
        // 10 dB -> 79.75 dB attenuation -> word 319 = 0x13F.
        assert_eq!(d.set_gain(Direction::Tx, Chain::Two, 10.0).unwrap(), 10.0);
        assert_eq!(
            d.bus.writes(),
            vec![
                (0x109, 40),
                (0x10C, 73),
                (0x073, 0x77),
                (0x074, 0x00),
                (0x07C, 0x40),
                (0x075, 0x3F),
                (0x076, 0x01),
                (0x07C, 0x40),
            ]
        );
        assert_eq!(d.gain(Direction::Tx, Chain::Two), 10.0);
    }

    #[test]
    fn tx_gain_quantizes_to_quarter_db() {
        let mut d = dev();
        // 50.1 dB -> attenuation 39.65 dB -> word floor(158.6) = 158
        // -> 89.75 - 39.5 = 50.25 dB applied.
        assert_eq!(d.set_gain(Direction::Tx, Chain::One, 50.1).unwrap(), 50.25);
    }

    /// M3e: manual gain control setup, exact reference sequence.
    #[test]
    fn gain_control_setup_sequence() {
        let mut d = dev();
        d.setup_gain_control().unwrap();
        assert_eq!(
            d.bus.writes(),
            vec![
                (0x0FA, 0xE0),
                (0x0FB, 0x08),
                (0x0FC, 0x23),
                (0x0FD, 0x4C),
                (0x0FE, 0x44),
                (0x100, 0x6F),
                (0x104, 0x2F),
                (0x105, 0x3A),
                (0x107, 0x31),
                (0x108, 0x39),
                (0x109, 0x23),
                (0x10A, 0x58),
                (0x10B, 0x00),
                (0x10C, 0x23),
                (0x10D, 0x18),
                (0x10E, 0x00),
                (0x114, 0x30),
                (0x11A, 0x27),
                (0x081, 0x00),
            ]
        );
    }

    #[test]
    fn mixer_gm_subtable_sequence() {
        let mut d = dev();
        d.program_mixer_gm_subtable().unwrap();
        let w = d.bus.writes();
        assert_eq!(w.len(), 1 + 16 * 7 + 4);
        assert_eq!(
            &w[..8],
            &[
                (0x13F, 0x02),
                (0x138, 15),
                (0x139, 0x78),
                (0x13A, 0x00),
                (0x13B, 0x00),
                (0x13F, 0x06),
                (0x13C, 0x00),
                (0x13C, 0x00),
            ]
        );
        // Last entry: index 0 gets gain 0x00, gm 0x3E.
        let n = w.len();
        assert_eq!(
            &w[n - 11..],
            &[
                (0x138, 0),
                (0x139, 0x00),
                (0x13A, 0x00),
                (0x13B, 0x3E),
                (0x13F, 0x06),
                (0x13C, 0x00),
                (0x13C, 0x00),
                (0x13F, 0x02),
                (0x13C, 0x00),
                (0x13C, 0x00),
                (0x13F, 0x00),
            ]
        );
    }

    #[test]
    fn gain_table_load_and_band_switching() {
        let mut d = dev();
        d.rx_freq = 800e6;
        d.program_gain_table().unwrap();
        let w = d.bus.writes();
        assert_eq!(w.len(), 1 + 91 * 7 + 4);
        // Index 0 of every table is {0x00, 0x00, 0x20}; index 8 of the
        // sub-1.3 GHz table is {0x01, 0x03, 0x20}.
        assert_eq!(
            &w[..8],
            &[
                (0x137, 0x1A),
                (0x130, 0),
                (0x131, 0x00),
                (0x132, 0x00),
                (0x133, 0x20),
                (0x137, 0x1E),
                (0x134, 0x00),
                (0x134, 0x00),
            ]
        );
        assert_eq!(
            &w[1 + 8 * 7..1 + 8 * 7 + 4],
            &[(0x130, 8), (0x131, 0x01), (0x132, 0x03), (0x133, 0x20)]
        );
        // Indices 77..=90 are zero-filled.
        assert_eq!(
            &w[1 + 90 * 7..1 + 90 * 7 + 4],
            &[(0x130, 90), (0x131, 0x00), (0x132, 0x00), (0x133, 0x00)]
        );
        assert_eq!(
            &w[w.len() - 4..],
            &[(0x137, 0x1A), (0x134, 0x00), (0x134, 0x00), (0x137, 0x00)]
        );

        // Same band: nothing written. New band: reloaded.
        d.bus.clear();
        d.rx_freq = 900e6;
        d.program_gain_table().unwrap();
        assert!(d.bus.ops.is_empty());
        d.rx_freq = 2.4e9;
        d.program_gain_table().unwrap();
        assert_eq!(d.bus.writes().len(), 1 + 91 * 7 + 4);
        d.bus.clear();
        d.rx_freq = 5.5e9;
        d.program_gain_table().unwrap();
        assert_eq!(d.bus.writes().len(), 1 + 91 * 7 + 4);
    }
}
