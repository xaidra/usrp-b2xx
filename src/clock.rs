//! Reference selection and clock-rate planning.
//!
//! The board has a single master clock: the AD9361 interface clock, which
//! is also the FPGA sample clock and the time base of the stream
//! timestamps. From 220 kS/s upwards the FPGA rate-conversion stages run
//! at unity: the master clock rate equals the sample rate seen by the
//! caller and all decimation/interpolation is done by the AD9361 filter
//! chain. Below that, which is the lowest clock the AD9361 can produce,
//! the master clock runs at a multiple of the sample rate and the FPGA
//! stages make up the difference (see [`rate_ratio`]).
//!
//! The 40 MHz reference oscillator is either free-running or disciplined
//! to an external 10 MHz input. On boards with a discrete reference PLL
//! (ADF4001) that PLL's charge pump is enabled to lock to the external
//! input and tri-stated to let the oscillator run free.

use crate::rfic::spi::SpiMaster;
use crate::Error;

/// Reference clock source.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum ClockSource {
    /// On-board oscillator, free-running.
    #[default]
    Internal,
    /// On-board oscillator disciplined to the external 10 MHz input.
    External,
}

/// Source of the pulse-per-second signal the time counters can be set
/// against.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum TimeSource {
    /// No pulse: the time counters free-run.
    #[default]
    None,
    /// A one-per-second pulse generated inside the FPGA from its bus
    /// clock. Useful for testing; not tied to anything external.
    Internal,
    /// The external PPS input.
    External,
    /// The on-board GPS receiver's PPS output.
    Gps,
}

impl TimeSource {
    /// Value of the PPS select field in the time/sync control register.
    pub fn select(self) -> u32 {
        match self {
            Self::Gps => 0,
            Self::External => 1,
            Self::Internal => 2,
            Self::None => 3,
        }
    }
}

/// Lowest supported sample rate in Hz.
pub const MIN_SAMPLE_RATE: f64 = 2e3;
/// Lowest master clock rate in Hz. Sample rates below it use the FPGA
/// rate-conversion stages.
pub const MIN_CLOCK_RATE: f64 = 220e3;
/// Master clock rates used with FPGA rate conversion are at least this,
/// in Hz.
pub const CONVERTED_CLOCK_FLOOR: f64 = 1e6;

/// Ratio of master clock rate to sample rate for a requested sample
/// rate: 1 from 220 kS/s upwards. Below, the smallest multiple of four
/// that puts the master clock at 1 MHz or more; a multiple of four
/// engages both half-band filters of the FPGA stages, which keeps their
/// passband flat. At most 500 (a CIC factor of 125), inside the range
/// of ratios the FPGA stages are used with elsewhere (up to 512).
pub fn rate_ratio(sps: f64) -> u32 {
    if !sps.is_finite() || sps >= MIN_CLOCK_RATE - RATE_TOLERANCE {
        return 1;
    }
    // The small allowance keeps a rate that lands exactly on the floor
    // from being pushed to the next ratio by rounding.
    let quads = (CONVERTED_CLOCK_FLOOR / (4.0 * sps.max(MIN_SAMPLE_RATE)) - 1e-6).ceil();
    4 * quads as u32
}

/// Samples per packet for streaming at `sps`: the largest packet, cut
/// down at low rates so that a packet spans about 50 ms at most. A
/// reduced count is made odd, so that the packet's byte length is never
/// a multiple of the USB packet size.
pub fn packet_samples(sps: f64, max: usize) -> usize {
    let n = (sps * 0.05).ceil().max(1.0);
    if n >= max as f64 {
        return max;
    }
    (n as usize | 1).min(max)
}
/// Highest sample rate with one channel active, in Hz.
pub const MAX_SAMPLE_RATE_1CH: f64 = 61.44e6;
/// Highest sample rate with two channels active, in Hz. The digital
/// interface to the RFIC is shared, so each channel gets half of it.
pub const MAX_SAMPLE_RATE_2CH: f64 = 30.72e6;

/// Slack allowed when comparing an achieved rate against a limit, in Hz.
pub const RATE_TOLERANCE: f64 = 1.0;

/// Highest sample rate for a given number of active channels per
/// direction.
pub fn max_sample_rate(channels: usize) -> f64 {
    if channels >= 2 {
        MAX_SAMPLE_RATE_2CH
    } else {
        MAX_SAMPLE_RATE_1CH
    }
}

/// Check a sample rate against the limits for `channels` active channels.
pub fn validate_sample_rate(sps: f64, channels: usize) -> Result<(), Error> {
    // The rate actually achieved by the PLL can differ from the nominal
    // value by a fraction of a hertz; allow for that at the limits.
    if !sps.is_finite() || sps < MIN_SAMPLE_RATE {
        return Err(Error::InvalidArgument("sample rate below 2 kS/s"));
    }
    if sps > max_sample_rate(channels) + RATE_TOLERANCE {
        return Err(Error::InvalidArgument(if channels >= 2 {
            "sample rate above 30.72 MS/s with two channels active"
        } else {
            "sample rate above 61.44 MS/s"
        }));
    }
    Ok(())
}

/// Convert a duration in seconds to sample-clock ticks.
pub fn seconds_to_ticks(seconds: f64, clock_rate: f64) -> u64 {
    (seconds * clock_rate).round().max(0.0) as u64
}

/// Convert sample-clock ticks to seconds.
pub fn ticks_to_seconds(ticks: u64, clock_rate: f64) -> f64 {
    ticks as f64 / clock_rate
}

/// Settings word for an FPGA rate-conversion stage (decimator or
/// interpolator) with overall ratio `ratio`. Up to two half-band stages
/// are enabled for each factor of two; the remainder goes to the CIC.
/// `rx` selects the receive encoding (the two half-band enable bits are
/// assigned in opposite order for transmit).
pub fn rate_stage_word(ratio: u32, rx: bool) -> u32 {
    let mut cic = ratio.max(1);
    let mut hb0 = 0;
    let mut hb1 = 0;
    if cic % 2 == 0 {
        hb0 = 1;
        cic /= 2;
    }
    if cic % 2 == 0 {
        hb1 = 1;
        cic /= 2;
    }
    if rx {
        (hb0 << 9) | (hb1 << 8) | (cic & 0xFF)
    } else {
        (hb1 << 9) | (hb0 << 8) | (cic & 0xFF)
    }
}

/// Scaling word for an FPGA rate-conversion stage. It compensates the
/// CORDIC gain (1.648) and the CIC gain (`cic^order`, less the
/// power-of-two part removed in the FPGA), in 1.16 fixed point.
pub fn rate_stage_scale(ratio: u32, rx: bool) -> u32 {
    let mut cic = ratio.max(1);
    for _ in 0..2 {
        if cic % 2 == 0 {
            cic /= 2;
        }
    }
    let order = if rx { 4 } else { 3 };
    let rate_pow = f64::from(cic & 0xFF).powi(order);
    let adjustment = 2f64.powf(rate_pow.log2().ceil()) / (1.648 * rate_pow);
    (65536.0 * adjustment).round() as u32
}

/// ADF4001 latch words in programming order (initialization latch,
/// function latch, R counter, N counter).
///
/// Configuration: R = 1, N = 4 (10 MHz reference against the 40 MHz
/// oscillator), both charge-pump currents at maximum, positive phase
/// detector polarity, digital lock detect on MUXOUT. The charge pump is
/// active when `lock_to_external` is set and tri-stated otherwise.
pub fn adf4001_latches(lock_to_external: bool) -> [u32; 4] {
    let function = (1 << 4)       // MUXOUT: digital lock detect
        | (1 << 7)                // phase detector polarity: positive
        | (u32::from(!lock_to_external) << 8) // charge pump tri-state
        | (7 << 15)               // charge pump current setting 1
        | (7 << 18); // charge pump current setting 2
    [
        function | 3,  // initialization latch
        function | 2,  // function latch
        1 << 2,        // R counter latch: R = 1
        (4 << 8) | 1,  // N counter latch: N = 4
    ]
}

/// Program the ADF4001 reference PLL through `spi`.
pub fn program_reference_pll(
    spi: &mut impl SpiMaster,
    lock_to_external: bool,
) -> Result<(), Error> {
    for latch in adf4001_latches(lock_to_external) {
        spi.transact(latch, 24, false)?;
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn time_source_select_values() {
        assert_eq!(TimeSource::Gps.select(), 0);
        assert_eq!(TimeSource::External.select(), 1);
        assert_eq!(TimeSource::Internal.select(), 2);
        assert_eq!(TimeSource::None.select(), 3);
        assert_eq!(TimeSource::default(), TimeSource::None);
    }

    #[test]
    fn sample_rate_limits() {
        assert!(validate_sample_rate(1e6, 1).is_ok());
        assert!(validate_sample_rate(61.44e6, 1).is_ok());
        assert!(validate_sample_rate(61.44e6, 2).is_err());
        assert!(validate_sample_rate(30.72e6, 2).is_ok());
        assert!(validate_sample_rate(100e3, 1).is_ok());
        assert!(validate_sample_rate(2e3, 1).is_ok());
        assert!(validate_sample_rate(1999.0, 1).is_err());
        assert!(validate_sample_rate(62e6, 1).is_err());
        // An achieved rate a fraction of a hertz off nominal is accepted.
        assert!(validate_sample_rate(61.44e6 + 0.01, 1).is_ok());
        assert!(validate_sample_rate(30.72e6 + 0.01, 2).is_ok());
        assert!(validate_sample_rate(220e3 - 0.01, 1).is_ok());
        assert_eq!(rate_ratio(220e3 - 0.01), 1);
        assert!(validate_sample_rate(61.44e6 + 2.0, 1).is_err());
        assert!(validate_sample_rate(f64::NAN, 1).is_err());
    }

    #[test]
    fn rate_ratios() {
        assert_eq!(rate_ratio(61.44e6), 1);
        assert_eq!(rate_ratio(220e3), 1);
        // Below the clock floor: smallest multiple of 4 reaching 1 MHz.
        assert_eq!(rate_ratio(219e3), 8); // 4 x 219k = 876k < 1M
        assert_eq!(rate_ratio(200e3), 8);
        assert_eq!(rate_ratio(100e3), 12); // 2.5 -> 3 quads
        assert_eq!(rate_ratio(125e3), 8);
        assert_eq!(rate_ratio(48e3), 24); // 5.2 -> 6 quads, 1.152 MHz
        assert_eq!(rate_ratio(2e3), 500);
        // A rate that lands exactly on the floor keeps its ratio when the
        // achieved value is a hair either side of nominal.
        assert_eq!(rate_ratio(1e6 / 220.0), 220);
        assert_eq!(rate_ratio(1e6 / 220.0 + 1e-5), 220);
        assert_eq!(rate_ratio(1e6 / 220.0 - 1e-5), 220);
        // Every ratio leaves a CIC factor the 8-bit field can hold and a
        // clock inside the RFIC's range.
        for sps in [2e3, 2.5e3, 7e3, 48e3, 96e3, 150e3, 219.9e3] {
            let d = rate_ratio(sps);
            assert_eq!(d % 4, 0);
            assert!(d <= 512);
            assert!(d as f64 * sps >= CONVERTED_CLOCK_FLOOR - 1.0 && d as f64 * sps < 2.0 * CONVERTED_CLOCK_FLOOR + 4.0 * sps);
            assert_eq!(rate_stage_word(d, true) & 0x300, 0x300);
        }
    }

    #[test]
    fn packet_sizes() {
        assert_eq!(packet_samples(1e6, 4086), 4086);
        assert_eq!(packet_samples(81_720.0, 4086), 4086);
        assert_eq!(packet_samples(48e3, 4086), 2401);
        assert_eq!(packet_samples(2e3, 4086), 101);
        // Reduced sizes are odd: 16 + 4n is then never a multiple of 512.
        for sps in [2e3, 3e3, 10e3, 48e3, 80e3] {
            assert_eq!(packet_samples(sps, 4086) % 2, 1);
        }
    }

    #[test]
    fn tick_conversion() {
        assert_eq!(seconds_to_ticks(0.05, 30.72e6), 1_536_000);
        assert_eq!(seconds_to_ticks(-1.0, 1e6), 0);
        assert_eq!(ticks_to_seconds(1_536_000, 30.72e6), 0.05);
    }

    #[test]
    fn rate_stage_words() {
        // Unity: no half-bands, CIC ratio 1.
        assert_eq!(rate_stage_word(1, true), 0x001);
        assert_eq!(rate_stage_word(1, false), 0x001);
        // 128 = 2 * 2 * 32: both half-bands, CIC 32.
        assert_eq!(rate_stage_word(128, true), 0x320);
        assert_eq!(rate_stage_word(128, false), 0x320);
        // 2: one half-band; the enable bit differs between RX and TX.
        assert_eq!(rate_stage_word(2, true), 0x201);
        assert_eq!(rate_stage_word(2, false), 0x101);
        // 6 = 2 * 3.
        assert_eq!(rate_stage_word(6, true), 0x203);
    }

    #[test]
    fn rate_stage_scaling() {
        // Unity: 65536 / 1.648 = 39766.99 -> 39767.
        assert_eq!(rate_stage_scale(1, true), 39767);
        assert_eq!(rate_stage_scale(1, false), 39767);
        // RX, CIC 3: 3^4 = 81 -> 128 / (1.648 * 81) * 65536 = 62841.7.
        assert_eq!(rate_stage_scale(12, true), 62842);
        // TX, CIC 3: 3^3 = 27 -> 32 / (1.648 * 27) * 65536 = 47131.2.
        assert_eq!(rate_stage_scale(12, false), 47131);
    }

    #[test]
    fn adf4001_latch_words() {
        // Function bits: 0x10 | 0x80 | 0x38000 | 0x1C0000 = 0x1F8090,
        // plus 0x100 for tri-state.
        assert_eq!(
            adf4001_latches(false),
            [0x1F_8193, 0x1F_8192, 0x00_0004, 0x00_0401]
        );
        assert_eq!(
            adf4001_latches(true),
            [0x1F_8093, 0x1F_8092, 0x00_0004, 0x00_0401]
        );
    }

    struct Rec(Vec<(u32, u32, bool)>);
    impl SpiMaster for Rec {
        fn transact(&mut self, word: u32, bits: u32, readback: bool) -> Result<u32, Error> {
            self.0.push((word, bits, readback));
            Ok(0)
        }
    }

    #[test]
    fn reference_pll_programming_order() {
        let mut spi = Rec(Vec::new());
        program_reference_pll(&mut spi, true).unwrap();
        assert_eq!(
            spi.0,
            vec![
                (0x1F_8093, 24, false),
                (0x1F_8092, 24, false),
                (0x00_0004, 24, false),
                (0x00_0401, 24, false),
            ]
        );
    }
}
