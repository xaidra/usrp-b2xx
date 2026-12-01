//! Phase-coherence measurements between the two channels of a 2x2 board.
//!
//! ```text
//! cargo run --release --example coherence -- <fx3_fw> <fpga_bin> rx|tx|skew|lags [carrier_hz] [reps]
//! ```
//!
//! `rx` transmits a two-tone burst from RF A and receives it on RF A and
//! RF B at once. The relative phase of the tone between the two receivers
//! does not depend on the phase of the source, so it isolates what the two
//! receive paths add. The measurement is repeated across events that
//! could disturb it (stream restart, transmit-chain re-enable, retune,
//! sample-rate change, device reopen) and at several tone offsets, which
//! separates a constant phase offset from a sampling-time skew: a skew of
//! one sample appears as a phase slope of 360 degrees per sample rate.
//!
//! Set `USRP_B2XX_WIRING` to `straight` or `crossed` if the board's
//! front-end wiring differs from what its EEPROM identity implies.
//!
//! The signal reaches the receivers through whatever couples the ports
//! (board leakage, or a splitter and cables if fitted). This mode radiates
//! RF from the TX/RX port of RF A.

use std::collections::BTreeMap;
use std::f64::consts::TAU;
use std::path::{Path, PathBuf};
use std::time::Duration;
use usrp_b2xx::{Channel, Complex, Device, Error, RxStream};

const RATE: f64 = 2e6;
/// TX LO sits this far above the RX LO.
const LO_OFFSET: f64 = 300e3;
/// Samples analysed per measurement.
const N: usize = 1 << 16;

#[allow(dead_code)]
fn tone(offset_hz: f64, rate: f64, seconds: f64) -> Vec<Complex<f32>> {
    (0..(rate * seconds) as usize)
        .map(|i| {
            let phase = TAU * (offset_hz / rate * i as f64).fract();
            Complex::new(0.5 * phase.cos() as f32, 0.5 * phase.sin() as f32)
        })
        .collect()
}

/// Complex amplitude of the component at `offset_hz`, and the ratio of
/// its power to everything else in the capture (dB).
fn tone_amplitude(x: &[Complex<f32>], offset_hz: f64, rate: f64) -> (Complex<f64>, f64) {
    let mut acc = Complex::new(0.0f64, 0.0);
    let mut total = 0.0f64;
    for (k, s) in x.iter().enumerate() {
        let phase = -TAU * (offset_hz / rate * k as f64).fract();
        let s = Complex::new(f64::from(s.re), f64::from(s.im));
        acc += s * Complex::new(phase.cos(), phase.sin());
        total += s.norm_sqr();
    }
    let n = x.len() as f64;
    let z = acc / n;
    let tone_power = z.norm_sqr();
    let rest = (total / n - tone_power).max(1e-30);
    (z, 10.0 * (tone_power / rest).log10())
}

/// Circular mean (degrees) and circular standard deviation (degrees).
fn circular(deg: &[f64]) -> (f64, f64) {
    let (mut c, mut s) = (0.0, 0.0);
    for d in deg {
        c += d.to_radians().cos();
        s += d.to_radians().sin();
    }
    let n = deg.len() as f64;
    let r = ((c / n).powi(2) + (s / n).powi(2)).sqrt().min(1.0);
    let std = if r > 0.0 { (-2.0 * r.ln()).sqrt() } else { f64::INFINITY };
    (s.atan2(c).to_degrees(), std.to_degrees())
}

fn wrap(deg: f64) -> f64 {
    (deg + 180.0).rem_euclid(360.0) - 180.0
}

/// One measurement on both receivers, from a burst carrying two tones.
#[derive(Debug, Clone, Copy)]
struct Reading {
    /// Phase of A relative to B extrapolated to the RX LO, degrees: the
    /// part of the phase difference that does not depend on frequency.
    rel_deg: f64,
    /// Sampling-time difference between A and B, in samples, from the
    /// phase slope between the two tones.
    skew: f64,
    /// Standard deviation of the A-B phase of the stronger tone across 16
    /// slices of the capture.
    within_deg: f64,
    snr_a: f64,
    snr_b: f64,
    /// Amplitude ratio A/B in dB.
    ratio_db: f64,
    peak: f32,
}

/// Tone offsets above the TX LO used for each reading.
const TONES: [f64; 2] = [200e3, -400e3];

fn two_tone(rate: f64, seconds: f64) -> Vec<Complex<f32>> {
    (0..(rate * seconds) as usize)
        .map(|i| {
            let mut s = Complex::new(0.0f32, 0.0);
            for f in TONES {
                let phase = TAU * (f / rate * i as f64).fract();
                s += Complex::new(0.3 * phase.cos() as f32, 0.3 * phase.sin() as f32);
            }
            s
        })
        .collect()
}

/// Collect `count` samples from both channels, aligned sample-for-sample,
/// none of them sampled before device time `not_before`.
async fn capture_pair(
    rx: &mut RxStream,
    not_before: u64,
    count: usize,
) -> Result<[Vec<Complex<f32>>; 2], Error> {
    let mut pending: [BTreeMap<u64, Vec<Complex<f32>>>; 2] = [BTreeMap::new(), BTreeMap::new()];
    let mut out = [Vec::with_capacity(count), Vec::with_capacity(count)];
    let mut next: Option<u64> = None;
    while out[0].len() < count {
        match rx.recv().await {
            Ok(buf) => {
                let Some(t) = buf.timestamp else { continue };
                if t < not_before {
                    continue;
                }
                let i = usize::from(buf.channel == Channel::B);
                pending[i].insert(t, buf.samples);
                // Take buffers present on both channels with the same
                // timestamp, in order, with no gap between them.
                loop {
                    let Some((&ta, _)) = pending[0].iter().next() else { break };
                    let Some((&tb, _)) = pending[1].iter().next() else { break };
                    if ta != tb {
                        // One channel is missing a buffer: drop the older.
                        let older = usize::from(tb < ta);
                        let key = ta.min(tb);
                        pending[older].remove(&key);
                        out[0].clear();
                        out[1].clear();
                        next = None;
                        continue;
                    }
                    let a = pending[0].remove(&ta).unwrap();
                    let b = pending[1].remove(&tb).unwrap();
                    if next.is_some_and(|n| n != ta) || a.len() != b.len() {
                        out[0].clear();
                        out[1].clear();
                    }
                    next = Some(ta + a.len() as u64);
                    out[0].extend(a);
                    out[1].extend(b);
                }
            }
            Err(Error::Overflow) => {
                pending[0].clear();
                pending[1].clear();
                out[0].clear();
                out[1].clear();
                next = None;
            }
            Err(e) => return Err(e),
        }
    }
    out[0].truncate(count);
    out[1].truncate(count);
    Ok(out)
}

/// Transmit the two-tone burst on RF A and measure it on both receivers.
async fn measure(dev: &Device, rx: &mut RxStream, rate: f64) -> Result<Reading, Error> {
    let burst = two_tone(rate, 0.45);
    let tx_dev = dev.clone();
    let tx = tokio::spawn(async move { tx_dev.transmit(Channel::A, &burst).await });
    // Let the burst get under way, then analyse a window inside it.
    tokio::time::sleep(Duration::from_millis(120)).await;
    let start = dev.time_now()?;
    let n = (N as f64 * rate / RATE) as usize;
    let [a, b] = capture_pair(rx, start, n).await?;
    tx.await.expect("transmit task")?;

    // Positions of the tones relative to the RX LO, from the programmed LOs.
    let lo_delta = dev.tx_frequency() - dev.rx_frequency();
    let f: Vec<f64> = TONES.iter().map(|t| lo_delta + t).collect();
    let za: Vec<_> = f.iter().map(|f| tone_amplitude(&a, *f, rate)).collect();
    let zb: Vec<_> = f.iter().map(|f| tone_amplitude(&b, *f, rate)).collect();
    let rel: Vec<f64> = (0..2)
        .map(|i| (za[i].0 * zb[i].0.conj()).arg().to_degrees())
        .collect();
    // Phase slope between the tones gives the skew; a skew of one sample
    // is 360 degrees per sample rate. The tone spacing keeps skews within
    // +-1.6 samples unambiguous.
    let slope = wrap(rel[0] - rel[1]) / (f[0] - f[1]);
    let skew = slope / 360.0 * rate;
    let rel_lo = wrap(rel[0] - slope * f[0]);
    let slice = n / 16;
    let slices: Vec<f64> = (0..16)
        .map(|i| {
            let (sa, _) = tone_amplitude(&a[i * slice..(i + 1) * slice], f[0], rate);
            let (sb, _) = tone_amplitude(&b[i * slice..(i + 1) * slice], f[0], rate);
            (sa * sb.conj()).arg().to_degrees()
        })
        .collect();
    let peak = a
        .iter()
        .chain(&b)
        .map(|s| s.re.abs().max(s.im.abs()))
        .fold(0.0f32, f32::max);
    Ok(Reading {
        rel_deg: rel_lo,
        skew,
        within_deg: circular(&slices).1,
        snr_a: za[0].1.min(za[1].1),
        snr_b: zb[0].1.min(zb[1].1),
        ratio_db: 20.0 * (za[0].0.norm() / zb[0].0.norm()).log10(),
        peak,
    })
}

fn report(label: &str, readings: &[Reading]) {
    let phases: Vec<f64> = readings.iter().map(|r| r.rel_deg).collect();
    let (mean, std) = circular(&phases);
    let spread = phases
        .iter()
        .map(|p| wrap(p - mean).abs())
        .fold(0.0f64, f64::max);
    let skews: Vec<f64> = readings.iter().map(|r| r.skew).collect();
    let (smin, smax) = skews
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), s| (lo.min(*s), hi.max(*s)));
    let (rmin, rmax) = readings
        .iter()
        .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), r| {
            (lo.min(r.ratio_db), hi.max(r.ratio_db))
        });
    let within = readings.iter().map(|r| r.within_deg).fold(0.0f64, f64::max);
    println!(
        "{label:<26} n={:<3} phase at LO: mean {mean:+7.2} std {std:5.2} max dev {spread:5.2} deg | \
         skew {smin:+.3}..{smax:+.3} samples | A/B level {rmin:+.1}..{rmax:+.1} dB | within-capture std <= {within:.2} deg",
        readings.len()
    );
    let list: Vec<String> = readings
        .iter()
        .map(|r| format!("{:+.0}/{:+.2}", r.rel_deg, r.skew))
        .collect();
    println!("    phase/skew: {}", list.join(" "));
}

struct Setup {
    fw: PathBuf,
    bin: PathBuf,
    carrier: f64,
}

fn open(setup: &Setup) -> Result<Device, Error> {
    // Front-end wiring: `auto`, `straight` or `crossed`.
    let options = usrp_b2xx::OpenOptions {
        frontend_wiring: match std::env::var("USRP_B2XX_WIRING") {
            Ok(w) => w.parse()?,
            Err(_) => Default::default(),
        },
        ..Default::default()
    };
    let dev = Device::open_first_with(&setup.fw, &setup.bin, &options)?;
    if dev.num_channels() < 2 {
        return Err(Error::InvalidArgument("this measurement needs a two-channel board"));
    }
    dev.set_sample_rate(RATE)?;
    dev.set_tx_frequency(Channel::A, setup.carrier)?;
    dev.set_rx_frequency(Channel::A, setup.carrier - LO_OFFSET)?;
    dev.set_tx_gain(Channel::A, 50.0)?;
    dev.set_tx_gain(Channel::B, 0.0)?;
    dev.set_rx_gain(Channel::A, 40.0)?;
    dev.set_rx_gain(Channel::B, 40.0)?;
    // Two receivers with one transmitter is not a valid chain selection;
    // both transmit chains are enabled and only A is driven.
    dev.set_tx_enabled(Channel::A, true)?;
    dev.set_tx_enabled(Channel::B, true)?;
    Ok(dev)
}

async fn rx_coherence(setup: &Setup, reps: usize) -> Result<(), Error> {
    let mut dev = open(setup)?;
    println!(
        "# RX A vs RX B, carrier {:.3} MHz, {RATE} S/s, {N} samples per reading, tones at {:?} Hz from TX LO",
        setup.carrier / 1e6,
        TONES
    );
    let mut rx = dev.start_rx(&[Channel::A, Channel::B])?;
    let first = measure(&dev, &mut rx, RATE).await?;
    println!(
        "# signal check: tone/rest A {:.1} dB, B {:.1} dB, A/B level {:+.1} dB, peak {:.3} of full scale",
        first.snr_a, first.snr_b, first.ratio_db, first.peak
    );

    // 1. Nothing changes between readings.
    let mut r = Vec::new();
    for _ in 0..reps {
        r.push(measure(&dev, &mut rx, RATE).await?);
    }
    report("repeat, nothing changed", &r);

    // 2. Stream stop and start.
    let mut r = Vec::new();
    for _ in 0..reps {
        rx.stop();
        rx = dev.start_rx(&[Channel::A, Channel::B])?;
        r.push(measure(&dev, &mut rx, RATE).await?);
    }
    report("stream stop/start", &r);

    // 3. Time counters reset on a common edge, nothing else changed.
    let mut r = Vec::new();
    for _ in 0..reps {
        rx.stop();
        dev.reset_time()?;
        rx = dev.start_rx(&[Channel::A, Channel::B])?;
        r.push(measure(&dev, &mut rx, RATE).await?);
    }
    report("time reset", &r);

    // 4. Transmit chains disabled and re-enabled: leaves and re-enters
    //    two-channel mode and re-runs the TX calibration.
    let mut r = Vec::new();
    for _ in 0..reps {
        rx.stop();
        dev.set_tx_enabled(Channel::B, false)?;
        dev.set_tx_enabled(Channel::A, false)?;
        dev.set_tx_enabled(Channel::A, true)?;
        dev.set_tx_enabled(Channel::B, true)?;
        rx = dev.start_rx(&[Channel::A, Channel::B])?;
        r.push(measure(&dev, &mut rx, RATE).await?);
    }
    report("two-channel mode off/on", &r);

    // 5. Retune away and back, inside and outside the calibration window.
    for (label, away) in [("retune -40 MHz and back", -40e6), ("retune -250 MHz and back", -250e6)] {
        let mut r = Vec::new();
        for _ in 0..reps {
            dev.set_rx_frequency(Channel::A, setup.carrier - LO_OFFSET + away)?;
            dev.set_rx_frequency(Channel::A, setup.carrier - LO_OFFSET)?;
            r.push(measure(&dev, &mut rx, RATE).await?);
        }
        report(label, &r);
    }

    // 6. Sample-rate change and back.
    let mut r = Vec::new();
    for _ in 0..reps {
        rx.stop();
        dev.set_sample_rate(4e6)?;
        dev.set_sample_rate(RATE)?;
        rx = dev.start_rx(&[Channel::A, Channel::B])?;
        r.push(measure(&dev, &mut rx, RATE).await?);
    }
    report("rate change and back", &r);

    // 7. Device closed and reopened (full RFIC re-initialisation).
    let mut r = Vec::new();
    for _ in 0..reps.min(10) {
        rx.stop();
        drop(dev);
        dev = open(setup)?;
        rx = dev.start_rx(&[Channel::A, Channel::B])?;
        r.push(measure(&dev, &mut rx, RATE).await?);
    }
    report("close and reopen", &r);

    rx.stop();
    dev.set_tx_enabled(Channel::B, false)?;
    dev.set_tx_enabled(Channel::A, false)?;
    Ok(())
}

/// Collect `count` aligned samples from both channels, with the device
/// time of the first one.
async fn capture_pair_timed(
    rx: &mut RxStream,
    not_before: u64,
    count: usize,
) -> Result<(u64, [Vec<Complex<f32>>; 2]), Error> {
    // Find the first timestamp at or after `not_before` by taking a
    // capture that starts on a packet boundary.
    let mut first = None;
    let mut pending: [BTreeMap<u64, Vec<Complex<f32>>>; 2] = [BTreeMap::new(), BTreeMap::new()];
    let mut out = [Vec::with_capacity(count), Vec::with_capacity(count)];
    let mut next: Option<u64> = None;
    while out[0].len() < count {
        match rx.recv().await {
            Ok(buf) => {
                let Some(t) = buf.timestamp else { continue };
                if t < not_before {
                    continue;
                }
                let i = usize::from(buf.channel == Channel::B);
                pending[i].insert(t, buf.samples);
                loop {
                    let Some((&ta, _)) = pending[0].iter().next() else { break };
                    let Some((&tb, _)) = pending[1].iter().next() else { break };
                    if ta != tb {
                        let older = usize::from(tb < ta);
                        pending[older].remove(&ta.min(tb));
                        out[0].clear();
                        out[1].clear();
                        next = None;
                        first = None;
                        continue;
                    }
                    let a = pending[0].remove(&ta).unwrap();
                    let b = pending[1].remove(&tb).unwrap();
                    if next.is_some_and(|n| n != ta) || a.len() != b.len() {
                        out[0].clear();
                        out[1].clear();
                        first = None;
                    }
                    if first.is_none() {
                        first = Some(ta);
                    }
                    next = Some(ta + a.len() as u64);
                    out[0].extend(a);
                    out[1].extend(b);
                }
            }
            Err(Error::Overflow) => {
                pending[0].clear();
                pending[1].clear();
                out[0].clear();
                out[1].clear();
                next = None;
                first = None;
            }
            Err(e) => return Err(e),
        }
    }
    out[0].truncate(count);
    out[1].truncate(count);
    Ok((first.unwrap_or(0), out))
}

fn tones(offsets: &[f64], rate: f64, seconds: f64) -> Vec<Complex<f32>> {
    let amp = 0.6 / offsets.len() as f32;
    (0..(rate * seconds) as usize)
        .map(|i| {
            let mut s = Complex::new(0.0f32, 0.0);
            for f in offsets {
                let phase = TAU * (f / rate * i as f64).fract();
                s += Complex::new(amp * phase.cos() as f32, amp * phase.sin() as f32);
            }
            s
        })
        .collect()
}

/// Phase (degrees) of the component at `f` in `x`, referred to a tone
/// that started with zero phase at device time `t0`; `first` is the
/// device time of `x[0]`.
fn referred_phase(x: &[Complex<f32>], f: f64, rate: f64, first: u64, t0: u64) -> f64 {
    let (z, _) = tone_amplitude(x, f, rate);
    let lead = first as f64 - t0 as f64;
    wrap(z.arg().to_degrees() - 360.0 * (f / rate * lead).fract())
}

/// For each entry into two-channel mode, measure the receive skew by RF
/// (from one transmitter) and the skew seen through the RFIC's digital
/// loopback. Run with channel alignment disabled in the driver to see
/// the raw behaviour, or enabled to check the correction.
async fn skew_study(setup: &Setup, reps: usize) -> Result<(), Error> {
    let dev = open(setup)?;
    dev.set_tx_gain(Channel::B, 50.0)?;
    println!("# rep  rx_skew(RF)  loopback_skew   [samples]");
    let fa = [200e3, -400e3];
    for rep in 0..reps {
        // Leave and re-enter two-channel mode.
        dev.set_tx_enabled(Channel::B, false)?;
        dev.set_tx_enabled(Channel::A, false)?;
        dev.set_tx_enabled(Channel::A, true)?;
        dev.set_tx_enabled(Channel::B, true)?;
        let mut rx = dev.start_rx(&[Channel::A, Channel::B])?;

        // Receive skew from a single transmitter.
        let rx_skew = measure(&dev, &mut rx, RATE).await?.skew;

        // Digital loopback: the same tone pair on both transmitters.
        dev.set_digital_loopback(true)?;
        let burst = tones(&fa, RATE, 0.5);
        let tx_dev = dev.clone();
        let tx = tokio::spawn(async move {
            tx_dev
                .transmit_aligned(&[(Channel::A, &burst[..]), (Channel::B, &burst[..])])
                .await
        });
        tokio::time::sleep(Duration::from_millis(250)).await;
        let now = dev.time_now()?;
        let (_, [a, b]) = capture_pair_timed(&mut rx, now, N).await?;
        tx.await.expect("transmit task")?;
        dev.set_digital_loopback(false)?;
        let rel = fa.map(|f| {
            let (za, _) = tone_amplitude(&a, f, RATE);
            let (zb, _) = tone_amplitude(&b, f, RATE);
            (za * zb.conj()).arg().to_degrees()
        });
        let lb_skew = wrap(rel[0] - rel[1]) / (fa[0] - fa[1]) / 360.0 * RATE;

        println!(
            "{rep:>4}   {rx_skew:+8.3}     {lb_skew:+8.3}      (alignment {:?})",
            dev.rx_alignment()
        );
        rx.stop();
    }
    dev.set_tx_enabled(Channel::B, false)?;
    dev.set_tx_enabled(Channel::A, false)?;
    Ok(())
}

/// One reading of transmitter B relative to transmitter A.
#[derive(Debug, Clone, Copy)]
struct TxReading {
    /// Phase of B relative to A extrapolated to the TX LO, degrees.
    rel_deg: f64,
    /// Timing of B relative to A, samples (positive: B later).
    skew: f64,
    /// Level of B relative to A at the receiver, dB.
    ratio_db: f64,
}

/// Transmit one aligned burst in which A sends a tone pair during the
/// first half and B continues the same tones during the second half, and
/// compare the two halves on receiver `rx_index` (0 = A, 1 = B).
async fn measure_tx(dev: &Device, rx: &mut RxStream, rx_index: usize) -> Result<TxReading, Error> {
    let half = (RATE * 0.2) as usize;
    let full = tones(&TONES, RATE, 0.4);
    let zero = Complex::new(0.0f32, 0.0);
    let a: Vec<Complex<f32>> = full.iter().enumerate().map(|(i, s)| if i < half { *s } else { zero }).collect();
    let b: Vec<Complex<f32>> = full.iter().enumerate().map(|(i, s)| if i >= half { *s } else { zero }).collect();

    let start = dev.time_now()?;
    let tx_dev = dev.clone();
    let tx = tokio::spawn(async move {
        tx_dev
            .transmit_aligned(&[(Channel::A, &a[..]), (Channel::B, &b[..])])
            .await
    });
    // Record across the whole burst; the start time is known afterwards.
    let (first, pair) = capture_pair_timed(rx, start, (RATE * 0.75) as usize).await?;
    let t0 = tx.await.expect("transmit task")?;
    let x = &pair[rx_index];

    let lo_delta = dev.tx_frequency() - dev.rx_frequency();
    let window = |from: usize| -> Result<(&[Complex<f32>], u64), Error> {
        let at = t0 + from as u64;
        let i = at.checked_sub(first).ok_or(Error::Protocol("capture started after the burst"))? as usize;
        x.get(i..i + N)
            .map(|w| (w, at))
            .ok_or(Error::Protocol("capture ended before the burst"))
    };
    // Windows well inside each half.
    let (wa, ta) = window(half / 4)?;
    let (wb, tb) = window(half + half / 4)?;
    let f = TONES.map(|t| lo_delta + t);
    let pa = [0, 1].map(|i| referred_phase(wa, f[i], RATE, ta, t0));
    let pb = [0, 1].map(|i| referred_phase(wb, f[i], RATE, tb, t0));
    let rel = [0, 1].map(|i| wrap(pb[i] - pa[i]));
    // Slope of B-minus-A phase against frequency: a later B gives a
    // phase that falls with frequency.
    let slope = wrap(rel[0] - rel[1]) / (TONES[0] - TONES[1]);
    let skew = -slope / 360.0 * RATE;
    // Extrapolate to the TX LO (zero baseband offset).
    let rel_lo = wrap(rel[0] - slope * TONES[0]);
    let (za, _) = tone_amplitude(wa, f[0], RATE);
    let (zb, _) = tone_amplitude(wb, f[0], RATE);
    Ok(TxReading {
        rel_deg: rel_lo,
        skew,
        ratio_db: 20.0 * (zb.norm() / za.norm()).log10(),
    })
}

fn report_tx(label: &str, r: &[TxReading]) {
    let phases: Vec<f64> = r.iter().map(|x| x.rel_deg).collect();
    let (mean, std) = circular(&phases);
    let spread = phases.iter().map(|p| wrap(p - mean).abs()).fold(0.0f64, f64::max);
    let (smin, smax) = r.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| (lo.min(x.skew), hi.max(x.skew)));
    let (rmin, rmax) = r.iter().fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), x| (lo.min(x.ratio_db), hi.max(x.ratio_db)));
    println!(
        "{label:<26} n={:<3} phase at LO: mean {mean:+7.2} std {std:5.2} max dev {spread:5.2} deg | \
         skew {smin:+.3}..{smax:+.3} samples | B/A level {rmin:+.1}..{rmax:+.1} dB",
        r.len()
    );
    let list: Vec<String> = r.iter().map(|x| format!("{:+.0}/{:+.2}", x.rel_deg, x.skew)).collect();
    println!("    phase/skew: {}", list.join(" "));
}

/// Transmitter B against transmitter A, across events that could disturb
/// their relationship.
async fn tx_coherence(setup: &Setup, reps: usize) -> Result<(), Error> {
    let mut dev = open(setup)?;
    dev.set_tx_gain(Channel::B, 50.0)?;
    println!(
        "# TX B vs TX A, carrier {:.3} MHz, {RATE} S/s, tones at {:?} Hz from TX LO",
        setup.carrier / 1e6,
        TONES
    );
    let mut rx = dev.start_rx(&[Channel::A, Channel::B])?;

    for (label, rx_index) in [("repeat, seen on RX A", 0), ("repeat, seen on RX B", 1)] {
        let mut r = Vec::new();
        for _ in 0..reps {
            r.push(measure_tx(&dev, &mut rx, rx_index).await?);
        }
        report_tx(label, &r);
    }

    let mut r = Vec::new();
    for _ in 0..reps {
        rx.stop();
        dev.set_tx_channels(&[])?;
        dev.set_tx_channels(&[Channel::A, Channel::B])?;
        rx = dev.start_rx(&[Channel::A, Channel::B])?;
        r.push(measure_tx(&dev, &mut rx, 0).await?);
    }
    report_tx("two-channel mode off/on", &r);

    for (label, away) in [("TX retune -40 MHz and back", -40e6), ("TX retune -250 MHz and back", -250e6)] {
        let mut r = Vec::new();
        for _ in 0..reps {
            dev.set_tx_frequency(Channel::A, setup.carrier + away)?;
            dev.set_tx_frequency(Channel::A, setup.carrier)?;
            r.push(measure_tx(&dev, &mut rx, 0).await?);
        }
        report_tx(label, &r);
    }

    let mut r = Vec::new();
    for _ in 0..reps.min(10) {
        rx.stop();
        drop(dev);
        dev = open(setup)?;
        dev.set_tx_gain(Channel::B, 50.0)?;
        rx = dev.start_rx(&[Channel::A, Channel::B])?;
        r.push(measure_tx(&dev, &mut rx, 0).await?);
    }
    report_tx("close and reopen", &r);

    rx.stop();
    dev.set_tx_channels(&[])?;
    Ok(())
}

const PN_PERIOD: usize = 1024;

/// One period of a pseudo-random QPSK sequence, amplitude 0.5.
fn pn_period() -> Vec<Complex<f32>> {
    let mut x: u32 = 0x1234_5678;
    (0..PN_PERIOD)
        .map(|_| {
            x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let i = if x & (1 << 30) != 0 { 0.5 } else { -0.5 };
            let q = if x & (1 << 29) != 0 { 0.5 } else { -0.5 };
            Complex::new(i, q)
        })
        .collect()
}

/// Lag (samples, modulo the sequence period) at which `x`, whose first
/// sample was taken at device time `first`, best matches the periodic
/// sequence started at device time `t0`. Also returns the ratio of the
/// best correlation to the runner-up.
fn pn_lag(x: &[Complex<f32>], pn: &[Complex<f32>], first: u64, t0: u64) -> (usize, f32) {
    let p = pn.len();
    let base = (first as i64 - t0 as i64).rem_euclid(p as i64) as usize;
    let mut best = (0usize, 0.0f32);
    let mut second = 0.0f32;
    for lag in 0..p {
        let mut acc = Complex::new(0.0f32, 0.0);
        for (k, s) in x.iter().enumerate() {
            acc += s * pn[(base + k + p - lag) % p].conj();
        }
        let m = acc.norm();
        if m > best.1 {
            second = best.1;
            best = (lag, m);
        } else if m > second {
            second = m;
        }
    }
    (best.0, best.1 / second.max(1e-12))
}

/// Measure each channel's loopback delay with a pseudo-random burst.
async fn loopback_lags(dev: &Device, rx: &mut RxStream, rate: f64) -> Result<[(usize, f32); 2], Error> {
    let pn = pn_period();
    let burst: Vec<Complex<f32>> = pn.iter().cycle().take((rate * 0.4) as usize).copied().collect();
    dev.set_digital_loopback(true)?;
    let tx_dev = dev.clone();
    let tx = tokio::spawn(async move {
        tx_dev
            .transmit_aligned(&[(Channel::A, &burst[..]), (Channel::B, &burst[..])])
            .await
    });
    tokio::time::sleep(Duration::from_millis(250)).await;
    let now = dev.time_now()?;
    let (first, [a, b]) = capture_pair_timed(rx, now, 4096).await?;
    let t0 = tx.await.expect("transmit task")?;
    dev.set_digital_loopback(false)?;
    Ok([pn_lag(&a, &pn, first, t0), pn_lag(&b, &pn, first, t0)])
}

/// Absolute loopback delay of each channel at several sample rates, and
/// whether it survives changes that do not leave two-channel mode.
async fn lag_study(setup: &Setup, reps: usize) -> Result<(), Error> {
    let dev = open(setup)?;
    dev.set_tx_gain(Channel::A, 0.0)?;
    dev.set_tx_gain(Channel::B, 0.0)?;
    println!("# loopback delay in samples (A, B) and correlation margin, per entry into two-channel mode");
    for rate in [2e6] {
        let mut line = format!("{:>6.2} MS/s:", rate / 1e6);
        for _ in 0..reps {
            dev.set_tx_enabled(Channel::B, false)?;
            dev.set_tx_enabled(Channel::A, false)?;
            dev.set_sample_rate(rate)?;
            dev.set_tx_enabled(Channel::A, true)?;
            dev.set_tx_enabled(Channel::B, true)?;
            let mut rx = dev.start_rx(&[Channel::A, Channel::B])?;
            let [a, b] = loopback_lags(&dev, &mut rx, rate).await?;
            line += &format!(" ({},{} x{:.0})", a.0, b.0, a.1.min(b.1));
            rx.stop();
        }
        println!("{line}");
    }

    // Does the state survive changes made without leaving two-channel mode?
    dev.set_tx_enabled(Channel::B, false)?;
    dev.set_tx_enabled(Channel::A, false)?;
    dev.set_sample_rate(RATE)?;
    dev.set_tx_enabled(Channel::A, true)?;
    dev.set_tx_enabled(Channel::B, true)?;
    let mut rx = dev.start_rx(&[Channel::A, Channel::B])?;
    let mut line = String::from("receiving on both, TX chains off/on:");
    for _ in 0..reps.max(6) {
        let [a, b] = loopback_lags(&dev, &mut rx, RATE).await?;
        line += &format!(" ({},{})", a.0, b.0);
        // Both receivers stay active, so two-channel mode is kept.
        dev.set_tx_channels(&[])?;
        dev.set_tx_channels(&[Channel::A, Channel::B])?;
    }
    println!("{line}");
    let mut line = String::from("retune, time reset, stream restart:");
    for i in 0..reps.max(6) {
        match i % 3 {
            0 => {
                dev.set_rx_frequency(Channel::A, setup.carrier - 100e6)?;
                dev.set_rx_frequency(Channel::A, setup.carrier - LO_OFFSET)?;
            }
            1 => {
                rx.stop();
                dev.reset_time()?;
                rx = dev.start_rx(&[Channel::A, Channel::B])?;
            }
            _ => {
                rx.stop();
                rx = dev.start_rx(&[Channel::A, Channel::B])?;
            }
        }
        let [a, b] = loopback_lags(&dev, &mut rx, RATE).await?;
        line += &format!(" ({},{})", a.0, b.0);
    }
    println!("{line}");
    rx.stop();
    dev.set_tx_enabled(Channel::B, false)?;
    dev.set_tx_enabled(Channel::A, false)?;
    Ok(())
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.len() < 3 {
        return Err("usage: coherence <fx3_fw> <fpga_bin> rx [carrier_hz] [reps]".into());
    }
    let setup = Setup {
        fw: Path::new(&args[0]).to_path_buf(),
        bin: Path::new(&args[1]).to_path_buf(),
        carrier: args.get(3).and_then(|a| a.parse().ok()).unwrap_or(2.45e9),
    };
    let reps = args.get(4).and_then(|a| a.parse().ok()).unwrap_or(20);
    match args[2].as_str() {
        "rx" => rx_coherence(&setup, reps).await?,
        "skew" => skew_study(&setup, reps).await?,
        "tx" => tx_coherence(&setup, reps).await?,
        "lags" => lag_study(&setup, reps).await?,
        other => return Err(format!("unknown mode {other}").into()),
    }
    Ok(())
}
