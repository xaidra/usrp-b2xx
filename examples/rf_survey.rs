//! RF checks against a live device: a receive spectrum sweep and a
//! single-tone transmit measurement.
//!
//! ```text
//! cargo run --release --example rf_survey -- <fx3_fw> <fpga_bin> sweep [start_hz stop_hz]
//! cargo run --release --example rf_survey -- <fx3_fw> <fpga_bin> tone  [freq_hz ...]
//! cargo run --release --example rf_survey -- <fx3_fw> <fpga_bin> spectrum <centre_hz> [rate] [gain_db]
//! ```
//!
//! `sweep` steps the receive LO across the range (default 70 MHz to
//! 6 GHz), averages an FFT at each step and prints, per step, the
//! synthesizer lock state, the noise floor and the strongest signal, then
//! a list of the strongest signals found.
//!
//! `tone` transmits a continuous single tone on RF A at each given carrier
//! frequency (default: 433.92 MHz, 915 MHz, 2.45 GHz, 5.8 GHz) at low
//! output level while receiving it on the same channel through on-board
//! coupling or a cable, and reports the measured tone frequency and
//! level, the residual LO leakage and the unwanted sideband.
//! This mode radiates RF from the TX/RX port of RF A. If the environment
//! variable `RF_SURVEY_SPECTRA` names a directory, the received spectrum
//! at each carrier is written there as `tone_<carrier_hz>.csv`.
//!
//! `spectrum <centre_hz> [rate] [gain_db]` prints one averaged receive
//! spectrum as `frequency_hz,dbfs` lines.

use std::f32::consts::TAU;
use std::path::Path;
use usrp_b2xx::{Channel, Complex, Device, Direction, Error};

fn fft(x: &mut [Complex<f32>]) {
    let n = x.len();
    assert!(n.is_power_of_two());
    let mut j = 0;
    for i in 1..n {
        let mut bit = n >> 1;
        while j & bit != 0 {
            j ^= bit;
            bit >>= 1;
        }
        j |= bit;
        if i < j {
            x.swap(i, j);
        }
    }
    let mut len = 2;
    while len <= n {
        let step = Complex::from_polar(1.0, -TAU / len as f32);
        for start in (0..n).step_by(len) {
            let mut w = Complex::new(1.0, 0.0);
            for k in 0..len / 2 {
                let a = x[start + k];
                let b = x[start + k + len / 2] * w;
                x[start + k] = a + b;
                x[start + k + len / 2] = a - b;
                w *= step;
            }
        }
        len <<= 1;
    }
}

/// Averaged, Hann-windowed power spectrum in dBFS per bin (a full-scale
/// tone reads 0 dBFS). Bin 0 is the LO; negative offsets are in the upper
/// half.
fn spectrum_dbfs(samples: &[Complex<f32>], n: usize) -> Vec<f32> {
    let frames = samples.len() / n;
    let mut acc = vec![0.0f32; n];
    let mut buf = vec![Complex::new(0.0, 0.0); n];
    for f in 0..frames {
        for (i, s) in samples[f * n..(f + 1) * n].iter().enumerate() {
            let w = 0.5 - 0.5 * (TAU * i as f32 / n as f32).cos();
            buf[i] = s * w;
        }
        fft(&mut buf);
        for (a, c) in acc.iter_mut().zip(&buf) {
            *a += c.norm_sqr();
        }
    }
    // Coherent gain of the Hann window is n / 2.
    let scale = 1.0 / (frames as f32 * (n as f32 / 2.0).powi(2));
    acc.iter()
        .map(|p| 10.0 * (p * scale).max(1e-20).log10())
        .collect()
}

fn offset_hz(bin: usize, n: usize, rate: f64) -> f64 {
    let k = if bin > n / 2 {
        bin as f64 - n as f64
    } else {
        bin as f64
    };
    k * rate / n as f64
}

fn bin_of(offset: f64, n: usize, rate: f64) -> usize {
    ((offset / rate * n as f64).round() as i64).rem_euclid(n as i64) as usize
}

/// Strongest bin within `span` bins of `centre`, with a parabolic
/// refinement of its position. Returns (fractional bin offset from
/// `centre`, level in dBFS).
fn peak_near(spec: &[f32], centre: usize, span: usize) -> (f64, f32) {
    let n = spec.len();
    let at = |d: i64| spec[(centre as i64 + d).rem_euclid(n as i64) as usize];
    let span = span as i64;
    let best = (-span..=span)
        .max_by(|a, b| at(*a).total_cmp(&at(*b)))
        .unwrap();
    let (l, c, r) = (at(best - 1), at(best), at(best + 1));
    let denom = l - 2.0 * c + r;
    let frac = if denom.abs() > 1e-6 {
        0.5 * (l - r) / denom
    } else {
        0.0
    };
    (best as f64 + f64::from(frac), c)
}

/// Reduce a spectrum to `points` values by taking the maximum of each
/// group of bins, ordered from the lowest to the highest frequency.
/// Returns `(offset_hz, dbfs)` pairs.
fn reduce(spec: &[f32], rate: f64, points: usize) -> Vec<(f64, f32)> {
    let n = spec.len();
    let group = (n / points).max(1);
    (0..n / group)
        .map(|g| {
            let level = (0..group)
                .map(|k| spec[(g * group + k + n / 2) % n])
                .fold(f32::MIN, f32::max);
            let centre = (g * group + group / 2) as f64 - (n / 2) as f64;
            (centre * rate / n as f64, level)
        })
        .collect()
}

async fn capture(dev: &Device, skip: usize, count: usize) -> Result<Vec<Complex<f32>>, Error> {
    let mut rx = dev.start_rx(&[Channel::A])?;
    let mut out = Vec::with_capacity(count);
    let mut skipped = 0;
    while out.len() < count {
        match rx.recv().await {
            Ok(buf) => {
                for s in buf.samples {
                    if skipped < skip {
                        skipped += 1;
                    } else if out.len() < count {
                        out.push(s);
                    }
                }
            }
            Err(Error::Overflow) => out.clear(),
            Err(e) => return Err(e),
        }
    }
    Ok(out)
}

async fn sweep(dev: &Device, start: f64, stop: f64) -> Result<(), Error> {
    let rate = 30.72e6;
    let step = 25e6;
    let n = 4096;
    let gain = 50.0;
    dev.set_sample_rate(rate)?;
    dev.set_rx_bandwidth(Channel::A, rate)?;
    dev.set_rx_gain(Channel::A, gain)?;
    println!("# sweep {start:.0}..{stop:.0} Hz, {rate} S/s, {gain} dB gain, {n}-point FFT");
    println!("# lo_hz,locked,floor_dbfs,peak_hz,peak_dbfs");

    let mut rx = dev.start_rx(&[Channel::A])?;
    let mut found: Vec<(f64, f32, f32)> = Vec::new();
    let mut unlocked = 0;
    let mut steps = 0;
    let mut lo = start + step / 2.0;
    while lo - step / 2.0 < stop {
        dev.set_rx_frequency(Channel::A, lo.min(stop))?;
        let locked = dev.lo_locked(Direction::Rx)?;
        unlocked += usize::from(!locked);
        steps += 1;
        // Discard everything sampled before the tune had settled (the
        // stream keeps running during a retune), then capture.
        let settled = dev.time_now()? + (rate * 0.005) as u64;
        let mut samples = Vec::with_capacity(32 * n);
        while samples.len() < 32 * n {
            match rx.recv().await {
                Ok(buf) => {
                    if buf.timestamp.is_some_and(|t| t >= settled) {
                        samples.extend_from_slice(&buf.samples);
                    }
                }
                Err(Error::Overflow) => samples.clear(),
                Err(e) => return Err(e),
            }
        }
        samples.truncate(32 * n);
        let spec = spectrum_dbfs(&samples, n);
        let mut sorted = spec.clone();
        sorted.sort_by(f32::total_cmp);
        let floor = sorted[n / 2];
        // Strongest bin inside the step, away from the LO (DC) bins.
        let usable = (step / 2.0 / rate * n as f64) as usize;
        let (bin, level) = (0..n)
            .filter(|b| {
                let k = if *b > n / 2 { n - b } else { *b };
                k > 8 && k <= usable
            })
            .map(|b| (b, spec[b]))
            .fold((0, f32::MIN), |a, b| if b.1 > a.1 { b } else { a });
        let actual_lo = dev.rx_frequency();
        let peak_hz = actual_lo + offset_hz(bin, n, rate);
        println!("{actual_lo:.0},{},{floor:.1},{peak_hz:.0},{level:.1}", u8::from(locked));
        if level - floor > 15.0 {
            found.push((peak_hz, level, level - floor));
        }
        lo += step;
    }
    rx.stop();

    found.sort_by(|a, b| b.2.total_cmp(&a.2));
    println!("# {steps} steps, {unlocked} with the synthesizer unlocked");
    println!("# strongest signals (frequency MHz, level dBFS, dB above floor):");
    for (hz, level, above) in found.iter().take(20) {
        println!("#   {:10.3}  {level:7.1}  {above:5.1}", hz / 1e6);
    }
    Ok(())
}

async fn tone(dev: &Device, freqs: &[f64]) -> Result<(), Error> {
    let rate = 2e6;
    let tone_offset = 200e3; // tone above the TX LO
    let lo_offset = 300e3; // TX LO above the RX LO
    let n = 65536;
    dev.set_sample_rate(rate)?;
    dev.set_tx_gain(Channel::A, 50.0)?;
    dev.set_rx_gain(Channel::A, 20.0)?;
    dev.set_tx_enabled(Channel::A, true)?;
    println!("# single tone at carrier + {tone_offset} Hz, {rate} S/s, {n}-point FFT");
    println!("# carrier_hz,tx_lock,rx_lock,tone_error_hz,tone_dbfs,lo_leak_dbc,sideband_dbc,floor_dbfs");

    // Phase is accumulated in double precision; single precision loses
    // enough accuracy over a million samples to add visible spurs.
    let burst: Vec<Complex<f32>> = (0..(rate * 1.5) as usize)
        .map(|i| {
            let phase = std::f64::consts::TAU * ((tone_offset / rate * i as f64).fract());
            Complex::new(0.5 * phase.cos() as f32, 0.5 * phase.sin() as f32)
        })
        .collect();

    for &carrier in freqs {
        dev.set_tx_frequency(Channel::A, carrier)?;
        dev.set_rx_frequency(Channel::A, carrier - lo_offset)?;
        let tx_lock = dev.lo_locked(Direction::Tx)?;
        let rx_lock = dev.lo_locked(Direction::Rx)?;

        // Receive first, then transmit, and capture inside the burst.
        let rx_dev = dev.clone();
        let rx_task = tokio::spawn(async move {
            capture(&rx_dev, (rate * 0.6) as usize, 4 * n).await
        });
        tokio::time::sleep(std::time::Duration::from_millis(100)).await;
        let sent = dev.transmit(Channel::A, &burst).await;
        let samples = rx_task.await.expect("capture task")?;
        if let Err(e) = sent {
            println!("{carrier:.0},{},{},transmit error: {e}", u8::from(tx_lock), u8::from(rx_lock));
            continue;
        }

        let spec = spectrum_dbfs(&samples, n);
        if let Ok(dir) = std::env::var("RF_SURVEY_SPECTRA") {
            let text: String = reduce(&spec, rate, 1024)
                .iter()
                .map(|(hz, db)| format!("{:.0},{db:.1}\n", dev.rx_frequency() + hz))
                .collect();
            let path = Path::new(&dir).join(format!("tone_{carrier:.0}.csv"));
            if let Err(e) = std::fs::write(&path, text) {
                eprintln!("could not write {}: {e}", path.display());
            }
        }
        let mut sorted = spec.clone();
        sorted.sort_by(f32::total_cmp);
        let floor = sorted[n / 2];
        // Where things land relative to the RX LO, using the LO
        // frequencies actually programmed.
        let lo_delta = dev.tx_frequency() - dev.rx_frequency();
        let expect = lo_delta + tone_offset;
        let (frac, tone_db) = peak_near(&spec, bin_of(expect, n, rate), 40);
        let measured = offset_hz(bin_of(expect, n, rate), n, rate) + frac * rate / n as f64;
        let (_, leak_db) = peak_near(&spec, bin_of(lo_delta, n, rate), 4);
        let (_, image_db) = peak_near(&spec, bin_of(lo_delta - tone_offset, n, rate), 4);
        println!(
            "{carrier:.0},{},{},{:+.1},{tone_db:.1},{:.1},{:.1},{floor:.1}",
            u8::from(tx_lock),
            u8::from(rx_lock),
            measured - expect,
            leak_db - tone_db,
            image_db - tone_db
        );
    }
    dev.set_tx_enabled(Channel::A, false)?;
    Ok(())
}

async fn spectrum(dev: &Device, centre: f64, rate: f64, gain: f64) -> Result<(), Error> {
    let n = 16384;
    dev.set_sample_rate(rate)?;
    dev.set_rx_bandwidth(Channel::A, rate.clamp(200e3, 56e6))?;
    dev.set_rx_gain(Channel::A, gain)?;
    dev.set_rx_frequency(Channel::A, centre)?;
    let samples = capture(dev, (rate * 0.2) as usize, 64 * n).await?;
    let spec = spectrum_dbfs(&samples, n);
    println!("# centre {:.0} Hz, {rate} S/s, {gain} dB gain, {n}-point FFT, 64 averages", dev.rx_frequency());
    for (hz, db) in reduce(&spec, rate, 1024) {
        println!("{:.0},{db:.1}", dev.rx_frequency() + hz);
    }
    Ok(())
}

#[tokio::main]
async fn main() -> Result<(), Box<dyn std::error::Error>> {
    let args: Vec<String> = std::env::args().skip(1).collect();
    if args.len() < 3 {
        return Err("usage: rf_survey <fx3_fw> <fpga_bin> sweep|tone|spectrum [args]".into());
    }
    // Front-end wiring: `auto`, `straight` or `crossed`.
    let options = usrp_b2xx::OpenOptions {
        frontend_wiring: match std::env::var("USRP_B2XX_WIRING") {
            Ok(w) => w.parse()?,
            Err(_) => Default::default(),
        },
        ..Default::default()
    };
    let dev = Device::open_first_with(Path::new(&args[0]), Path::new(&args[1]), &options)?;
    let nums: Vec<f64> = args[3..].iter().filter_map(|a| a.parse().ok()).collect();
    match args[2].as_str() {
        "sweep" => {
            let start = nums.first().copied().unwrap_or(70e6);
            let stop = nums.get(1).copied().unwrap_or(6e9);
            sweep(&dev, start, stop).await?;
        }
        "tone" => {
            let freqs = if nums.is_empty() {
                vec![433.92e6, 915e6, 2.45e9, 5.8e9]
            } else {
                nums
            };
            tone(&dev, &freqs).await?;
        }
        "spectrum" => {
            let centre = nums.first().copied().ok_or("spectrum needs a centre frequency")?;
            let rate = nums.get(1).copied().unwrap_or(2e6);
            let gain = nums.get(2).copied().unwrap_or(50.0);
            spectrum(&dev, centre, rate, gain).await?;
        }
        other => return Err(format!("unknown mode {other}").into()),
    }
    Ok(())
}
