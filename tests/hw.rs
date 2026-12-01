//! Hardware-in-the-loop acceptance tests, one per milestone.
//!
//! These need a USRP B2xx attached and are compiled only with
//! `--features hw-tests`:
//!
//! ```text
//! USRP_B2XX_FW=usrp_b200_fw.hex USRP_B2XX_FPGA=usrp_b210_fpga.bin \
//!     cargo test --features hw-tests --test hw -- --test-threads=1
//! ```
//!
//! Environment:
//!
//! * `USRP_B2XX_FW`    – FX3 firmware image (required)
//! * `USRP_B2XX_FPGA`  – FPGA bitstream for the attached board (required)
//! * `USRP_B2XX_WIRING`  – `auto` (default), `straight` or `crossed`:
//!   how the board's front ends are wired to the RFIC chains
//! * `USRP_B2XX_SOAK_SECS` – duration of each sustained-streaming run
//!   (default 10; set to several minutes for a full soak)
//! * `USRP_B2XX_TONE_HZ` – frequency of a CW signal injected into RF A's
//!   RX2 port; enables the tone-in-the-right-bin checks
//! * `USRP_B2XX_FM_HZ` – carrier frequency of a broadcast FM station
//!   receivable on RF A (antenna on RX2 or TX/RX); enables the
//!   demodulated-pilot check
//! * `USRP_B2XX_LOOPBACK=1` – RF A's TX/RX port is cabled (through an
//!   attenuator) to its RX2 port, or on-board leakage between the two is
//!   sufficient; enables the transmit tone recovery check
#![cfg(feature = "hw-tests")]
// The device lock is deliberately held for the whole of each test.
#![allow(clippy::await_holding_lock)]

use std::f32::consts::TAU;
use std::path::PathBuf;
use std::sync::Mutex;
use std::time::{Duration, Instant};
use usrp_b2xx::rfic::rates::rate_plan;
use usrp_b2xx::{boot, fpga, Channel, Complex, Device, Direction, Error};

/// The device is a single shared resource; run one test at a time.
static DEVICE_LOCK: Mutex<()> = Mutex::new(());

fn guard() -> std::sync::MutexGuard<'static, ()> {
    DEVICE_LOCK.lock().unwrap_or_else(|e| e.into_inner())
}

fn env_path(name: &str) -> PathBuf {
    PathBuf::from(std::env::var(name).unwrap_or_else(|_| panic!("{name} must be set")))
}

fn open() -> Device {
    let options = usrp_b2xx::OpenOptions {
        frontend_wiring: std::env::var("USRP_B2XX_WIRING")
            .map(|w| w.parse().expect("USRP_B2XX_WIRING"))
            .unwrap_or_default(),
        ..Default::default()
    };
    Device::open_first_with(
        &env_path("USRP_B2XX_FW"),
        &env_path("USRP_B2XX_FPGA"),
        &options,
    )
    .expect("device bring-up failed")
}

fn soak_secs() -> u64 {
    std::env::var("USRP_B2XX_SOAK_SECS")
        .ok()
        .and_then(|s| s.parse().ok())
        .unwrap_or(10)
}

fn tone_hz() -> Option<f64> {
    std::env::var("USRP_B2XX_TONE_HZ").ok()?.parse().ok()
}

/// In-place radix-2 FFT.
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

/// Index of the strongest FFT bin and its power relative to the median.
fn peak_bin(samples: &[Complex<f32>]) -> (usize, f32) {
    let n = samples.len();
    let mut x: Vec<Complex<f32>> = samples
        .iter()
        .enumerate()
        .map(|(i, s)| {
            // Hann window.
            let w = 0.5 - 0.5 * (TAU * i as f32 / n as f32).cos();
            s * w
        })
        .collect();
    fft(&mut x);
    let power: Vec<f32> = x.iter().map(|c| c.norm_sqr()).collect();
    let (bin, peak) = power
        .iter()
        .copied()
        .enumerate()
        .fold((0, 0.0f32), |a, b| if b.1 > a.1 { b } else { a });
    let mut sorted = power.clone();
    sorted.sort_by(f32::total_cmp);
    let median = sorted[n / 2].max(f32::MIN_POSITIVE);
    (bin, 10.0 * (peak / median).log10())
}

/// FFT bin of a frequency offset from the LO.
fn bin_of(offset_hz: f64, rate: f64, n: usize) -> usize {
    let k = (offset_hz / rate * n as f64).round() as i64;
    k.rem_euclid(n as i64) as usize
}

/// Collect `count` contiguous samples from channel A, discarding the
/// first `skip` samples (settling).
async fn capture(dev: &Device, skip: usize, count: usize) -> Vec<Complex<f32>> {
    let mut rx = dev.start_rx(&[Channel::A]).unwrap();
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
            Err(Error::Overflow) => {
                out.clear();
            }
            Err(e) => panic!("receive failed: {e}"),
        }
    }
    rx.stop();
    out
}

/// Stream for `secs` seconds; return (samples, overflows, elapsed).
async fn soak(dev: &Device, channels: &[Channel], secs: u64) -> (u64, u64, Duration) {
    let mut rx = dev.start_rx(channels).unwrap();
    // Let the stream start before timing it.
    let _ = rx.recv().await;
    let start = Instant::now();
    let mut samples = 0u64;
    while start.elapsed() < Duration::from_secs(secs) {
        match rx.recv().await {
            Ok(buf) => samples += buf.samples.len() as u64,
            Err(Error::Overflow) => {}
            Err(e) => panic!("receive failed: {e}"),
        }
    }
    let elapsed = start.elapsed();
    let overflows = rx.overflow_count();
    if overflows != 0 {
        println!("{:?}", rx.stats());
    }
    rx.stop();
    (samples, overflows, elapsed)
}

/// M0 — enumerate and boot: the provisioned ID appears and the EEPROM
/// identity is readable.
#[test]
fn m0_enumerate_and_boot() {
    let _g = guard();
    let dev = open();
    let info = boot::find_device().unwrap().expect("device present");
    assert!(boot::firmware_running(&info));
    assert_eq!(dev.firmware_version().0, fpga::FW_COMPAT_MAJOR);
    let id = dev.identity();
    assert!(!id.serial.is_empty(), "serial number should be readable");
    println!("{:?} rev {} serial {}", id.product, id.revision, id.serial);
    println!("front-end wiring in effect: {:?}", dev.frontend_wiring());
}

/// M1 — FPGA load: a forced reload runs the full handshake, status reads
/// "running" and the signature/version register reads the expected value.
#[test]
fn m1_fpga_load() {
    let _g = guard();
    // Bring the device up once so the firmware is running, then force a
    // bitstream reload through the raw handshake.
    drop(open());
    {
        let info = boot::find_device().unwrap().expect("device present");
        let usb = usrp_b2xx::transport::UsbDevice::open(&info).unwrap();
        let bitstream = std::fs::read(env_path("USRP_B2XX_FPGA")).unwrap();
        assert!(fpga::load_bitstream(&usb, &bitstream, true).unwrap());
        assert_eq!(fpga::fx3_state(&usb).unwrap(), fpga::Fx3State::Running);
        // An identical image is not loaded twice.
        assert!(!fpga::load_bitstream(&usb, &bitstream, false).unwrap());
    }
    let dev = open();
    assert_eq!(dev.fx3_state().unwrap(), fpga::Fx3State::Running);
    let expected = if dev.identity().product.is_mini() {
        fpga::FPGA_COMPAT_MINI
    } else {
        fpga::FPGA_COMPAT_B200
    };
    assert_eq!(dev.fpga_version().0, expected);
}

/// M2 — transport: the bulk IN ring sustains the target byte rate with no
/// transfer errors.
#[tokio::test(flavor = "multi_thread")]
async fn m2_transport_throughput() {
    let _g = guard();
    let dev = open();
    let rate = if dev.is_superspeed() { 20e6 } else { 4e6 };
    dev.set_sample_rate(rate).unwrap();
    let (samples, overflows, elapsed) = soak(&dev, &[Channel::A], 5).await;
    let byte_rate = samples as f64 * 4.0 / elapsed.as_secs_f64();
    println!("{:.1} MB/s, {overflows} overflows", byte_rate / 1e6);
    assert_eq!(overflows, 0);
    assert!(byte_rate > 0.98 * rate * 4.0, "byte rate {byte_rate}");
}

/// M3a — SPI path: the product ID register reads the known constant.
#[test]
fn m3a_rfic_product_id() {
    let _g = guard();
    let dev = open();
    assert_eq!(dev.read_rfic_register(0x037).unwrap() & 0xF8, 0x08);
}

/// M3b — BBPLL lock bit set.
#[test]
fn m3b_bbpll_lock() {
    let _g = guard();
    let dev = open();
    for rate in [1e6, 10e6, 30.72e6] {
        dev.set_sample_rate(rate).unwrap();
        assert!(dev.bbpll_locked().unwrap(), "BBPLL unlocked at {rate}");
    }
}

/// M3c — RF synthesizers lock and the divider readback matches the tuned
/// frequency.
#[test]
fn m3c_rf_synthesizer_tuning() {
    let _g = guard();
    let dev = open();
    for f in [100e6, 915e6, 2.45e9, 5.8e9] {
        dev.set_rx_frequency(Channel::A, f).unwrap();
        dev.set_tx_frequency(Channel::A, f + 10e6).unwrap();
        assert!(dev.lo_locked(Direction::Rx).unwrap(), "RX unlocked at {f}");
        assert!(dev.lo_locked(Direction::Tx).unwrap(), "TX unlocked at {f}");
        let rx = dev.read_lo_frequency(Direction::Rx).unwrap();
        let tx = dev.read_lo_frequency(Direction::Tx).unwrap();
        assert!((rx - f).abs() < 10.0, "RX readback {rx} for {f}");
        assert!((tx - f - 10e6).abs() < 10.0, "TX readback {tx}");
    }
}

/// M3d — rate/filter registers match the planned chain; with an injected
/// tone, it shows up inside the passband.
#[tokio::test(flavor = "multi_thread")]
async fn m3d_rate_and_filter_chain() {
    let _g = guard();
    let dev = open();
    for rate in [500e3, 4e6, 22e6, 30.72e6] {
        dev.set_sample_rate(rate).unwrap();
        let plan = rate_plan(rate).unwrap();
        // Bits 5:0 select the filter stages; bits 7:6 are chain enables.
        assert_eq!(dev.read_rfic_register(0x003).unwrap() & 0x3F, plan.rxfilt & 0x3F);
        assert_eq!(dev.read_rfic_register(0x002).unwrap() & 0x3F, plan.txfilt & 0x3F);
        assert!((dev.sample_rate() - rate).abs() < 1.0);
    }

    if let Some(tone) = tone_hz() {
        let rate = 4e6;
        dev.set_sample_rate(rate).unwrap();
        dev.set_rx_bandwidth(Channel::A, rate).unwrap();
        dev.set_rx_gain(Channel::A, 40.0).unwrap();
        // Tone at +0.3 * rate from the LO: inside the passband.
        dev.set_rx_frequency(Channel::A, tone - 0.3 * rate).unwrap();
        let n = 16384;
        let (bin, snr) = peak_bin(&capture(&dev, 200_000, n).await);
        let offset = tone - dev.rx_frequency();
        let expect = bin_of(offset, rate, n);
        assert!(bin.abs_diff(expect) <= 2, "bin {bin}, expected {expect}");
        assert!(snr > 30.0, "in-band tone only {snr} dB above the floor");
    }
}

/// M3e — gain and attenuation registers read back the mapped values.
#[tokio::test(flavor = "multi_thread")]
async fn m3e_gain() {
    let _g = guard();
    let dev = open();
    // Which RFIC chain serves RF A depends on the board; one of the two
    // gain index registers must hold the value. The RFIC only reports the
    // gain index of a receive chain that is powered, so read it back
    // while streaming.
    dev.set_rx_gain(Channel::A, 37.0).unwrap();
    let mut rx = dev.start_rx(&[Channel::A]).unwrap();
    rx.recv().await.unwrap();
    let rx_regs = [
        dev.read_rfic_register(0x109).unwrap(),
        dev.read_rfic_register(0x10C).unwrap(),
    ];
    assert!(rx_regs.contains(&37), "RX gain registers {rx_regs:?}");
    dev.set_rx_gain(Channel::A, 52.0).unwrap();
    let rx_regs = [
        dev.read_rfic_register(0x109).unwrap(),
        dev.read_rfic_register(0x10C).unwrap(),
    ];
    assert!(rx_regs.contains(&52), "RX gain registers {rx_regs:?}");
    rx.stop();

    // 60 dB -> 29.75 dB attenuation -> word 119 = 0x077.
    dev.set_tx_gain(Channel::A, 60.0).unwrap();
    let tx = [
        (
            dev.read_rfic_register(0x073).unwrap(),
            dev.read_rfic_register(0x074).unwrap() & 1,
        ),
        (
            dev.read_rfic_register(0x075).unwrap(),
            dev.read_rfic_register(0x076).unwrap() & 1,
        ),
    ];
    assert!(tx.contains(&(0x77, 0)), "TX attenuation registers {tx:?}");

    assert!(dev.set_rx_gain(Channel::A, 80.0).is_err());
    assert!(dev.set_tx_gain(Channel::A, -1.0).is_err());
}

/// M3f — each calibration completes: its control bit self-clears.
#[test]
fn m3f_calibrations() {
    let _g = guard();
    let dev = open();
    dev.calibrate().unwrap();
    // Bits 0 (BB DC), 1 (RF DC), 4 (TX quad), 5 (RX quad) must be clear.
    assert_eq!(dev.read_rfic_register(0x016).unwrap() & 0x33, 0);
    dev.set_tx_enabled(Channel::A, true).unwrap();
    assert_eq!(dev.read_rfic_register(0x016).unwrap() & 0x33, 0);
    dev.set_tx_enabled(Channel::A, false).unwrap();
}

/// M4 — sustained reception at a mid and a high rate with no dropped
/// buffers; an injected CW tone lands in the correct FFT bin.
#[tokio::test(flavor = "multi_thread")]
async fn m4_rx_streaming() {
    let _g = guard();
    let dev = open();
    let rates: &[f64] = if dev.is_superspeed() {
        &[4e6, 30.72e6]
    } else {
        &[1e6, 4e6]
    };
    for &rate in rates {
        dev.set_sample_rate(rate).unwrap();
        let (samples, overflows, elapsed) = soak(&dev, &[Channel::A], soak_secs()).await;
        let measured = samples as f64 / elapsed.as_secs_f64();
        println!("{rate}: {measured:.0} S/s, {overflows} overflows");
        assert_eq!(overflows, 0, "dropped buffers at {rate}");
        assert!((measured / rate - 1.0).abs() < 0.02, "rate {measured}");
    }

    if let Some(tone) = tone_hz() {
        let rate = 2e6;
        let offset = 250e3;
        dev.set_sample_rate(rate).unwrap();
        dev.set_rx_gain(Channel::A, 40.0).unwrap();
        dev.set_rx_frequency(Channel::A, tone - offset).unwrap();
        let n = 16384;
        let (bin, snr) = peak_bin(&capture(&dev, 200_000, n).await);
        let expect = bin_of(tone - dev.rx_frequency(), rate, n);
        assert!(bin.abs_diff(expect) <= 2, "bin {bin}, expected {expect}");
        assert!(snr > 30.0, "tone only {snr} dB above the floor");
    }
}

/// M5 — transmit a tone burst; with a loopback cable the receiver
/// recovers it at the set frequency offset.
#[tokio::test(flavor = "multi_thread")]
async fn m5_tx_streaming() {
    let _g = guard();
    let dev = open();
    let rate = 2e6;
    let offset = 200e3;
    dev.set_sample_rate(rate).unwrap();
    dev.set_tx_frequency(Channel::A, 915e6).unwrap();
    dev.set_rx_frequency(Channel::A, 915e6).unwrap();
    dev.set_tx_gain(Channel::A, 40.0).unwrap();
    dev.set_rx_gain(Channel::A, 30.0).unwrap();
    dev.set_tx_enabled(Channel::A, true).unwrap();

    // 2 s of a half-scale complex tone at +offset.
    let n = (rate * 2.0) as usize;
    let tone: Vec<Complex<f32>> = (0..n)
        .map(|i| {
            let phase = std::f64::consts::TAU * (offset / rate * i as f64).fract();
            Complex::new(0.5 * phase.cos() as f32, 0.5 * phase.sin() as f32)
        })
        .collect();

    if std::env::var("USRP_B2XX_LOOPBACK").is_ok() {
        let fft_len = 16384;
        // Offset the LOs so a mirrored spectrum on either side would put
        // the tone in a different bin.
        dev.set_rx_frequency(Channel::A, 915e6 - 300e3).unwrap();
        dev.set_tx_gain(Channel::A, 50.0).unwrap();
        dev.set_rx_gain(Channel::A, 20.0).unwrap();
        // Reception is started first: changing the active chains would
        // interrupt a burst in progress.
        let mut rx = dev.start_rx(&[Channel::A]).unwrap();
        let tx_dev = dev.clone();
        let burst = tone.clone();
        let started = Instant::now();
        let tx = tokio::spawn(async move { tx_dev.transmit(Channel::A, &burst).await });
        // Capture from the middle of the burst (0.8 s to 1.2 s in).
        let mut captured = Vec::with_capacity(fft_len);
        while captured.len() < fft_len {
            match rx.recv().await {
                Ok(buf) => {
                    if started.elapsed() > Duration::from_millis(800) {
                        captured.extend(buf.samples);
                    }
                }
                Err(Error::Overflow) => captured.clear(),
                Err(e) => panic!("receive failed: {e}"),
            }
            assert!(
                started.elapsed() < Duration::from_millis(1500),
                "capture did not complete inside the burst"
            );
        }
        captured.truncate(fft_len);
        tx.await.unwrap().expect("transmit failed");
        rx.stop();
        let (bin, snr) = peak_bin(&captured);
        let expect = bin_of(offset + dev.tx_frequency() - dev.rx_frequency(), rate, fft_len);
        assert!(bin.abs_diff(expect) <= 2, "bin {bin}, expected {expect}");
        println!("loopback tone in bin {bin} (expected {expect}), {snr:.1} dB above the floor");
        assert!(snr > 30.0, "tone only {snr} dB above the floor");
        let peak = captured.iter().map(|s| s.norm()).fold(0.0f32, f32::max);
        println!("loopback peak amplitude {peak:.3}");
        assert!(peak > 0.001 && peak < 1.0, "received amplitude {peak}");
    } else {
        // Without a cable: the burst must be accepted and its end
        // acknowledged by the device.
        dev.transmit(Channel::A, &tone).await.expect("transmit failed");
    }

    // An empty burst is a no-op.
    dev.transmit(Channel::A, &[]).await.unwrap();
    dev.set_tx_enabled(Channel::A, false).unwrap();
}

/// M6 — dual channel, reconfiguration between runs, repeated start/stop
/// and clean teardown.
#[tokio::test(flavor = "multi_thread")]
async fn m6_dual_channel_and_robustness() {
    let _g = guard();
    let dev = open();

    if dev.num_channels() == 2 {
        dev.set_sample_rate(4e6).unwrap();
        let mut rx = dev.start_rx(&[Channel::A, Channel::B]).unwrap();
        let mut seen = [0u64; 2];
        let mut first_time = [None; 2];
        let start = Instant::now();
        while start.elapsed() < Duration::from_secs(3) {
            match rx.recv().await {
                Ok(buf) => {
                    let i = usize::from(buf.channel == Channel::B);
                    seen[i] += buf.samples.len() as u64;
                    first_time[i] = first_time[i].or(buf.timestamp);
                }
                Err(Error::Overflow) => {}
                Err(e) => panic!("receive failed: {e}"),
            }
        }
        assert_eq!(rx.overflow_count(), 0);
        // The sample alignment between the channels was calibrated when
        // the stream started (the result is dropped again once two-channel
        // mode is left): each channel is delayed by at most one
        // sample and the two measured delays differ by at most one.
        let alignment = dev.rx_alignment().expect("alignment calibration result");
        assert!(alignment.iter().all(|(_, delay)| *delay <= 1), "{alignment:?}");
        assert!(alignment[0].0.abs_diff(alignment[1].0) <= 1, "{alignment:?}");
        rx.stop();
        assert!(dev.rx_alignment().is_none());
        assert!(seen[0] > 8_000_000 && seen[1] > 8_000_000, "{seen:?}");
        // Both channels start on the same sample clock tick.
        assert!(first_time[0].is_some(), "packets carry no timestamp");
        assert_eq!(first_time[0], first_time[1]);
        // Too fast for two channels.
        dev.set_sample_rate(50e6).unwrap();
        assert!(dev.start_rx(&[Channel::A, Channel::B]).is_err());
    } else {
        assert!(dev.start_rx(&[Channel::B]).is_err());
    }

    // Transmit on each channel in turn, then on both at once.
    dev.set_sample_rate(2e6).unwrap();
    dev.set_tx_frequency(Channel::A, 915e6).unwrap();
    let burst: Vec<Complex<f32>> = (0..400_000)
        .map(|i| Complex::from_polar(0.25, TAU * 0.05 * i as f32))
        .collect();
    dev.set_tx_gain(Channel::A, 30.0).unwrap();
    dev.transmit(Channel::A, &burst).await.expect("transmit on A");
    if dev.num_channels() == 2 {
        dev.set_tx_gain(Channel::B, 30.0).unwrap();
        dev.transmit(Channel::B, &burst).await.expect("transmit on B");
        let (a, b) = tokio::join!(
            dev.transmit(Channel::A, &burst),
            dev.transmit(Channel::B, &burst)
        );
        a.expect("concurrent transmit on A");
        b.expect("concurrent transmit on B");
        dev.set_tx_enabled(Channel::B, false).unwrap();
    }
    dev.set_tx_enabled(Channel::A, false).unwrap();

    // Re-tune, change rate, start and stop repeatedly without re-boot.
    let freqs = [433e6, 915e6, 2.45e9, 5.2e9];
    let rates = [1e6, 2e6, 5e6, 8e6];
    for cycle in 0..20 {
        dev.set_sample_rate(rates[cycle % rates.len()]).unwrap();
        dev.set_rx_frequency(Channel::A, freqs[cycle % freqs.len()]).unwrap();
        let mut rx = dev.start_rx(&[Channel::A]).unwrap();
        // A second stream is refused while one is running.
        assert!(matches!(dev.start_rx(&[Channel::A]), Err(Error::Busy(_))));
        assert!(matches!(dev.set_sample_rate(3e6), Err(Error::Busy(_))));
        let mut got = 0;
        while got < 100_000 {
            match rx.recv().await {
                Ok(buf) => got += buf.samples.len(),
                Err(Error::Overflow) => {}
                Err(e) => panic!("cycle {cycle}: {e}"),
            }
        }
        if cycle % 2 == 0 {
            rx.stop();
        } else {
            drop(rx);
        }
    }

    // Teardown releases the device: it can be opened again immediately.
    drop(dev);
    let dev = open();
    assert_eq!(dev.read_rfic_register(0x037).unwrap() & 0xF8, 0x08);
}

/// Receive a broadcast FM station and find the 19 kHz stereo pilot in the
/// demodulated signal. The pilot is a crystal-accurate tone, so finding
/// it at the right frequency checks the sample rate, the tuning and the
/// integrity of the I/Q stream against an external signal.
#[tokio::test(flavor = "multi_thread")]
async fn rx_fm_broadcast_pilot() {
    let Some(carrier) = std::env::var("USRP_B2XX_FM_HZ")
        .ok()
        .and_then(|s| s.parse::<f64>().ok())
    else {
        return;
    };
    let _g = guard();
    let dev = open();
    let rate = 1e6;
    dev.set_sample_rate(rate).unwrap();
    dev.set_rx_bandwidth(Channel::A, rate).unwrap();
    dev.set_rx_frequency(Channel::A, carrier).unwrap();
    dev.set_rx_gain(Channel::A, 60.0).unwrap();

    let n = 1 << 18;
    let mut best = (f32::MIN, 0.0f64, usrp_b2xx::RxPort::Rx2, 0.0f32);
    for port in [usrp_b2xx::RxPort::Rx2, usrp_b2xx::RxPort::TxRx] {
        dev.set_rx_port(Channel::A, port).unwrap();
        let iq = capture(&dev, 300_000, n + 1).await;

        // Channel filter: keep +-100 kHz around the tuned carrier by
        // zeroing the other FFT bins, then transform back.
        let mut spec: Vec<Complex<f32>> = iq[..n].to_vec();
        fft(&mut spec);
        let width = (100e3 / rate * n as f64) as usize;
        let total: f32 = spec.iter().map(|c| c.norm_sqr()).sum();
        // Offset of the strongest 50 kHz slice, for information.
        let slice = (50e3 / rate * n as f64) as usize;
        let strongest = (0..n / slice)
            .max_by(|a, b| {
                let p = |i: &usize| -> f32 {
                    spec[i * slice..(i + 1) * slice].iter().map(|c| c.norm_sqr()).sum()
                };
                p(a).total_cmp(&p(b))
            })
            .unwrap();
        let strongest_hz = {
            let centre = (strongest * slice + slice / 2) as f64 * rate / n as f64;
            if centre > rate / 2.0 { centre - rate } else { centre }
        };
        for (k, c) in spec.iter_mut().enumerate() {
            if k >= width && k < n - width {
                *c = Complex::new(0.0, 0.0);
            }
        }
        let inband: f32 = spec.iter().map(|c| c.norm_sqr()).sum();
        // Inverse transform via conjugation.
        for c in spec.iter_mut() {
            *c = c.conj();
        }
        fft(&mut spec);
        let filtered: Vec<Complex<f32>> = spec.iter().map(|c| c.conj()).collect();

        // FM discriminator: phase difference between successive samples.
        let mut demod: Vec<Complex<f32>> = filtered
            .windows(2)
            .map(|w| Complex::new((w[1] * w[0].conj()).arg(), 0.0))
            .collect();
        demod.push(Complex::new(0.0, 0.0));
        demod.truncate(n);
        fft(&mut demod);
        let hz_per_bin = rate / n as f64;
        let bin = |hz: f64| (hz / hz_per_bin).round() as usize;
        // Strongest line between 17 and 21 kHz against the median there.
        let band: Vec<f32> = demod[bin(17e3)..bin(21e3)]
            .iter()
            .map(|c| c.norm_sqr())
            .collect();
        let (k, peak) = band
            .iter()
            .copied()
            .enumerate()
            .fold((0, 0.0f32), |a, b| if b.1 > a.1 { b } else { a });
        let mut sorted = band.clone();
        sorted.sort_by(f32::total_cmp);
        let snr = 10.0 * (peak / sorted[sorted.len() / 2].max(f32::MIN_POSITIVE)).log10();
        let pilot_hz = (bin(17e3) + k) as f64 * hz_per_bin;
        println!(
            "{port:?}: {:.1}% of power within 100 kHz of carrier (strongest slice at {:+.0} kHz); \
             pilot {pilot_hz:.1} Hz, {snr:.1} dB",
            100.0 * inband / total,
            strongest_hz / 1e3
        );
        if snr > best.0 {
            best = (snr, pilot_hz, port, inband / total);
        }
    }
    let (snr, pilot_hz, port, _) = best;
    println!("best port {port:?}");
    assert!(snr > 20.0, "no stereo pilot found ({snr:.1} dB)");
    assert!((pilot_hz - 19e3).abs() < 10.0, "pilot at {pilot_hz} Hz");
}

/// Component of `x` at `offset_hz`, as a complex amplitude.
fn component(x: &[Complex<f32>], offset_hz: f64, rate: f64) -> (f64, f64) {
    let (mut re, mut im) = (0.0f64, 0.0f64);
    for (k, s) in x.iter().enumerate() {
        let ph = -std::f64::consts::TAU * (offset_hz / rate * k as f64).fract();
        let (c, sn) = (ph.cos(), ph.sin());
        re += f64::from(s.re) * c - f64::from(s.im) * sn;
        im += f64::from(s.re) * sn + f64::from(s.im) * c;
    }
    (re, im)
}

/// Two-channel sample alignment: a two-tone burst from one transmitter is
/// received on both channels, and the phase difference between the
/// channels at the two tone frequencies gives their relative timing. A
/// skew of one sample would be a slope of 360 degrees per sample rate.
/// The check is repeated over several entries into two-channel mode,
/// since that is when the alignment is decided. Needs RF coupling between
/// the ports (`USRP_B2XX_LOOPBACK=1`).
#[tokio::test(flavor = "multi_thread")]
async fn two_channel_alignment() {
    if std::env::var("USRP_B2XX_LOOPBACK").is_err() {
        return;
    }
    let _g = guard();
    let dev = open();
    if dev.num_channels() < 2 {
        return;
    }
    let rate = 2e6;
    let carrier = 2.45e9;
    let tones = [200e3, -400e3];
    dev.set_sample_rate(rate).unwrap();
    dev.set_tx_frequency(Channel::A, carrier).unwrap();
    dev.set_rx_frequency(Channel::A, carrier - 300e3).unwrap();
    dev.set_tx_gain(Channel::A, 50.0).unwrap();
    dev.set_rx_gain(Channel::A, 40.0).unwrap();
    dev.set_rx_gain(Channel::B, 40.0).unwrap();
    let burst: Vec<Complex<f32>> = (0..(rate * 1.6) as usize)
        .map(|i| {
            let mut s = Complex::new(0.0f32, 0.0);
            for f in tones {
                let ph = std::f64::consts::TAU * (f / rate * i as f64).fract();
                s += Complex::new(0.3 * ph.cos() as f32, 0.3 * ph.sin() as f32);
            }
            s
        })
        .collect();

    let n = 1 << 15;
    for entry in 0..6 {
        // Leave and re-enter two-channel mode. Even entries enable the
        // transmit chains first and send on A alone; odd entries start
        // receiving with transmit off and then send an aligned burst on
        // both channels (silence on B), which has to enable both chains
        // in one step under a running two-channel stream.
        dev.set_tx_channels(&[]).unwrap();
        let aligned = entry % 2 == 1;
        if !aligned {
            dev.set_tx_channels(&[Channel::A, Channel::B]).unwrap();
        }
        let mut rx = dev.start_rx(&[Channel::A, Channel::B]).unwrap();
        assert!(dev.rx_alignment().is_some());

        let tx_dev = dev.clone();
        let tx_burst = burst.clone();
        let tx = tokio::spawn(async move {
            if aligned {
                let silence = vec![Complex::new(0.0f32, 0.0); tx_burst.len()];
                tx_dev
                    .transmit_aligned(&[(Channel::A, &tx_burst[..]), (Channel::B, &silence[..])])
                    .await
                    .map(|_| ())
            } else {
                tx_dev.transmit(Channel::A, &tx_burst).await
            }
        });
        // Allow for the chain enable and the start lead, then analyse a
        // window inside the burst.
        tokio::time::sleep(Duration::from_millis(900)).await;
        let from = dev.time_now().unwrap();

        // Collect `n` samples per channel starting at a common timestamp.
        let mut got: [Vec<(u64, Vec<Complex<f32>>)>; 2] = [Vec::new(), Vec::new()];
        let mut have = [0usize; 2];
        while have[0] < n + 8192 || have[1] < n + 8192 {
            match rx.recv().await {
                Ok(buf) => {
                    let t = buf.timestamp.expect("timestamp");
                    if t >= from {
                        let i = usize::from(buf.channel == Channel::B);
                        have[i] += buf.samples.len();
                        got[i].push((t, buf.samples));
                    }
                }
                // Enabling the transmit chains under a running stream can
                // interrupt it; take samples from after the interruption.
                Err(Error::Overflow) if aligned => {
                    got = [Vec::new(), Vec::new()];
                    have = [0; 2];
                }
                Err(Error::Overflow) => panic!("overflow during alignment capture"),
                Err(e) => panic!("receive failed: {e}"),
            }
        }
        tx.await.unwrap().expect("transmit failed");
        rx.stop();
        let first = got[0][0].0.max(got[1][0].0);
        let flat: Vec<Vec<Complex<f32>>> = got
            .iter()
            .map(|bufs| {
                let mut out = Vec::new();
                let mut next = None;
                for (t, s) in bufs {
                    assert!(next.is_none_or(|n| n == *t), "stream not contiguous");
                    next = Some(*t + s.len() as u64);
                    let skip = first.saturating_sub(*t) as usize;
                    if skip < s.len() {
                        out.extend_from_slice(&s[skip..]);
                    }
                }
                out.truncate(n);
                out
            })
            .collect();
        assert_eq!((flat[0].len(), flat[1].len()), (n, n));

        let lo_delta = dev.tx_frequency() - dev.rx_frequency();
        let rel: Vec<f64> = tones
            .iter()
            .map(|t| {
                let f = lo_delta + t;
                let (ar, ai) = component(&flat[0], f, rate);
                let (br, bi) = component(&flat[1], f, rate);
                // arg(a * conj(b))
                (ai * br - ar * bi).atan2(ar * br + ai * bi).to_degrees()
            })
            .collect();
        // The tones must actually be there, on both channels: together
        // they should hold most of the received power.
        for (i, x) in flat.iter().enumerate() {
            let total: f64 = x.iter().map(|s| f64::from(s.norm_sqr())).sum::<f64>() / n as f64;
            let tone_power: f64 = tones
                .iter()
                .map(|t| {
                    let (re, im) = component(x, lo_delta + t, rate);
                    (re * re + im * im) / (n as f64 * n as f64)
                })
                .sum();
            assert!(
                tone_power > 0.2 * total,
                "channel {i}: test tones hold only {:.1}% of the received power",
                100.0 * tone_power / total
            );
        }
        let dphi = (rel[0] - rel[1] + 180.0).rem_euclid(360.0) - 180.0;
        let skew = dphi / (tones[0] - tones[1]) / 360.0 * rate;
        println!(
            "entry {entry} ({}): skew {skew:+.4} samples, alignment {:?}",
            if aligned { "aligned burst, TX enabled under stream" } else { "single burst" },
            dev.rx_alignment().unwrap()
        );
        assert!(skew.abs() < 0.05, "channels are {skew} samples apart");
    }
    dev.set_tx_channels(&[]).unwrap();
}

/// Transmit throughput: long bursts at rates well above those the other
/// tests use, at maximum attenuation, on one channel and on two aligned
/// channels. A burst must complete without underflow at 8 and 16 MS/s and
/// the device must still be on the bus afterwards; higher rates are
/// reported without being required. (Too many transfers in flight makes
/// the USB controller fault and re-enumerate under exactly this load.)
#[tokio::test(flavor = "multi_thread")]
async fn tx_throughput() {
    let _g = guard();
    let dev = open();
    dev.set_tx_frequency(Channel::A, 2.45e9).unwrap();
    dev.set_tx_gain(Channel::A, 0.0).unwrap();
    let two = dev.num_channels() == 2;
    if two {
        dev.set_tx_gain(Channel::B, 0.0).unwrap();
    }
    let required: &[f64] = if dev.is_superspeed() { &[8e6, 16e6] } else { &[2e6, 4e6] };
    let reported: &[f64] = if dev.is_superspeed() { &[30.72e6, 61.44e6] } else { &[] };
    for (rates, must_pass) in [(required, true), (reported, false)] {
        for &rate in rates {
            dev.set_tx_channels(&[]).unwrap();
            dev.set_sample_rate(rate).unwrap();
            let burst = vec![Complex::new(0.1f32, 0.0); (rate * 2.0) as usize];
            let single = dev.transmit(Channel::A, &burst).await;
            let dual = if two && rate <= 30.72e6 {
                Some(
                    dev.transmit_aligned(&[(Channel::A, &burst[..]), (Channel::B, &burst[..])])
                        .await
                        .map(|_| ()),
                )
            } else {
                None
            };
            println!("{:>6.2} MS/s: one channel {single:?}, two channels {dual:?}", rate / 1e6);
            if must_pass {
                single.expect("single-channel burst");
                if let Some(d) = dual {
                    d.expect("two-channel burst");
                }
            }
        }
    }
    dev.set_tx_channels(&[]).unwrap();
    let info = boot::find_device().unwrap().expect("device still present");
    assert!(boot::firmware_running(&info), "device left the bus or reset");
    assert_eq!(dev.read_rfic_register(0x037).unwrap() & 0xF8, 0x08);
}

/// Automatic gain control: with a channel under AGC, a 20 dB step in the
/// transmitted level must move the gain the RFIC reports, in the opposite
/// direction, and leave the received level roughly where it was. Back in
/// manual mode the reported gain is the one that was set. Needs RF
/// coupling between the ports (`USRP_B2XX_LOOPBACK=1`).
#[tokio::test(flavor = "multi_thread")]
async fn agc_follows_signal() {
    if std::env::var("USRP_B2XX_LOOPBACK").is_err() {
        return;
    }
    let _g = guard();
    let dev = open();
    let rate = 2e6;
    let offset = 200e3;
    dev.set_sample_rate(rate).unwrap();
    dev.set_tx_frequency(Channel::A, 2.45e9).unwrap();
    dev.set_rx_frequency(Channel::A, 2.45e9 - 300e3).unwrap();
    dev.set_rx_gain(Channel::A, 30.0).unwrap();
    dev.set_tx_enabled(Channel::A, true).unwrap();
    dev.set_rx_gain_mode(Channel::A, usrp_b2xx::GainMode::SlowAgc).unwrap();
    let tone: Vec<Complex<f32>> = (0..(rate * 1.6) as usize)
        .map(|i| {
            let phase = std::f64::consts::TAU * (offset / rate * i as f64).fract();
            Complex::new(0.5 * phase.cos() as f32, 0.5 * phase.sin() as f32)
        })
        .collect();

    let mut rx = dev.start_rx(&[Channel::A]).unwrap();
    let mut readings = Vec::new();
    for tx_gain in [40.0, 60.0] {
        dev.set_tx_gain(Channel::A, tx_gain).unwrap();
        let tx_dev = dev.clone();
        let burst = tone.clone();
        let tx = tokio::spawn(async move { tx_dev.transmit(Channel::A, &burst).await });
        // Let the loop settle on the tone, then read the gain and the level.
        tokio::time::sleep(Duration::from_millis(900)).await;
        let from = dev.time_now().unwrap();
        let gain = dev.rx_gain_now(Channel::A).unwrap();
        let mut x = Vec::new();
        while x.len() < 32768 {
            match rx.recv().await {
                Ok(buf) if buf.timestamp.is_some_and(|t| t >= from) => x.extend(buf.samples),
                Ok(_) => {}
                Err(Error::Overflow) => x.clear(),
                Err(e) => panic!("receive failed: {e}"),
            }
        }
        tx.await.unwrap().expect("transmit failed");
        let (re, im) = component(&x[..32768], 300e3 + offset, rate);
        let level = 10.0 * ((re * re + im * im) / (32768.0f64 * 32768.0)).log10();
        println!("TX gain {tx_gain}: AGC gain {gain} dB, received tone {level:.1} dBFS");
        readings.push((gain, level));
    }
    let gain_drop = readings[0].0 - readings[1].0;
    let level_rise = readings[1].1 - readings[0].1;
    assert!(gain_drop > 8.0, "AGC gain moved only {gain_drop} dB for a 20 dB step");
    assert!(level_rise < 12.0, "received level rose {level_rise:.1} dB under AGC");

    // Manual again: the gain that was set is the gain in use.
    dev.set_rx_gain_mode(Channel::A, usrp_b2xx::GainMode::Manual).unwrap();
    assert_eq!(dev.rx_gain_now(Channel::A).unwrap(), 30.0);
    dev.set_rx_gain(Channel::A, 44.0).unwrap();
    assert_eq!(dev.rx_gain_now(Channel::A).unwrap(), 44.0);
    rx.stop();
    dev.set_tx_enabled(Channel::A, false).unwrap();
}

/// Timed receive: a stream started at a chosen device time begins with
/// the sample taken at that time; a finite capture delivers exactly the
/// requested number of contiguous samples and then ends; a start time
/// already in the past is reported as late. Receive only.
#[tokio::test(flavor = "multi_thread")]
async fn timed_receive() {
    // Every wait is bounded: a stream that never starts or never ends
    // must fail the test, not hang it.
    async fn take(rx: &mut usrp_b2xx::RxStream) -> Result<usrp_b2xx::RxBuffer, Error> {
        tokio::time::timeout(Duration::from_secs(5), rx.recv())
            .await
            .expect("stream went silent")
    }
    let _g = guard();
    let dev = open();
    let rate = 2e6;
    dev.set_sample_rate(rate).unwrap();

    // Continuous stream starting 0.2 s from now.
    let at = dev.time_now().unwrap() + (rate * 0.2) as u64;
    let mut rx = dev.start_rx_at(&[Channel::A], at).unwrap();
    let first = take(&mut rx).await.expect("first buffer");
    assert_eq!(first.timestamp, Some(at));
    let second = take(&mut rx).await.expect("second buffer");
    assert_eq!(second.timestamp, Some(at + first.samples.len() as u64));
    rx.stop();

    // Exact-length capture, started immediately.
    let mut rx = dev.capture(&[Channel::A], 100_000, None).unwrap();
    let mut total = 0u64;
    let mut next = None;
    loop {
        match take(&mut rx).await {
            Ok(buf) => {
                let t = buf.timestamp.expect("timestamp");
                assert!(next.is_none_or(|n| n == t), "capture not contiguous");
                next = Some(t + buf.samples.len() as u64);
                total += buf.samples.len() as u64;
            }
            Err(Error::StreamClosed) => break,
            Err(e) => panic!("capture failed: {e}"),
        }
    }
    assert_eq!(total, 100_000);
    rx.stop();

    // Exact-length capture on two channels at a chosen time.
    if dev.num_channels() == 2 {
        // Allow for the alignment calibration that precedes the start.
        let at = dev.time_now().unwrap() + (rate * 1.5) as u64;
        let mut rx = dev.capture(&[Channel::A, Channel::B], 50_000, Some(at)).unwrap();
        let mut total = [0u64; 2];
        let mut first = [None; 2];
        loop {
            match take(&mut rx).await {
                Ok(buf) => {
                    let i = usize::from(buf.channel == Channel::B);
                    first[i] = first[i].or(buf.timestamp);
                    total[i] += buf.samples.len() as u64;
                }
                Err(Error::StreamClosed) => break,
                Err(e) => panic!("two-channel capture failed: {e}"),
            }
        }
        assert_eq!(total, [50_000, 50_000]);
        assert_eq!(first, [Some(at), Some(at)]);
        rx.stop();
    }

    // A start time in the past, or too close to reach the device, is
    // refused, not silently never started.
    let past = dev.time_now().unwrap().saturating_sub(1000);
    assert!(matches!(dev.start_rx_at(&[Channel::A], past), Err(Error::Late)));
    let too_soon = dev.time_now().unwrap() + (rate * 0.0005) as u64;
    assert!(matches!(dev.capture(&[Channel::A], 1000, Some(too_soon)), Err(Error::Late)));

    // The device is still usable afterwards.
    let mut rx = dev.start_rx(&[Channel::A]).unwrap();
    assert!(take(&mut rx).await.is_ok());
    rx.stop();
    assert!(matches!(
        dev.capture(&[Channel::A], 0, None),
        Err(Error::InvalidArgument(_))
    ));
}

/// Continuous transmit: samples fed in pieces of arbitrary size must go
/// out back to back, with nothing dropped, repeated or reordered at the
/// joins. Checked through the RFIC's digital loopback (transmit samples
/// return on the receive port inside the chip, attenuation at maximum):
/// a periodic pseudo-random sequence is sent, and its position in the
/// received stream must stay the same from start to end. With two
/// channels both must also show the same position.
#[tokio::test(flavor = "multi_thread")]
async fn tx_stream_continuous() {
    use usrp_b2xx::stream::{alignment_sequence, sequence_delay};
    let _g = guard();
    let dev = open();
    let rate = 2e6;
    dev.set_sample_rate(rate).unwrap();
    dev.set_tx_gain(Channel::A, 0.0).unwrap();
    let seq = alignment_sequence();
    let total = (rate * 1.2) as usize;
    let wave: Vec<Complex<f32>> = seq.iter().cycle().take(total).copied().collect();
    // Piece sizes chosen to straddle packet boundaries in every way.
    // None is a multiple of the sequence period, so a lost or repeated
    // piece always moves the sequence.
    let pieces = [1usize, 4085, 4086, 4087, 333, 20_000, 8172, 2, 65_537, 12_345];

    let channel_sets: Vec<Vec<Channel>> = if dev.num_channels() == 2 {
        dev.set_tx_gain(Channel::B, 0.0).unwrap();
        vec![vec![Channel::A], vec![Channel::A, Channel::B]]
    } else {
        vec![vec![Channel::A]]
    };
    for channels in channel_sets {
        dev.set_tx_channels(&channels).unwrap();
        dev.set_digital_loopback(true).unwrap();
        let mut rx = dev.start_rx(&channels).unwrap();
        let mut tx = dev.start_tx(&channels).await.unwrap();

        // Receive in the background while sending.
        let n_ch = channels.len();
        let collector = tokio::spawn(async move {
            let mut got: Vec<Vec<(u64, Vec<Complex<f32>>)>> = vec![Vec::new(); n_ch];
            let mut have = vec![0usize; n_ch];
            let want = (rate * 1.6) as usize;
            while have.iter().any(|h| *h < want) {
                match tokio::time::timeout(Duration::from_secs(5), rx.recv()).await {
                    Ok(Ok(buf)) => {
                        let i = if n_ch == 1 { 0 } else { usize::from(buf.channel == Channel::B) };
                        have[i] += buf.samples.len();
                        got[i].push((buf.timestamp.expect("timestamp"), buf.samples));
                    }
                    Ok(Err(e)) => panic!("receive failed: {e}"),
                    Err(_) => panic!("receive went silent"),
                }
            }
            rx.stop();
            got
        });

        let mut pos = 0;
        let mut k = 0;
        while pos < total {
            let n = pieces[k % pieces.len()].min(total - pos);
            let piece = &wave[pos..pos + n];
            let slices: Vec<&[Complex<f32>]> = channels.iter().map(|_| piece).collect();
            tx.send(&slices).await.expect("send");
            pos += n;
            k += 1;
        }
        assert_eq!(tx.underflow_count(), 0);
        tx.finish().await.expect("finish");
        let got = collector.await.unwrap();
        dev.set_digital_loopback(false).unwrap();

        // Where the sequence sits in each channel's stream, at ten points
        // spread over the transmission. Windows are located by level.
        let mut positions: Vec<Vec<usize>> = Vec::new();
        for bufs in &got {
            let loud: Vec<&(u64, Vec<Complex<f32>>)> = bufs
                .iter()
                .filter(|(_, s)| s.len() >= 4086 && s.iter().all(|x| x.norm() > 0.3))
                .collect();
            assert!(loud.len() > 100, "only {} buffers carry the sequence", loud.len());
            // The loud buffers must be one unbroken run of samples.
            for pair in loud.windows(2) {
                assert_eq!(pair[0].0 + pair[0].1.len() as u64, pair[1].0, "received run has a hole");
            }
            let mut found = Vec::new();
            for j in 0..10 {
                let (t, samples) = loud[2 + j * (loud.len() - 4) / 10];
                let (delay, margin) = sequence_delay(&samples[..2048], &seq, *t, 0);
                assert!(margin > 5.0, "sequence not recognised (margin {margin:.1})");
                found.push(delay);
                // And at the end of the same buffer.
                let off = samples.len() - 2048;
                let (delay, margin) = sequence_delay(&samples[off..], &seq, *t + off as u64, 0);
                assert!(margin > 5.0, "sequence not recognised (margin {margin:.1})");
                found.push(delay);
            }
            positions.push(found);
        }
        println!("{channels:?}: sequence position over time {positions:?}");
        for found in &positions {
            assert!(found.iter().all(|d| *d == found[0]), "transmit stream is not continuous: {found:?}");
        }
        if positions.len() == 2 {
            assert_eq!(positions[0][0], positions[1][0], "channels are not sample-aligned");
        }
    }
    // A stream dropped without `finish` must not leave the transmitter
    // waiting: a burst sent afterwards completes normally.
    dev.set_tx_channels(&[Channel::A]).unwrap();
    {
        let mut tx = dev.start_tx(&[Channel::A]).await.unwrap();
        tx.send(&[&wave[..50_000]]).await.unwrap();
    }
    tokio::time::sleep(Duration::from_millis(200)).await;
    match dev.transmit(Channel::A, &wave[..100_000]).await {
        // The abandoned stream may have run dry before it was closed.
        Ok(()) | Err(Error::Underflow) => {}
        Err(e) => panic!("burst after an abandoned stream: {e}"),
    }
    dev.transmit(Channel::A, &wave[..100_000]).await.expect("second burst");
    dev.set_tx_channels(&[]).unwrap();
}

/// Time sources: with the FPGA's internal one-per-second pulse selected,
/// pulses are one second of sample-clock ticks apart; the time can be set
/// at a pulse and reads back exactly; and that pulse-exact time survives
/// stream starts and changes between one- and two-channel operation.
/// A source with no signal is reported as a timeout. Receive only.
#[tokio::test(flavor = "multi_thread")]
async fn time_sources() {
    use usrp_b2xx::TimeSource;
    let _g = guard();
    let dev = open();
    let rate = 4e6;
    let second = rate as u64;
    dev.set_sample_rate(rate).unwrap();

    // No source selected: nothing to set the time against.
    assert_eq!(dev.time_source(), TimeSource::None);
    assert!(matches!(dev.set_time_at_next_pps(0), Err(Error::InvalidArgument(_))));
    assert!(!dev.wait_for_pps(Duration::from_millis(1300)).unwrap());

    // Internal pulse: exactly one second of ticks between edges.
    dev.set_time_source(TimeSource::Internal).unwrap();
    assert!(dev.wait_for_pps(Duration::from_millis(1500)).unwrap());
    let first = dev.time_last_pps().unwrap();
    assert!(dev.wait_for_pps(Duration::from_millis(1500)).unwrap());
    let next = dev.time_last_pps().unwrap();
    assert_eq!(next - first, second, "PPS interval in ticks");

    // Set the time at a pulse; the pulse must latch exactly that value.
    let epoch = 7_000_000_000u64;
    dev.set_time_at_next_pps(epoch).unwrap();
    let set_at = std::time::Instant::now();
    assert_eq!(dev.time_last_pps().unwrap(), epoch);
    // Device time since the epoch must track the host's clock: a time
    // base that slipped by a whole second would still put pulses on
    // whole seconds.
    let check_elapsed = |what: &str| {
        let device = (dev.time_last_pps().unwrap() - epoch) as f64 / rate;
        let host = set_at.elapsed().as_secs_f64();
        assert!((device - host).abs() < 0.3, "{what}: device {device:.3} s, host {host:.3} s since the epoch");
    };
    let now = dev.time_now().unwrap();
    assert!(now > epoch && now < epoch + second, "time now {now}");

    // Pulses stay on whole seconds of that time base through a
    // single-channel stream ...
    let mut rx = dev.start_rx(&[Channel::A]).unwrap();
    let buf = tokio::time::timeout(Duration::from_secs(5), rx.recv()).await.unwrap().unwrap();
    assert!(buf.timestamp.unwrap() > epoch);
    rx.stop();
    assert!(dev.wait_for_pps(Duration::from_millis(1500)).unwrap());
    assert_eq!((dev.time_last_pps().unwrap() - epoch) % second, 0);
    check_elapsed("after a one-channel stream");

    // ... and through entering and leaving two-channel operation, which
    // re-aligns the counters at a pulse.
    if dev.num_channels() == 2 {
        let mut rx = dev.start_rx(&[Channel::A, Channel::B]).unwrap();
        let buf = tokio::time::timeout(Duration::from_secs(5), rx.recv()).await.unwrap().unwrap();
        assert!(buf.timestamp.unwrap() > epoch);
        assert!(dev.wait_for_pps(Duration::from_millis(1500)).unwrap());
        let in_dual = dev.time_last_pps().unwrap();
        assert_eq!((in_dual - epoch) % second, 0, "pulse off the second in two-channel mode");
        check_elapsed("in two-channel mode");
        rx.stop();
        let mut rx = dev.start_rx(&[Channel::A]).unwrap();
        tokio::time::timeout(Duration::from_secs(5), rx.recv()).await.unwrap().unwrap();
        assert!(dev.wait_for_pps(Duration::from_millis(1500)).unwrap());
        let back = dev.time_last_pps().unwrap();
        assert_eq!((back - epoch) % second, 0, "pulse off the second after leaving two-channel mode");
        assert!(back > in_dual);
        check_elapsed("after leaving two-channel mode");
        rx.stop();
    }

    // A source with no signal: a clear timeout, and the time is left alone.
    let before = dev.time_now().unwrap();
    for source in [TimeSource::External, TimeSource::Gps] {
        dev.set_time_source(source).unwrap();
        if dev.wait_for_pps(Duration::from_millis(1500)).unwrap() {
            println!("{source:?}: pulses present");
        } else {
            println!("{source:?}: no pulses");
            assert!(matches!(dev.set_time_at_next_pps(0), Err(Error::Timeout(_))));
            assert!(dev.time_now().unwrap() > before);
        }
    }
    dev.set_time_source(TimeSource::None).unwrap();
}

/// Sample rates below 220 kS/s, where the FPGA converts between the
/// sample rate and a faster sample clock. For each rate: timestamps
/// advance by the conversion ratio per sample; the measured throughput
/// matches; a timed finite capture delivers its exact count; two
/// channels deliver identical timestamps, including on the first
/// two-channel stream after the rate change; and a tone sent through the
/// RFIC's digital loopback (nothing radiated) comes back at the same
/// frequency and level, which checks the interpolation and decimation
/// ratios and both scaling words together.
#[tokio::test(flavor = "multi_thread")]
async fn low_sample_rates() {
    let _g = guard();
    let dev = open();
    assert!(matches!(dev.set_sample_rate(1900.0), Err(Error::InvalidArgument(_))));
    // The rate achieved at the bottom of the unity range can be asked
    // for again.
    dev.set_sample_rate(220e3).unwrap();
    let achieved = dev.sample_rate();
    dev.set_sample_rate(achieved).unwrap();
    assert_eq!(dev.ticks_per_sample(), 1);
    // The same at the top, coming from a different rate, and a rate
    // refused for being too high leaves the device usable.
    dev.set_sample_rate(61.44e6).unwrap();
    let top = dev.sample_rate();
    dev.set_sample_rate(1e6).unwrap();
    dev.set_sample_rate(top).unwrap();
    assert!((dev.sample_rate() - 61.44e6).abs() < 1.0);
    assert!(dev.set_sample_rate(61.44e6 + 5.0).is_err());
    dev.set_sample_rate(1e6).unwrap();
    assert_eq!(dev.sample_rate(), 1e6);
    let two = dev.num_channels() == 2;
    // The first and last rates are controls at unity ratio; the last
    // shows that conversion leaves nothing behind.
    for (rate, ratio) in [(1e6, 1u32), (200e3, 8), (48e3, 24), (10e3, 100), (2e3, 500), (1e6, 1)] {
        dev.set_sample_rate(rate).unwrap();
        assert_eq!(dev.ticks_per_sample(), ratio);
        // Asking for the achieved rate changes nothing.
        let (achieved, tick) = (dev.sample_rate(), dev.tick_rate());
        dev.set_sample_rate(achieved).unwrap();
        assert_eq!((dev.sample_rate(), dev.tick_rate(), dev.ticks_per_sample()), (achieved, tick, ratio));
        assert!((dev.sample_rate() - rate).abs() < 0.01, "achieved {}", dev.sample_rate());
        assert!((dev.tick_rate() - rate * f64::from(ratio)).abs() < 1.0);
        let d = u64::from(ratio);

        // Single channel, free-running: step and throughput.
        let mut rx = dev.start_rx(&[Channel::A]).unwrap();
        let mut first: Option<u64> = None;
        let mut expect: Option<u64> = None;
        let mut count = 0u64;
        let mut wall: Option<(std::time::Instant, u64)> = None;
        let mut last_arrival = std::time::Instant::now();
        while count < (rate * 1.5) as u64 {
            let buf = tokio::time::timeout(Duration::from_secs(5), rx.recv())
                .await
                .expect("stream went silent")
                .expect("receive");
            let t = buf.timestamp.unwrap();
            if let Some(e) = expect {
                assert_eq!(t, e, "{rate}: timestamps do not advance {d} ticks per sample");
            }
            first.get_or_insert(t);
            last_arrival = std::time::Instant::now();
            wall.get_or_insert((last_arrival, buf.samples.len() as u64));
            count += buf.samples.len() as u64;
            expect = Some(t + buf.samples.len() as u64 * d);
        }
        rx.stop();
        // Throughput by the device's own clock: count samples span
        // count x ratio ticks, which the timestamp check above pinned.
        assert_eq!(expect.unwrap() - first.unwrap(), count * d);
        // And by the host's clock, from the first buffer's arrival to
        // the last's (which excludes the first buffer's own samples).
        let (t0, first_len) = wall.unwrap();
        let measured = (count - first_len) as f64 / (last_arrival - t0).as_secs_f64();
        assert!((measured / rate - 1.0).abs() < 0.1, "{rate}: about {measured:.0} S/s by the host clock");

        // Timed finite capture.
        let want = (rate * 0.3) as u64;
        let at = dev.time_now().unwrap() + (dev.tick_rate() * 0.3) as u64;
        let mut rx = dev.capture(&[Channel::A], want, Some(at)).unwrap();
        let mut got = 0u64;
        let mut start = None;
        loop {
            match tokio::time::timeout(Duration::from_secs(5), rx.recv()).await.expect("capture went silent") {
                Ok(buf) => {
                    start.get_or_insert(buf.timestamp.unwrap());
                    got += buf.samples.len() as u64;
                }
                Err(Error::StreamClosed) => break,
                Err(e) => panic!("capture: {e}"),
            }
        }
        rx.stop();
        assert_eq!(got, want);
        let late = start.unwrap().checked_sub(at).expect("capture started before its time");
        println!("{rate}: ratio {ratio}, timed capture starts {late} ticks ({:.1} samples) after the set time", late as f64 / d as f64);
        assert!(late < 16 * d, "start delay {late} ticks");
        if ratio == 1 {
            assert_eq!(late, 0);
        }

        // Tone and sequence through the digital loopback.
        let channels: Vec<Channel> = if two { vec![Channel::A, Channel::B] } else { vec![Channel::A] };
        dev.set_tx_channels(&channels).unwrap();
        dev.set_digital_loopback(true).unwrap();
        // This is the first two-channel stream since the rate change.
        let mut rx = dev.start_rx(&channels).unwrap();
        let mut tx = dev.start_tx(&channels).await.unwrap();
        let n_ch = channels.len();
        let total = (rate * 1.0) as usize;
        let collector = tokio::spawn(async move {
            let mut got: Vec<Vec<(u64, Vec<Complex<f32>>)>> = vec![Vec::new(); n_ch];
            let mut have = vec![0usize; n_ch];
            while have.iter().any(|h| *h < total + total / 2) {
                match tokio::time::timeout(Duration::from_secs(5), rx.recv()).await {
                    Ok(Ok(buf)) => {
                        let i = if n_ch == 1 { 0 } else { usize::from(buf.channel == Channel::B) };
                        have[i] += buf.samples.len();
                        got[i].push((buf.timestamp.unwrap(), buf.samples));
                    }
                    Ok(Err(e)) => panic!("receive failed: {e}"),
                    Err(_) => panic!("receive went silent"),
                }
            }
            rx.stop();
            got
        });
        // A tone at 1/16 of the sample rate, amplitude 0.5.
        let half = total;
        let tone: Vec<Complex<f32>> = (0..half)
            .map(|i| {
                let p = 2.0 * std::f32::consts::PI * (i % 16) as f32 / 16.0;
                Complex::new(0.5 * p.cos(), 0.5 * p.sin())
            })
            .collect();
        for piece in tone.chunks(777) {
            let slices: Vec<&[Complex<f32>]> = channels.iter().map(|_| piece).collect();
            tx.send(&slices).await.expect("send");
        }
        tx.finish().await.expect("finish");
        let got = collector.await.unwrap();
        dev.set_digital_loopback(false).unwrap();
        dev.set_tx_channels(&[]).unwrap();

        let mut mids: Vec<Vec<Complex<f32>>> = Vec::new();
        for (c, bufs) in got.iter().enumerate() {
            // Timestamps of the two channels are identical throughout.
            if c == 1 {
                let n = bufs.len().min(got[0].len());
                for k in 0..n {
                    assert_eq!(bufs[k].0, got[0][k].0, "{rate}: channel timestamps differ");
                }
            }
            let all: Vec<Complex<f32>> = bufs.iter().flat_map(|(_, s)| s.iter().copied()).collect();
            let on = got[0]
                .iter()
                .flat_map(|(_, s)| s.iter())
                .position(|x| x.norm() > 0.2)
                .expect("nothing received");
            // Level and frequency, well inside the tone.
            let part = &all[on + half / 4..on + half / 2];
            let rms = (part.iter().map(|x| x.norm_sqr()).sum::<f32>() / part.len() as f32).sqrt();
            let step: Complex<f32> = part.windows(2).map(|w| w[1] * w[0].conj()).sum();
            let cycles = step.arg() / (2.0 * std::f32::consts::PI);
            assert!((rms - 0.5).abs() < 0.02, "{rate}: tone level {rms:.4}, sent 0.5");
            assert!((cycles - 1.0 / 16.0).abs() < 1e-3, "{rate}: tone at {cycles:.5} cycles/sample");
            mids.push(part.to_vec());
        }
        if mids.len() == 2 {
            // The same samples went out on both channels, so the phase
            // between the received tones is the time offset between the
            // channels: one sample is 1/16 cycle.
            let cross: Complex<f32> = mids[0].iter().zip(&mids[1]).map(|(a, b)| a * b.conj()).sum();
            // One of the two loopback paths inverts the signal (also at
            // unity ratio), so half a cycle is removed first.
            let cross = -cross;
            let samples = cross.arg() / (2.0 * std::f32::consts::PI) * 16.0;
            println!(
                "{rate}: channel A to B offset {samples:+.4} samples ({:+.2} ticks)",
                samples * ratio as f32
            );
            let limit = if ratio == 1 { 0.01 } else { 1.5 / ratio as f32 };
            assert!(samples.abs() < limit, "{rate}: channels {samples:+.4} samples apart");
        }
    }
    dev.set_sample_rate(1e6).unwrap();
    assert_eq!(dev.ticks_per_sample(), 1);
}
