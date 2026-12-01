# usrp-b2xx

A pure-Rust, in-process, user-space driver for the USRP B200 / B210 / B200mini
family of software-defined radios (Cypress FX3 USB controller, FPGA, Analog
Devices AD9361 transceiver).

The crate talks to the device directly over USB with [`nusb`]. It needs no
vendor library, no kernel module and no daemon. Firmware and FPGA images are
treated as opaque files: they are uploaded as they are and never parsed for
content or regenerated.

Author: Dan Kennedy, xAIDRA Pty Ltd — <https://www.threatpursuit.com>

[`nusb`]: https://github.com/kevinmehall/nusb

## What it does

- Firmware upload to the FX3 and bitstream load to the FPGA
- AD9361 bring-up, tuning (50 MHz to 6 GHz), sample rate, analog bandwidth,
  gain and calibration
- Receive and transmit on one channel or two coherent channels
  - one channel: up to 61.44 MS/s
  - two channels: up to 30.72 MS/s each
- Sample rates from 2 kS/s; below 220 kS/s the FPGA rate-conversion stages
  are used
- Manual gain, and slow or fast automatic gain control per receive channel
- Receive streams and fixed-length captures that start at a set device time
- Burst transmit, time-aligned two-channel bursts, and continuous transmit
  streams
- Pulse-per-second time sources (internal, external, GPS) and setting the
  device time at a pulse
- Internal or external 10 MHz reference
- Two-channel sample alignment: the one-sample start-up ambiguity between
  the channels is measured through the transceiver's digital loopback and
  corrected
- Front-end wiring detection, for boards whose RF switch wiring does not
  match their identity data

## Requirements

- Rust (2021 edition) and a Linux host with a USB 3 port
- The FX3 firmware image (`usrp_b200_fw.hex`) and an FPGA bitstream that
  matches the board. Neither is included in this repository. Stock images
  are distributed by the hardware vendor; third-party boards need the
  bitstream supplied by their maker.
- Permission to open the USB device. For example, as a udev rule:

  ```
  SUBSYSTEM=="usb", ATTR{idVendor}=="2500", MODE="0666"
  ```

## Quick start

```toml
[dependencies]
usrp-b2xx = { git = "https://github.com/xaidra/usrp-b2xx" }
tokio = { version = "1.40", features = ["rt-multi-thread", "macros"] }
```

Receive:

```rust
use std::path::Path;
use usrp_b2xx::{Channel, Device, Error};

#[tokio::main]
async fn main() -> Result<(), Error> {
    let dev = Device::open_first(
        Path::new("usrp_b200_fw.hex"),
        Path::new("usrp_b210_fpga.bin"),
    )?;

    dev.set_sample_rate(1e6)?;
    dev.set_rx_frequency(Channel::A, 100e6)?;
    dev.set_rx_gain(Channel::A, 40.0)?;

    let mut rx = dev.start_rx(&[Channel::A])?;
    for _ in 0..100 {
        let buf = rx.recv().await?;
        // buf.channel, buf.timestamp (sample-clock ticks), buf.samples (Complex<f32>)
        println!("{} samples at {:?}", buf.samples.len(), buf.timestamp);
    }
    rx.stop();
    Ok(())
}
```

Transmit a burst, then a continuous stream:

```rust
use usrp_b2xx::{Channel, Complex, Device, Error};

async fn send(dev: &Device, iq: &[Complex<f32>]) -> Result<(), Error> {
    dev.set_tx_frequency(Channel::A, 2.45e9)?;
    dev.set_tx_gain(Channel::A, 30.0)?;

    // One burst; returns when the device has played it out.
    dev.transmit(Channel::A, iq).await?;

    // A stream fed in pieces of any size.
    let mut tx = dev.start_tx(&[Channel::A]).await?;
    for piece in iq.chunks(10_000) {
        tx.send(&[piece]).await?;
    }
    tx.finish().await
}
```

Transmitting radiates RF energy. Make sure the frequency and power are
permitted where you are, or use a cable and attenuator.

## API overview

| Area | Calls |
|---|---|
| Open | `Device::open_first`, `open_first_with` (options), `open`, `open_with` |
| Identity | `identity`, `num_channels`, `fpga_version`, `firmware_version`, `is_superspeed`, `frontend_wiring` |
| Tuning | `set_rx_frequency`, `set_tx_frequency`, `rx_frequency`, `tx_frequency`, `lo_locked` |
| Rate and bandwidth | `set_sample_rate`, `sample_rate`, `tick_rate`, `ticks_per_sample`, `set_rx_bandwidth`, `set_tx_bandwidth` |
| Gain | `set_rx_gain`, `set_tx_gain`, `set_rx_gain_mode`, `rx_gain_now` |
| Receive | `start_rx`, `start_rx_at`, `capture` → `RxStream` (`recv`, `recv_blocking`, `stats`, `stop`) |
| Transmit | `transmit`, `transmit_aligned`, `start_tx` → `TxStream` (`send`, `flush`, `finish`), `set_tx_channels` |
| Time | `time_now`, `reset_time`, `set_time_source`, `time_last_pps`, `wait_for_pps`, `set_time_at_next_pps` |
| Reference | `set_clock_source`, `reference_locked`, `bbpll_locked` |
| Other | `set_rx_port`, `calibrate`, `set_digital_loopback`, `rx_alignment` |

The full reference is in the doc comments:

```
cargo doc --no-deps --open
```

### Things worth knowing

- **Time is counted in sample-clock ticks.** From 220 kS/s upwards one tick
  is one sample. Below that, consecutive samples are
  `ticks_per_sample()` ticks apart.
- **Two channels share** one receive oscillator, one transmit oscillator,
  one sample clock and one set of analog filters. That is what makes them
  coherent, and it means frequency, rate and bandwidth apply to both.
- **Two receivers with one transmitter, or the reverse, is not a valid
  combination** on this hardware; use 1+1, 2+0, 0+2 or 2+2.
- **A timed start must be at least 5 ms in the future** when the command is
  issued. A time already past is refused with `Error::Late`.
- **A fixed-length capture ends with `Error::Overflow` if any sample is
  lost**, since its samples would no longer be contiguous.
- **Constant phase offsets between channels are left to the application.**
  The driver makes them repeatable; it does not calibrate them out.

## Layout

```
src/lib.rs         crate overview, Channel, Error, re-exports
src/device.rs      the Device API: streams, alignment, time, rates
src/transport.rs   USB bulk and control transfers
src/boot.rs        firmware image parsing and upload
src/fpga.rs        bitstream load, settings bus, SPI tunnel
src/clock.rs       reference selection, rate planning
src/stream.rs      packet formats, sample conversion, RxStream
src/rfic/          AD9361 driver: SPI, PLLs, rates and filters, gain, calibration
tests/hw.rs        hardware acceptance tests
examples/          fw_info, rf_survey, coherence
```

## Tests

Unit tests need no hardware. The transceiver driver is written against a
register-bus trait and checked against recorded register sequences:

```
cargo test
```

Hardware tests are behind a feature and need a device attached:

```
USRP_B2XX_FW=/path/to/usrp_b200_fw.hex \
USRP_B2XX_FPGA=/path/to/fpga.bin \
cargo test --release --features hw-tests -- --test-threads=1
```

Optional environment variables:

| Variable | Effect |
|---|---|
| `USRP_B2XX_LOOPBACK=1` | Enable tests that rely on transmit-to-receive coupling (board leakage is enough). These transmit at low level. |
| `USRP_B2XX_FM_HZ` | Frequency of a local FM broadcast station for the off-air test |
| `USRP_B2XX_WIRING` | `auto` (default), `straight` or `crossed` front-end wiring |
| `USRP_B2XX_SOAK_SECS` | Duration of the sustained receive test |
| `USRP_B2XX_TONE_HZ` | Carrier for the transmit loopback test |

## Examples

```
cargo run --release --example fw_info  -- <firmware image>
cargo run --release --example rf_survey -- <fw> <fpga> sweep|tone|spectrum ...
cargo run --release --example coherence -- <fw> <fpga> rx|tx|skew|lags [carrier] [reps]
```

`rf_survey` sweeps the receive band or transmits a tone. `coherence`
measures phase and timing between the two channels across retunes, rate
changes and restarts.

## Status and limits

- All hardware verification so far is on a single B210-compatible board
  with a third-party bitstream. Stock B200, B210 and B200mini boards share
  the firmware and register protocol but have not been tested.
- Pulse-per-second timing was verified with the FPGA's internal pulse.
  External PPS and GPS inputs are selectable but unverified, and GPS serial
  data is not read.
- Changing frequency or gain at a set device time is not implemented.
- Automatic gain control was exercised in slow mode only.
- Sample rates below 220 kS/s were verified through the transceiver's
  digital loopback, not with an off-air signal.
- Streaming over USB 2 is untested.
- The driver never writes the board's EEPROM, so the board stays usable
  with the vendor's own software.

## Licence

MIT. Copyright © 2026 xAIDRA Pty Ltd. See [LICENSE](LICENSE).
