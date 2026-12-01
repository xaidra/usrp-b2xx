//! Native Rust driver for the Ettus USRP B200 / B210 / B200mini.
//!
//! The board is a Cypress FX3 USB 3.0 controller in front of a Xilinx
//! Spartan-6 FPGA and an Analog Devices AD9361 RF transceiver (70 MHz to
//! 6 GHz, up to 61.44 MS/s, 2×2). This crate talks to it directly over
//! USB, in process: it uploads the FX3 firmware and FPGA bitstream,
//! programs the AD9361, and moves baseband IQ samples in and out as
//! `Complex<f32>` buffers.
//!
//! ```no_run
//! use std::path::Path;
//! use usrp_b2xx::{Channel, Device};
//!
//! # async fn demo() -> Result<(), usrp_b2xx::Error> {
//! let dev = Device::open_first(
//!     Path::new("usrp_b200_fw.hex"),
//!     Path::new("usrp_b210_fpga.bin"),
//! )?;
//! dev.set_sample_rate(4e6)?;
//! dev.set_rx_frequency(Channel::A, 915e6)?;
//! dev.set_rx_gain(Channel::A, 40.0)?;
//!
//! let mut rx = dev.start_rx(&[Channel::A])?;
//! let buffer = rx.recv().await?;
//! println!("{} samples", buffer.samples.len());
//! # Ok(())
//! # }
//! ```
//!
//! # Layers
//!
//! | module        | role |
//! |---------------|------|
//! | [`transport`] | USB open, endpoint claim, vendor requests, queued bulk IN/OUT |
//! | [`boot`]      | FX3 firmware upload to RAM and re-enumeration |
//! | [`fpga`]      | bitstream load handshake; FPGA settings bus and SPI master |
//! | [`rfic`]      | AD9361 register sequences: PLLs, rates/filters, gain, calibration |
//! | [`clock`]     | reference selection, clock-rate limits, reference PLL |
//! | [`stream`]    | packet framing, sc16 ↔ cf32 conversion, stream handles |
//! | [`device`]    | [`Device`], tying the layers together |
//!
//! # Things to know up front
//!
//! * **The AD9361 is the deep end.** Bring-up is several hundred ordered
//!   register writes with settling delays, PLL lock waits and
//!   self-clearing calibration bits. The sequences in [`rfic`] are
//!   expressed against a register-bus trait and verified against expected
//!   write sequences without hardware.
//! * **Register access path.** AD9361 registers are reached through the
//!   FPGA: the SPI master is a peripheral on the FPGA settings bus, which
//!   runs over a pair of bulk endpoints. USB control transfers are used
//!   only for the FX3 (firmware upload, bitstream load, EEPROM).
//! * **Throughput.** Sustained high sample rates need SuperSpeed and
//!   several bulk transfers in flight at all times; see [`transport`].
//!   Receive overflow is detected and reported, not hidden.
//! * **Boot timing.** After firmware upload the device leaves the bus and
//!   returns after a second or more; [`boot`] waits and retries.
//! * **Firmware and bitstream are opaque.** They are uploaded as
//!   supplied. Only the firmware container (Intel HEX or FX3 boot image)
//!   is read, to recover the download records.
//! * **Shared resources.** One RX LO, one TX LO, one sample clock and one
//!   set of analog filters serve both channels.

#![warn(missing_docs)]

pub mod boot;
pub mod clock;
pub mod device;
pub mod fpga;
pub mod rfic;
pub mod stream;
pub mod transport;

pub use clock::{ClockSource, TimeSource};
pub use device::{Device, FrontendWiring, Identity, OpenOptions, Product, RxPort, TxStream};
pub use num_complex::Complex;
pub use rfic::gain::GainMode;
pub use rfic::Direction;
pub use stream::{RxBuffer, RxStats, RxStream};

/// RF channel (front end) of the board.
#[derive(Debug, Copy, Clone, PartialEq, Eq, Hash)]
pub enum Channel {
    /// First front end (RF A).
    A,
    /// Second front end (RF B); two-channel boards only.
    B,
}

/// Driver error.
#[derive(Debug, thiserror::Error)]
pub enum Error {
    /// No supported device is attached.
    #[error("no USRP B2xx device found")]
    DeviceNotFound,
    /// USB or file I/O failure.
    #[error("I/O: {0}")]
    Io(#[from] std::io::Error),
    /// A USB transfer completed with an error.
    #[error("USB transfer: {0}")]
    Transfer(nusb::transfer::TransferError),
    /// An operation did not complete in time.
    #[error("timed out: {0}")]
    Timeout(&'static str),
    /// Firmware image or firmware upload problem.
    #[error("firmware: {0}")]
    Firmware(String),
    /// Bitstream load or FPGA verification problem.
    #[error("FPGA: {0}")]
    Fpga(String),
    /// AD9361 programming, lock or calibration failure.
    #[error("RFIC: {0}")]
    Rfic(&'static str),
    /// Unexpected data from the device.
    #[error("protocol: {0}")]
    Protocol(&'static str),
    /// A parameter was outside the supported range.
    #[error("invalid argument: {0}")]
    InvalidArgument(&'static str),
    /// The operation conflicts with one already in progress.
    #[error("busy: {0}")]
    Busy(&'static str),
    /// Received samples were lost (device FIFO overflow, lost packets, or
    /// the receive queue was full).
    #[error("receive overflow: samples were dropped")]
    Overflow,
    /// The transmitter ran out of samples during a burst.
    #[error("transmit underflow")]
    Underflow,
    /// A timed command or burst reached the device after its start time.
    #[error("timed command arrived after its start time")]
    Late,
    /// The stream has ended.
    #[error("stream closed")]
    StreamClosed,
}
