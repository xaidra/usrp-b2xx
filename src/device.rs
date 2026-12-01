//! The [`Device`] type: bring-up and runtime control of one board.
//!
//! Bring-up order: locate the device, upload FX3 firmware if the
//! bootloader is running, load the FPGA bitstream, open the control and
//! data endpoints, verify the FPGA, reset and initialize the AD9361, then
//! configure each radio's FPGA blocks.
//!
//! ## Channels
//!
//! [`Channel::A`] and [`Channel::B`] are the two RF front ends (B on
//! two-channel boards only). The AD9361 has one receive LO and one
//! transmit LO, one sample clock and one set of analog filters, shared by
//! both channels: frequency, sample-rate and bandwidth settings apply to
//! both channels regardless of the channel argument. Gain is per channel.
//!
//! ## Threading
//!
//! Configuration calls block the calling thread for the duration of the
//! register traffic (milliseconds for gain, up to a few seconds for a
//! sample-rate change, which repeats all calibrations). Sample reception
//! runs on a dedicated thread per active stream.

use crate::clock::{self, ClockSource, TimeSource};
use crate::fpga::{self, atr, misc, rb, sr, FpgaSpi, SettingsBus, SpiCache, TxEvent};
use crate::rfic::spi::{RegisterBus, SpiBus};
use crate::rfic::{self, Ad9361, BoardParams, Chain, ClockingMode, DigitalInterface, Direction};
use crate::stream::{
    self, RxBuffer, RxCounters, RxPacket, RxStream, SequenceTracker, StreamCommand,
};
use crate::transport::{self, BulkIn, BulkOut, UsbDevice};
use crate::{boot, Channel, Error};
use num_complex::Complex;
use std::path::Path;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex, MutexGuard};
use std::time::{Duration, Instant};
use tokio::sync::mpsc;

/// Board model.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Product {
    /// B200: one channel.
    B200,
    /// B210: two channels.
    B210,
    /// B200mini: one channel.
    B200Mini,
    /// B205mini: one channel.
    B205Mini,
    /// B206mini: one channel.
    B206Mini,
}

impl Product {
    /// True for the mini form-factor boards (no reference PLL, no band
    /// select switches).
    pub fn is_mini(self) -> bool {
        matches!(self, Self::B200Mini | Self::B205Mini | Self::B206Mini)
    }

    fn from_pid(vid: u16, pid: u16) -> Option<Self> {
        match (vid, pid) {
            (transport::VID_NI, transport::PID_NI_2900) => Some(Self::B200),
            (transport::VID_NI, transport::PID_NI_2901) => Some(Self::B210),
            (transport::VID_ETTUS, transport::PID_B200MINI) => Some(Self::B200Mini),
            (transport::VID_ETTUS, transport::PID_B205MINI) => Some(Self::B205Mini),
            (transport::VID_ETTUS, transport::PID_B206MINI) => Some(Self::B206Mini),
            _ => None,
        }
    }

    fn from_eeprom_code(code: u16) -> Option<Self> {
        match code {
            0x0001 | 0x7737 | 0x7813 => Some(Self::B200),
            0x0002 | 0x7738 | 0x7814 => Some(Self::B210),
            0x0003 | 0x7739 => Some(Self::B200Mini),
            0x0004 | 0x773A => Some(Self::B205Mini),
            0x0005 | 0x773B => Some(Self::B206Mini),
            _ => None,
        }
    }
}

/// Identity read from the board EEPROM.
#[derive(Debug, Clone, PartialEq, Eq)]
pub struct Identity {
    /// Board model.
    pub product: Product,
    /// Hardware revision.
    pub revision: u16,
    /// Serial number.
    pub serial: String,
    /// User-assigned name, if any.
    pub name: String,
}

const EEPROM_SIGNATURE_REV1: u32 = 0xB01A_5943;
const EEPROM_BASE_REV1: u16 = 0x7F00;
const EEPROM_SIGNATURE_REV0: u32 = 0xB214_5943;
const EEPROM_BASE_REV0: u16 = 0x04DC;
const EEPROM_NAME_LEN: usize = 23;
const EEPROM_SERIAL_LEN: usize = 9;

fn eeprom_string(bytes: &[u8]) -> String {
    bytes
        .iter()
        .take_while(|b| **b != 0 && **b != 0xFF)
        .filter(|b| b.is_ascii_graphic() || **b == b' ')
        .map(|b| *b as char)
        .collect::<String>()
        .trim()
        .to_string()
}

/// Decode the identity block. `block` starts at the revision field:
/// revision (u16 LE), product code (u16 LE), name, serial.
pub(crate) fn parse_identity_block(
    block: &[u8],
    pid_product: Option<Product>,
) -> Result<Identity, Error> {
    if block.len() < 4 + EEPROM_NAME_LEN + EEPROM_SERIAL_LEN {
        return Err(Error::Protocol("short EEPROM identity block"));
    }
    let revision = u16::from_le_bytes([block[0], block[1]]);
    let code = u16::from_le_bytes([block[2], block[3]]);
    let product = pid_product
        .or_else(|| Product::from_eeprom_code(code))
        .ok_or(Error::Protocol("unknown product code in EEPROM"))?;
    Ok(Identity {
        product,
        revision,
        name: eeprom_string(&block[4..4 + EEPROM_NAME_LEN]),
        serial: eeprom_string(
            &block[4 + EEPROM_NAME_LEN..4 + EEPROM_NAME_LEN + EEPROM_SERIAL_LEN],
        ),
    })
}

fn read_identity(usb: &UsbDevice, pid_product: Option<Product>) -> Result<Identity, Error> {
    let sig = fpga::read_eeprom(usb, 0, 4)?;
    let signature = u32::from_le_bytes([sig[0], sig[1], sig[2], sig[3]]);
    let len = 4 + EEPROM_NAME_LEN + EEPROM_SERIAL_LEN;
    let block = match signature {
        // Revision 1 layout: magic, layout revision, compat, VID, PID
        // (2 bytes each) precede the revision field.
        EEPROM_SIGNATURE_REV1 => fpga::read_eeprom(usb, EEPROM_BASE_REV1 + 10, len)?,
        EEPROM_SIGNATURE_REV0 => fpga::read_eeprom(usb, EEPROM_BASE_REV0, len)?,
        _ => return Err(Error::Protocol("unrecognised EEPROM signature")),
    };
    parse_identity_block(&block, pid_product)
}

/// How the two RF front ends are wired to the two chains of the RFIC.
///
/// Each front end has its own amplifier enable and antenna switches, and
/// those must follow the RFIC chain that actually feeds that front end.
/// Boards differ: some connect RF A to RFIC chain 1, others to chain 2.
/// With the wrong setting single-channel operation still works (the one
/// active chain and its switches are exchanged together), but with two
/// channels active each channel's samples use the other channel's front
/// end, so a channel transmitting on its own comes out through a front
/// end whose amplifier is off.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum FrontendWiring {
    /// On two-channel boards, measure it when the device is opened: the
    /// two RFIC chains are briefly given very different receive gains and
    /// the noise level on each channel shows which chain serves it
    /// (nothing is transmitted). If the measurement is inconclusive, and
    /// on single-channel boards, the board model and revision in the
    /// EEPROM decide.
    #[default]
    Auto,
    /// RF A is on RFIC chain 1 and RF B on chain 2.
    Straight,
    /// RF A is on RFIC chain 2 and RF B on chain 1.
    Crossed,
}

impl std::str::FromStr for FrontendWiring {
    type Err = Error;

    fn from_str(s: &str) -> Result<Self, Error> {
        match s.to_ascii_lowercase().as_str() {
            "auto" => Ok(Self::Auto),
            "straight" => Ok(Self::Straight),
            "crossed" => Ok(Self::Crossed),
            _ => Err(Error::InvalidArgument(
                "front-end wiring must be auto, straight or crossed",
            )),
        }
    }
}

/// Options for bringing up a device.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct OpenOptions {
    /// Front-end wiring. The default takes it from the EEPROM identity;
    /// set it explicitly for boards whose identity does not match their
    /// wiring.
    pub frontend_wiring: FrontendWiring,
    /// Calibrate and correct the sample alignment between the channels
    /// when a two-channel receive stream starts (default on). See
    /// [`Device::rx_alignment`].
    pub align_channels: bool,
}

impl Default for OpenOptions {
    fn default() -> Self {
        Self {
            frontend_wiring: FrontendWiring::Auto,
            align_channels: true,
        }
    }
}

/// RF port used for reception on a channel.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub enum RxPort {
    /// The dedicated receive port.
    #[default]
    Rx2,
    /// The shared transmit/receive port.
    TxRx,
}

/// AD9361 integration parameters for a board model.
pub fn board_params(product: Product) -> BoardParams {
    let (rx0, rx1, tx0) = if product.is_mini() {
        // Single RF path: always port A.
        (0.0, 0.0, 0.0)
    } else {
        (2.2e9, 4.0e9, 2.5e9)
    };
    BoardParams {
        clocking: ClockingMode::XtalN,
        interface: DigitalInterface::Cmos,
        rx_clk_delay: 0,
        rx_data_delay: 0xF,
        tx_clk_delay: 0,
        tx_data_delay: 0xF,
        rx_band_edge0: rx0,
        rx_band_edge1: rx1,
        tx_band_edge0: tx0,
    }
}

/// Band-select bits of the board control register for the given LO
/// frequencies.
pub fn band_select_bits(rx_freq: f64, tx_freq: f64) -> u32 {
    let rx = if rx_freq < 2.2e9 {
        misc::RX_BANDSEL_C
    } else if rx_freq < 4.0e9 {
        misc::RX_BANDSEL_B
    } else {
        misc::RX_BANDSEL_A
    };
    let tx = if tx_freq < 2.5e9 {
        misc::TX_BANDSEL_B
    } else {
        misc::TX_BANDSEL_A
    };
    rx | tx
}

/// Antenna-switch register values `(idle, rx_only, tx_only, full_duplex)`
/// for a radio given which directions are in use.
pub fn switch_states(rx_on: bool, tx_on: bool, port: RxPort) -> (u32, u32, u32, u32) {
    let rx_only = match (rx_on, port) {
        (false, _) => atr::STATE_OFF,
        (true, RxPort::Rx2) => atr::STATE_RX2,
        (true, RxPort::TxRx) => atr::STATE_TXRX,
    };
    let tx_only = if tx_on { atr::STATE_TX } else { atr::STATE_OFF };
    let fdx = match (rx_on, tx_on) {
        (true, true) => atr::STATE_FDX,
        (true, false) => rx_only,
        (false, true) => tx_only,
        (false, false) => atr::STATE_OFF,
    };
    (atr::STATE_OFF, rx_only, tx_only, fdx)
}

/// Decide the channel mapping from the two probe measurements: the level
/// of radio 1 relative to radio 0 (dB) with RFIC chain 2 at high gain,
/// and again with chain 1 at high gain. Returns the radio served by chain
/// 1, or `None` unless both measurements are clear and agree.
pub(crate) fn mapping_from_levels(chain2_high: f64, chain1_high: f64) -> Option<usize> {
    let m = MAPPING_PROBE_MARGIN;
    if chain2_high > m && chain1_high < -m {
        // Radio 1 follows chain 2: radio 0 is on chain 1.
        Some(0)
    } else if chain2_high < -m && chain1_high > m {
        Some(1)
    } else {
        None
    }
}

fn radio_sid(radio: usize) -> u32 {
    if radio == 0 {
        fpga::SID_RADIO0
    } else {
        fpga::SID_RADIO1
    }
}

fn rx_data_sid(radio: usize) -> u32 {
    if radio == 0 {
        stream::SID_RX0
    } else {
        stream::SID_RX1
    }
}

fn tx_data_sid(radio: usize) -> u32 {
    if radio == 0 {
        stream::SID_TX0
    } else {
        stream::SID_TX1
    }
}

fn channel_of(radio: usize) -> Channel {
    if radio == 0 {
        Channel::A
    } else {
        Channel::B
    }
}

fn lock<T>(m: &Mutex<T>) -> MutexGuard<'_, T> {
    m.lock().unwrap_or_else(|e| e.into_inner())
}

/// Settings bus plus the state that must change together with it.
struct BusState {
    bus: SettingsBus,
    spi_cache: SpiCache,
    /// Transmit status reports not yet claimed by a `transmit` call.
    tx_events: Vec<TxEvent>,
}

/// Register bus for the AD9361 that takes the shared settings bus for the
/// duration of each access.
struct RficBus {
    shared: Arc<Mutex<BusState>>,
}

impl RegisterBus for RficBus {
    fn write(&mut self, addr: u16, value: u8) -> Result<(), Error> {
        let mut guard = lock(&self.shared);
        let state = &mut *guard;
        SpiBus::new(FpgaSpi::ad9361(&mut state.bus, &mut state.spi_cache)).write(addr, value)
    }

    fn read(&mut self, addr: u16) -> Result<u8, Error> {
        let mut guard = lock(&self.shared);
        let state = &mut *guard;
        SpiBus::new(FpgaSpi::ad9361(&mut state.bus, &mut state.spi_cache)).read(addr)
    }
}

/// Mutable configuration state, guarded by one mutex.
struct State {
    rfic: Ad9361<RficBus>,
    misc_word: u32,
    sample_rate: f64,
    /// Master (sample-clock) rate: `sample_rate` times `rate_ratio`.
    tick_rate: f64,
    /// FPGA decimation and interpolation ratio.
    rate_ratio: u32,
    /// Samples per transmit packet at the current rate.
    tx_packet: usize,
    rx_bandwidth: Option<f64>,
    tx_bandwidth: Option<f64>,
    rx_active: [bool; 2],
    tx_enabled: [bool; 2],
    rx_port: [RxPort; 2],
    tx_seq: [u16; 2],
    rx_running: bool,
    clock_source: ClockSource,
    time_source: TimeSource,
    /// The time counters were last set at a PPS edge, so they are
    /// re-aligned at a PPS edge too.
    time_from_pps: bool,
    /// The radios' time counters have been set on a common clock edge
    /// since the sample clock was last switched.
    time_aligned: bool,
    /// Per-radio receive delay (samples) found by the alignment
    /// calibration; valid until two-channel mode is left.
    rx_delay: Option<[u8; 2]>,
    /// Per-radio loopback delay measured by that calibration.
    rx_measured: Option<[usize; 2]>,
    /// Power transmit chains without running the TX calibration (they
    /// are being enabled only to carry loopback data).
    skip_tx_calibration: bool,
    /// Digital loopback as last set by the caller.
    loopback: bool,
}

struct Inner {
    usb: UsbDevice,
    identity: Identity,
    fpga_version: (u16, u16),
    firmware_version: (u8, u8),
    num_radios: usize,
    /// Radio index served by RFIC chain 1.
    fe1: std::sync::atomic::AtomicUsize,
    align_channels: bool,
    bus: Arc<Mutex<BusState>>,
    state: Mutex<State>,
    data_in: Mutex<Option<BulkIn>>,
    data_out: Arc<tokio::sync::Mutex<BulkOut>>,
    // Claimed interfaces, held for the lifetime of the device.
    _interfaces: Vec<nusb::Interface>,
}

/// An opened and initialized USRP B2xx.
///
/// Cloning is cheap and yields another handle to the same device. The
/// USB interfaces are released when the last handle (including any
/// [`RxStream`]) is dropped.
#[derive(Clone)]
pub struct Device {
    inner: Arc<Inner>,
}

/// Sample rate configured by [`Device::open_first`].
pub const DEFAULT_SAMPLE_RATE: f64 = 1e6;

const DATA_IN_TRANSFER_LEN: usize = 16384;
/// In-flight receive transfers at SuperSpeed: 2 MiB, about 8 ms of data at
/// the highest sample rate.
const DATA_IN_DEPTH_SS: usize = 128;
/// In-flight receive transfers at high speed.
const DATA_IN_DEPTH_HS: usize = 32;
/// In-flight transmit transfers. Also bounds how many packets can be
/// queued without waiting for the device to accept them.
const DATA_OUT_DEPTH: usize = 16;
const CTRL_DEPTH: usize = 4;
/// Capacity of the queue between the reader thread and [`RxStream`]:
/// about 8 M samples.
const RX_QUEUE_BUFFERS: usize = 2048;
/// Consecutive late timed starts tolerated before the stream gives up.
const MAX_LATE_STARTS: u32 = 8;
/// Length of the alignment calibration burst, in sequence periods.
const ALIGN_BURST_PERIODS: usize = 12;
/// Samples at either end of the calibration burst that are not used.
const ALIGN_SETTLE: u64 = 1024;
/// The earlier of the two loopback delays the sample interface produces
/// in two-channel mode with the rate-conversion stages at unity.
const ALIGN_DELAY_EARLY: usize = 85;
/// Gain of the high-gain chain in the channel mapping probe, in dB.
const MAPPING_PROBE_GAIN: f64 = 60.0;
/// Samples per radio used by the channel mapping probe.
const MAPPING_PROBE_SAMPLES: usize = 16_384;
/// Level difference that counts as a clear result in the probe, in dB.
const MAPPING_PROBE_MARGIN: f64 = 6.0;
/// Ticks between the time in a receive stream command and the timestamp
/// of the first sample it produces, with the FPGA rate-conversion stage
/// at unity. Measured: constant across sample rates, channels and
/// one- or two-channel starts.
const RX_START_LATENCY: u64 = 7;
/// Shortest time ahead, in seconds, at which a timed receive command is
/// accepted: enough for its register writes to reach the device.
const MIN_COMMAND_LEAD: f64 = 0.005;
/// Generous bound on the samples the device can hold ahead of the
/// transmitter (FPGA and USB controller buffers together).
const DEVICE_TX_BUFFER_SAMPLES: f64 = 32768.0;
/// Samples each radio is run for after its rate stages are reprogrammed.
const PRIME_SAMPLES: u32 = 16;
/// How long after its expected start a timed stream or finite capture may
/// stay silent before it is declared late.
const FIRST_PACKET_GRACE: Duration = Duration::from_millis(1000);
/// How long a finite capture may go without a packet before it is declared
/// to have stopped short.
const STREAM_STALL_LIMIT: Duration = Duration::from_millis(1000);
/// Largest sample count of a finite capture (the command's 28-bit field).
const MAX_CAPTURE_SAMPLES: u64 = 0x0FFF_FFFF;
/// Lead time of a two-channel receive start, in seconds.
const RX_START_LEAD: f64 = 0.05;
/// Lead times inside the alignment calibration, in seconds: the receive
/// start, then the burst. Register traffic between the two takes a few
/// milliseconds.
const ALIGN_RX_LEAD: f64 = 0.01;
const ALIGN_TX_LEAD: f64 = 0.04;
/// Lead time given to an aligned transmission, in seconds.
const TX_START_LEAD: f64 = 0.1;
const TIME_SOURCE_NONE: u32 = 3;
const TIME_CTRL_LATCH_PPS: u32 = 1 << 1;
const TIME_SYNC_LATCH: u32 = 1 << 2;
const TIME_CTRL_LATCH_SYNC: u32 = 1 << 2;
const TX_POLICY_NEXT_PACKET: u32 = 1 << 1;
const RX_MUX_INVERT_Q: u32 = 1 << 2;
const RX_MUX_INVERT_I: u32 = 1 << 3;

impl Device {
    /// Find the first attached B2xx, bring it up and return a handle.
    ///
    /// `fx3_fw` is the FX3 firmware image (Intel HEX or FX3 boot image)
    /// and `fpga_bin` the raw FPGA bitstream for the board model. The
    /// firmware is uploaded only if the device is still running its
    /// bootloader, and the bitstream only if it is not already loaded.
    /// Both files are sent as-is.
    ///
    /// On return the AD9361 is initialized and calibrated, both LOs are
    /// at their defaults (RX 800 MHz, TX 850 MHz), and the sample rate is
    /// [`DEFAULT_SAMPLE_RATE`]. This call blocks for several seconds.
    pub fn open_first(fx3_fw: &Path, fpga_bin: &Path) -> Result<Self, Error> {
        Self::open_first_with(fx3_fw, fpga_bin, &OpenOptions::default())
    }

    /// As [`open_first`](Self::open_first), with explicit options.
    pub fn open_first_with(
        fx3_fw: &Path,
        fpga_bin: &Path,
        options: &OpenOptions,
    ) -> Result<Self, Error> {
        let info = boot::find_device()?.ok_or(Error::DeviceNotFound)?;
        let info = if boot::needs_firmware(&info) {
            let firmware = std::fs::read(fx3_fw)?;
            boot::boot(&info, &firmware)?
        } else {
            info
        };
        let bitstream = std::fs::read(fpga_bin)?;
        Self::open_with(&info, &bitstream, options)
    }

    /// Bring up a device that is already running its firmware.
    pub fn open(info: &nusb::DeviceInfo, bitstream: &[u8]) -> Result<Self, Error> {
        Self::open_with(info, bitstream, &OpenOptions::default())
    }

    /// Bring up a device that is already running its firmware, with
    /// explicit options.
    pub fn open_with(
        info: &nusb::DeviceInfo,
        bitstream: &[u8],
        options: &OpenOptions,
    ) -> Result<Self, Error> {
        let usb = UsbDevice::open(info)?;

        let firmware_version = fpga::firmware_compat(&usb)?;
        if firmware_version.0 != fpga::FW_COMPAT_MAJOR {
            return Err(Error::Firmware(format!(
                "firmware compatibility {}.{} is not supported (expected major {})",
                firmware_version.0,
                firmware_version.1,
                fpga::FW_COMPAT_MAJOR
            )));
        }

        let identity = read_identity(
            &usb,
            Product::from_pid(info.vendor_id(), info.product_id()),
        )?;
        tracing::info!(
            "found {:?} rev {} serial {}",
            identity.product,
            identity.revision,
            identity.serial
        );

        fpga::load_bitstream(&usb, bitstream, false)?;
        fpga::reset_gpif(&usb)?;

        // Endpoints. Control packets are small; one USB packet each.
        let max_packet = if usb.is_superspeed() { 1024 } else { 512 };
        let if_data_out = usb.claim(transport::IFACE_DATA_OUT)?;
        let if_data_in = usb.claim(transport::IFACE_DATA_IN)?;
        let if_ctrl_out = usb.claim(transport::IFACE_CTRL_OUT)?;
        let if_ctrl_in = usb.claim(transport::IFACE_CTRL_IN)?;

        let mut bus = SettingsBus::new(
            BulkOut::new(&if_ctrl_out, transport::EP_CTRL_OUT, CTRL_DEPTH),
            BulkIn::new(&if_ctrl_in, transport::EP_CTRL_IN, max_packet, CTRL_DEPTH),
        );
        bus.flush();

        let mut data_in = BulkIn::new(
            &if_data_in,
            transport::EP_DATA_IN,
            DATA_IN_TRANSFER_LEN,
            if usb.is_superspeed() {
                DATA_IN_DEPTH_SS
            } else {
                DATA_IN_DEPTH_HS
            },
        );
        data_in.flush(Duration::from_millis(20));
        let data_out = BulkOut::new(&if_data_out, transport::EP_DATA_OUT, DATA_OUT_DEPTH);

        // FPGA signature and compatibility number.
        let compat = bus.peek64(fpga::SID_LOCAL, rb::TEST)?;
        if (compat >> 32) as u32 != fpga::FPGA_SIGNATURE {
            return Err(Error::Fpga(format!(
                "signature readback {:#010x}, expected {:#010x}",
                (compat >> 32) as u32,
                fpga::FPGA_SIGNATURE
            )));
        }
        let fpga_version = ((compat >> 16) as u16, compat as u16);
        let expected = if identity.product.is_mini() {
            fpga::FPGA_COMPAT_MINI
        } else {
            fpga::FPGA_COMPAT_B200
        };
        if fpga_version.0 != expected {
            return Err(Error::Fpga(format!(
                "bitstream compatibility {}.{} does not match this board (expected major {expected})",
                fpga_version.0, fpga_version.1
            )));
        }

        // Front-end mapping: on the B210 and early B200 revisions radio 1
        // is wired to RFIC chain 1 and the switch outputs are swapped. The
        // EEPROM identity decides unless the caller knows better.
        let swapped = match identity.product {
            Product::B210 => true,
            Product::B200 => identity.revision <= 4,
            _ => false,
        };
        let swapped = match options.frontend_wiring {
            FrontendWiring::Auto => swapped,
            FrontendWiring::Straight => false,
            // Single-channel mini boards only have chain 1 fitted.
            FrontendWiring::Crossed => !identity.product.is_mini(),
        };
        let fe1 = usize::from(swapped);

        let mut misc_word = if swapped { misc::SWAP_ATR } else { 0 };
        if !identity.product.is_mini() {
            misc_word |= band_select_bits(800e6, 850e6);
        }
        bus.poke32(fpga::SID_LOCAL, sr::CORE_MISC, misc_word)?;
        bus.poke32(fpga::SID_LOCAL, sr::CORE_SYNC, TIME_SOURCE_NONE)?;

        let status = bus.peek32(fpga::SID_LOCAL, rb::CORE_STATUS)?;
        let num_radios = (((status >> 8) & 0xFF) as usize).clamp(1, 2);

        let mut spi_cache = SpiCache::default();

        // Reference PLL: let the oscillator run free.
        if !identity.product.is_mini() {
            clock::program_reference_pll(&mut FpgaSpi::adf4001(&mut bus, &mut spi_cache), false)?;
        }

        // Pulse the RFIC reset line.
        bus.poke32(fpga::SID_LOCAL, sr::CORE_MISC, misc_word | misc::CODEC_ARST)?;
        bus.poke32(fpga::SID_LOCAL, sr::CORE_MISC, misc_word)?;

        let shared = Arc::new(Mutex::new(BusState {
            bus,
            spi_cache,
            tx_events: Vec::new(),
        }));

        let mut rfic = Ad9361::new(
            RficBus {
                shared: Arc::clone(&shared),
            },
            board_params(identity.product),
        );
        rfic.initialize()?;

        let inner = Inner {
            usb,
            identity,
            fpga_version,
            firmware_version,
            num_radios,
            fe1: std::sync::atomic::AtomicUsize::new(fe1),
            align_channels: options.align_channels,
            bus: shared,
            state: Mutex::new(State {
                rfic,
                misc_word,
                sample_rate: 0.0,
                tick_rate: 0.0,
                rate_ratio: 1,
                tx_packet: stream::TX_SAMPLES_PER_PACKET,
                rx_bandwidth: None,
                tx_bandwidth: None,
                rx_active: [false; 2],
                tx_enabled: [false; 2],
                rx_port: [RxPort::default(); 2],
                tx_seq: [0; 2],
                rx_running: false,
                clock_source: ClockSource::Internal,
                time_source: TimeSource::None,
                time_from_pps: false,
                time_aligned: false,
                rx_delay: None,
                rx_measured: None,
                skip_tx_calibration: false,
                loopback: false,
            }),
            data_in: Mutex::new(Some(data_in)),
            data_out: Arc::new(tokio::sync::Mutex::new(data_out)),
            _interfaces: vec![if_data_out, if_data_in, if_ctrl_out, if_ctrl_in],
        };

        for radio in 0..num_radios {
            inner.setup_radio(radio)?;
        }

        {
            let mut state = lock(&inner.state);
            for radio in 0..num_radios {
                inner.codec_loopback_test(&mut state, radio)?;
            }
            inner.apply_sample_rate(&mut state, DEFAULT_SAMPLE_RATE)?;
            if num_radios == 2 && options.frontend_wiring == FrontendWiring::Auto {
                // Measure the mapping instead of trusting the identity:
                // boards exist whose identity does not match it.
                let detected = inner.detect_chain_mapping(&mut state).unwrap_or_else(|e| {
                    tracing::warn!("channel mapping measurement failed: {e}");
                    None
                });
                match detected {
                    Some(measured) => {
                        if measured != fe1 {
                            tracing::warn!(
                                "channel mapping measured as {} but the board identity implies {}; \
                                 using the measurement",
                                if measured == 1 { "crossed" } else { "straight" },
                                if fe1 == 1 { "crossed" } else { "straight" },
                            );
                        }
                        inner.apply_chain_mapping(&mut state, measured)?;
                    }
                    None => tracing::warn!(
                        "channel mapping could not be measured; using the board identity"
                    ),
                }
            }
            inner.update_enables(&mut state)?;
        }

        Ok(Self {
            inner: Arc::new(inner),
        })
    }

    /// Board identity from the EEPROM.
    pub fn identity(&self) -> &Identity {
        &self.inner.identity
    }

    /// The front-end wiring in effect: as given in the options, or as
    /// measured (or taken from the board identity) when the option was
    /// [`FrontendWiring::Auto`].
    pub fn frontend_wiring(&self) -> FrontendWiring {
        if self.inner.fe1.load(Ordering::Relaxed) == 1 {
            FrontendWiring::Crossed
        } else {
            FrontendWiring::Straight
        }
    }

    /// Number of RF channels on this board (1 or 2).
    pub fn num_channels(&self) -> usize {
        self.inner.num_radios
    }

    /// FPGA compatibility number `(major, minor)` read after load.
    pub fn fpga_version(&self) -> (u16, u16) {
        self.inner.fpga_version
    }

    /// FX3 firmware compatibility number `(major, minor)`.
    pub fn firmware_version(&self) -> (u8, u8) {
        self.inner.firmware_version
    }

    /// State of the FX3 firmware's FPGA state machine.
    pub fn fx3_state(&self) -> Result<fpga::Fx3State, Error> {
        fpga::fx3_state(&self.inner.usb)
    }

    /// True when the link negotiated SuperSpeed.
    pub fn is_superspeed(&self) -> bool {
        self.inner.usb.is_superspeed()
    }

    /// Tune the receive LO. The LO is shared by both channels. Returns an
    /// error if the synthesizer does not lock.
    pub fn set_rx_frequency(&self, ch: Channel, hz: f64) -> Result<(), Error> {
        self.inner.radio(ch)?;
        self.inner.tune(Direction::Rx, hz)
    }

    /// Tune the transmit LO. The LO is shared by both channels. Returns
    /// an error if the synthesizer does not lock.
    pub fn set_tx_frequency(&self, ch: Channel, hz: f64) -> Result<(), Error> {
        self.inner.radio(ch)?;
        self.inner.tune(Direction::Tx, hz)
    }

    /// Receive LO frequency actually programmed, in Hz.
    pub fn rx_frequency(&self) -> f64 {
        lock(&self.inner.state).rfic.frequency(Direction::Rx)
    }

    /// Transmit LO frequency actually programmed, in Hz.
    pub fn tx_frequency(&self) -> f64 {
        lock(&self.inner.state).rfic.frequency(Direction::Tx)
    }

    /// Set the complex sample rate for both directions and all channels:
    /// 2 kS/s to 61.44 MS/s (30.72 MS/s with two channels active in one
    /// direction). Re-tunes the baseband PLL, reloads the digital filters
    /// and repeats the RFIC calibrations; the analog bandwidth is reset to
    /// the last value set, or to the sample-clock rate if none was set.
    /// Not allowed while a receive stream is running.
    ///
    /// From 220 kS/s upwards the sample clock runs at the sample rate.
    /// Below, the sample clock runs at a multiple of four times the
    /// sample rate (1 MHz or a little more) and the FPGA decimates and
    /// interpolates by that ratio, see
    /// [`ticks_per_sample`](Self::ticks_per_sample). In that mode:
    ///
    /// - device times and timestamps still count sample-clock ticks, so
    ///   consecutive samples are `ticks_per_sample` ticks apart;
    /// - a receive stream started at a set time delivers its first sample
    ///   a few samples after that time (a fixed filter start-up delay for
    ///   each rate; the buffer's timestamp is the one to rely on);
    /// - two channels sample at the same instants, to within one tick;
    ///   the whole-sample alignment correction used at higher rates is
    ///   not needed and not applied;
    /// - packets are shortened so each spans about 50 ms.
    pub fn set_sample_rate(&self, sps: f64) -> Result<(), Error> {
        let mut state = lock(&self.inner.state);
        if state.rx_running {
            return Err(Error::Busy("sample rate change while receiving"));
        }
        self.inner.apply_sample_rate(&mut state, sps)
    }

    /// Current sample rate in Hz.
    pub fn sample_rate(&self) -> f64 {
        lock(&self.inner.state).sample_rate
    }

    /// Rate of the sample clock in Hz: the unit of every device time and
    /// timestamp. Equal to the sample rate from 220 kS/s upwards and a
    /// whole multiple of it below ([`ticks_per_sample`](Self::ticks_per_sample)).
    pub fn tick_rate(&self) -> f64 {
        lock(&self.inner.state).tick_rate
    }

    /// Sample-clock ticks per sample: 1 from 220 kS/s upwards. Below,
    /// the FPGA converts between the sample rate and a faster sample
    /// clock, and consecutive samples are this many ticks apart.
    pub fn ticks_per_sample(&self) -> u32 {
        lock(&self.inner.state).rate_ratio
    }

    /// Set the receive analog filter bandwidth (two-sided RF bandwidth,
    /// 200 kHz to 56 MHz, limited to the sample-clock rate). Shared by
    /// both channels. Below 220 kS/s the FPGA's decimating filters, not
    /// this one, set the bandwidth seen in the samples.
    pub fn set_rx_bandwidth(&self, ch: Channel, hz: f64) -> Result<(), Error> {
        self.inner.radio(ch)?;
        check_range(hz, rfic::MIN_BW, rfic::MAX_BW, "bandwidth out of range")?;
        let mut state = lock(&self.inner.state);
        state.rfic.set_bw_filter(Direction::Rx, hz)?;
        state.rx_bandwidth = Some(hz);
        Ok(())
    }

    /// Set the transmit analog filter bandwidth (two-sided RF bandwidth,
    /// 200 kHz to 56 MHz, limited to the sample-clock rate). Shared by
    /// both channels.
    pub fn set_tx_bandwidth(&self, ch: Channel, hz: f64) -> Result<(), Error> {
        self.inner.radio(ch)?;
        check_range(hz, rfic::MIN_BW, rfic::MAX_BW, "bandwidth out of range")?;
        let mut state = lock(&self.inner.state);
        state.rfic.set_bw_filter(Direction::Tx, hz)?;
        state.tx_bandwidth = Some(hz);
        Ok(())
    }

    /// Set the receive gain of one channel in dB (0 to 76, 1 dB steps),
    /// in manual gain control mode.
    pub fn set_rx_gain(&self, ch: Channel, db: f64) -> Result<(), Error> {
        let radio = self.inner.radio(ch)?;
        check_range(db, 0.0, rfic::MAX_RX_GAIN, "RX gain out of range")?;
        let chain = self.inner.chain_of(radio);
        lock(&self.inner.state)
            .rfic
            .set_gain(Direction::Rx, chain, db)?;
        Ok(())
    }

    /// Set the transmit gain of one channel in dB (0 to 89.75, 0.25 dB
    /// steps). The gain is realised as attenuation from full output:
    /// 89.75 dB is no attenuation.
    pub fn set_tx_gain(&self, ch: Channel, db: f64) -> Result<(), Error> {
        let radio = self.inner.radio(ch)?;
        check_range(db, 0.0, rfic::MAX_TX_GAIN, "TX gain out of range")?;
        let chain = self.inner.chain_of(radio);
        lock(&self.inner.state)
            .rfic
            .set_gain(Direction::Tx, chain, db)?;
        Ok(())
    }

    /// Select manual or automatic gain control for one channel's receiver.
    /// Under automatic control the gain set with
    /// [`set_rx_gain`](Self::set_rx_gain) is not used until the channel is
    /// returned to manual.
    pub fn set_rx_gain_mode(&self, ch: Channel, mode: rfic::gain::GainMode) -> Result<(), Error> {
        let radio = self.inner.radio(ch)?;
        let chain = self.inner.chain_of(radio);
        lock(&self.inner.state).rfic.set_gain_mode(chain, mode)
    }

    /// The receive gain a channel is using right now, in dB, as reported
    /// by the RFIC. Under automatic gain control this follows the signal.
    /// Only meaningful while the channel is receiving.
    pub fn rx_gain_now(&self, ch: Channel) -> Result<f64, Error> {
        let radio = self.inner.radio(ch)?;
        let chain = self.inner.chain_of(radio);
        Ok(f64::from(lock(&self.inner.state).rfic.rx_gain_index_now(chain)?))
    }

    /// Select the RF port a channel receives on.
    pub fn set_rx_port(&self, ch: Channel, port: RxPort) -> Result<(), Error> {
        let radio = self.inner.radio(ch)?;
        let mut state = lock(&self.inner.state);
        state.rx_port[radio] = port;
        self.inner.update_switches(&state)
    }

    /// Select the reference clock source.
    pub fn set_clock_source(&self, source: ClockSource) -> Result<(), Error> {
        let mut state = lock(&self.inner.state);
        let external = source == ClockSource::External;
        if self.inner.identity.product.is_mini() {
            // The reference-select bit switches to the external input.
            state.misc_word = (state.misc_word & !misc::REF_SEL)
                | if external { misc::REF_SEL } else { 0 };
            lock(&self.inner.bus)
                .bus
                .poke32(fpga::SID_LOCAL, sr::CORE_MISC, state.misc_word)?;
        } else {
            state.misc_word &= !misc::REF_SEL;
            let mut guard = lock(&self.inner.bus);
            let bs = &mut *guard;
            bs.bus
                .poke32(fpga::SID_LOCAL, sr::CORE_MISC, state.misc_word)?;
            clock::program_reference_pll(
                &mut FpgaSpi::adf4001(&mut bs.bus, &mut bs.spi_cache),
                external,
            )?;
        }
        state.clock_source = source;
        Ok(())
    }

    /// Current value of the device time counter, in sample-clock ticks.
    /// This is the time base of [`RxBuffer::timestamp`]; comparing the
    /// two tells whether a buffer was sampled before or after a
    /// configuration change.
    pub fn time_now(&self) -> Result<u64, Error> {
        lock(&self.inner.bus)
            .bus
            .peek64(fpga::SID_RADIO0, rb::TIME_NOW)
    }

    /// Enable or disable the RFIC's digital loopback: transmit samples
    /// are returned on the receive port of the same channel inside the
    /// chip, bypassing the RF path. Meant for checking the sample
    /// interface and its timing.
    pub fn set_digital_loopback(&self, enabled: bool) -> Result<(), Error> {
        let mut state = lock(&self.inner.state);
        state.rfic.set_data_port_loopback(enabled)?;
        state.loopback = enabled;
        Ok(())
    }

    /// Result of the last sample-alignment calibration, if one is in
    /// effect: for each channel (A, B), the loopback delay measured in
    /// samples and the delay the driver adds to that channel's receive
    /// stream to compensate.
    ///
    /// When the board enters two-channel mode, each receive channel comes
    /// up with one of two sample timings, one sample apart, independently
    /// of the other. The driver measures which by sending a short
    /// pseudo-random burst through the RFIC's digital loopback (with the
    /// RF amplifiers off and transmit attenuation at maximum) when a
    /// two-channel receive stream starts, and delays the early channel by
    /// one sample. The result stays valid until two-channel mode is left.
    /// Always `None` below 220 kS/s, where the ambiguity is a fraction of
    /// a sample and no correction is applied.
    pub fn rx_alignment(&self) -> Option<[(usize, u8); 2]> {
        let state = lock(&self.inner.state);
        match (state.rx_measured, state.rx_delay) {
            (Some(m), Some(d)) => Some([(m[0], d[0]), (m[1], d[1])]),
            _ => None,
        }
    }

    /// Set the time counters of all channels to zero on one common clock
    /// edge. Timestamps and timed commands count from this moment. Not
    /// allowed while a receive stream is running.
    ///
    /// Apart from this call the device time runs on from when the device
    /// was opened. It slips by a few milliseconds when the board changes
    /// between one- and two-channel operation, so a time read before such
    /// a change should be read again for precise scheduling.
    pub fn reset_time(&self) -> Result<(), Error> {
        let mut state = lock(&self.inner.state);
        if state.rx_running {
            return Err(Error::Busy("time reset while receiving"));
        }
        // A timed burst in flight was stamped against the current count.
        let _out = self
            .inner
            .data_out
            .try_lock()
            .map_err(|_| Error::Busy("time reset while transmitting"))?;
        self.inner.load_time(&mut state, 0)
    }

    /// Select the pulse-per-second source the time counters can be set
    /// against. This only routes the pulse; use
    /// [`set_time_at_next_pps`](Self::set_time_at_next_pps) to set the
    /// time from it.
    pub fn set_time_source(&self, source: TimeSource) -> Result<(), Error> {
        let mut state = lock(&self.inner.state);
        lock(&self.inner.bus)
            .bus
            .poke32(fpga::SID_LOCAL, sr::CORE_SYNC, source.select())?;
        state.time_source = source;
        if source == TimeSource::None {
            state.time_from_pps = false;
        }
        Ok(())
    }

    /// The selected pulse-per-second source.
    pub fn time_source(&self) -> TimeSource {
        lock(&self.inner.state).time_source
    }

    /// Device time latched at the most recent pulse of the selected
    /// source, in sample-clock ticks. Does not change while no pulses
    /// arrive.
    pub fn time_last_pps(&self) -> Result<u64, Error> {
        self.inner.last_pps()
    }

    /// Wait up to `timeout` for a pulse from the selected source. Returns
    /// whether one arrived.
    pub fn wait_for_pps(&self, timeout: Duration) -> Result<bool, Error> {
        Ok(self.inner.wait_for_pps(timeout)?.is_some())
    }

    /// Set the device time to `ticks` (sample-clock ticks, see
    /// [`tick_rate`](Self::tick_rate)) at the next pulse of the selected
    /// source, on all channels, and wait for that pulse. A later change
    /// of sample rate changes the tick rate and ends the relation
    /// between device time and the pulses; set the time again after it. Two devices
    /// given the same pulse and the same value then share a time base.
    /// Returns `Err(Error::Timeout)` if no pulse arrives within a second
    /// and a half; the call takes up to three seconds otherwise. Not
    /// allowed while receiving or transmitting.
    ///
    /// Time set this way is kept pulse-exact across changes between one-
    /// and two-channel operation, at the cost of waiting for up to two
    /// pulses when such a change happens.
    pub fn set_time_at_next_pps(&self, ticks: u64) -> Result<(), Error> {
        let mut state = lock(&self.inner.state);
        if state.rx_running {
            return Err(Error::Busy("time change while receiving"));
        }
        let _out = self
            .inner
            .data_out
            .try_lock()
            .map_err(|_| Error::Busy("time change while transmitting"))?;
        if state.time_source == TimeSource::None {
            return Err(Error::InvalidArgument("no time source selected"));
        }
        // Arm just after an edge so the whole second is available.
        if self.inner.wait_for_pps(Duration::from_millis(1500))?.is_none() {
            return Err(Error::Timeout("PPS from the selected time source"));
        }
        self.inner.load_time_at_pps(&mut state, ticks)?;
        if self.inner.wait_for_pps(Duration::from_millis(1500))?.is_none() {
            // Load the time again without the pulse, intending to replace
            // the pulse-armed load. Whether the FPGA then ignores a pulse
            // that arrives later was not verified.
            let now = lock(&self.inner.bus).bus.peek64(fpga::SID_RADIO0, rb::TIME_NOW)?;
            self.inner.load_time(&mut state, now)?;
            return Err(Error::Timeout("PPS from the selected time source"));
        }
        Ok(())
    }

    /// True when the reference oscillator reports lock to its source.
    pub fn reference_locked(&self) -> Result<bool, Error> {
        let word = lock(&self.inner.bus)
            .bus
            .peek32(fpga::SID_LOCAL, rb::CORE_MISC)?;
        Ok(word & 1 == 1)
    }

    /// True when the RF synthesizer for `direction` reports lock.
    pub fn lo_locked(&self, direction: Direction) -> Result<bool, Error> {
        lock(&self.inner.state).rfic.rfpll_locked(direction)
    }

    /// True when the baseband PLL reports lock.
    pub fn bbpll_locked(&self) -> Result<bool, Error> {
        lock(&self.inner.state).rfic.bbpll_locked()
    }

    /// Read an AD9361 register.
    pub fn read_rfic_register(&self, addr: u16) -> Result<u8, Error> {
        if addr > rfic::spi::MAX_REGISTER {
            return Err(Error::InvalidArgument("RFIC register address out of range"));
        }
        lock(&self.inner.state).rfic.read(addr)
    }

    /// Read the synthesizer divider registers back and return the LO
    /// frequency they encode, in Hz.
    pub fn read_lo_frequency(&self, direction: Direction) -> Result<f64, Error> {
        lock(&self.inner.state).rfic.read_lo_frequency(direction)
    }

    /// Re-run the baseband DC, RF DC and receive quadrature calibrations
    /// at the current settings. Not allowed while receiving.
    pub fn calibrate(&self) -> Result<(), Error> {
        let mut state = lock(&self.inner.state);
        if state.rx_running {
            return Err(Error::Busy("calibration while receiving"));
        }
        // Calibrations run from the ALERT state with both receive chains
        // powered.
        state.rfic.in_alert(|rfic| {
            let rxfilt = rfic.regs.rxfilt;
            let result = (|| {
                rfic.write(0x003, rxfilt | 0xC0)?;
                rfic.calibrate_baseband_dc_offset()?;
                rfic.calibrate_rf_dc_offset()?;
                rfic.calibrate_rx_quadrature()?;
                rfic.set_dc_offset_tracking(true)?;
                rfic.set_iq_balance_tracking(true)
            })();
            let restored = rfic.write(0x003, rxfilt);
            result.and(restored)
        })
    }

    /// Enable or disable the transmit chain of a channel. Enabling runs
    /// the transmit quadrature calibration. [`transmit`](Self::transmit)
    /// enables the chain on first use; calling this beforehand keeps that
    /// delay out of the first burst. Changing the enabled chains briefly
    /// interrupts a running receive stream.
    pub fn set_tx_enabled(&self, ch: Channel, enabled: bool) -> Result<(), Error> {
        let radio = self.inner.radio(ch)?;
        let mut state = lock(&self.inner.state);
        self.inner.set_tx_enabled(&mut state, radio, enabled)
    }

    /// Enable the transmit chains of exactly the given channels and
    /// disable the others, in one step.
    ///
    /// The hardware cannot run two channels in one direction with only
    /// one in the other, so with two receivers running the transmit
    /// chains can only be switched together; this call does that where
    /// [`set_tx_enabled`](Self::set_tx_enabled), one channel at a time,
    /// cannot.
    pub fn set_tx_channels(&self, channels: &[Channel]) -> Result<(), Error> {
        let mut tx = [false; 2];
        for ch in channels {
            tx[self.inner.radio(*ch)?] = true;
        }
        let mut state = lock(&self.inner.state);
        self.inner.set_tx_set(&mut state, tx)
    }

    /// Start continuous reception on the given channels.
    ///
    /// Returns a stream handle delivering buffers of `Complex<f32>`
    /// samples in arrival order, each tagged with its channel and
    /// timestamp. With two channels the streams start on the same sample
    /// clock tick. Only one receive stream can exist at a time; drop or
    /// [`stop`](RxStream::stop) it before starting another.
    ///
    /// Starting and stopping a stream changes the RFIC's active chains.
    /// The RFIC passes through its ALERT state to do so (and repeats the
    /// transmit quadrature calibration if a transmit chain is enabled),
    /// which interrupts a transmit burst in progress. Start reception
    /// before transmitting when both are used together.
    pub fn start_rx(&self, ch: &[Channel]) -> Result<RxStream, Error> {
        self.start_stream(ch, None, None)
    }

    /// Start continuous reception at a given device time (sample-clock
    /// ticks, the time base of [`time_now`](Self::time_now)). The first
    /// sample delivered on each channel is the one taken at `at` (below
    /// 220 kS/s, a few samples after it; see
    /// [`set_sample_rate`](Self::set_sample_rate)). `at` is in
    /// sample-clock ticks, see [`tick_rate`](Self::tick_rate).
    ///
    /// The time must still be at least 5 ms ahead when the command is
    /// issued, which is after the receive chains have been enabled and,
    /// on a first two-channel start, after the alignment calibration:
    /// allow a few hundred milliseconds. If the time was set at a pulse
    /// ([`set_time_at_next_pps`](Self::set_time_at_next_pps)) and this
    /// start changes between one- and two-channel operation, allow three
    /// seconds more, or read [`time_now`](Self::time_now) after a first
    /// start in the intended mode. If it is not, `Err(Error::Late)`
    /// is returned and nothing is started. Should the command still miss
    /// its time, the stream yields `Err(Error::Late)` about a second
    /// after `at` and ends.
    pub fn start_rx_at(&self, ch: &[Channel], at: u64) -> Result<RxStream, Error> {
        self.start_stream(ch, Some(at), None)
    }

    /// Receive exactly `samples` samples per channel and stop: at device
    /// time `at`, or as soon as possible when `at` is `None`. The returned
    /// stream delivers the samples and then ends (`Error::StreamClosed`).
    /// If samples are lost during the capture it reports
    /// `Err(Error::Overflow)` and ends early.
    ///
    /// With two channels and a one-sample alignment correction in effect,
    /// the corrected channel's capture is shifted by that sample: it
    /// starts with one zero and its last sample is not delivered.
    pub fn capture(
        &self,
        ch: &[Channel],
        samples: u64,
        at: Option<u64>,
    ) -> Result<RxStream, Error> {
        if samples == 0 || samples > MAX_CAPTURE_SAMPLES {
            return Err(Error::InvalidArgument(
                "capture length must be between 1 and 268435455 samples",
            ));
        }
        self.start_stream(ch, at, Some(samples))
    }

    fn start_stream(
        &self,
        ch: &[Channel],
        at: Option<u64>,
        count: Option<u64>,
    ) -> Result<RxStream, Error> {
        let inner = &self.inner;
        if ch.is_empty() {
            return Err(Error::InvalidArgument("no channels given"));
        }
        let mut radios = [false; 2];
        for c in ch {
            radios[inner.radio(*c)?] = true;
        }

        let mut state = lock(&inner.state);
        if state.rx_running {
            return Err(Error::Busy("a receive stream is already running"));
        }
        let rx_count = radios.iter().filter(|r| **r).count();
        let tx_count = state.tx_enabled.iter().filter(|t| **t).count();
        if rx_count + tx_count == 3 {
            return Err(Error::InvalidArgument(
                "two channels in one direction with one in the other is not supported",
            ));
        }
        clock::validate_sample_rate(state.sample_rate, rx_count.max(tx_count))?;

        let mut data_in = lock(&inner.data_in)
            .take()
            .ok_or(Error::Busy("receive endpoint in use"))?;

        state.rx_active = radios;
        let started = (|| {
            inner.update_enables(&mut state)?;
            data_in.flush(Duration::from_millis(5));
            inner.ensure_time_aligned(&mut state)?;
            if rx_count == 2 && inner.align_channels && state.rx_delay.is_none() && state.rate_ratio == 1 {
                // One retry: a calibration burst can be spoiled by a
                // momentary stall on the host.
                let tx_before = state.tx_enabled;
                let mut calibrated = inner.calibrate_alignment(&mut state, &mut data_in);
                if let Err(e) = &calibrated {
                    tracing::warn!("sample alignment calibration failed ({e}); retrying");
                    calibrated = inner.calibrate_alignment(&mut state, &mut data_in);
                }
                // Whatever happened inside, leave the transmit chains as
                // the caller had them.
                let restored = inner.set_tx_set(&mut state, tx_before);
                calibrated?;
                restored?;
            }
            let command = match count {
                Some(n) => StreamCommand::NumSamplesAndDone(n as u32),
                None => StreamCommand::StartContinuous,
            };
            // Receive transfers are pending before the stream starts.
            data_in.fill();
            // The receive path starts a fixed number of ticks after the
            // commanded time; command it early by that much so the first
            // sample is the one taken at the time the caller asked for.
            // (With FPGA rate conversion the decimating filters add a
            // start-up delay of their own, which is left visible in the
            // first timestamp.)
            let latency = if state.rate_ratio == 1 { RX_START_LATENCY } else { 0 };
            let commanded = at.map(|t| t.saturating_sub(latency));
            let mut wait = RX_START_LEAD;
            if let Some(t) = commanded {
                // The device does not report a command that arrives after
                // its time; it simply never starts. Refuse times too close
                // to reach it.
                let now = lock(&inner.bus).bus.peek64(fpga::SID_RADIO0, rb::TIME_NOW)?;
                if t < now.saturating_add(clock::seconds_to_ticks(MIN_COMMAND_LEAD, state.tick_rate)) {
                    return Err(Error::Late);
                }
                wait = clock::ticks_to_seconds(t - now, state.tick_rate);
            }
            inner.issue_stream(&radios, state.tick_rate, command, commanded, RX_START_LEAD)?;
            // When the first packet must have arrived by, if the command
            // took effect.
            Ok(Instant::now() + Duration::from_secs_f64(wait) + FIRST_PACKET_GRACE)
        })();
        let first_deadline = match started {
            Ok(deadline) => deadline,
            Err(e) => {
                state.rx_active = [false; 2];
                let _ = inner.update_enables(&mut state);
                *lock(&inner.data_in) = Some(data_in);
                return Err(e);
            }
        };
        state.rx_running = true;
        let sample_rate = state.tick_rate;
        let delays = if rx_count == 2 && state.rate_ratio == 1 {
            state.rx_delay.unwrap_or([0; 2])
        } else {
            [0; 2]
        };
        drop(state);

        let (tx, rx) = mpsc::channel(RX_QUEUE_BUFFERS);
        let overflows = Arc::new(AtomicU64::new(0));
        let counters = Arc::new(RxCounters::default());
        let stop_flag = Arc::new(AtomicBool::new(false));

        let worker = RxWorker {
            inner: Arc::clone(inner),
            data_in,
            radios,
            sample_rate,
            tx,
            overflows: Arc::clone(&overflows),
            counters: Arc::clone(&counters),
            stop: Arc::clone(&stop_flag),
            seq: [SequenceTracker::default(); 2],
            gap_pending: false,
            late_starts: 0,
            delays,
            delay_lines: [stream::SampleDelay::default(); 2],
            remaining: count.map(|n| [n; 2]),
            caller_timed: at.is_some(),
            // Only bounded streams are watched for silence: a continuous
            // stream started "now" has nothing it could be late for.
            deadline: (at.is_some() || count.is_some()).then_some(first_deadline),
            started: false,
        };
        let handle = std::thread::Builder::new()
            .name("usrp-b2xx-rx".into())
            .spawn(move || worker.run())
            .map_err(Error::Io)?;

        let inner = Arc::clone(inner);
        let stop = Box::new(move || {
            stop_flag.store(true, Ordering::Release);
            if handle.join().is_err() {
                tracing::error!("receive thread panicked");
            }
            let mut state = lock(&inner.state);
            state.rx_running = false;
            state.rx_active = [false; 2];
            if let Err(e) = inner.update_enables(&mut state) {
                tracing::warn!("failed to idle receive chains: {e}");
            }
        });

        Ok(RxStream {
            rx,
            overflows,
            counters,
            stop: Some(stop),
        })
    }

    /// Transmit one burst of samples on a channel.
    ///
    /// Samples are full scale at ±1.0; larger values saturate. An empty
    /// slice is a no-op. The burst
    /// starts as soon as the first packet reaches the FPGA and the call
    /// returns after the device has reported the end of the burst. If the
    /// device ran out of samples at any point during the burst,
    /// `Err(Error::Underflow)` is returned (the burst was still sent, with
    /// a gap). If the device never reports the end of the burst,
    /// `Err(Error::Timeout)` is returned.
    ///
    /// Enabling the transmit chain reconfigures the RFIC's active chains,
    /// which briefly interrupts a running receive stream.
    ///
    /// The transmit chain of the channel is enabled on first use, which
    /// includes a calibration; see [`set_tx_enabled`](Self::set_tx_enabled).
    ///
    /// The returned future should be driven to completion: dropping it
    /// part-way leaves the burst without its end marker. Register traffic
    /// inside this call (chain enable, status polling) briefly blocks the
    /// executor thread it runs on.
    pub async fn transmit(&self, ch: Channel, iq: &[Complex<f32>]) -> Result<(), Error> {
        self.transmit_bursts(&[(ch, iq)], false).await.map(|_| ())
    }

    /// Begin a continuous transmission on one channel, or on two channels
    /// together. Returns a [`TxStream`] to feed with samples.
    ///
    /// The transmit chains of the given channels are enabled if they are
    /// not already, which includes a calibration and briefly interrupts a
    /// running receive stream. Waits for any burst in progress to finish.
    pub async fn start_tx(&self, ch: &[Channel]) -> Result<TxStream, Error> {
        let inner = &self.inner;
        if ch.is_empty() {
            return Err(Error::InvalidArgument("no channels given"));
        }
        let mut radios = Vec::with_capacity(ch.len());
        for c in ch {
            let radio = inner.radio(*c)?;
            if radios.contains(&radio) {
                return Err(Error::InvalidArgument("channel listed twice"));
            }
            radios.push(radio);
        }
        let out = Arc::clone(&inner.data_out).lock_owned().await;
        let (sample_rate, tick_rate, packet_samples) = {
            let mut state = lock(&inner.state);
            let mut tx = state.tx_enabled;
            for radio in &radios {
                tx[*radio] = true;
            }
            inner.set_tx_set(&mut state, tx)?;
            if radios.len() > 1 && !state.rx_running {
                inner.ensure_time_aligned(&mut state)?;
            }
            (state.sample_rate, state.tick_rate, state.tx_packet)
        };
        {
            // Status reports left by earlier bursts are not this stream's.
            let mut guard = lock(&inner.bus);
            let fresh = guard.bus.poll_tx_events(Duration::from_millis(1))?;
            guard.tx_events.extend(fresh);
            guard
                .tx_events
                .retain(|e| !radios.iter().any(|r| tx_data_sid(*r) == e.sid));
        }
        Ok(TxStream {
            inner: Arc::clone(inner),
            out,
            pending: vec![Vec::new(); radios.len()],
            closing: std::collections::VecDeque::new(),
            // Two channels start together at a time chosen when the first
            // packets are ready; one channel starts as soon as data arrives.
            start: (radios.len() > 1).then_some(0),
            radios,
            started: false,
            underflows: 0,
            sample_rate,
            tick_rate,
            packet_samples,
            sent: 0,
            finished: false,
        })
    }

    /// Transmit one burst on each of several channels, starting all of
    /// them on the same sample-clock tick.
    ///
    /// Each burst is stamped with a common start time a short interval in
    /// the future and the device holds every channel until that time, so
    /// the first samples of all bursts leave the converters together and
    /// stay sample-aligned for as long as the bursts last. Bursts may
    /// differ in length. Returns the start time in sample-clock ticks,
    /// in the same time base as [`RxBuffer::timestamp`] and
    /// [`time_now`](Self::time_now).
    ///
    /// Errors are as for [`transmit`](Self::transmit), plus
    /// `Err(Error::Late)` if the data did not reach the device before the
    /// start time.
    pub async fn transmit_aligned(
        &self,
        bursts: &[(Channel, &[Complex<f32>])],
    ) -> Result<u64, Error> {
        if bursts.is_empty() || bursts.iter().any(|(_, iq)| iq.is_empty()) {
            return Err(Error::InvalidArgument("empty burst in an aligned transmission"));
        }
        self.transmit_bursts(bursts, true)
            .await?
            .ok_or(Error::Protocol("no start time for aligned transmission"))
    }

    async fn transmit_bursts(
        &self,
        bursts: &[(Channel, &[Complex<f32>])],
        timed: bool,
    ) -> Result<Option<u64>, Error> {
        let inner = &self.inner;
        let mut radios: Vec<(usize, &[Complex<f32>])> = Vec::with_capacity(bursts.len());
        for (ch, iq) in bursts {
            let radio = inner.radio(*ch)?;
            if radios.iter().any(|(r, _)| *r == radio) {
                return Err(Error::InvalidArgument("channel listed twice"));
            }
            // Nothing to send; the device does not acknowledge a burst
            // that carries no samples.
            if !iq.is_empty() {
                radios.push((radio, iq));
            }
        }
        if radios.is_empty() {
            return Ok(None);
        }

        let mut codes = [0u32; 2];
        let start = {
            // The OUT endpoint is held until the bursts are acknowledged.
            // The chain enable, sequence numbering and status handling all
            // happen while holding it, so bursts from concurrent callers
            // reach the device whole and in order, a first-use enable
            // cannot disturb another caller's burst, and each caller sees
            // its own status reports.
            let mut out = inner.data_out.lock().await;

            let (sample_rate, tick_rate) = {
                let mut state = lock(&inner.state);
                // Enable every requested chain in one step: with two
                // receivers running, one transmitter at a time is not a
                // valid intermediate state.
                let mut tx = state.tx_enabled;
                for (radio, _) in &radios {
                    tx[*radio] = true;
                }
                inner.set_tx_set(&mut state, tx)?;
                if timed && !state.rx_running {
                    inner.ensure_time_aligned(&mut state)?;
                }
                (state.sample_rate, state.tick_rate)
            };

            // Discard status reports left over from earlier bursts on
            // these streams, including any still waiting on the endpoint.
            {
                let mut guard = lock(&inner.bus);
                let fresh = guard.bus.poll_tx_events(Duration::from_millis(1))?;
                guard.tx_events.extend(fresh);
                guard
                    .tx_events
                    .retain(|e| !radios.iter().any(|(r, _)| tx_data_sid(*r) == e.sid));
            }

            let mut queues: Vec<std::collections::VecDeque<Vec<u8>>> = {
                let mut state = lock(&inner.state);
                radios
                    .iter()
                    .map(|(radio, iq)| {
                        let mut seq = state.tx_seq[*radio];
                        let packets = stream::build_tx_burst(
                            tx_data_sid(*radio),
                            &mut seq,
                            iq,
                            stream::F32_TO_SC16,
                            timed.then_some(0),
                            Vec::new,
                        );
                        state.tx_seq[*radio] = seq;
                        packets.into()
                    })
                    .collect()
            };

            // The start time is chosen only now, with the packets built,
            // so that building a long burst does not use up the lead.
            let start = if timed {
                let now = lock(&inner.bus).bus.peek64(fpga::SID_RADIO0, rb::TIME_NOW)?;
                let at = now.saturating_add(clock::seconds_to_ticks(TX_START_LEAD, tick_rate));
                for queue in &mut queues {
                    if let Some(first) = queue.front_mut() {
                        stream::set_packet_time(first, at);
                    }
                }
                Some(at)
            } else {
                None
            };

            // Send the channels' packets in turn so every channel's
            // buffer in the device is fed at the same pace.
            let mut result = Ok(());
            'send: loop {
                let mut sent = false;
                for queue in &mut queues {
                    if let Some(packet) = queue.pop_front() {
                        sent = true;
                        result = out.submit(packet).await;
                        if result.is_err() {
                            break 'send;
                        }
                    }
                }
                if !sent {
                    break;
                }
            }
            let drained = out.drain().await;
            result.and(drained)?;

            // Wait for every end-of-burst report; collect error reports
            // on the way.
            let longest = radios.iter().map(|(_, iq)| iq.len()).max().unwrap_or(0);
            let burst_time = Duration::from_secs_f64(longest as f64 / sample_rate.max(1.0));
            let deadline = Instant::now() + burst_time + Duration::from_secs(1);
            loop {
                {
                    let mut guard = lock(&inner.bus);
                    let fresh = guard.bus.poll_tx_events(Duration::from_millis(2))?;
                    guard.tx_events.extend(fresh);
                    guard.tx_events.retain(|e| {
                        match radios.iter().find(|(r, _)| tx_data_sid(*r) == e.sid) {
                            Some((radio, _)) => {
                                codes[*radio] |= e.code;
                                false
                            }
                            None => true,
                        }
                    });
                }
                if radios
                    .iter()
                    .all(|(r, _)| codes[*r] & stream::TX_EVENT_BURST_ACK != 0)
                {
                    break;
                }
                if Instant::now() >= deadline {
                    let code = codes[0] | codes[1];
                    if code & stream::TX_EVENT_TIME_ERROR != 0 {
                        return Err(Error::Late);
                    }
                    if code & (stream::TX_EVENT_UNDERFLOW | stream::TX_EVENT_UNDERFLOW_IN_PACKET)
                        != 0
                    {
                        return Err(Error::Underflow);
                    }
                    return Err(Error::Timeout("transmit end-of-burst report"));
                }
                tokio::task::yield_now().await;
            }
            start
        };

        let code = codes[0] | codes[1];
        if code & stream::TX_EVENT_TIME_ERROR != 0 {
            return Err(Error::Late);
        }
        if code & (stream::TX_EVENT_UNDERFLOW | stream::TX_EVENT_UNDERFLOW_IN_PACKET) != 0 {
            return Err(Error::Underflow);
        }
        if code & (stream::TX_EVENT_SEQ_ERROR | stream::TX_EVENT_SEQ_ERROR_IN_BURST) != 0 {
            return Err(Error::Protocol("transmit packet sequence error"));
        }
        Ok(start)
    }
}

/// A running continuous transmission on one or two channels.
///
/// Created by [`Device::start_tx`]. Samples are supplied in pieces with
/// [`send`](Self::send) and are transmitted back to back: the transmitter
/// keeps running between calls as long as samples keep arriving in time.
/// [`finish`](Self::finish) ends the transmission cleanly.
///
/// With two channels, the first samples of both leave on the same
/// sample-clock tick and stay aligned unless an underflow occurs.
///
/// While a `TxStream` exists it has the transmit path to itself: bursts
/// sent with [`Device::transmit`] wait for it to finish, and starting a
/// two-channel receive (which calibrates through the transmit path) or
/// resetting the device time is refused. Start reception first.
pub struct TxStream {
    inner: Arc<Inner>,
    out: tokio::sync::OwnedMutexGuard<BulkOut>,
    radios: Vec<usize>,
    /// Samples accepted but not yet sent, per channel. At least one
    /// sample is always kept back so the final packet can carry data.
    pending: Vec<Vec<Complex<f32>>>,
    /// End-of-burst packets built by `finish` and not yet submitted.
    closing: std::collections::VecDeque<Vec<u8>>,
    /// Start time for the first packet of a two-channel stream.
    start: Option<u64>,
    started: bool,
    underflows: u64,
    sample_rate: f64,
    tick_rate: f64,
    /// Samples per packet: the largest packet, or less at low rates so
    /// that samples are not held back for long.
    packet_samples: usize,
    sent: u64,
    finished: bool,
}

impl TxStream {
    /// Start time of the transmission in sample-clock ticks, if it was
    /// started at a set time (two-channel streams are).
    pub fn start_time(&self) -> Option<u64> {
        if self.started { self.start } else { None }
    }

    /// Number of underflow reports received from the device so far.
    pub fn underflow_count(&self) -> u64 {
        self.underflows
    }

    /// Queue samples for transmission: one slice per channel, in the
    /// order the channels were given to [`Device::start_tx`], all of the
    /// same length. Full scale is ±1.0.
    ///
    /// Returns once the samples have been handed to the device or kept
    /// for the next packet; it waits while the device's buffer is full,
    /// which paces the caller to the sample rate. If the device reports
    /// that it ran out of samples since the last call,
    /// `Err(Error::Underflow)` is returned: the samples of this call were
    /// still accepted and the stream continues, but there was a gap on
    /// air and, with two channels, the channels may no longer be aligned.
    /// `Err(Error::Late)` means the timed start of a two-channel stream
    /// reached the device after its time, and `Err(Error::Protocol)` that
    /// the device saw packets out of order; in both cases end the stream.
    pub async fn send(&mut self, iq: &[&[Complex<f32>]]) -> Result<(), Error> {
        if iq.len() != self.radios.len() {
            return Err(Error::InvalidArgument("one sample slice per channel is required"));
        }
        if iq.iter().any(|x| x.len() != iq[0].len()) {
            return Err(Error::InvalidArgument("channels must be given equal sample counts"));
        }
        for (pending, x) in self.pending.iter_mut().zip(iq) {
            pending.extend_from_slice(x);
        }
        self.emit(false).await?;
        self.poll_status()
    }

    /// Send everything queued so far except the one sample that is always
    /// kept back, without waiting for a packet to fill.
    pub async fn flush(&mut self) -> Result<(), Error> {
        self.emit(true).await?;
        self.poll_status()
    }

    /// End the transmission: send what is queued, mark the end of the
    /// burst, and wait for the device to confirm it has played out.
    /// Returns `Err(Error::Underflow)` if an underflow was reported since
    /// the last call.
    pub async fn finish(mut self) -> Result<(), Error> {
        if !self.started && self.pending.iter().all(Vec::is_empty) {
            // Nothing was ever sent.
            self.finished = true;
            return Ok(());
        }
        self.emit(true).await?;
        // The final packet of each channel carries the kept-back sample
        // and the end-of-burst mark. If nothing has gone out yet these
        // are also the first packets and carry the start time.
        self.choose_start()?;
        for i in 0..self.radios.len() {
            let tail = std::mem::take(&mut self.pending[i]);
            let packet = self.packet(i, &tail, true);
            self.closing.push_back(packet);
        }
        self.started = true;
        // The closing packets stay in `closing` until submitted, so that
        // `Drop` can still send them if this call is abandoned here.
        while let Some(packet) = self.closing.front().cloned() {
            self.out.submit(packet).await?;
            self.closing.pop_front();
        }
        // From here the burst is closed; `Drop` has nothing left to do.
        self.finished = true;
        self.out.drain().await?;

        let remaining = Duration::from_secs_f64(
            // What can still be waiting to play: the queued transfers
            // and the device's own buffers.
            (self.packet_samples as f64 * DATA_OUT_DEPTH as f64 + DEVICE_TX_BUFFER_SAMPLES)
                / self.sample_rate.max(1.0),
        );
        let deadline = Instant::now() + remaining + Duration::from_secs(1);
        let mut acked = vec![false; self.radios.len()];
        let mut fault = 0u32;
        loop {
            {
                let mut guard = lock(&self.inner.bus);
                let fresh = guard.bus.poll_tx_events(Duration::from_millis(2))?;
                guard.tx_events.extend(fresh);
                let radios = &self.radios;
                guard.tx_events.retain(|e| {
                    match radios.iter().position(|r| tx_data_sid(*r) == e.sid) {
                        Some(i) => {
                            fault |= e.code;
                            if e.code & stream::TX_EVENT_BURST_ACK != 0 {
                                acked[i] = true;
                            }
                            false
                        }
                        None => true,
                    }
                });
            }
            if acked.iter().all(|a| *a) {
                break;
            }
            if Instant::now() >= deadline {
                // A fault already reported explains the missing
                // acknowledgement better than a timeout does.
                self.classify(fault)?;
                return Err(Error::Timeout("transmit end-of-burst report"));
            }
            tokio::task::yield_now().await;
        }
        self.classify(fault)
    }

    /// Turn collected status bits into a result, in one fixed order of
    /// precedence, counting underflows.
    fn classify(&mut self, code: u32) -> Result<(), Error> {
        let underflow = code & (stream::TX_EVENT_UNDERFLOW | stream::TX_EVENT_UNDERFLOW_IN_PACKET) != 0;
        if underflow {
            self.underflows += 1;
        }
        if code & stream::TX_EVENT_TIME_ERROR != 0 {
            return Err(Error::Late);
        }
        if underflow {
            return Err(Error::Underflow);
        }
        if code & (stream::TX_EVENT_SEQ_ERROR | stream::TX_EVENT_SEQ_ERROR_IN_BURST) != 0 {
            return Err(Error::Protocol("transmit packet sequence error"));
        }
        Ok(())
    }

    /// Before the first packets of a two-channel stream go out, choose
    /// their common start time.
    fn choose_start(&mut self) -> Result<(), Error> {
        if self.started {
            return Ok(());
        }
        if let Some(start) = &mut self.start {
            let now = lock(&self.inner.bus)
                .bus
                .peek64(fpga::SID_RADIO0, rb::TIME_NOW)?;
            *start = now.saturating_add(clock::seconds_to_ticks(TX_START_LEAD, self.tick_rate));
        }
        Ok(())
    }

    /// Build the next packet of channel `i` from `samples`.
    fn packet(&mut self, i: usize, samples: &[Complex<f32>], eob: bool) -> Vec<u8> {
        let radio = self.radios[i];
        let mut state = lock(&self.inner.state);
        let seq = state.tx_seq[radio];
        state.tx_seq[radio] = (seq + 1) & 0xFFF;
        // Only the very first packet of each channel carries the time.
        let time = if self.started { None } else { self.start };
        stream::build_tx_packet(tx_data_sid(radio), seq, samples, stream::F32_TO_SC16, time, eob)
    }

    /// Send queued samples as packets, in turn across the channels. Full
    /// packets only unless `all` is set; one sample per channel always
    /// stays queued.
    async fn emit(&mut self, all: bool) -> Result<(), Error> {
        loop {
            let available = self.pending[0].len().saturating_sub(1);
            let header = if !self.started && self.start.is_some() {
                stream::HEADER_LEN_WITH_TIME
            } else {
                stream::HEADER_LEN
            };
            let n = stream::tx_packet_samples(available.min(self.packet_samples), header);
            if n == 0 || (!all && available < self.packet_samples) {
                return Ok(());
            }
            self.choose_start()?;
            let mut packets = Vec::with_capacity(self.radios.len());
            for i in 0..self.radios.len() {
                let chunk: Vec<Complex<f32>> = self.pending[i].drain(..n).collect();
                packets.push(self.packet(i, &chunk, false));
            }
            self.started = true;
            self.sent += n as u64;
            for packet in packets {
                self.out.submit(packet).await?;
            }
        }
    }

    /// Collect status reports for this stream's channels without waiting.
    fn poll_status(&mut self) -> Result<(), Error> {
        let mut code = 0u32;
        {
            let mut guard = lock(&self.inner.bus);
            let fresh = guard.bus.poll_tx_events(Duration::ZERO)?;
            guard.tx_events.extend(fresh);
            let radios = &self.radios;
            guard.tx_events.retain(|e| {
                if radios.iter().any(|r| tx_data_sid(*r) == e.sid) {
                    code |= e.code;
                    false
                } else {
                    true
                }
            });
        }
        self.classify(code)
    }
}

impl Drop for TxStream {
    fn drop(&mut self) {
        if self.finished || !self.started {
            return;
        }
        // Dropped without `finish`: close the burst so the transmitter
        // does not sit waiting for more. One sample per channel is always
        // queued, so the closing packets carry data.
        // An abandoned `finish` leaves its closing packets behind.
        while let Some(packet) = self.closing.pop_front() {
            if transport::block_on_timeout(self.out.submit(packet), Duration::from_secs(1)).is_none() {
                return;
            }
        }
        for i in 0..self.radios.len() {
            let tail = std::mem::take(&mut self.pending[i]);
            // More than one packet's worth is only left over after a
            // failed or cancelled send; the excess is not transmitted.
            if tail.is_empty() {
                // Its closing packet was built by `finish`.
                continue;
            }
            let n = stream::tx_packet_samples(tail.len().min(self.packet_samples), stream::HEADER_LEN).max(1);
            let packet = self.packet(i, &tail[..n], true);
            if transport::block_on_timeout(self.out.submit(packet), Duration::from_secs(1)).is_none() {
                break;
            }
        }
        let _ = transport::block_on_timeout(self.out.drain(), Duration::from_secs(1));
    }
}

fn check_range(value: f64, lo: f64, hi: f64, what: &'static str) -> Result<(), Error> {
    if value.is_finite() && (lo..=hi).contains(&value) {
        Ok(())
    } else {
        Err(Error::InvalidArgument(what))
    }
}

impl Inner {
    /// Radio index for a channel, checked against the board.
    fn radio(&self, ch: Channel) -> Result<usize, Error> {
        let radio = match ch {
            Channel::A => 0,
            Channel::B => 1,
        };
        if radio >= self.num_radios {
            return Err(Error::InvalidArgument("channel not present on this board"));
        }
        Ok(radio)
    }

    /// RFIC chain wired to a radio.
    fn chain_of(&self, radio: usize) -> Chain {
        if radio == self.fe1.load(Ordering::Relaxed) {
            Chain::One
        } else {
            Chain::Two
        }
    }

    fn poke_radio(&self, radio: usize, register: u32, value: u32) -> Result<(), Error> {
        lock(&self.bus).bus.poke32(radio_sid(radio), register, value)
    }

    /// One-time configuration of a radio's FPGA blocks.
    fn setup_radio(&self, radio: usize) -> Result<(), Error> {
        let sid = radio_sid(radio);
        let mut guard = lock(&self.bus);
        let bus = &mut guard.bus;

        bus.loopback_test(sid)?;

        // Antenna switches follow stream activity automatically.
        for (reg, value) in [
            (sr::ATR_IDLE, atr::STATE_OFF),
            (sr::ATR_RX, atr::STATE_OFF),
            (sr::ATR_TX, atr::STATE_OFF),
            (sr::ATR_FDX, atr::STATE_OFF),
            (sr::ATR_DDR, 0),
            (sr::ATR_DISABLE, 0),
        ] {
            bus.poke32(sid, reg, value)?;
        }

        // Receive: sc16 wire format, fixed packet size, unity rate stage.
        // The second radio's sample port has both components inverted.
        let mux = if radio == 1 {
            RX_MUX_INVERT_I | RX_MUX_INVERT_Q
        } else {
            0
        };
        bus.poke32(sid, sr::RX_CMD, stream::stream_command_word(StreamCommand::StopContinuous, true))?;
        bus.poke32(sid, sr::RX_TIME_HI, 0)?;
        bus.poke32(sid, sr::RX_TIME_LO, 0)?;
        bus.poke32(sid, sr::RX_FMT, 0)?;
        bus.poke32(sid, sr::RX_MAXLEN, stream::RX_SAMPLES_PER_PACKET as u32)?;
        bus.poke32(sid, sr::RX_SID, rx_data_sid(radio))?;
        bus.poke32(sid, sr::RX_DSP_MUX, mux)?;
        bus.poke32(sid, sr::RX_DSP_FREQ, 0)?;
        bus.poke32(sid, sr::RX_DSP_DECIM, clock::rate_stage_word(1, true))?;
        bus.poke32(sid, sr::RX_DSP_SCALE, clock::rate_stage_scale(1, true))?;

        // Transmit: no flow control, continue with the next packet after
        // an underflow, sc16 wire format, unity rate stage.
        bus.poke32(sid, sr::TX_FC_CYCLES, 0)?;
        bus.poke32(sid, sr::TX_FC_PACKETS, 0)?;
        bus.poke32(sid, sr::TX_ERROR_POLICY, TX_POLICY_NEXT_PACKET)?;
        bus.poke32(sid, sr::TX_FMT, 0)?;
        bus.poke32(sid, sr::TX_DSP_FREQ, 0)?;
        bus.poke32(sid, sr::TX_DSP_INTERP, clock::rate_stage_word(1, false))?;
        bus.poke32(sid, sr::TX_DSP_SCALE, clock::rate_stage_scale(1, false))?;
        Ok(())
    }

    /// Verify the sample interface between FPGA and RFIC using the RFIC's
    /// digital loopback: words driven on the transmit port must come back
    /// on the receive port.
    fn codec_loopback_test(&self, state: &mut State, radio: usize) -> Result<(), Error> {
        let sid = radio_sid(radio);
        state.rfic.set_data_port_loopback(true)?;
        std::thread::sleep(Duration::from_millis(1));
        let result = (|| {
            let mut guard = lock(&self.bus);
            let bus = &mut guard.bus;
            let mut word: u32 = 0x5A5A_1234;
            for i in 0..32u32 {
                word = word.rotate_left(7) ^ 0x9E37_79B9u32.wrapping_mul(i + 1);
                // The sample port carries 12 bits per component.
                let test = word & 0xFFF0_FFF0;
                bus.poke32(sid, sr::CODEC_IDLE, test)?;
                let readback = bus.peek64(sid, rb::CODEC)?;
                let (tx, rx) = ((readback >> 32) as u32, readback as u32);
                if tx != test || rx != test {
                    return Err(Error::Fpga(format!(
                        "RFIC sample-port loopback mismatch on radio {radio}: \
                         wrote {test:#010x}, read TX {tx:#010x} RX {rx:#010x}"
                    )));
                }
            }
            bus.poke32(sid, sr::CODEC_IDLE, 0)
        })();
        state.rfic.set_data_port_loopback(false)?;
        result
    }

    fn tune(&self, direction: Direction, hz: f64) -> Result<(), Error> {
        check_range(hz, rfic::MIN_FREQ, rfic::MAX_FREQ, "frequency out of range")?;
        let mut state = lock(&self.state);
        state.rfic.tune(direction, hz)?;
        if !self.identity.product.is_mini() {
            let bits = band_select_bits(
                state.rfic.frequency(Direction::Rx),
                state.rfic.frequency(Direction::Tx),
            );
            let all = misc::RX_BANDSEL_A
                | misc::RX_BANDSEL_B
                | misc::RX_BANDSEL_C
                | misc::TX_BANDSEL_A
                | misc::TX_BANDSEL_B;
            let word = (state.misc_word & !all) | bits;
            if word != state.misc_word {
                state.misc_word = word;
                lock(&self.bus)
                    .bus
                    .poke32(fpga::SID_LOCAL, sr::CORE_MISC, word)?;
            }
        }
        Ok(())
    }

    fn apply_sample_rate(&self, state: &mut State, sps: f64) -> Result<(), Error> {
        let rx = state.rx_active.iter().filter(|r| **r).count();
        let tx = state.tx_enabled.iter().filter(|t| **t).count();
        clock::validate_sample_rate(sps, rx.max(tx))?;
        // The interface clock is about to be reprogrammed; measure the
        // channel alignment again at the next two-channel start.
        state.rx_delay = None;
        state.rx_measured = None;
        // The time counters count sample-clock ticks, so a time set at a
        // pulse does not survive a change of that clock.
        state.time_from_pps = false;
        // Asking again for the rate in force (as achieved, a fraction of
        // a hertz off nominal) must not move to a different ratio.
        let ratio = if state.tick_rate > 0.0 && (sps - state.sample_rate).abs() < 0.5 {
            state.rate_ratio
        } else {
            clock::rate_ratio(sps)
        };
        let actual = state.rfic.set_clock_rate(sps * f64::from(ratio))?;
        state.tick_rate = actual;
        state.rate_ratio = ratio;
        state.sample_rate = actual / f64::from(ratio);
        state.tx_packet = clock::packet_samples(state.sample_rate, stream::TX_SAMPLES_PER_PACKET);
        {
            // FPGA rate conversion: unity from 220 kS/s upwards. Packets
            // are shortened at low rates so each spans little time.
            let rx_packet = clock::packet_samples(state.sample_rate, stream::RX_SAMPLES_PER_PACKET);
            let mut guard = lock(&self.bus);
            let bus = &mut guard.bus;
            for radio in 0..self.num_radios {
                let sid = radio_sid(radio);
                bus.poke32(sid, sr::RX_DSP_DECIM, clock::rate_stage_word(ratio, true))?;
                bus.poke32(sid, sr::RX_DSP_SCALE, clock::rate_stage_scale(ratio, true))?;
                bus.poke32(sid, sr::TX_DSP_INTERP, clock::rate_stage_word(ratio, false))?;
                bus.poke32(sid, sr::TX_DSP_SCALE, clock::rate_stage_scale(ratio, false))?;
                bus.poke32(sid, sr::RX_MAXLEN, rx_packet as u32)?;
            }
        }
        // A rate change resets the analog filters to the full sample
        // rate; restore the caller's bandwidth settings.
        if let Some(bw) = state.rx_bandwidth {
            state.rfic.set_bw_filter(Direction::Rx, bw)?;
        }
        if let Some(bw) = state.tx_bandwidth {
            state.rfic.set_bw_filter(Direction::Tx, bw)?;
        }
        if ratio > 1 {
            self.prime_rate_stages(state)?;
        }
        Ok(())
    }

    /// Run every radio's receive path for a few samples and discard them.
    ///
    /// A decimator that has not run since its ratio was programmed starts
    /// its first stream at a different point of its cycle than one that
    /// has; two radios in different states then sample at different
    /// instants (measured: a fixed fraction of a sample apart, on the
    /// first two-channel stream after a rate change only). One short run
    /// puts them all in the same state.
    fn prime_rate_stages(&self, state: &mut State) -> Result<(), Error> {
        let Some(mut data_in) = lock(&self.data_in).take() else {
            // Not reachable through the public interface: rate changes
            // are refused while receiving.
            return Ok(());
        };
        let radios = [true, self.num_radios > 1];
        let result = (|| {
            for (radio, active) in radios.iter().enumerate() {
                if *active {
                    let mut guard = lock(&self.bus);
                    Self::issue_command(
                        &mut guard.bus,
                        radio,
                        StreamCommand::NumSamplesAndDone(PRIME_SAMPLES),
                        None,
                    )?;
                }
            }
            Ok(())
        })();
        let run = f64::from(PRIME_SAMPLES + 8) / state.sample_rate.max(1.0);
        data_in.fill();
        data_in.flush(Duration::from_secs_f64(run) + Duration::from_millis(30));
        *lock(&self.data_in) = Some(data_in);
        result
    }

    fn set_tx_enabled(&self, state: &mut State, radio: usize, enabled: bool) -> Result<(), Error> {
        let mut tx = state.tx_enabled;
        tx[radio] = enabled;
        self.set_tx_set(state, tx)
    }

    /// Make `tx` the set of enabled transmit chains, in one step.
    fn set_tx_set(&self, state: &mut State, tx: [bool; 2]) -> Result<(), Error> {
        if state.tx_enabled == tx {
            return Ok(());
        }
        let rx_count = state.rx_active.iter().filter(|r| **r).count();
        let tx_count = tx.iter().filter(|t| **t).count();
        if rx_count + tx_count == 3 {
            return Err(Error::InvalidArgument(
                "two channels in one direction with one in the other is not supported",
            ));
        }
        clock::validate_sample_rate(state.sample_rate, rx_count.max(tx_count))?;
        let previous = state.tx_enabled;
        state.tx_enabled = tx;
        if let Err(e) = self.update_enables(state) {
            state.tx_enabled = previous;
            return Err(e);
        }
        Ok(())
    }

    /// Apply the chain enables to the RFIC, the dual-channel mode bit to
    /// the FPGA and the antenna switch states.
    fn update_enables(&self, state: &mut State) -> Result<(), Error> {
        let fe1 = self.fe1.load(Ordering::Relaxed);
        let fe2 = 1 - fe1;
        let (tx1, tx2) = (state.tx_enabled[fe1], state.tx_enabled[fe2]);
        let (rx1, rx2) = (state.rx_active[fe1], state.rx_active[fe2]);
        if tx1 || tx2 || rx1 || rx2 {
            let calibrate = !state.skip_tx_calibration;
            state
                .rfic
                .set_active_chains_with(tx1, tx2, rx1, rx2, calibrate)?;
        } else {
            // Keep one chain of each direction powered while idle. No
            // transmit calibration is needed for that; it runs when a
            // transmit chain is enabled for use.
            state
                .rfic
                .set_active_chains_with(true, false, true, false, false)?;
        }
        // The RFIC only takes a gain setting on a chain that is powered
        // when it is written, so settings made while a chain was off are
        // applied again now.
        state.rfic.reprogram_gains()?;

        let dual = (rx1 && rx2) || (tx1 && tx2);
        let word = (state.misc_word & !misc::MIMO) | if dual { misc::MIMO } else { 0 };
        if word != state.misc_word {
            lock(&self.bus)
                .bus
                .poke32(fpga::SID_LOCAL, sr::CORE_MISC, word)?;
            state.misc_word = word;
            // Changing the channel mode switches the FPGA sample clock,
            // so the time counters have to be aligned again.
            state.time_aligned = false;
            // The sample alignment between the channels is decided when
            // two-channel mode is entered.
            state.rx_delay = None;
            state.rx_measured = None;
        }
        self.update_switches(state)
    }

    fn update_switches(&self, state: &State) -> Result<(), Error> {
        for radio in 0..self.num_radios {
            let (idle, rx, tx, fdx) = switch_states(
                state.rx_active[radio],
                state.tx_enabled[radio],
                state.rx_port[radio],
            );
            self.poke_radio(radio, sr::ATR_IDLE, idle)?;
            self.poke_radio(radio, sr::ATR_RX, rx)?;
            self.poke_radio(radio, sr::ATR_TX, tx)?;
            self.poke_radio(radio, sr::ATR_FDX, fdx)?;
        }
        Ok(())
    }

    fn issue_command(
        bus: &mut SettingsBus,
        radio: usize,
        cmd: StreamCommand,
        at: Option<u64>,
    ) -> Result<(), Error> {
        let sid = radio_sid(radio);
        let ticks = at.unwrap_or(0);
        bus.poke32(sid, sr::RX_CMD, stream::stream_command_word(cmd, at.is_none()))?;
        bus.poke32(sid, sr::RX_TIME_HI, (ticks >> 32) as u32)?;
        // Writing the low word latches the command.
        bus.poke32(sid, sr::RX_TIME_LO, ticks as u32)
    }

    /// Find out which radio the FPGA pairs with which RFIC chain in
    /// two-channel mode, by receiving noise with very different gains on
    /// the two chains. Nothing is transmitted. Returns the radio index
    /// served by chain 1, or `None` if the two levels were too close to
    /// tell (for example a very strong signal on both inputs).
    fn detect_chain_mapping(&self, state: &mut State) -> Result<Option<usize>, Error> {
        let mut data_in = lock(&self.data_in)
            .take()
            .ok_or(Error::Busy("receive endpoint in use"))?;
        let prev_gain = [
            state.rfic.gain(Direction::Rx, Chain::One),
            state.rfic.gain(Direction::Rx, Chain::Two),
        ];
        state.rx_active = [true, true];

        let result = (|| {
            self.update_enables(state)?;
            self.ensure_time_aligned(state)?;
            // Level of radio 1 relative to radio 0, in dB, with the given
            // gains on chains 1 and 2.
            let mut level_difference = |gain1: f64, gain2: f64| -> Result<f64, Error> {
                state.rfic.set_gain(Direction::Rx, Chain::One, gain1)?;
                state.rfic.set_gain(Direction::Rx, Chain::Two, gain2)?;
                data_in.fill();
                self.issue_start_in(&[true, true], state.tick_rate, ALIGN_RX_LEAD)?;
                let measured = (|| {
                    let mut power = [0.0f64; 2];
                    let mut count = [0usize; 2];
                    let mut skipped = [0usize; 2];
                    let mut restarts = 0;
                    let deadline = Instant::now() + Duration::from_secs(2);
                    while count.iter().any(|c| *c < MAPPING_PROBE_SAMPLES) {
                        if Instant::now() >= deadline {
                            return Err(Error::Timeout("channel mapping detection"));
                        }
                        let buf = match data_in.next_blocking(Duration::from_millis(200)) {
                            Ok(buf) => buf,
                            Err(Error::Timeout(_)) => continue,
                            Err(e) => return Err(e),
                        };
                        match stream::classify_rx_packet(&buf) {
                            Ok(RxPacket::Samples { radio, payload, .. }) => {
                                // The first packets cover the gain change
                                // settling.
                                if skipped[radio] < 2 {
                                    skipped[radio] += 1;
                                } else {
                                    let mut samples = Vec::new();
                                    stream::sc16_to_cf32(payload, stream::SC16_TO_F32, &mut samples);
                                    power[radio] += samples
                                        .iter()
                                        .map(|s| f64::from(s.norm_sqr()))
                                        .sum::<f64>();
                                    count[radio] += samples.len();
                                }
                            }
                            // Stopped (overflow) or never started (late
                            // start): start again, a few times at most.
                            Ok(RxPacket::Overflow { .. }) | Ok(RxPacket::Status { .. }) => {
                                restarts += 1;
                                if restarts > 4 {
                                    return Err(Error::Timeout("channel mapping detection"));
                                }
                                self.issue_stop(&[true, true])?;
                                self.issue_start_in(
                                    &[true, true],
                                    state.tick_rate,
                                    RX_START_LEAD,
                                )?;
                                power = [0.0; 2];
                                count = [0; 2];
                                skipped = [0; 2];
                            }
                            _ => {}
                        }
                        data_in.recycle(buf);
                    }
                    let db = |i: usize| 10.0 * (power[i] / count[i] as f64).max(1e-20).log10();
                    Ok(db(1) - db(0))
                })();
                let _ = self.issue_stop(&[true, true]);
                data_in.flush(Duration::from_millis(10));
                measured
            };

            // Measure twice with the gains exchanged. Receiver noise
            // follows the gain, so the level difference changes sign; a
            // strong signal on one input does not, and is not mistaken
            // for a mapping.
            let first = level_difference(0.0, MAPPING_PROBE_GAIN)?;
            let second = level_difference(MAPPING_PROBE_GAIN, 0.0)?;
            tracing::debug!(
                "channel mapping probe: radio 1 relative to radio 0 is {first:+.1} dB with \
                 chain 2 high, {second:+.1} dB with chain 1 high"
            );
            Ok(mapping_from_levels(first, second))
        })();

        *lock(&self.data_in) = Some(data_in);
        let _ = state.rfic.set_gain(Direction::Rx, Chain::One, prev_gain[0]);
        let _ = state.rfic.set_gain(Direction::Rx, Chain::Two, prev_gain[1]);
        state.rx_active = [false; 2];
        self.update_enables(state)?;
        result
    }

    /// Record which radio RFIC chain 1 serves and route each radio's
    /// antenna-switch outputs to the matching front end.
    fn apply_chain_mapping(&self, state: &mut State, fe1: usize) -> Result<(), Error> {
        self.fe1.store(fe1, Ordering::Relaxed);
        let word = (state.misc_word & !misc::SWAP_ATR) | if fe1 == 1 { misc::SWAP_ATR } else { 0 };
        if word != state.misc_word {
            lock(&self.bus)
                .bus
                .poke32(fpga::SID_LOCAL, sr::CORE_MISC, word)?;
            state.misc_word = word;
        }
        Ok(())
    }

    /// Measure each receive channel's sample timing through the RFIC's
    /// digital loopback and record the per-channel delay that aligns
    /// them. Called with both receive chains enabled and no stream
    /// running; leaves the streams stopped and the transmit settings as
    /// they were.
    fn calibrate_alignment(&self, state: &mut State, data_in: &mut BulkIn) -> Result<(), Error> {
        let mut out = self
            .data_out
            .try_lock()
            .map_err(|_| Error::Busy("transmit in progress during alignment calibration"))?;

        let prev_tx = state.tx_enabled;
        let prev_gain = [
            state.rfic.gain(Direction::Tx, Chain::One),
            state.rfic.gain(Direction::Tx, Chain::Two),
        ];
        // The transmit chains only carry loopback data here, so their RF
        // calibration is not needed (it runs when the caller enables them).
        state.skip_tx_calibration = true;
        let enabled = self.set_tx_set(state, [true, true]);
        state.skip_tx_calibration = false;
        enabled?;

        // When the calibration burst, once queued, will have finished
        // playing. Nothing is restored before then.
        let mut burst_done: Option<Instant> = None;
        let result = (|| {
            // Nothing should leave the board: amplifiers and antenna
            // switches stay in their receive state, attenuation at maximum.
            for (radio, port) in state.rx_port.iter().enumerate() {
                let (idle, rx, _, _) = switch_states(true, false, *port);
                for reg in [sr::ATR_IDLE, sr::ATR_RX, sr::ATR_TX, sr::ATR_FDX] {
                    self.poke_radio(radio, reg, if reg == sr::ATR_IDLE { idle } else { rx })?;
                }
            }
            state.rfic.set_gain(Direction::Tx, Chain::One, 0.0)?;
            state.rfic.set_gain(Direction::Tx, Chain::Two, 0.0)?;
            state.rfic.set_data_port_loopback(true)?;

            self.ensure_time_aligned(state)?;
            {
                // Status reports left by earlier bursts are not ours.
                let mut guard = lock(&self.bus);
                let _ = guard.bus.poll_tx_events(Duration::from_millis(1))?;
                guard.tx_events.clear();
            }

            let seq = stream::alignment_sequence();
            let burst: Vec<Complex<f32>> = seq
                .iter()
                .cycle()
                .take(ALIGN_BURST_PERIODS * seq.len())
                .copied()
                .collect();
            let mut queues: Vec<std::collections::VecDeque<Vec<u8>>> = (0..2)
                .map(|radio| {
                    let mut n = state.tx_seq[radio];
                    let packets = stream::build_tx_burst(
                        tx_data_sid(radio),
                        &mut n,
                        &burst,
                        stream::F32_TO_SC16,
                        Some(0),
                        Vec::new,
                    );
                    state.tx_seq[radio] = n;
                    packets.into()
                })
                .collect();
            // Start receiving first, with transfers already pending so the
            // receive path is serviced from its first packet. The burst
            // is then queued (it fits in the transfer queue, so queuing
            // does not wait for the device) and plays at its start time.
            if queues.iter().map(|q| q.len()).sum::<usize>() > DATA_OUT_DEPTH {
                return Err(Error::Protocol("alignment burst exceeds the transmit queue"));
            }
            data_in.fill();
            self.issue_start_in(&[true, true], state.tick_rate, ALIGN_RX_LEAD)?;
            let now = lock(&self.bus).bus.peek64(fpga::SID_RADIO0, rb::TIME_NOW)?;
            let sent = now.saturating_add(clock::seconds_to_ticks(ALIGN_TX_LEAD, state.tick_rate));
            for queue in &mut queues {
                if let Some(first) = queue.front_mut() {
                    stream::set_packet_time(first, sent);
                }
            }
            burst_done = Some(
                Instant::now()
                    + Duration::from_secs_f64(
                        ALIGN_TX_LEAD + burst.len() as f64 / state.sample_rate.max(1.0) + 0.02,
                    ),
            );
            loop {
                let mut any = false;
                for queue in &mut queues {
                    if let Some(packet) = queue.pop_front() {
                        any = true;
                        transport::block_on(out.submit(packet))?;
                    }
                }
                if !any {
                    break;
                }
            }

            // Take, for each radio, one receive packet lying wholly
            // inside the burst and locate the sequence in it.
            let burst_end = sent + burst.len() as u64;
            let mut measured: [Option<usize>; 2] = [None; 2];
            let (mut seen, mut other) = (0u32, 0u32);
            let mut span: Option<(u64, u64)> = None;
            let deadline = Instant::now() + Duration::from_secs(3);
            while measured.iter().any(Option::is_none) {
                if Instant::now() >= deadline {
                    return Err(Error::Fpga(format!(
                        "sample alignment calibration saw no usable packets: {seen} sample \
                         packets, {other} others, timestamps {span:?}, burst {sent}..{burst_end}"
                    )));
                }
                let buf = match data_in.next_blocking(Duration::from_millis(200)) {
                    Ok(buf) => buf,
                    Err(Error::Timeout(_)) => continue,
                    Err(e) => return Err(e),
                };
                if let Ok(RxPacket::Samples {
                    radio,
                    timestamp: Some(t),
                    payload,
                    ..
                }) = stream::classify_rx_packet(&buf)
                {
                    seen += 1;
                    span = Some(span.map_or((t, t), |(lo, hi)| (lo.min(t), hi.max(t))));
                    let n = (payload.len() / stream::BYTES_PER_SAMPLE) as u64;
                    let inside = t >= sent + ALIGN_SETTLE && t + n + ALIGN_SETTLE <= burst_end;
                    if inside && measured[radio].is_none() {
                        let mut samples = Vec::new();
                        stream::sc16_to_cf32(payload, stream::SC16_TO_F32, &mut samples);
                        samples.truncate(2 * seq.len());
                        let (delay, margin) = stream::sequence_delay(&samples, &seq, t, sent);
                        if margin < 3.0 {
                            return Err(Error::Fpga(format!(
                                "sample alignment calibration: no clear match on radio {radio} \
                                 (margin {margin:.1})"
                            )));
                        }
                        measured[radio] = Some(delay);
                    }
                } else {
                    other += 1;
                    // If the receive stream stopped (overflow) or never
                    // started (late start), the burst will be missed:
                    // end this attempt now and let the caller retry.
                    match stream::classify_rx_packet(&buf) {
                        Ok(RxPacket::Overflow { .. }) => {
                            return Err(Error::Fpga(
                                "receive overflow during sample alignment calibration".into(),
                            ));
                        }
                        Ok(RxPacket::Status { code, .. })
                            if code == stream::RX_CODE_LATE_COMMAND =>
                        {
                            return Err(Error::Late);
                        }
                        _ => {}
                    }
                }
                data_in.recycle(buf);
            }
            transport::block_on(out.drain())?;
            Ok([measured[0].unwrap_or(0), measured[1].unwrap_or(0)])
        })();

        // Put everything back, whatever happened, but only once the
        // burst has played out: until then the loopback, attenuation and
        // switch settings are what keep it off the air.
        let _ = transport::block_on_timeout(out.drain(), Duration::from_secs(2));
        if let Some(done) = burst_done {
            let wait = done.saturating_duration_since(Instant::now());
            if !wait.is_zero() {
                std::thread::sleep(wait);
            }
        }
        let _ = self.issue_stop(&[true, true]);
        data_in.flush(Duration::from_millis(10));
        let _ = state.rfic.set_data_port_loopback(state.loopback);
        let _ = state.rfic.set_gain(Direction::Tx, Chain::One, prev_gain[0]);
        let _ = state.rfic.set_gain(Direction::Tx, Chain::Two, prev_gain[1]);
        // Collect the status reports of the calibration burst. If it was
        // late or ran dry, the samples measured may not be where the
        // calculation assumes, so the measurement is not trusted.
        let burst_code = {
            let mut guard = lock(&self.bus);
            let mut code = 0;
            let mut acks = 0;
            // Both radios report the end of the burst; give them a moment.
            for _ in 0..10 {
                if let Ok(events) = guard.bus.poll_tx_events(Duration::from_millis(10)) {
                    guard.tx_events.extend(events);
                }
                for e in guard.tx_events.drain(..) {
                    code |= e.code;
                    if e.code & stream::TX_EVENT_BURST_ACK != 0 {
                        acks += 1;
                    }
                }
                if acks >= 2 || burst_done.is_none() {
                    break;
                }
            }
            code
        };
        let burst_fault = stream::TX_EVENT_TIME_ERROR
            | stream::TX_EVENT_UNDERFLOW
            | stream::TX_EVENT_UNDERFLOW_IN_PACKET
            | stream::TX_EVENT_SEQ_ERROR
            | stream::TX_EVENT_SEQ_ERROR_IN_BURST;
        let result = match result {
            Ok(_) if burst_code & burst_fault != 0 => Err(Error::Fpga(format!(
                "sample alignment calibration burst did not play cleanly (status {burst_code:#x})"
            ))),
            other => other,
        };
        if state.tx_enabled == prev_tx {
            // set_tx_set would return early; restore the switches directly.
            self.update_switches(state)?;
        } else {
            self.set_tx_set(state, prev_tx)?;
        }

        let measured = result?;
        let latest = measured[0].max(measured[1]);
        if latest - measured[0].min(measured[1]) > 1 {
            return Err(Error::Fpga(format!(
                "sample alignment calibration: channel delays {measured:?} differ by more than one sample"
            )));
        }
        // Bring both channels to the later of the two timings this
        // hardware produces, so the result is the same on every start.
        let target = if (ALIGN_DELAY_EARLY..=ALIGN_DELAY_EARLY + 1).contains(&latest)
            && measured.iter().all(|m| *m >= ALIGN_DELAY_EARLY)
        {
            ALIGN_DELAY_EARLY + 1
        } else {
            tracing::warn!(
                "unexpected loopback delays {measured:?}; aligning the channels to each other only"
            );
            latest
        };
        state.rx_measured = Some(measured);
        state.rx_delay = Some([(target - measured[0]) as u8, (target - measured[1]) as u8]);
        tracing::debug!("sample alignment: measured {measured:?}, applying {:?}", state.rx_delay);
        Ok(())
    }

    /// Put every radio's time counter on a common footing, unless that
    /// has already been done since the sample clock last changed: all
    /// counters are loaded, on one clock edge, with the time the first
    /// radio currently shows. Time therefore carries on across a change of
    /// channel mode (slipping by the few milliseconds the register
    /// traffic takes) and is not restarted. Must not be called while a
    /// stream depends on the counters.
    fn ensure_time_aligned(&self, state: &mut State) -> Result<(), Error> {
        if state.time_aligned {
            return Ok(());
        }
        if state.time_from_pps {
            // Time was set against the PPS: keep it exact by re-arming
            // the counters for the edge after the next one, whose time is
            // known. This waits for an edge, up to a little over a second.
            if let Some(previous) = self.wait_for_pps(Duration::from_millis(1500))? {
                let second = clock::seconds_to_ticks(1.0, state.tick_rate);
                // `previous` was latched one edge ago; the edge just seen
                // is one second after it and the next one two.
                self.load_time_at_pps(state, previous + 2 * second)?;
                // Wait for that edge so the counters hold the new time.
                if self.wait_for_pps(Duration::from_millis(1500))?.is_some() {
                    return Ok(());
                }
            }
            tracing::warn!("PPS lost; device time now free-runs");
        }
        let now = lock(&self.bus).bus.peek64(fpga::SID_RADIO0, rb::TIME_NOW)?;
        self.load_time(state, now)
    }

    /// Load `ticks` into every radio's time counter on one common clock
    /// edge.
    fn load_time(&self, state: &mut State, ticks: u64) -> Result<(), Error> {
        let mut guard = lock(&self.bus);
        let bus = &mut guard.bus;
        for radio in 0..self.num_radios {
            let sid = radio_sid(radio);
            bus.poke32(sid, sr::TIME_HI, (ticks >> 32) as u32)?;
            bus.poke32(sid, sr::TIME_LO, ticks as u32)?;
            bus.poke32(sid, sr::TIME_CTRL, TIME_CTRL_LATCH_SYNC)?;
        }
        let source = state.time_source.select();
        bus.poke32(fpga::SID_LOCAL, sr::CORE_SYNC, TIME_SYNC_LATCH | source)?;
        bus.poke32(fpga::SID_LOCAL, sr::CORE_SYNC, source)?;
        state.time_aligned = true;
        state.time_from_pps = false;
        Ok(())
    }

    /// Time counter value latched at the most recent PPS edge.
    fn last_pps(&self) -> Result<u64, Error> {
        lock(&self.bus).bus.peek64(fpga::SID_RADIO0, rb::TIME_PPS)
    }

    /// Wait for the next PPS edge of the selected source. Returns the
    /// time latched at the edge before it, or `None` if no edge arrived
    /// within `timeout`.
    fn wait_for_pps(&self, timeout: Duration) -> Result<Option<u64>, Error> {
        let before = self.last_pps()?;
        let deadline = Instant::now() + timeout;
        while Instant::now() < deadline {
            std::thread::sleep(Duration::from_millis(5));
            if self.last_pps()? != before {
                return Ok(Some(before));
            }
        }
        Ok(None)
    }

    /// Arm every radio's time counter to load `ticks` at the next PPS
    /// edge.
    fn load_time_at_pps(&self, state: &mut State, ticks: u64) -> Result<(), Error> {
        let mut guard = lock(&self.bus);
        let bus = &mut guard.bus;
        for radio in 0..self.num_radios {
            let sid = radio_sid(radio);
            bus.poke32(sid, sr::TIME_HI, (ticks >> 32) as u32)?;
            bus.poke32(sid, sr::TIME_LO, ticks as u32)?;
            bus.poke32(sid, sr::TIME_CTRL, TIME_CTRL_LATCH_PPS)?;
        }
        state.time_aligned = true;
        state.time_from_pps = true;
        Ok(())
    }

    /// Start continuous streaming on the selected radios. A single radio
    /// starts immediately; two radios start together at a common time
    /// shortly in the future. The time counters must already be aligned.
    fn issue_start(&self, radios: &[bool; 2], sample_rate: f64) -> Result<(), Error> {
        self.issue_start_in(radios, sample_rate, RX_START_LEAD)
    }

    /// As [`issue_start`](Self::issue_start) with an explicit lead time
    /// (seconds) for the common start of two radios.
    fn issue_start_in(&self, radios: &[bool; 2], sample_rate: f64, lead: f64) -> Result<(), Error> {
        self.issue_stream(radios, sample_rate, StreamCommand::StartContinuous, None, lead)
    }

    /// Issue a stream command to the selected radios. With `at` set they
    /// all act at that device time. Without it a single radio acts
    /// immediately, and two radios act together `lead` seconds from now.
    fn issue_stream(
        &self,
        radios: &[bool; 2],
        sample_rate: f64,
        command: StreamCommand,
        at: Option<u64>,
        lead: f64,
    ) -> Result<(), Error> {
        let mut guard = lock(&self.bus);
        let bus = &mut guard.bus;
        let at = match at {
            Some(t) => Some(t),
            None if radios[0] && radios[1] => {
                let now = bus.peek64(fpga::SID_RADIO0, rb::TIME_NOW)?;
                Some(now.saturating_add(clock::seconds_to_ticks(lead, sample_rate)))
            }
            None => None,
        };
        for (radio, active) in radios.iter().enumerate() {
            if *active {
                Self::issue_command(bus, radio, command, at)?;
            }
        }
        Ok(())
    }

    fn issue_stop(&self, radios: &[bool; 2]) -> Result<(), Error> {
        let mut guard = lock(&self.bus);
        for (radio, active) in radios.iter().enumerate() {
            if *active {
                Self::issue_command(&mut guard.bus, radio, StreamCommand::StopContinuous, None)?;
            }
        }
        Ok(())
    }
}

impl Drop for Inner {
    fn drop(&mut self) {
        // Leave the radios idle. Errors are irrelevant at this point.
        let mut guard = lock(&self.bus);
        for radio in 0..self.num_radios {
            let _ = Self::issue_command(&mut guard.bus, radio, StreamCommand::StopContinuous, None);
            let _ = guard
                .bus
                .poke32(radio_sid(radio), sr::ATR_IDLE, atr::STATE_OFF);
        }
    }
}

/// Background reader for the sample IN endpoint.
struct RxWorker {
    inner: Arc<Inner>,
    data_in: BulkIn,
    radios: [bool; 2],
    sample_rate: f64,
    tx: mpsc::Sender<Result<RxBuffer, Error>>,
    overflows: Arc<AtomicU64>,
    counters: Arc<RxCounters>,
    stop: Arc<AtomicBool>,
    seq: [SequenceTracker; 2],
    gap_pending: bool,
    /// Consecutive timed starts the device reported as late.
    late_starts: u32,
    /// Per-radio sample delay applied to align the channels.
    delays: [u8; 2],
    delay_lines: [stream::SampleDelay; 2],
    /// Samples still to deliver per radio in a finite capture.
    remaining: Option<[u64; 2]>,
    /// The start time was chosen by the caller, so a late start is the
    /// caller's to handle and is not retried.
    caller_timed: bool,
    /// For timed starts and finite captures: when the next packet must
    /// have arrived by. The device says nothing if a timed command missed
    /// its time, or after a finite capture's last packet was lost.
    deadline: Option<Instant>,
    /// A sample packet has been received.
    started: bool,
}

/// Outcome of handling one transfer.
enum Flow {
    Continue,
    /// The stream cannot go on; report this to the consumer and end.
    Failed(Error),
    /// A finite capture has delivered all its samples.
    Finished,
    /// The device stopped streaming after a FIFO overflow.
    Restart,
    /// The consumer went away.
    Closed,
}

impl RxWorker {
    /// Deliver a final error to the consumer. Unlike a sample buffer it
    /// must not be dropped when the queue is full, so this waits for room
    /// (or for the consumer to go away).
    fn fail(&self, error: Error) {
        let _ = self.tx.blocking_send(Err(error));
    }

    fn run(mut self) {
        while !self.stop.load(Ordering::Acquire) {
            match self.data_in.next_blocking(Duration::from_millis(100)) {
                Ok(buf) => {
                    let flow = self.handle_transfer(&buf);
                    self.data_in.recycle(buf);
                    match flow {
                        Flow::Continue => {}
                        Flow::Closed | Flow::Finished => break,
                        Flow::Failed(e) => {
                            self.fail(e);
                            break;
                        }
                        Flow::Restart if self.remaining.is_some() => {
                            // A finite capture is not resumed: its
                            // samples would no longer be contiguous.
                            self.fail(Error::Overflow);
                            break;
                        }
                        Flow::Restart => {
                            if let Err(e) = self.restart() {
                                self.fail(e);
                                break;
                            }
                        }
                    }
                }
                Err(Error::Timeout(_)) => {
                    if self.deadline.is_some_and(|d| Instant::now() >= d) {
                        if !self.started {
                            // The command missed its time and the device
                            // never started.
                            self.fail(Error::Late);
                            break;
                        }
                        if self.remaining.is_some() {
                            // The capture stopped short of its count.
                            self.fail(Error::Overflow);
                            break;
                        }
                        // A continuous stream that has started is not
                        // watched any further.
                        self.deadline = None;
                    }
                }
                Err(e) => {
                    tracing::error!("receive transfer failed: {e}");
                    self.fail(e);
                    break;
                }
            }
        }

        if let Err(e) = self.inner.issue_stop(&self.radios) {
            tracing::warn!("failed to stop receive stream: {e}");
        }
        // Drain what the device had in flight, then hand the endpoint back.
        self.data_in.flush(Duration::from_millis(20));
        *lock(&self.inner.data_in) = Some(self.data_in);
    }

    fn note_gap(&mut self, cause: &AtomicU64) {
        cause.fetch_add(1, Ordering::Relaxed);
        self.overflows.fetch_add(1, Ordering::Relaxed);
        self.gap_pending = true;
        // Samples on either side of a gap are not adjacent.
        for line in &mut self.delay_lines {
            line.reset();
        }
    }

    fn handle_transfer(&mut self, buf: &[u8]) -> Flow {
        let (radio, seq, timestamp, payload) = match stream::classify_rx_packet(buf) {
            Ok(RxPacket::Samples {
                radio,
                seq,
                timestamp,
                payload,
            }) => (radio, seq, timestamp, payload),
            Ok(RxPacket::Overflow { radio }) => {
                if !self.radios[radio] {
                    return Flow::Continue;
                }
                let counters = Arc::clone(&self.counters);
                self.note_gap(&counters.device_overflows);
                return Flow::Restart;
            }
            Ok(RxPacket::Status { radio, code }) => {
                if code == stream::RX_CODE_LATE_COMMAND && self.radios[radio] {
                    // A timed start arrived after its time and was not
                    // executed. If the caller chose the time, report it;
                    // otherwise issue the start again.
                    if self.caller_timed || self.remaining.is_some() {
                        return Flow::Failed(Error::Late);
                    }
                    self.late_starts += 1;
                    if self.late_starts > MAX_LATE_STARTS {
                        return Flow::Failed(Error::Timeout("timed stream start kept arriving late"));
                    }
                    tracing::warn!("timed stream start on radio {radio} was late; retrying");
                    return Flow::Restart;
                }
                tracing::debug!("receive status code {code:#x} on radio {radio}");
                return Flow::Continue;
            }
            Ok(RxPacket::Foreign) => return Flow::Continue,
            Err(e) => {
                tracing::debug!("discarding malformed receive packet: {e}");
                let counters = Arc::clone(&self.counters);
                self.note_gap(&counters.lost_packets);
                return if self.remaining.is_some() {
                    Flow::Failed(Error::Overflow)
                } else {
                    Flow::Continue
                };
            }
        };
        if !self.radios[radio] {
            return Flow::Continue;
        }

        self.late_starts = 0;
        self.started = true;
        if self.deadline.is_some() {
            // Bounded streams must keep delivering samples.
            self.deadline = Some(Instant::now() + STREAM_STALL_LIMIT);
        }
        if self.seq[radio].check(seq) != 0 {
            let counters = Arc::clone(&self.counters);
            self.note_gap(&counters.lost_packets);
        }
        if self.remaining.is_some() && self.gap_pending {
            // A finite capture promises contiguous samples; with any gap
            // it ends here.
            return Flow::Failed(Error::Overflow);
        }

        // Report a gap before the first buffer that follows it.
        if self.gap_pending {
            match self.tx.try_send(Err(Error::Overflow)) {
                Ok(()) => self.gap_pending = false,
                Err(mpsc::error::TrySendError::Full(_)) => return Flow::Continue,
                Err(mpsc::error::TrySendError::Closed(_)) => return Flow::Closed,
            }
        }

        let mut samples = Vec::with_capacity(payload.len() / stream::BYTES_PER_SAMPLE);
        stream::sc16_to_cf32(payload, stream::SC16_TO_F32, &mut samples);
        self.delay_lines[radio].apply(self.delays[radio], &mut samples);
        let mut finished = false;
        if let Some(remaining) = &mut self.remaining {
            // Finite capture: deliver exactly the requested count.
            samples.truncate(remaining[radio].min(samples.len() as u64) as usize);
            remaining[radio] -= samples.len() as u64;
            finished = (0..2).all(|r| !self.radios[r] || remaining[r] == 0);
            if samples.is_empty() {
                return if finished { Flow::Finished } else { Flow::Continue };
            }
        }
        let buffer = RxBuffer {
            channel: channel_of(radio),
            timestamp,
            samples,
        };
        match self.tx.try_send(Ok(buffer)) {
            Ok(()) if finished => Flow::Finished,
            Ok(()) => Flow::Continue,
            Err(mpsc::error::TrySendError::Full(_)) => {
                // The consumer is not keeping up; drop this buffer.
                let counters = Arc::clone(&self.counters);
                self.note_gap(&counters.queue_drops);
                if self.remaining.is_some() {
                    Flow::Failed(Error::Overflow)
                } else {
                    Flow::Continue
                }
            }
            Err(mpsc::error::TrySendError::Closed(_)) => Flow::Closed,
        }
    }

    /// Resume streaming after the device reported an overflow.
    fn restart(&mut self) -> Result<(), Error> {
        if self.radios[0] && self.radios[1] {
            // Stop both, discard what is in flight, restart aligned.
            self.inner.issue_stop(&self.radios)?;
            self.data_in.flush(Duration::from_millis(5));
        }
        self.seq = [SequenceTracker::default(); 2];
        for line in &mut self.delay_lines {
            line.reset();
        }
        self.inner.issue_start(&self.radios, self.sample_rate)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn frontend_wiring_parsing() {
        assert_eq!("auto".parse::<FrontendWiring>().unwrap(), FrontendWiring::Auto);
        assert_eq!(
            "Straight".parse::<FrontendWiring>().unwrap(),
            FrontendWiring::Straight
        );
        assert_eq!(
            "CROSSED".parse::<FrontendWiring>().unwrap(),
            FrontendWiring::Crossed
        );
        assert!("swapped".parse::<FrontendWiring>().is_err());
        assert_eq!(OpenOptions::default().frontend_wiring, FrontendWiring::Auto);
    }

    #[test]
    fn mapping_decision() {
        // Noise follows the gain: 40 dB louder on whichever radio has the
        // high-gain chain.
        assert_eq!(mapping_from_levels(40.0, -40.0), Some(0));
        assert_eq!(mapping_from_levels(-40.0, 40.0), Some(1));
        // A strong signal on one input gives the same sign both times.
        assert_eq!(mapping_from_levels(30.0, 25.0), None);
        assert_eq!(mapping_from_levels(-30.0, -12.0), None);
        // Too close to call.
        assert_eq!(mapping_from_levels(3.0, -40.0), None);
        assert_eq!(mapping_from_levels(40.0, -5.9), None);
        assert_eq!(mapping_from_levels(0.0, 0.0), None);
    }

    #[test]
    fn product_identification() {
        assert_eq!(Product::from_pid(0x2500, 0x0021), Some(Product::B200Mini));
        assert_eq!(Product::from_pid(0x3923, 0x7814), Some(Product::B210));
        // 2500:0020 covers both B200 and B210; the EEPROM decides.
        assert_eq!(Product::from_pid(0x2500, 0x0020), None);
        assert_eq!(Product::from_eeprom_code(0x0001), Some(Product::B200));
        assert_eq!(Product::from_eeprom_code(0x7738), Some(Product::B210));
        assert_eq!(Product::from_eeprom_code(0x773B), Some(Product::B206Mini));
        assert_eq!(Product::from_eeprom_code(0x1234), None);
        assert!(Product::B205Mini.is_mini());
        assert!(!Product::B210.is_mini());
    }

    #[test]
    fn identity_block_decoding() {
        let mut block = vec![0u8; 36];
        block[0..2].copy_from_slice(&5u16.to_le_bytes());
        block[2..4].copy_from_slice(&0x0002u16.to_le_bytes());
        block[4..9].copy_from_slice(b"bench");
        for b in &mut block[9..27] {
            *b = 0xFF;
        }
        block[27..34].copy_from_slice(b"30AB123");
        let id = parse_identity_block(&block, None).unwrap();
        assert_eq!(
            id,
            Identity {
                product: Product::B210,
                revision: 5,
                serial: "30AB123".into(),
                name: "bench".into(),
            }
        );
        // A product implied by the USB PID wins over the EEPROM code.
        let id = parse_identity_block(&block, Some(Product::B200Mini)).unwrap();
        assert_eq!(id.product, Product::B200Mini);
        // Unknown code and no PID hint.
        block[2] = 0x77;
        block[3] = 0x00;
        assert!(parse_identity_block(&block, None).is_err());
        assert!(parse_identity_block(&block[..10], None).is_err());
    }

    #[test]
    fn band_select() {
        assert_eq!(
            band_select_bits(800e6, 850e6),
            misc::RX_BANDSEL_C | misc::TX_BANDSEL_B
        );
        assert_eq!(
            band_select_bits(2.4e9, 2.6e9),
            misc::RX_BANDSEL_B | misc::TX_BANDSEL_A
        );
        assert_eq!(
            band_select_bits(5.8e9, 2.4e9),
            misc::RX_BANDSEL_A | misc::TX_BANDSEL_B
        );
        // Default LOs with swapped switch outputs: 0x100 | 0x08 | 0x40.
        assert_eq!(misc::SWAP_ATR | band_select_bits(800e6, 850e6), 0x148);
    }

    #[test]
    fn switch_state_selection() {
        assert_eq!(
            switch_states(false, false, RxPort::Rx2),
            (0x48, 0x48, 0x48, 0x48)
        );
        assert_eq!(
            switch_states(true, false, RxPort::Rx2),
            (0x48, 0x4C, 0x48, 0x4C)
        );
        assert_eq!(
            switch_states(true, false, RxPort::TxRx),
            (0x48, 0x1A, 0x48, 0x1A)
        );
        assert_eq!(
            switch_states(false, true, RxPort::Rx2),
            (0x48, 0x48, 0xE1, 0xE1)
        );
        assert_eq!(
            switch_states(true, true, RxPort::TxRx),
            (0x48, 0x1A, 0xE1, 0xE5)
        );
    }

    #[test]
    fn board_parameters() {
        let p = board_params(Product::B210);
        assert_eq!(
            (p.rx_band_edge0, p.rx_band_edge1, p.tx_band_edge0),
            (2.2e9, 4.0e9, 2.5e9)
        );
        assert_eq!(p.clocking, ClockingMode::XtalN);
        assert_eq!(p.interface, DigitalInterface::Cmos);
        let p = board_params(Product::B200Mini);
        assert_eq!(
            (p.rx_band_edge0, p.rx_band_edge1, p.tx_band_edge0),
            (0.0, 0.0, 0.0)
        );
    }

    #[test]
    fn stream_ids() {
        assert_eq!((radio_sid(0), radio_sid(1)), (0x10, 0x20));
        assert_eq!((rx_data_sid(0), rx_data_sid(1)), (0xA0, 0xB0));
        assert_eq!((tx_data_sid(0), tx_data_sid(1)), (0x50, 0x60));
    }

    #[test]
    fn range_checks() {
        assert!(check_range(1.0, 0.0, 2.0, "x").is_ok());
        assert!(check_range(2.5, 0.0, 2.0, "x").is_err());
        assert!(check_range(f64::NAN, 0.0, 2.0, "x").is_err());
    }
}
