//! FPGA bitstream load and FPGA register access.
//!
//! Two layers live here:
//!
//! 1. **Bitstream load** through the FX3 firmware. The firmware exposes a
//!    small state machine over vendor requests; the host requests
//!    configuration mode, waits for the FPGA to be ready, streams the raw
//!    bitstream in fixed-size control transfers, and waits for the state
//!    machine to report that the FPGA is running. The bitstream is an
//!    opaque blob and is sent byte-for-byte.
//!
//! 2. **Settings bus** to the running FPGA. Registers are written with
//!    small command packets on a dedicated bulk OUT endpoint; every
//!    command is acknowledged on a bulk IN endpoint with a packet carrying
//!    a 64-bit readback value selected by a readback-mux register. The
//!    FPGA's SPI master (to the AD9361 and the reference PLL) is one of the
//!    peripherals on this bus. Transmit-stream status packets arrive on
//!    the same IN endpoint and are collected as [`TxEvent`]s.

use crate::rfic::spi::SpiMaster;
use crate::stream::{self, flip_sid, PacketHeader};
use crate::transport::{BulkIn, BulkOut, UsbDevice};
use crate::Error;
use std::collections::VecDeque;
use std::time::{Duration, Instant};

/// FX3 firmware vendor requests.
pub mod vreq {
    /// Begin sending bitstream data.
    pub const FPGA_START: u8 = 0x02;
    /// Bitstream data chunk.
    pub const FPGA_DATA: u8 = 0x12;
    /// Read firmware compatibility number (major, minor).
    pub const GET_COMPAT: u8 = 0x15;
    /// Store the hash of the loaded bitstream.
    pub const SET_FPGA_HASH: u8 = 0x1C;
    /// Read the hash of the loaded bitstream.
    pub const GET_FPGA_HASH: u8 = 0x1D;
    /// Control-transfer size probe.
    pub const LOOP: u8 = 0x22;
    /// Enter FPGA configuration mode.
    pub const FPGA_CONFIG: u8 = 0x55;
    /// Reset the parallel interface between FX3 and FPGA.
    pub const GPIF_RESET: u8 = 0x72;
    /// Read the negotiated USB speed.
    pub const GET_USB_SPEED: u8 = 0x80;
    /// Read the firmware state machine state.
    pub const GET_STATUS: u8 = 0x83;
    /// Read from the board EEPROM.
    pub const EEPROM_READ: u8 = 0xBB;
}

/// Firmware compatibility major number this driver works with.
pub const FW_COMPAT_MAJOR: u8 = 8;
/// Upper 32 bits of the FPGA signature/compatibility readback.
pub const FPGA_SIGNATURE: u32 = 0xACE0_BA5E;
/// FPGA compatibility major number of B200/B210 images.
pub const FPGA_COMPAT_B200: u16 = 16;
/// FPGA compatibility major number of B200mini/B205mini images.
pub const FPGA_COMPAT_MINI: u16 = 7;

/// State of the FX3 firmware's FPGA state machine.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Fx3State {
    /// State not yet determined.
    Undefined,
    /// FPGA is in configuration mode, waiting for the start request.
    FpgaReady,
    /// FPGA is accepting bitstream data.
    ConfiguringFpga,
    /// Firmware is busy.
    Busy,
    /// FPGA is configured and the data path is running.
    Running,
    /// FPGA is not configured.
    Unconfigured,
    /// Configuration failed.
    Error,
    /// A value outside the known set.
    Unknown(u8),
}

impl From<u8> for Fx3State {
    fn from(v: u8) -> Self {
        match v {
            0 => Self::Undefined,
            1 => Self::FpgaReady,
            2 => Self::ConfiguringFpga,
            3 => Self::Busy,
            4 => Self::Running,
            5 => Self::Unconfigured,
            6 => Self::Error,
            other => Self::Unknown(other),
        }
    }
}

const VREQ_TIMEOUT: Duration = Duration::from_millis(1000);

/// Read the firmware state machine state.
pub fn fx3_state(dev: &UsbDevice) -> Result<Fx3State, Error> {
    let r = dev.vendor_in(vreq::GET_STATUS, 0, 0, 1, VREQ_TIMEOUT)?;
    r.first()
        .map(|b| Fx3State::from(*b))
        .ok_or(Error::Protocol("empty status response"))
}

/// Read the firmware compatibility number as `(major, minor)`.
pub fn firmware_compat(dev: &UsbDevice) -> Result<(u8, u8), Error> {
    let r = dev.vendor_in(vreq::GET_COMPAT, 0, 0, 2, VREQ_TIMEOUT)?;
    match r.as_slice() {
        [major, minor] => Ok((*major, *minor)),
        _ => Err(Error::Protocol("short firmware compatibility response")),
    }
}

/// Read the USB speed as seen by the firmware: 3 for SuperSpeed, 2 for
/// high/full speed.
pub fn usb_speed(dev: &UsbDevice) -> Result<u8, Error> {
    let r = dev.vendor_in(vreq::GET_USB_SPEED, 0, 0, 1, VREQ_TIMEOUT)?;
    r.first()
        .copied()
        .ok_or(Error::Protocol("empty USB speed response"))
}

/// Reset the parallel interface between the FX3 and the FPGA.
pub fn reset_gpif(dev: &UsbDevice) -> Result<(), Error> {
    dev.vendor_out(vreq::GPIF_RESET, 0, 0, &[0; 4], VREQ_TIMEOUT)?;
    Ok(())
}

/// Read `len` bytes from the board EEPROM starting at `addr`.
pub fn read_eeprom(dev: &UsbDevice, addr: u16, len: usize) -> Result<Vec<u8>, Error> {
    let r = dev.vendor_in(vreq::EEPROM_READ, 0, addr, len, VREQ_TIMEOUT)?;
    if r.len() != len {
        return Err(Error::Protocol("short EEPROM read"));
    }
    Ok(r)
}

/// Hash identifying a bitstream. The firmware stores the hash of the
/// loaded image so an identical image is not loaded twice.
pub fn bitstream_hash(data: &[u8]) -> u32 {
    let mut hash: u32 = 0;
    for &b in data {
        // Each byte is sign-extended before mixing.
        let ch = b as i8 as i32 as u32;
        hash ^= ch
            .wrapping_add(0x9E37_79B9)
            .wrapping_add(hash << 6)
            .wrapping_add(hash >> 2);
    }
    hash
}

fn wait_for_state(
    dev: &UsbDevice,
    want: Fx3State,
    max_polls: u32,
    abort_on_error: bool,
) -> Result<(), Error> {
    let mut last = Fx3State::Undefined;
    for _ in 0..max_polls {
        last = fx3_state(dev)?;
        if last == want {
            return Ok(());
        }
        if abort_on_error && matches!(last, Fx3State::Error | Fx3State::Undefined) {
            break;
        }
        std::thread::sleep(Duration::from_millis(10));
    }
    Err(Error::Fpga(format!(
        "timed out waiting for state {want:?}, device reports {last:?}"
    )))
}

/// Load a bitstream into the FPGA.
///
/// Unless `force` is set, the load is skipped when the firmware reports
/// that an image with the same hash is already running. Returns `true` if
/// the bitstream was uploaded and `false` if the load was skipped.
///
/// Handshake: probe the control-transfer size, clear the stored hash,
/// request configuration mode and wait for *ready*, send the start
/// request and wait for *configuring*, stream the image in transfer-size
/// chunks, wait for *running*, then store the new hash.
pub fn load_bitstream(dev: &UsbDevice, bitstream: &[u8], force: bool) -> Result<bool, Error> {
    if bitstream.is_empty() {
        return Err(Error::Fpga("empty bitstream".into()));
    }
    let hash = bitstream_hash(bitstream);

    if !force {
        let loaded = dev.vendor_in(vreq::GET_FPGA_HASH, 0, 0, 4, Duration::from_millis(500))?;
        if loaded.as_slice() == hash.to_le_bytes()
            && fx3_state(dev)? == Fx3State::Running
        {
            tracing::debug!("bitstream {hash:#010x} already loaded");
            return Ok(false);
        }
    }

    // Control transfers carry 512 bytes at SuperSpeed, 64 otherwise.
    let transfer_size: usize = if usb_speed(dev)? == 3 { 512 } else { 64 };
    let probe = dev.vendor_in(vreq::LOOP, 0, 0, transfer_size, VREQ_TIMEOUT)?;
    if probe.len() != transfer_size {
        return Err(Error::Fpga(format!(
            "control transfer size probe returned {} of {transfer_size} bytes",
            probe.len()
        )));
    }

    dev.vendor_out(vreq::SET_FPGA_HASH, 0, 0, &0u32.to_le_bytes(), VREQ_TIMEOUT)?;

    dev.vendor_out(vreq::FPGA_CONFIG, 0, 0, &[0], VREQ_TIMEOUT)?;
    wait_for_state(dev, Fx3State::FpgaReady, 500, true)?;

    dev.vendor_out(vreq::FPGA_START, 0, 0, &[0], VREQ_TIMEOUT)?;
    wait_for_state(dev, Fx3State::ConfiguringFpga, 1000, true)?;

    tracing::info!("loading FPGA bitstream ({} bytes)", bitstream.len());
    for chunk in bitstream.chunks(transfer_size) {
        let sent = dev.vendor_out(vreq::FPGA_DATA, 0, 0, chunk, Duration::from_secs(5))?;
        if sent != chunk.len() {
            return Err(Error::Fpga("short bitstream write".into()));
        }
    }

    wait_for_state(dev, Fx3State::Running, 500, true).map_err(|e| match e {
        Error::Fpga(msg) => Error::Fpga(format!(
            "FPGA did not start after the bitstream was sent ({msg}); \
             check that the bitstream matches the FPGA fitted to this board"
        )),
        other => other,
    })?;

    dev.vendor_out(vreq::SET_FPGA_HASH, 0, 0, &hash.to_le_bytes(), VREQ_TIMEOUT)?;
    Ok(true)
}

/// Settings-bus stream ID of the board-level (local) register block.
pub const SID_LOCAL: u32 = 0x40;
/// Settings-bus stream ID of radio 0.
pub const SID_RADIO0: u32 = 0x10;
/// Settings-bus stream ID of radio 1.
pub const SID_RADIO1: u32 = 0x20;

/// Settings register numbers. A write addresses a register by number; each
/// register is 32 bits wide.
pub mod sr {
    // Local block.
    /// SPI master: clock divider.
    pub const CORE_SPI_DIV: u32 = 8;
    /// SPI master: control word.
    pub const CORE_SPI_CTRL: u32 = 9;
    /// SPI master: data word; writing it starts a transaction.
    pub const CORE_SPI_DATA: u32 = 10;
    /// Board control: reference select, dual-channel mode, RFIC reset,
    /// band selects, antenna-switch swap.
    pub const CORE_MISC: u32 = 16;
    /// Time/PPS source select.
    pub const CORE_SYNC: u32 = 48;

    // Per-radio block.
    /// Antenna/amplifier switch state: idle.
    pub const ATR_IDLE: u32 = 12;
    /// Switch state: receive only.
    pub const ATR_RX: u32 = 13;
    /// Switch state: transmit only.
    pub const ATR_TX: u32 = 14;
    /// Switch state: full duplex.
    pub const ATR_FDX: u32 = 15;
    /// Switch pin direction.
    pub const ATR_DDR: u32 = 16;
    /// Switch automatic-mode disable mask.
    pub const ATR_DISABLE: u32 = 17;
    /// Loopback test register.
    pub const TEST: u32 = 21;
    /// Word driven to the RFIC transmit port while idle.
    pub const CODEC_IDLE: u32 = 22;
    /// Readback mux select.
    pub const READBACK: u32 = 32;
    /// Transmit error policy.
    pub const TX_ERROR_POLICY: u32 = 64;
    /// Transmit flow control: cycle window.
    pub const TX_FC_CYCLES: u32 = 66;
    /// Transmit flow control: packet window.
    pub const TX_FC_PACKETS: u32 = 67;
    /// Receive stream command.
    pub const RX_CMD: u32 = 96;
    /// Receive command time, upper word.
    pub const RX_TIME_HI: u32 = 97;
    /// Receive command time, lower word; writing it latches the command.
    pub const RX_TIME_LO: u32 = 98;
    /// Receive samples per packet.
    pub const RX_MAXLEN: u32 = 100;
    /// Stream ID applied to receive packets.
    pub const RX_SID: u32 = 101;
    /// Time counter value to load, upper word.
    pub const TIME_HI: u32 = 128;
    /// Time counter value to load, lower word.
    pub const TIME_LO: u32 = 129;
    /// Time counter load control.
    pub const TIME_CTRL: u32 = 130;
    /// Receive wire format.
    pub const RX_FMT: u32 = 136;
    /// Transmit wire format.
    pub const TX_FMT: u32 = 138;
    /// Receive DSP: frequency shift word.
    pub const RX_DSP_FREQ: u32 = 144;
    /// Receive DSP: output scaling.
    pub const RX_DSP_SCALE: u32 = 145;
    /// Receive DSP: decimation.
    pub const RX_DSP_DECIM: u32 = 146;
    /// Receive DSP: I/Q mux and inversion.
    pub const RX_DSP_MUX: u32 = 147;
    /// Transmit DSP: frequency shift word.
    pub const TX_DSP_FREQ: u32 = 184;
    /// Transmit DSP: input scaling.
    pub const TX_DSP_SCALE: u32 = 185;
    /// Transmit DSP: interpolation.
    pub const TX_DSP_INTERP: u32 = 186;
}

/// Readback addresses. The mux value is `addr / 8`; a 32-bit read returns
/// the upper half of the 64-bit word when `addr / 4` is odd.
pub mod rb {
    /// Loopback of the test register (radio block); signature and
    /// compatibility number (local block, 64 bits).
    pub const TEST: u32 = 0;
    /// Current time counter (radio block, 64 bits).
    pub const TIME_NOW: u32 = 8;
    /// Time counter value latched at the last PPS edge (radio block, 64 bits).
    pub const TIME_PPS: u32 = 16;
    /// SPI master readback (local block).
    pub const CORE_SPI: u32 = 8;
    /// Board control readback (local block). Bit 0: reference locked.
    pub const CORE_MISC: u32 = 16;
    /// Board status (local block). Bits 15:8: number of radio chains.
    pub const CORE_STATUS: u32 = 20;
    /// RFIC data-port readback (radio block, 64 bits): TX word in the
    /// upper half, RX word in the lower half.
    pub const CODEC: u32 = 24;
    /// Synthesizer lock status (local block). Bit 0: TX, bit 1: RX.
    pub const CORE_PLL: u32 = 24;
}

/// Bits of the board control register ([`sr::CORE_MISC`]).
pub mod misc {
    /// Reference select.
    pub const REF_SEL: u32 = 1 << 0;
    /// Dual-channel sample interface mode.
    pub const MIMO: u32 = 1 << 1;
    /// RFIC reset.
    pub const CODEC_ARST: u32 = 1 << 2;
    /// RX band select C (below 2.2 GHz).
    pub const RX_BANDSEL_C: u32 = 1 << 3;
    /// RX band select B (2.2 GHz to 4 GHz).
    pub const RX_BANDSEL_B: u32 = 1 << 4;
    /// RX band select A (above 4 GHz).
    pub const RX_BANDSEL_A: u32 = 1 << 5;
    /// TX band select B (below 2.5 GHz).
    pub const TX_BANDSEL_B: u32 = 1 << 6;
    /// TX band select A (above 2.5 GHz).
    pub const TX_BANDSEL_A: u32 = 1 << 7;
    /// Swap the antenna-switch outputs of the two radios.
    pub const SWAP_ATR: u32 = 1 << 8;
}

/// Antenna switch, amplifier and LED control bits of the per-radio
/// switch-state registers.
pub mod atr {
    /// TX amplifier enable.
    pub const TX_ENABLE: u32 = 1 << 7;
    /// TX/RX port switch: route to receiver.
    pub const SFDX_RX: u32 = 1 << 6;
    /// TX/RX port switch: route to transmitter.
    pub const SFDX_TX: u32 = 1 << 5;
    /// Receiver input switch: take the TX/RX port.
    pub const SRX_RX: u32 = 1 << 4;
    /// Receiver input switch: take the RX2 port.
    pub const SRX_TX: u32 = 1 << 3;
    /// RX2 LED.
    pub const LED_RX: u32 = 1 << 2;
    /// TX/RX LED, receive colour.
    pub const LED_TXRX_RX: u32 = 1 << 1;
    /// TX/RX LED, transmit colour.
    pub const LED_TXRX_TX: u32 = 1 << 0;

    /// No stream active.
    pub const STATE_OFF: u32 = SFDX_RX | SRX_TX;
    /// Receiving on the RX2 port.
    pub const STATE_RX2: u32 = SFDX_RX | SRX_TX | LED_RX;
    /// Receiving on the TX/RX port.
    pub const STATE_TXRX: u32 = SRX_RX | SRX_TX | LED_TXRX_RX;
    /// Transmitting on TX/RX while receiving on RX2.
    pub const STATE_FDX: u32 = TX_ENABLE | SFDX_RX | SFDX_TX | LED_TXRX_TX | LED_RX;
    /// Transmitting on TX/RX.
    pub const STATE_TX: u32 = TX_ENABLE | SFDX_RX | SFDX_TX | LED_TXRX_TX;
}

/// Status report for a transmit stream.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct TxEvent {
    /// Stream ID of the transmit stream the report belongs to
    /// ([`stream::SID_TX0`] or [`stream::SID_TX1`]).
    pub sid: u32,
    /// Event bits (`stream::TX_EVENT_*`).
    pub code: u32,
}

/// Build a settings-bus write command.
pub fn build_command(sid: u32, seq: u16, register: u32, value: u32) -> Vec<u8> {
    let mut header = PacketHeader::new(sid, seq, 8, None);
    header.context = true;
    let mut out = Vec::with_capacity(16);
    header.write(&mut out);
    out.extend_from_slice(&register.to_le_bytes());
    out.extend_from_slice(&value.to_le_bytes());
    out
}

/// A packet received on the settings-bus response endpoint.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Response {
    /// Acknowledgement of a command, with the 64-bit readback value.
    Ack {
        /// Stream ID of the block that acknowledged (unflipped).
        sid: u32,
        /// Sequence number of the acknowledged command.
        seq: u16,
        /// Readback value selected by the readback mux.
        readback: u64,
    },
    /// Transmit-stream status report.
    Tx(TxEvent),
    /// Anything else (e.g. serial-port data from an optional peripheral).
    Other,
}

/// Classify a packet from the response endpoint.
pub fn parse_response(buf: &[u8]) -> Result<Response, Error> {
    let (header, payload) = PacketHeader::parse(buf)?;
    let source = flip_sid(header.sid);
    let word = |i: usize| -> Option<u32> {
        payload
            .get(4 * i..4 * i + 4)
            .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
    };
    match source {
        SID_LOCAL | SID_RADIO0 | SID_RADIO1 => {
            let (hi, lo) = match (word(0), word(1)) {
                (Some(hi), Some(lo)) if payload.len() == 8 => (hi, lo),
                _ => return Err(Error::Protocol("malformed settings-bus acknowledgement")),
            };
            Ok(Response::Ack {
                sid: source,
                seq: header.seq,
                readback: (u64::from(hi) << 32) | u64::from(lo),
            })
        }
        stream::SID_TX0 | stream::SID_TX1 => Ok(Response::Tx(TxEvent {
            sid: source,
            code: word(0).ok_or(Error::Protocol("empty transmit status packet"))? & 0xFF,
        })),
        _ => Ok(Response::Other),
    }
}

/// Split a readback address into the mux value and whether a 32-bit read
/// takes the upper half of the 64-bit word.
pub fn readback_select(addr: u32) -> (u32, bool) {
    (addr / 8, (addr / 4) & 1 == 1)
}

/// The FPGA settings bus over the control bulk endpoints.
pub struct SettingsBus {
    out: BulkOut,
    inp: BulkIn,
    seq: [u16; 3],
    events: VecDeque<TxEvent>,
    ack_timeout: Duration,
}

impl SettingsBus {
    /// Create the bus over its command and response endpoints.
    pub fn new(out: BulkOut, inp: BulkIn) -> Self {
        Self {
            out,
            inp,
            seq: [0; 3],
            events: VecDeque::new(),
            ack_timeout: Duration::from_secs(2),
        }
    }

    fn seq_slot(sid: u32) -> Result<usize, Error> {
        match sid {
            SID_RADIO0 => Ok(0),
            SID_RADIO1 => Ok(1),
            SID_LOCAL => Ok(2),
            _ => Err(Error::InvalidArgument("unknown settings-bus stream ID")),
        }
    }

    /// Discard stale packets left on the response endpoint.
    pub fn flush(&mut self) {
        self.inp.flush(Duration::from_millis(50));
        self.events.clear();
    }

    /// Send one command and wait for its acknowledgement. Returns the
    /// 64-bit readback value carried by the acknowledgement.
    fn transact(&mut self, sid: u32, register: u32, value: u32) -> Result<u64, Error> {
        let slot = Self::seq_slot(sid)?;
        let seq = self.seq[slot];
        self.seq[slot] = (seq + 1) & 0xFFF;

        let mut buf = self.out.buffer();
        buf.extend_from_slice(&build_command(sid, seq, register, value));
        self.out.send_blocking(buf, self.ack_timeout)?;

        let deadline = Instant::now() + self.ack_timeout;
        loop {
            let remaining = deadline.saturating_duration_since(Instant::now());
            if remaining.is_zero() {
                return Err(Error::Timeout("settings-bus acknowledgement"));
            }
            let packet = self.inp.next_blocking(remaining).map_err(|e| match e {
                Error::Timeout(_) => Error::Timeout("settings-bus acknowledgement"),
                other => other,
            })?;
            let parsed = parse_response(&packet);
            self.inp.recycle(packet);
            match parsed? {
                Response::Ack {
                    sid: s,
                    seq: q,
                    readback,
                } if s == sid && q == seq => return Ok(readback),
                Response::Ack { .. } => {
                    // Acknowledgement of an earlier, abandoned command.
                    tracing::debug!("discarding stale settings-bus acknowledgement");
                }
                Response::Tx(event) => self.push_event(event),
                Response::Other => {}
            }
        }
    }

    fn push_event(&mut self, event: TxEvent) {
        if self.events.len() >= 1024 {
            self.events.pop_front();
        }
        self.events.push_back(event);
    }

    /// Write a settings register.
    pub fn poke32(&mut self, sid: u32, register: u32, value: u32) -> Result<(), Error> {
        self.transact(sid, register, value).map(|_| ())
    }

    /// Read a 64-bit readback word.
    pub fn peek64(&mut self, sid: u32, addr: u32) -> Result<u64, Error> {
        self.transact(sid, sr::READBACK, addr / 8)
    }

    /// Read a 32-bit readback value.
    pub fn peek32(&mut self, sid: u32, addr: u32) -> Result<u32, Error> {
        let (mux, upper) = readback_select(addr);
        let word = self.transact(sid, sr::READBACK, mux)?;
        Ok(if upper { (word >> 32) as u32 } else { word as u32 })
    }

    /// Take the transmit status reports collected so far without reading
    /// the response endpoint.
    pub fn take_tx_events(&mut self) -> Vec<TxEvent> {
        self.events.drain(..).collect()
    }

    /// Collect transmit status reports. Waits up to `wait` for traffic on
    /// the response endpoint, then returns everything received so far.
    pub fn poll_tx_events(&mut self, wait: Duration) -> Result<Vec<TxEvent>, Error> {
        let mut wait = wait;
        loop {
            match self.inp.next_blocking(wait) {
                Ok(packet) => {
                    let parsed = parse_response(&packet);
                    self.inp.recycle(packet);
                    if let Ok(Response::Tx(event)) = parsed {
                        self.push_event(event);
                    }
                    // Drain whatever else is already there without waiting
                    // any longer than the caller was prepared to.
                    wait = wait.min(Duration::from_millis(1));
                }
                Err(Error::Timeout(_)) => break,
                Err(e) => return Err(e),
            }
        }
        Ok(self.events.drain(..).collect())
    }

    /// Verify the settings bus of one block by writing a sequence of
    /// values to its test register and reading them back.
    pub fn loopback_test(&mut self, sid: u32) -> Result<(), Error> {
        let mut value: u32 = 0x1234_5678;
        for i in 0..16u32 {
            value = value.rotate_left(5) ^ (0x9E37_79B9u32.wrapping_mul(i + 1));
            self.poke32(sid, sr::TEST, value)?;
            if self.peek32(sid, rb::TEST)? != value {
                return Err(Error::Fpga("settings-bus register loopback mismatch".into()));
            }
        }
        Ok(())
    }
}

/// SPI slave-select mask of the AD9361.
pub const SPI_SLAVE_AD9361: u32 = 1 << 0;
/// SPI slave-select mask of the reference PLL (ADF4001).
pub const SPI_SLAVE_ADF4001: u32 = 1 << 1;
/// SPI divider for the AD9361 (1 MHz from the 100 MHz bus clock).
pub const SPI_DIV_AD9361: u32 = 49;
/// SPI divider for the reference PLL (10 kHz from the 100 MHz bus clock).
pub const SPI_DIV_ADF4001: u32 = 4999;

/// Build the SPI master control word: slave-select mask in bits 23:0, bit
/// count in bits 29:24, bit 30 = sample MISO on the rising edge, bit 31 =
/// drive MOSI on the falling edge.
pub fn spi_control_word(slave: u32, bits: u32, miso_rising: bool, mosi_falling: bool) -> u32 {
    (slave & 0x00FF_FFFF)
        | ((bits & 0x3F) << 24)
        | (u32::from(miso_rising) << 30)
        | (u32::from(mosi_falling) << 31)
}

/// The FPGA's SPI master, addressed through the local settings block and
/// bound to one slave device.
pub struct FpgaSpi<'a> {
    bus: &'a mut SettingsBus,
    cache: &'a mut SpiCache,
    slave: u32,
    divider: u32,
    miso_rising: bool,
    mosi_falling: bool,
}

/// Last divider and control word written to the SPI master, so they are
/// only rewritten when they change.
#[derive(Debug, Default, Clone, Copy)]
pub struct SpiCache {
    divider: Option<u32>,
    control: Option<u32>,
}

impl<'a> FpgaSpi<'a> {
    /// SPI master configured for the AD9361: 1 MHz, MOSI driven and MISO
    /// sampled on the falling edge.
    pub fn ad9361(bus: &'a mut SettingsBus, cache: &'a mut SpiCache) -> Self {
        Self {
            bus,
            cache,
            slave: SPI_SLAVE_AD9361,
            divider: SPI_DIV_AD9361,
            miso_rising: false,
            mosi_falling: true,
        }
    }

    /// SPI master configured for the ADF4001 reference PLL: 10 kHz, both
    /// edges rising.
    pub fn adf4001(bus: &'a mut SettingsBus, cache: &'a mut SpiCache) -> Self {
        Self {
            bus,
            cache,
            slave: SPI_SLAVE_ADF4001,
            divider: SPI_DIV_ADF4001,
            miso_rising: true,
            mosi_falling: false,
        }
    }
}

impl SpiMaster for FpgaSpi<'_> {
    fn transact(&mut self, word: u32, bits: u32, readback: bool) -> Result<u32, Error> {
        if self.cache.divider != Some(self.divider) {
            self.bus.poke32(SID_LOCAL, sr::CORE_SPI_DIV, self.divider)?;
            self.cache.divider = Some(self.divider);
        }
        let control = spi_control_word(self.slave, bits, self.miso_rising, self.mosi_falling);
        if self.cache.control != Some(control) {
            self.bus.poke32(SID_LOCAL, sr::CORE_SPI_CTRL, control)?;
            self.cache.control = Some(control);
        }
        // Data is shifted out MSB-first from the top of the register.
        self.bus
            .poke32(SID_LOCAL, sr::CORE_SPI_DATA, word << (32 - bits))?;
        if readback {
            self.bus.peek32(SID_LOCAL, rb::CORE_SPI)
        } else {
            Ok(0)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn golden_command_packet() {
        // Write 0x00000100 to register 16 of the local block, sequence 0.
        assert_eq!(
            build_command(SID_LOCAL, 0, sr::CORE_MISC, 0x0000_0100),
            [
                0x10, 0x00, 0x00, 0x80, // context, length 16, seq 0
                0x40, 0x00, 0x00, 0x00, // stream ID
                0x10, 0x00, 0x00, 0x00, // register number
                0x00, 0x01, 0x00, 0x00, // value
            ]
        );
        // Sequence number lands in bits 27:16.
        let p = build_command(SID_RADIO1, 0xABC, sr::READBACK, 3);
        assert_eq!(&p[..12], [0x10, 0x00, 0xBC, 0x8A, 0x20, 0, 0, 0, 0x20, 0, 0, 0]);
    }

    #[test]
    fn golden_acknowledgement() {
        // ACK from the local block for sequence 5, readback
        // 0xACE0BA5E_0010_0002.
        let ack = [
            0x10, 0x00, 0x05, 0x80, // context, length 16, seq 5
            0x00, 0x00, 0x40, 0x00, // flipped stream ID
            0x5E, 0xBA, 0xE0, 0xAC, // upper word
            0x02, 0x00, 0x10, 0x00, // lower word
        ];
        assert_eq!(
            parse_response(&ack).unwrap(),
            Response::Ack {
                sid: SID_LOCAL,
                seq: 5,
                readback: 0xACE0_BA5E_0010_0002
            }
        );
    }

    #[test]
    fn transmit_status_packets() {
        // Underflow report for TX stream 0.
        let underflow = [
            0x0C, 0x00, 0x00, 0x80, 0x00, 0x00, 0x50, 0x00, 0x02, 0x00, 0x00, 0x00,
        ];
        assert_eq!(
            parse_response(&underflow).unwrap(),
            Response::Tx(TxEvent {
                sid: stream::SID_TX0,
                code: stream::TX_EVENT_UNDERFLOW
            })
        );
        // Burst acknowledgement for TX stream 1, with a timestamp.
        let ack = [
            0x14, 0x00, 0x01, 0xA0, 0x00, 0x00, 0x60, 0x00, 0, 0, 0, 0, 0x10, 0, 0, 0, 0x01, 0,
            0, 0,
        ];
        assert_eq!(
            parse_response(&ack).unwrap(),
            Response::Tx(TxEvent {
                sid: stream::SID_TX1,
                code: stream::TX_EVENT_BURST_ACK
            })
        );
    }

    #[test]
    fn unexpected_response_packets() {
        // Unknown source.
        let other = [0x0C, 0x00, 0x00, 0x80, 0x00, 0x00, 0x30, 0x00, 0x41, 0, 0, 0];
        assert_eq!(parse_response(&other).unwrap(), Response::Other);
        // Acknowledgement with only one payload word.
        let short = [0x0C, 0x00, 0x00, 0x80, 0x00, 0x00, 0x10, 0x00, 1, 0, 0, 0];
        assert!(parse_response(&short).is_err());
        assert!(parse_response(&[0; 4]).is_err());
    }

    #[test]
    fn readback_address_decoding() {
        assert_eq!(readback_select(rb::TEST), (0, false));
        assert_eq!(readback_select(rb::CORE_SPI), (1, false));
        assert_eq!(readback_select(rb::CORE_MISC), (2, false));
        assert_eq!(readback_select(rb::CORE_STATUS), (2, true));
        assert_eq!(readback_select(rb::CORE_PLL), (3, false));
    }

    #[test]
    fn spi_control_words() {
        // AD9361: slave 1, 24 bits, MOSI on falling edge.
        assert_eq!(
            spi_control_word(SPI_SLAVE_AD9361, 24, false, true),
            0x9800_0001
        );
        // ADF4001: slave 2, 24 bits, MISO on rising edge.
        assert_eq!(
            spi_control_word(SPI_SLAVE_ADF4001, 24, true, false),
            0x5800_0002
        );
    }

    #[test]
    fn switch_state_values() {
        assert_eq!(atr::STATE_OFF, 0x48);
        assert_eq!(atr::STATE_RX2, 0x4C);
        assert_eq!(atr::STATE_TXRX, 0x1A);
        assert_eq!(atr::STATE_FDX, 0xE5);
        assert_eq!(atr::STATE_TX, 0xE1);
    }

    #[test]
    fn fx3_state_decoding() {
        assert_eq!(Fx3State::from(1), Fx3State::FpgaReady);
        assert_eq!(Fx3State::from(2), Fx3State::ConfiguringFpga);
        assert_eq!(Fx3State::from(4), Fx3State::Running);
        assert_eq!(Fx3State::from(6), Fx3State::Error);
        assert_eq!(Fx3State::from(9), Fx3State::Unknown(9));
    }

    #[test]
    fn bitstream_hash_values() {
        assert_eq!(bitstream_hash(&[]), 0);
        // One byte 0x01: 0 ^ (1 + 0x9E3779B9 + 0 + 0) = 0x9E3779BA.
        assert_eq!(bitstream_hash(&[0x01]), 0x9E37_79BA);
        // One byte 0xFF is sign-extended: 0xFFFFFFFF + 0x9E3779B9
        // = 0x9E3779B8 (wrapping).
        assert_eq!(bitstream_hash(&[0xFF]), 0x9E37_79B8);
        // Order matters.
        assert_ne!(bitstream_hash(&[1, 2]), bitstream_hash(&[2, 1]));
    }
}
