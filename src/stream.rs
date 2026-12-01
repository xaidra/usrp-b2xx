//! Sample stream framing and conversion.
//!
//! Samples travel between host and FPGA in packets with a compact header:
//! two little-endian 32-bit words, optionally followed by a 64-bit
//! timestamp, then the payload.
//!
//! ```text
//! word 0   bit 31     context flag (0 = sample data, 1 = control/status)
//!          bit 29     timestamp present
//!          bit 28     end of burst
//!          bits 27:16 12-bit sequence number
//!          bits 15:0  packet length in bytes, header included
//! word 1   stream ID
//! [word 2] timestamp, upper 32 bits   (only if bit 29 is set)
//! [word 3] timestamp, lower 32 bits
//! payload  ...
//! ```
//!
//! Sample payloads use the `sc16` wire format: one little-endian 32-bit
//! item per complex sample, I in bits 31:16 and Q in bits 15:0, i.e. the
//! byte order on the wire is `Q.lo Q.hi I.lo I.hi`. The caller-facing
//! format is `Complex<f32>` with full scale at ±1.0.
//!
//! Status packets (context flag set) on the receive stream report
//! overflow; status packets for a transmit stream report burst
//! completion, underflow and sequence errors.

use crate::{Channel, Error};
use num_complex::Complex;
use std::sync::atomic::{AtomicU64, Ordering};
use std::sync::Arc;
use tokio::sync::mpsc;

/// Stream ID of receive samples from radio 0.
pub const SID_RX0: u32 = 0x0000_00A0;
/// Stream ID of receive samples from radio 1.
pub const SID_RX1: u32 = 0x0000_00B0;
/// Stream ID of transmit samples to radio 0.
pub const SID_TX0: u32 = 0x0000_0050;
/// Stream ID of transmit samples to radio 1.
pub const SID_TX1: u32 = 0x0000_0060;

/// Size of the header without a timestamp, in bytes.
pub const HEADER_LEN: usize = 8;
/// Size of the header with a timestamp, in bytes.
pub const HEADER_LEN_WITH_TIME: usize = 16;
/// Bytes per complex sample on the wire.
pub const BYTES_PER_SAMPLE: usize = 4;
/// Samples per receive packet. With a timestamped header this gives
/// 16360-byte packets: the largest the link carries, to keep the number
/// of USB transfers per second low at high sample rates. The size is not
/// a multiple of the USB packet size, so every packet terminates its
/// bulk transfer with a short packet.
pub const RX_SAMPLES_PER_PACKET: usize = 4086;
/// Maximum samples per transmit packet. As for receive, the largest
/// packet the link carries keeps the transfer rate low at high sample
/// rates.
pub const TX_SAMPLES_PER_PACKET: usize = 4086;

/// Scale factor from a wire sample to `f32` full scale.
pub const SC16_TO_F32: f32 = 1.0 / 32767.0;
/// Scale factor from `f32` full scale to a wire sample.
pub const F32_TO_SC16: f32 = 32767.0;

/// Receive status code: samples were dropped in the device.
pub const RX_CODE_OVERFLOW: u32 = 0x8;
/// Receive status code: a timed command arrived after its time.
pub const RX_CODE_LATE_COMMAND: u32 = 0x2;

/// Transmit status bit: burst completed.
pub const TX_EVENT_BURST_ACK: u32 = 0x01;
/// Transmit status bit: underflow between packets.
pub const TX_EVENT_UNDERFLOW: u32 = 0x02;
/// Transmit status bit: packet sequence error.
pub const TX_EVENT_SEQ_ERROR: u32 = 0x04;
/// Transmit status bit: packet timestamp was in the past.
pub const TX_EVENT_TIME_ERROR: u32 = 0x08;
/// Transmit status bit: underflow inside a packet.
pub const TX_EVENT_UNDERFLOW_IN_PACKET: u32 = 0x10;
/// Transmit status bit: sequence error inside a burst.
pub const TX_EVENT_SEQ_ERROR_IN_BURST: u32 = 0x20;

/// Swap the source and destination halves of a stream ID. Responses carry
/// the stream ID of the request with its halves exchanged.
pub const fn flip_sid(sid: u32) -> u32 {
    sid.rotate_left(16)
}

/// Parsed packet header.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct PacketHeader {
    /// Context flag: set for control/status packets, clear for samples.
    pub context: bool,
    /// End-of-burst flag.
    pub eob: bool,
    /// 12-bit sequence number.
    pub seq: u16,
    /// Total packet length in bytes, header included.
    pub length: u16,
    /// Stream ID.
    pub sid: u32,
    /// Timestamp in sample-clock ticks, if present.
    pub timestamp: Option<u64>,
}

impl PacketHeader {
    /// Header for a packet carrying `payload_len` payload bytes.
    pub fn new(sid: u32, seq: u16, payload_len: usize, timestamp: Option<u64>) -> Self {
        let hdr = if timestamp.is_some() {
            HEADER_LEN_WITH_TIME
        } else {
            HEADER_LEN
        };
        Self {
            context: false,
            eob: false,
            seq: seq & 0xFFF,
            length: (hdr + payload_len) as u16,
            sid,
            timestamp,
        }
    }

    /// Length of this header on the wire, in bytes.
    pub fn header_len(&self) -> usize {
        if self.timestamp.is_some() {
            HEADER_LEN_WITH_TIME
        } else {
            HEADER_LEN
        }
    }

    /// Append the wire encoding of the header to `out`.
    pub fn write(&self, out: &mut Vec<u8>) {
        let word0 = u32::from(self.length)
            | (u32::from(self.seq & 0xFFF) << 16)
            | (u32::from(self.eob) << 28)
            | (u32::from(self.timestamp.is_some()) << 29)
            | (u32::from(self.context) << 31);
        out.extend_from_slice(&word0.to_le_bytes());
        out.extend_from_slice(&self.sid.to_le_bytes());
        if let Some(t) = self.timestamp {
            out.extend_from_slice(&((t >> 32) as u32).to_le_bytes());
            out.extend_from_slice(&(t as u32).to_le_bytes());
        }
    }

    /// Parse a packet from the start of `buf`. Returns the header and the
    /// payload slice. `buf` may be longer than the packet (transfer
    /// padding); it must not be shorter.
    pub fn parse(buf: &[u8]) -> Result<(Self, &[u8]), Error> {
        if buf.len() < HEADER_LEN {
            return Err(Error::Protocol("packet shorter than header"));
        }
        let word0 = le32(buf, 0);
        let sid = le32(buf, 4);
        let has_time = word0 & (1 << 29) != 0;
        let length = (word0 & 0xFFFF) as usize;
        let hdr = if has_time {
            HEADER_LEN_WITH_TIME
        } else {
            HEADER_LEN
        };
        if length < hdr || length > buf.len() {
            return Err(Error::Protocol("packet length field out of bounds"));
        }
        let timestamp =
            has_time.then(|| (u64::from(le32(buf, 8)) << 32) | u64::from(le32(buf, 12)));
        let header = Self {
            context: word0 & (1 << 31) != 0,
            eob: word0 & (1 << 28) != 0,
            seq: ((word0 >> 16) & 0xFFF) as u16,
            length: length as u16,
            sid,
            timestamp,
        };
        Ok((header, &buf[hdr..length]))
    }
}

fn le32(buf: &[u8], at: usize) -> u32 {
    u32::from_le_bytes([buf[at], buf[at + 1], buf[at + 2], buf[at + 3]])
}

/// Convert an `sc16` payload to `Complex<f32>`, appending to `out`. Each
/// component is multiplied by `scale`. Trailing bytes that do not form a
/// whole sample are ignored.
///
/// On little-endian hosts an aligned payload is reinterpreted in place as
/// `[i16; 2]` items without an intermediate copy; otherwise the bytes are
/// decoded one sample at a time.
pub fn sc16_to_cf32(payload: &[u8], scale: f32, out: &mut Vec<Complex<f32>>) {
    let whole = payload.len() / BYTES_PER_SAMPLE * BYTES_PER_SAMPLE;
    let payload = &payload[..whole];
    out.reserve(whole / BYTES_PER_SAMPLE);
    if cfg!(target_endian = "little") {
        if let Ok(items) = bytemuck::try_cast_slice::<u8, [i16; 2]>(payload) {
            // Item layout in memory: [Q, I].
            out.extend(
                items
                    .iter()
                    .map(|qi| Complex::new(f32::from(qi[1]) * scale, f32::from(qi[0]) * scale)),
            );
            return;
        }
    }
    out.extend(payload.chunks_exact(BYTES_PER_SAMPLE).map(|b| {
        let q = i16::from_le_bytes([b[0], b[1]]);
        let i = i16::from_le_bytes([b[2], b[3]]);
        Complex::new(f32::from(i) * scale, f32::from(q) * scale)
    }));
}

fn f32_to_i16(x: f32) -> i16 {
    // `as` saturates and maps NaN to zero.
    x.round() as i16
}

/// Convert `Complex<f32>` samples to an `sc16` payload, appending to
/// `out`. Each component is multiplied by `scale`, rounded to nearest and
/// saturated to the 16-bit range.
pub fn cf32_to_sc16(samples: &[Complex<f32>], scale: f32, out: &mut Vec<u8>) {
    out.reserve(samples.len() * BYTES_PER_SAMPLE);
    for s in samples {
        out.extend_from_slice(&f32_to_i16(s.im * scale).to_le_bytes());
        out.extend_from_slice(&f32_to_i16(s.re * scale).to_le_bytes());
    }
}

/// Receive stream command.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum StreamCommand {
    /// Stream until stopped.
    StartContinuous,
    /// Stop a continuous stream.
    StopContinuous,
    /// Stream exactly this many samples, then stop.
    NumSamplesAndDone(u32),
}

/// Encode a stream command word.
///
/// Bit 31: start immediately (otherwise at the programmed time); bit 30:
/// chain (another command follows); bit 29: reload (repeat the command);
/// bit 28: stop; bits 27:0: sample count.
pub fn stream_command_word(cmd: StreamCommand, now: bool) -> u32 {
    let word = match cmd {
        StreamCommand::StartContinuous => 0x6000_0001,
        StreamCommand::StopContinuous => 0x1000_0000,
        StreamCommand::NumSamplesAndDone(n) => n & 0x0FFF_FFFF,
    };
    word | (u32::from(now) << 31)
}

/// Number of samples to put in the next transmit packet given `remaining`
/// samples and a header of `header_len` bytes.
///
/// A packet whose total size is an exact multiple of the USB packet size
/// would not end its bulk transfer with a short packet, so such sizes are
/// avoided by carrying one sample over to the following packet.
pub fn tx_packet_samples(remaining: usize, header_len: usize) -> usize {
    let n = remaining.min(TX_SAMPLES_PER_PACKET);
    if n > 1 && (header_len + n * BYTES_PER_SAMPLE) % 512 == 0 {
        n - 1
    } else {
        n
    }
}

/// Build the transmit packets for one burst. Samples are split into
/// packets, sequence numbers are taken from (and advanced in) `seq`, and
/// the final packet has the end-of-burst flag set. `buffer` supplies an
/// empty `Vec` for each packet (to allow buffer reuse).
///
/// With `start` set, the first packet carries that time (in sample-clock
/// ticks) and the device holds the burst until its time counter reaches
/// it; the remaining packets follow contiguously. Without it the burst
/// starts as soon as the first packet arrives.
pub fn build_tx_burst(
    sid: u32,
    seq: &mut u16,
    samples: &[Complex<f32>],
    scale: f32,
    start: Option<u64>,
    mut buffer: impl FnMut() -> Vec<u8>,
) -> Vec<Vec<u8>> {
    let mut packets = Vec::with_capacity(samples.len() / TX_SAMPLES_PER_PACKET + 1);
    let mut rest = samples;
    let mut time = start;
    loop {
        let header_len = if time.is_some() {
            HEADER_LEN_WITH_TIME
        } else {
            HEADER_LEN
        };
        let n = tx_packet_samples(rest.len(), header_len);
        let (chunk, tail) = rest.split_at(n);
        let mut header = PacketHeader::new(sid, *seq, n * BYTES_PER_SAMPLE, time.take());
        header.eob = tail.is_empty();
        *seq = (*seq + 1) & 0xFFF;
        let mut buf = buffer();
        buf.clear();
        header.write(&mut buf);
        cf32_to_sc16(chunk, scale, &mut buf);
        packets.push(buf);
        rest = tail;
        if rest.is_empty() {
            return packets;
        }
    }
}

/// Build one transmit packet from `samples` (at most
/// [`TX_SAMPLES_PER_PACKET`]). `time` stamps the packet with a start
/// time; `eob` marks it as the end of the burst.
pub fn build_tx_packet(
    sid: u32,
    seq: u16,
    samples: &[Complex<f32>],
    scale: f32,
    time: Option<u64>,
    eob: bool,
) -> Vec<u8> {
    let mut header = PacketHeader::new(sid, seq, samples.len() * BYTES_PER_SAMPLE, time);
    header.eob = eob;
    let mut buf = Vec::with_capacity(header.header_len() + samples.len() * BYTES_PER_SAMPLE);
    header.write(&mut buf);
    cf32_to_sc16(samples, scale, &mut buf);
    buf
}

/// Overwrite the timestamp of a packet that was built with one. Returns
/// `false` (and leaves the packet alone) if the packet has no timestamp
/// field.
pub fn set_packet_time(packet: &mut [u8], time: u64) -> bool {
    if packet.len() < HEADER_LEN_WITH_TIME || packet[3] & 0x20 == 0 {
        return false;
    }
    packet[8..12].copy_from_slice(&((time >> 32) as u32).to_le_bytes());
    packet[12..16].copy_from_slice(&(time as u32).to_le_bytes());
    true
}

/// Period of the sequence used for sample-alignment calibration.
pub const ALIGNMENT_PERIOD: usize = 1024;

/// One period of the pseudo-random QPSK sequence used for sample-alignment
/// calibration. Each component is ±0.5 of full scale.
pub fn alignment_sequence() -> Vec<Complex<f32>> {
    // Linear congruential generator; two of its upper bits per sample.
    let mut x: u32 = 0x1234_5678;
    (0..ALIGNMENT_PERIOD)
        .map(|_| {
            x = x.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            let i = if x & (1 << 30) != 0 { 0.5 } else { -0.5 };
            let q = if x & (1 << 29) != 0 { 0.5 } else { -0.5 };
            Complex::new(i, q)
        })
        .collect()
}

/// Find the delay of a received copy of a periodic sequence.
///
/// `seq` is one period of a sequence whose first sample was sent at time
/// `sent` (in samples); `received` is a capture whose first sample was
/// taken at time `first`. Returns the delay in samples, modulo the period,
/// and the ratio of the best correlation magnitude to the next best (a
/// measure of how unambiguous the match is). The match is insensitive to
/// gain and to a constant phase rotation of the received copy.
pub fn sequence_delay(
    received: &[Complex<f32>],
    seq: &[Complex<f32>],
    first: u64,
    sent: u64,
) -> (usize, f32) {
    let p = seq.len();
    if p == 0 || received.is_empty() {
        return (0, 0.0);
    }
    let base = (first as i128 - sent as i128).rem_euclid(p as i128) as usize;
    let mut best = (0usize, 0.0f32);
    let mut second = 0.0f32;
    for delay in 0..p {
        let mut acc = Complex::new(0.0f32, 0.0);
        for (k, s) in received.iter().enumerate() {
            acc += s * seq[(base + k + p - delay) % p].conj();
        }
        let m = acc.norm();
        if m > best.1 {
            second = best.1;
            best = (delay, m);
        } else if m > second {
            second = m;
        }
    }
    (best.0, best.1 / second.max(f32::MIN_POSITIVE))
}

/// Delays one channel's sample stream by zero or one sample across
/// buffer boundaries, keeping buffer lengths and timestamps unchanged.
#[derive(Debug, Default, Clone, Copy)]
pub struct SampleDelay {
    carry: Option<Complex<f32>>,
}

impl SampleDelay {
    /// Apply a delay of `delay` samples (0 or 1) to `samples` in place.
    /// With a delay of one, the last sample is held back for the next
    /// buffer and the previously held sample is placed first; the very
    /// first buffer after a [`reset`](Self::reset) starts with a zero.
    pub fn apply(&mut self, delay: u8, samples: &mut [Complex<f32>]) {
        if delay == 0 || samples.is_empty() {
            return;
        }
        let last = samples[samples.len() - 1];
        samples.copy_within(..samples.len() - 1, 1);
        samples[0] = self.carry.unwrap_or(Complex::new(0.0, 0.0));
        self.carry = Some(last);
    }

    /// Forget the held sample (after a gap in the stream).
    pub fn reset(&mut self) {
        self.carry = None;
    }
}

/// Tracks the 12-bit sequence number of one receive stream.
#[derive(Debug, Default, Clone, Copy)]
pub struct SequenceTracker {
    next: Option<u16>,
}

impl SequenceTracker {
    /// Record a received sequence number. Returns the number of packets
    /// missing before it (0 when in sequence or on the first packet).
    pub fn check(&mut self, seq: u16) -> u16 {
        let seq = seq & 0xFFF;
        let missing = match self.next {
            Some(expected) => seq.wrapping_sub(expected) & 0xFFF,
            None => 0,
        };
        self.next = Some((seq + 1) & 0xFFF);
        missing
    }

    /// Forget the expected sequence number (after a stream restart).
    pub fn reset(&mut self) {
        self.next = None;
    }
}

/// A packet from the sample IN endpoint, classified.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum RxPacket<'a> {
    /// Sample data from a radio.
    Samples {
        /// Radio index (0 or 1).
        radio: usize,
        /// 12-bit sequence number.
        seq: u16,
        /// Time of the first sample in sample-clock ticks.
        timestamp: Option<u64>,
        /// `sc16` payload.
        payload: &'a [u8],
    },
    /// The radio's FIFO overflowed and it stopped streaming.
    Overflow {
        /// Radio index (0 or 1).
        radio: usize,
    },
    /// Any other status report from a radio.
    Status {
        /// Radio index (0 or 1).
        radio: usize,
        /// Status code (`RX_CODE_*`).
        code: u32,
    },
    /// A packet with a stream ID that is not a receive stream.
    Foreign,
}

/// Classify one packet from the sample IN endpoint.
pub fn classify_rx_packet(buf: &[u8]) -> Result<RxPacket<'_>, Error> {
    let (header, payload) = PacketHeader::parse(buf)?;
    let radio = match header.sid {
        SID_RX0 => 0,
        SID_RX1 => 1,
        _ => return Ok(RxPacket::Foreign),
    };
    if header.context {
        // The status code is the low byte of the first payload word.
        let code = match payload.get(..4) {
            Some(b) => u32::from_le_bytes([b[0], b[1], b[2], b[3]]) & 0xFF,
            None => return Err(Error::Protocol("empty receive status packet")),
        };
        return Ok(if code == RX_CODE_OVERFLOW {
            RxPacket::Overflow { radio }
        } else {
            RxPacket::Status { radio, code }
        });
    }
    Ok(RxPacket::Samples {
        radio,
        seq: header.seq,
        timestamp: header.timestamp,
        payload,
    })
}

/// One buffer of received samples.
#[derive(Debug, Clone, PartialEq)]
pub struct RxBuffer {
    /// Channel the samples were received on.
    pub channel: Channel,
    /// Time of the first sample in sample-clock ticks since the device
    /// time counter was started, if the packet carried a timestamp.
    /// Consecutive samples are one tick apart at 220 kS/s and above, and
    /// `Device::ticks_per_sample` ticks apart below.
    pub timestamp: Option<u64>,
    /// Baseband samples, full scale ±1.0.
    pub samples: Vec<Complex<f32>>,
}

/// Counters describing where gaps in a receive stream came from.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Default)]
pub struct RxStats {
    /// Overflow reports from the device: its FIFO filled because the host
    /// did not collect data fast enough, and streaming was restarted.
    pub device_overflows: u64,
    /// Gaps detected from the packet sequence numbers (one per gap,
    /// however many packets it spans), plus packets discarded as
    /// malformed.
    pub lost_packets: u64,
    /// Times a buffer was dropped on the host because the stream's queue
    /// was full (the consumer of [`RxStream`] is not keeping up). Further
    /// buffers dropped while that gap is still unreported are not counted
    /// again.
    pub queue_drops: u64,
}

#[derive(Debug, Default)]
pub(crate) struct RxCounters {
    pub device_overflows: AtomicU64,
    pub lost_packets: AtomicU64,
    pub queue_drops: AtomicU64,
}

/// Handle to a running receive stream.
///
/// Buffers are produced by a background reader and queued; call
/// [`recv`](Self::recv) to take them in order. Dropping the handle stops
/// the stream and releases the receive path.
pub struct RxStream {
    pub(crate) rx: mpsc::Receiver<Result<RxBuffer, Error>>,
    pub(crate) overflows: Arc<AtomicU64>,
    pub(crate) counters: Arc<RxCounters>,
    pub(crate) stop: Option<Box<dyn FnOnce() + Send>>,
}

impl RxStream {
    /// Wait for the next buffer.
    ///
    /// Returns `Err(Error::Overflow)` once for each discontinuity in the
    /// sample stream (device FIFO overflow, lost packets, or buffers
    /// dropped because the queue was full); streaming continues and the
    /// next call returns the samples that follow the gap. Returns
    /// `Err(Error::StreamClosed)` when the stream has ended.
    pub async fn recv(&mut self) -> Result<RxBuffer, Error> {
        match self.rx.recv().await {
            Some(item) => item,
            None => Err(Error::StreamClosed),
        }
    }

    /// Blocking variant of [`recv`](Self::recv) for use outside an async
    /// context.
    pub fn recv_blocking(&mut self) -> Result<RxBuffer, Error> {
        crate::transport::block_on(self.recv())
    }

    /// Wait for the next buffer and return only its samples.
    pub async fn next(&mut self) -> Result<Vec<Complex<f32>>, Error> {
        self.recv().await.map(|b| b.samples)
    }

    /// Total number of overflow events since the stream started.
    pub fn overflow_count(&self) -> u64 {
        self.overflows.load(Ordering::Relaxed)
    }

    /// Breakdown of the overflow events by cause.
    pub fn stats(&self) -> RxStats {
        RxStats {
            device_overflows: self.counters.device_overflows.load(Ordering::Relaxed),
            lost_packets: self.counters.lost_packets.load(Ordering::Relaxed),
            queue_drops: self.counters.queue_drops.load(Ordering::Relaxed),
        }
    }

    /// Stop streaming and wait for the receive path to be released.
    pub fn stop(mut self) {
        self.shutdown();
    }

    fn shutdown(&mut self) {
        self.rx.close();
        if let Some(stop) = self.stop.take() {
            stop();
        }
    }
}

impl Drop for RxStream {
    fn drop(&mut self) {
        self.shutdown();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn golden_control_header() {
        // Settings-bus write, sequence 0, stream ID 0x40, 16 bytes total:
        // word 0 = 0x80000010.
        let h = PacketHeader {
            context: true,
            eob: false,
            seq: 0,
            length: 16,
            sid: 0x40,
            timestamp: None,
        };
        let mut out = Vec::new();
        h.write(&mut out);
        assert_eq!(out, [0x10, 0x00, 0x00, 0x80, 0x40, 0x00, 0x00, 0x00]);
    }

    #[test]
    fn golden_data_header_with_time() {
        // Data packet, seq 0xABC, EOB, timestamp 0x0000000123456789,
        // 4 payload bytes -> length 20:
        // word 0 = 0x14 | 0xABC << 16 | 1 << 28 | 1 << 29 = 0x3ABC0014.
        let mut h = PacketHeader::new(SID_RX0, 0xABC, 4, Some(0x1_2345_6789));
        h.eob = true;
        let mut out = Vec::new();
        h.write(&mut out);
        let golden = [
            0x14, 0x00, 0xBC, 0x3A, // word 0
            0xA0, 0x00, 0x00, 0x00, // stream ID
            0x01, 0x00, 0x00, 0x00, // time, upper word
            0x89, 0x67, 0x45, 0x23, // time, lower word
        ];
        assert_eq!(out, golden);

        let mut packet = golden.to_vec();
        packet.extend_from_slice(&[1, 2, 3, 4]);
        // Transfer padding after the packet is ignored.
        packet.extend_from_slice(&[0xEE; 4]);
        let (parsed, payload) = PacketHeader::parse(&packet).unwrap();
        assert_eq!(parsed, h);
        assert_eq!(payload, [1, 2, 3, 4]);
    }

    #[test]
    fn golden_data_header_without_time() {
        // TX data, seq 5, 8 payload bytes -> length 16: word 0 = 0x00050010.
        let golden = [
            0x10, 0x00, 0x05, 0x00, 0x50, 0x00, 0x00, 0x00, 9, 9, 9, 9, 7, 7, 7, 7,
        ];
        let (h, payload) = PacketHeader::parse(&golden).unwrap();
        assert_eq!(
            h,
            PacketHeader {
                context: false,
                eob: false,
                seq: 5,
                length: 16,
                sid: SID_TX0,
                timestamp: None
            }
        );
        assert_eq!(payload.len(), 8);
        let mut out = Vec::new();
        h.write(&mut out);
        assert_eq!(out, golden[..8]);
    }

    #[test]
    fn parse_rejects_malformed_packets() {
        assert!(PacketHeader::parse(&[0; 7]).is_err());
        // Length field smaller than the header.
        assert!(PacketHeader::parse(&[4, 0, 0, 0, 0, 0, 0, 0]).is_err());
        // Length field larger than the buffer.
        assert!(PacketHeader::parse(&[32, 0, 0, 0, 0, 0, 0, 0]).is_err());
        // Timestamp flagged but buffer too short for it.
        assert!(PacketHeader::parse(&[12, 0, 0, 0x20, 0, 0, 0, 0, 0, 0, 0, 0]).is_err());
        // Header-only packet is valid.
        let (h, p) = PacketHeader::parse(&[8, 0, 0, 0, 0xB0, 0, 0, 0]).unwrap();
        assert_eq!((h.sid, p.len()), (SID_RX1, 0));
    }

    #[test]
    fn sid_flip() {
        assert_eq!(flip_sid(0x0000_0040), 0x0040_0000);
        assert_eq!(flip_sid(0x0000_0050), 0x0050_0000);
        assert_eq!(flip_sid(0x1234_5678), 0x5678_1234);
    }

    #[test]
    fn sc16_wire_order_and_endianness() {
        // I = 0x1234, Q = 0x5678 -> item 0x12345678 -> bytes 78 56 34 12.
        let mut out = Vec::new();
        cf32_to_sc16(
            &[Complex::new(0x1234 as f32, 0x5678 as f32)],
            1.0,
            &mut out,
        );
        assert_eq!(out, [0x78, 0x56, 0x34, 0x12]);

        let mut samples = Vec::new();
        sc16_to_cf32(&[0x78, 0x56, 0x34, 0x12], 1.0, &mut samples);
        assert_eq!(samples, [Complex::new(0x1234 as f32, 0x5678 as f32)]);

        // Negative values: I = -2 (0xFFFE), Q = 1.
        let mut samples = Vec::new();
        sc16_to_cf32(&[0x01, 0x00, 0xFE, 0xFF], 1.0, &mut samples);
        assert_eq!(samples, [Complex::new(-2.0, 1.0)]);
    }

    #[test]
    fn sc16_round_trip_all_alignments() {
        let samples: Vec<Complex<f32>> = (-50..50)
            .map(|k| Complex::new(k as f32 * 600.0, -(k as f32) * 321.0 + 7.0))
            .collect();
        let mut wire = Vec::new();
        cf32_to_sc16(&samples, 1.0, &mut wire);
        assert_eq!(wire.len(), samples.len() * 4);
        // Decode from both an even and an odd address so the aligned and
        // the byte-wise paths are both exercised.
        for offset in 0..2 {
            let mut shifted = vec![0u8; offset];
            shifted.extend_from_slice(&wire);
            let mut back = Vec::new();
            sc16_to_cf32(&shifted[offset..], 1.0, &mut back);
            assert_eq!(back, samples, "offset {offset}");
        }
    }

    #[test]
    fn sc16_full_scale_round_trip() {
        let samples = [
            Complex::new(1.0f32, -1.0),
            Complex::new(0.5, 0.25),
            Complex::new(0.0, -0.125),
        ];
        let mut wire = Vec::new();
        cf32_to_sc16(&samples, F32_TO_SC16, &mut wire);
        // 1.0 -> 32767 = 0x7FFF, -1.0 -> -32767 = 0x8001.
        assert_eq!(&wire[..4], [0x01, 0x80, 0xFF, 0x7F]);
        let mut back = Vec::new();
        sc16_to_cf32(&wire, SC16_TO_F32, &mut back);
        for (a, b) in samples.iter().zip(&back) {
            assert!((a - b).norm() < 1.0 / 32767.0, "{a} vs {b}");
        }
    }

    #[test]
    fn cf32_to_sc16_saturates_and_handles_nan() {
        let mut wire = Vec::new();
        cf32_to_sc16(
            &[Complex::new(2.0, -2.0), Complex::new(f32::NAN, 0.4 / 32767.0)],
            F32_TO_SC16,
            &mut wire,
        );
        assert_eq!(
            wire,
            [0x00, 0x80, 0xFF, 0x7F, /* NaN -> 0, 0.4 rounds to 0 */ 0, 0, 0, 0]
        );
    }

    #[test]
    fn sc16_ignores_partial_trailing_sample() {
        let mut out = Vec::new();
        sc16_to_cf32(&[1, 0, 2, 0, 9, 9], 1.0, &mut out);
        assert_eq!(out, [Complex::new(2.0, 1.0)]);
    }

    #[test]
    fn stream_command_words() {
        assert_eq!(
            stream_command_word(StreamCommand::StartContinuous, true),
            0xE000_0001
        );
        assert_eq!(
            stream_command_word(StreamCommand::StartContinuous, false),
            0x6000_0001
        );
        assert_eq!(
            stream_command_word(StreamCommand::StopContinuous, true),
            0x9000_0000
        );
        assert_eq!(
            stream_command_word(StreamCommand::NumSamplesAndDone(1000), true),
            0x8000_03E8
        );
        assert_eq!(
            stream_command_word(StreamCommand::NumSamplesAndDone(u32::MAX), false),
            0x0FFF_FFFF
        );
    }

    #[test]
    fn tx_packet_sizes_avoid_usb_packet_multiples() {
        assert_eq!(tx_packet_samples(10_000, HEADER_LEN), 4086);
        assert_eq!(tx_packet_samples(100, HEADER_LEN), 100);
        // 8 + 126 * 4 = 512 and 8 + 254 * 4 = 1024 are avoided.
        assert_eq!(tx_packet_samples(126, HEADER_LEN), 125);
        assert_eq!(tx_packet_samples(254, HEADER_LEN), 253);
        assert_eq!(tx_packet_samples(1, HEADER_LEN), 1);
        assert_eq!(tx_packet_samples(0, HEADER_LEN), 0);
    }

    #[test]
    fn tx_burst_framing() {
        let samples = vec![Complex::new(0.5f32, -0.5); 4086 + 254];
        let mut seq = 0xFFE;
        let packets = build_tx_burst(SID_TX1, &mut seq, &samples, F32_TO_SC16, None, Vec::new);
        // 4086, then 254 split into 253 + 1.
        assert_eq!(packets.len(), 3);
        let mut total = 0;
        let expected_seq = [0xFFE, 0xFFF, 0x000];
        for (i, p) in packets.iter().enumerate() {
            let (h, payload) = PacketHeader::parse(p).unwrap();
            assert_eq!(usize::from(h.length), p.len());
            assert_eq!(h.sid, SID_TX1);
            assert_eq!(h.seq, expected_seq[i]);
            assert!(!h.context);
            assert_eq!(h.timestamp, None);
            assert_eq!(h.eob, i == 2);
            assert_ne!(p.len() % 512, 0);
            total += payload.len() / 4;
        }
        assert_eq!(total, samples.len());
        assert_eq!(seq, 0x001);
        // 0.5 * 32767 = 16383.5 -> 16384 = 0x4000; -16384 = 0xC000.
        assert_eq!(&packets[0][8..12], [0x00, 0xC0, 0x00, 0x40]);
    }

    #[test]
    fn timed_burst_carries_time_on_first_packet_only() {
        // 3 samples at tick 0x0000_0002_0000_0010 on TX stream 0, seq 9.
        let samples = [
            Complex::new(1.0f32, 0.0),
            Complex::new(0.0, 1.0),
            Complex::new(-1.0, 0.0),
        ];
        let mut seq = 9;
        let packets = build_tx_burst(
            SID_TX0,
            &mut seq,
            &samples,
            F32_TO_SC16,
            Some(0x0000_0002_0000_0010),
            Vec::new,
        );
        assert_eq!(packets.len(), 1);
        // Length 16 + 12 = 28 = 0x1C; flags: time (bit 29) and end of
        // burst (bit 28) -> word 0 = 0x3009001C.
        assert_eq!(
            packets[0],
            [
                0x1C, 0x00, 0x09, 0x30, // word 0
                0x50, 0x00, 0x00, 0x00, // stream ID
                0x02, 0x00, 0x00, 0x00, // time, upper word
                0x10, 0x00, 0x00, 0x00, // time, lower word
                0x00, 0x00, 0xFF, 0x7F, // I = 32767, Q = 0
                0xFF, 0x7F, 0x00, 0x00, // I = 0, Q = 32767
                0x00, 0x00, 0x01, 0x80, // I = -32767, Q = 0
            ]
        );

        // A longer burst: only the first packet is timed, and the size
        // rule accounts for its longer header (16 + 4 * 124 = 512 is
        // avoided on the first packet, 8 + 4 * 126 = 512 on later ones).
        let samples = vec![Complex::new(0.0f32, 0.0); 4086 + 126];
        let mut seq = 0;
        let packets = build_tx_burst(SID_TX1, &mut seq, &samples, 1.0, Some(77), Vec::new);
        assert_eq!(packets.len(), 3);
        let (h0, p0) = PacketHeader::parse(&packets[0]).unwrap();
        assert_eq!((h0.timestamp, h0.eob, p0.len() / 4), (Some(77), false, 4086));
        assert_eq!(packets[0].len(), 16360);
        let (h1, p1) = PacketHeader::parse(&packets[1]).unwrap();
        assert_eq!((h1.timestamp, h1.eob, p1.len() / 4), (None, false, 125));
        let (h2, p2) = PacketHeader::parse(&packets[2]).unwrap();
        assert_eq!((h2.timestamp, h2.eob, p2.len() / 4), (None, true, 1));
        let short = vec![Complex::new(0.0f32, 0.0); 124];
        let packets = build_tx_burst(SID_TX1, &mut seq, &short, 1.0, Some(1), Vec::new);
        assert_eq!(packets.len(), 2);
        assert_ne!(packets[0].len() % 512, 0);
    }

    #[test]
    fn packet_time_can_be_rewritten() {
        let mut seq = 0;
        let samples = [Complex::new(0.25f32, -0.25); 4];
        let mut timed = build_tx_burst(SID_TX0, &mut seq, &samples, F32_TO_SC16, Some(0), Vec::new);
        assert!(set_packet_time(&mut timed[0], 0x0000_00AB_1234_5678));
        let (h, payload) = PacketHeader::parse(&timed[0]).unwrap();
        assert_eq!(h.timestamp, Some(0x0000_00AB_1234_5678));
        assert_eq!(payload.len(), 16);
        assert!(h.eob);
        // A packet without a timestamp field is left untouched.
        let mut plain = build_tx_burst(SID_TX0, &mut seq, &samples, F32_TO_SC16, None, Vec::new);
        let before = plain[0].clone();
        assert!(!set_packet_time(&mut plain[0], 99));
        assert_eq!(plain[0], before);
    }

    #[test]
    fn alignment_sequence_properties() {
        let seq = alignment_sequence();
        assert_eq!(seq.len(), ALIGNMENT_PERIOD);
        assert!(seq.iter().all(|s| s.re.abs() == 0.5 && s.im.abs() == 0.5));
        // Roughly balanced, and not a repetition of a shorter pattern.
        let ones = seq.iter().filter(|s| s.re > 0.0).count();
        assert!((400..=624).contains(&ones), "{ones}");
        assert_ne!(&seq[..512], &seq[512..]);
        // Deterministic.
        assert_eq!(seq, alignment_sequence());
    }

    #[test]
    fn sequence_delay_recovers_known_delays() {
        let seq = alignment_sequence();
        let p = seq.len() as u64;
        // A capture starting at `first` of a copy delayed by `delay`,
        // with a gain and a phase rotation applied.
        let capture = |first: u64, sent: u64, delay: u64, n: usize| -> Vec<Complex<f32>> {
            (0..n as u64)
                .map(|k| {
                    let idx = (first + k + 1000 * p - sent - delay) % p;
                    seq[idx as usize] * Complex::new(0.0, -0.37)
                })
                .collect()
        };
        for (first, sent, delay) in [(5000, 1234, 0), (5000, 1234, 85), (70_001, 99, 86), (4, 2000, 1023)] {
            let (d, margin) = sequence_delay(&capture(first, sent, delay, 2048), &seq, first, sent);
            assert_eq!(d as u64, delay, "first {first} sent {sent}");
            assert!(margin > 5.0, "margin {margin}");
        }
        // Adjacent delays are told apart.
        let a = sequence_delay(&capture(900, 0, 85, 2048), &seq, 900, 0).0;
        let b = sequence_delay(&capture(900, 0, 86, 2048), &seq, 900, 0).0;
        assert_eq!((a, b), (85, 86));
        // Degenerate inputs.
        assert_eq!(sequence_delay(&[], &seq, 0, 0), (0, 0.0));
        // Noise only: no clear winner.
        let noise: Vec<Complex<f32>> = (0..2048)
            .map(|k| Complex::new(((k * 7919) % 13) as f32 - 6.0, ((k * 104_729) % 11) as f32 - 5.0))
            .collect();
        assert!(sequence_delay(&noise, &seq, 0, 0).1 < 2.0);
    }

    #[test]
    fn sample_delay_shifts_across_buffers() {
        let c = |v: f32| Complex::new(v, -v);
        let mut d = SampleDelay::default();
        // No delay: untouched.
        let mut a = vec![c(1.0), c(2.0), c(3.0)];
        d.apply(0, &mut a);
        assert_eq!(a, [c(1.0), c(2.0), c(3.0)]);
        // One sample: first buffer starts with zero, last sample carried.
        d.apply(1, &mut a);
        assert_eq!(a, [c(0.0), c(1.0), c(2.0)]);
        let mut b = vec![c(4.0), c(5.0)];
        d.apply(1, &mut b);
        assert_eq!(b, [c(3.0), c(4.0)]);
        let mut e = vec![c(6.0)];
        d.apply(1, &mut e);
        assert_eq!(e, [c(5.0)]);
        // Empty buffers do not disturb the held sample.
        d.apply(1, &mut []);
        let mut f = vec![c(7.0), c(8.0)];
        d.apply(1, &mut f);
        assert_eq!(f, [c(6.0), c(7.0)]);
        // After a gap the held sample is dropped.
        d.reset();
        let mut g = vec![c(9.0), c(10.0)];
        d.apply(1, &mut g);
        assert_eq!(g, [c(0.0), c(9.0)]);
    }

    #[test]
    fn single_packet_builder_matches_burst_builder() {
        let samples = [Complex::new(0.5f32, -0.25); 5];
        // Middle of a stream: no time, no end-of-burst.
        let p = build_tx_packet(SID_TX1, 0x123, &samples, F32_TO_SC16, None, false);
        let (h, payload) = PacketHeader::parse(&p).unwrap();
        assert_eq!((h.sid, h.seq, h.eob, h.timestamp), (SID_TX1, 0x123, false, None));
        assert_eq!(payload.len(), 20);
        // First packet of a timed stream: 16-byte header.
        let p = build_tx_packet(SID_TX0, 0, &samples, F32_TO_SC16, Some(0x55), false);
        let (h, payload) = PacketHeader::parse(&p).unwrap();
        assert_eq!((h.timestamp, h.eob, payload.len()), (Some(0x55), false, 20));
        // A one-packet burst built either way is byte-identical.
        let mut seq = 7;
        let burst = build_tx_burst(SID_TX0, &mut seq, &samples, F32_TO_SC16, Some(9), Vec::new);
        assert_eq!(burst[0], build_tx_packet(SID_TX0, 7, &samples, F32_TO_SC16, Some(9), true));
    }

    #[test]
    fn empty_burst_is_a_single_eob_packet() {
        let mut seq = 7;
        let packets = build_tx_burst(SID_TX0, &mut seq, &[], F32_TO_SC16, None, Vec::new);
        assert_eq!(packets, vec![vec![0x08, 0x00, 0x07, 0x10, 0x50, 0, 0, 0]]);
        assert_eq!(seq, 8);
    }

    #[test]
    fn rx_packet_classification() {
        // Samples from radio 1, seq 3, timestamp 0x10, one sample.
        let data = [
            0x14, 0x00, 0x03, 0x20, 0xB0, 0, 0, 0, 0, 0, 0, 0, 0x10, 0, 0, 0, 1, 0, 2, 0,
        ];
        assert_eq!(
            classify_rx_packet(&data).unwrap(),
            RxPacket::Samples {
                radio: 1,
                seq: 3,
                timestamp: Some(0x10),
                payload: &[1, 0, 2, 0]
            }
        );
        // Overflow report from radio 0: context packet, code 8.
        let overflow = [
            0x14, 0x00, 0x00, 0xA0, 0xA0, 0, 0, 0, 0, 0, 0, 0, 0x99, 0, 0, 0, 0x08, 0, 0, 0,
        ];
        assert_eq!(
            classify_rx_packet(&overflow).unwrap(),
            RxPacket::Overflow { radio: 0 }
        );
        // Late-command report from radio 1, no timestamp.
        let late = [0x0C, 0x00, 0x00, 0x80, 0xB0, 0, 0, 0, 0x02, 0, 0, 0];
        assert_eq!(
            classify_rx_packet(&late).unwrap(),
            RxPacket::Status {
                radio: 1,
                code: RX_CODE_LATE_COMMAND
            }
        );
        // Not a receive stream ID.
        let foreign = [0x08, 0x00, 0x00, 0x00, 0x50, 0, 0, 0];
        assert_eq!(classify_rx_packet(&foreign).unwrap(), RxPacket::Foreign);
        // Status packet without a code word; truncated packet.
        assert!(classify_rx_packet(&[0x08, 0x00, 0x00, 0x80, 0xA0, 0, 0, 0]).is_err());
        assert!(classify_rx_packet(&data[..10]).is_err());
    }

    #[test]
    fn sequence_tracking() {
        let mut t = SequenceTracker::default();
        assert_eq!(t.check(0xFFE), 0);
        assert_eq!(t.check(0xFFF), 0);
        assert_eq!(t.check(0x000), 0);
        assert_eq!(t.check(0x003), 2);
        assert_eq!(t.check(0x004), 0);
        t.reset();
        assert_eq!(t.check(0x123), 0);
    }
}
