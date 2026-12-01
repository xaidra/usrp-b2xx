//! AD9361 register access.
//!
//! The RFIC is controlled through a 4-wire SPI port. Each transaction is a
//! 24-bit word: a 16-bit instruction (R/W flag, byte count, 10-bit register
//! address) followed by one data byte. On the B2xx the SPI master lives in
//! the FPGA and is reached through the FPGA settings bus, so a register
//! access is a small number of settings-bus transactions on the control
//! endpoints (see [`crate::fpga`]).
//!
//! Everything above this module talks to the chip through the
//! [`RegisterBus`] trait, which keeps the register-sequence logic
//! independent of the transport and lets it run against a recording bus
//! with no device attached.

use crate::Error;
use std::time::Duration;

/// Number of bits clocked per AD9361 SPI transaction.
pub const SPI_WORD_BITS: u32 = 24;

/// Highest valid AD9361 register address.
pub const MAX_REGISTER: u16 = 0x3FF;

/// Byte-wide register access to the AD9361.
pub trait RegisterBus {
    /// Write one register.
    fn write(&mut self, addr: u16, value: u8) -> Result<(), Error>;
    /// Read one register.
    fn read(&mut self, addr: u16) -> Result<u8, Error>;
    /// Wait for `dur` before the next access. Programming sequences call
    /// this for settling times and between lock/calibration polls.
    fn delay(&mut self, dur: Duration) {
        std::thread::sleep(dur);
    }
}

impl<T: RegisterBus + ?Sized> RegisterBus for &mut T {
    fn write(&mut self, addr: u16, value: u8) -> Result<(), Error> {
        (**self).write(addr, value)
    }
    fn read(&mut self, addr: u16) -> Result<u8, Error> {
        (**self).read(addr)
    }
    fn delay(&mut self, dur: Duration) {
        (**self).delay(dur)
    }
}

/// Build the 24-bit SPI word for a single-byte register write.
///
/// Layout (MSB first): bit 23 = 1 (write), bits 22:20 = 0 (one byte),
/// bits 17:8 = register address, bits 7:0 = data.
pub fn write_word(addr: u16, value: u8) -> u32 {
    0x0080_0000 | (u32::from(addr & MAX_REGISTER) << 8) | u32::from(value)
}

/// Build the 24-bit SPI word for a single-byte register read. The data
/// byte is returned in bits 7:0 of the word shifted back from the device.
pub fn read_word(addr: u16) -> u32 {
    u32::from(addr & MAX_REGISTER) << 8
}

/// A raw SPI master able to shift a word out and return the word shifted in.
pub trait SpiMaster {
    /// Shift `bits` bits of `word` out MSB-first. When `readback` is set the
    /// bits shifted in during the transaction are returned.
    fn transact(&mut self, word: u32, bits: u32, readback: bool) -> Result<u32, Error>;
}

/// [`RegisterBus`] implemented over a raw [`SpiMaster`].
pub struct SpiBus<M: SpiMaster> {
    master: M,
}

impl<M: SpiMaster> SpiBus<M> {
    /// Wrap an SPI master.
    pub fn new(master: M) -> Self {
        Self { master }
    }

    /// Access the wrapped SPI master.
    pub fn master_mut(&mut self) -> &mut M {
        &mut self.master
    }
}

impl<M: SpiMaster> RegisterBus for SpiBus<M> {
    fn write(&mut self, addr: u16, value: u8) -> Result<(), Error> {
        self.master
            .transact(write_word(addr, value), SPI_WORD_BITS, false)
            .map(|_| ())
    }

    fn read(&mut self, addr: u16) -> Result<u8, Error> {
        let word = self.master.transact(read_word(addr), SPI_WORD_BITS, true)?;
        Ok((word & 0xFF) as u8)
    }
}

/// Recording register bus used by the unit tests.
#[cfg(test)]
pub(crate) mod mock {
    use super::*;
    use std::collections::HashMap;

    /// One bus operation as seen by the device.
    #[derive(Debug, Clone, Copy, PartialEq, Eq)]
    pub(crate) enum Op {
        Write(u16, u8),
        Read(u16),
        Delay(Duration),
    }

    /// Records every operation. Reads return, in priority order: a queued
    /// one-shot value, a sticky override, or the last value written.
    #[derive(Default)]
    pub(crate) struct MockBus {
        pub ops: Vec<Op>,
        pub regs: HashMap<u16, u8>,
        pub sticky: HashMap<u16, u8>,
        pub queued: HashMap<u16, Vec<u8>>,
        /// When set, writes to the state request register update the
        /// state readback.
        pub model_ensm: bool,
    }

    impl MockBus {
        /// A bus that answers like a healthy, locked, idle device: product
        /// ID present, PLLs locked, charge-pump calibrations complete, state
        /// machine in ALERT and every self-clearing calibration bit already
        /// cleared.
        pub(crate) fn healthy() -> Self {
            let mut bus = Self::default();
            bus.sticky.insert(0x037, 0x0A);
            bus.sticky.insert(0x05E, 0x80);
            bus.sticky.insert(0x017, 0x05);
            bus.sticky.insert(0x244, 0x80);
            bus.sticky.insert(0x284, 0x80);
            bus.sticky.insert(0x247, 0x02);
            bus.sticky.insert(0x287, 0x02);
            bus.sticky.insert(0x016, 0x00);
            bus.sticky.insert(0x1EB, 0x18);
            bus.sticky.insert(0x1EC, 0x30);
            bus.sticky.insert(0x1E6, 0x01);
            bus.sticky.insert(0x0A3, 0x40);
            bus.model_ensm = true;
            bus
        }

        pub(crate) fn clear(&mut self) {
            self.ops.clear();
        }

        /// Only the register writes, in order.
        pub(crate) fn writes(&self) -> Vec<(u16, u8)> {
            self.ops
                .iter()
                .filter_map(|op| match op {
                    Op::Write(a, v) => Some((*a, *v)),
                    _ => None,
                })
                .collect()
        }
    }

    impl RegisterBus for MockBus {
        fn write(&mut self, addr: u16, value: u8) -> Result<(), Error> {
            self.ops.push(Op::Write(addr, value));
            self.regs.insert(addr, value);
            // Model the enable state machine: requests written to 0x014
            // are reflected in the state readback at 0x017.
            if addr == 0x014 {
                let state = match value {
                    0x21 => Some(0x0A), // FDD
                    0x01 | 0x05 => Some(0x05), // ALERT
                    0x00 => Some(0x00), // SLEEP/WAIT
                    _ => None,
                };
                if let (Some(state), true) = (state, self.model_ensm) {
                    self.sticky.insert(0x017, state);
                }
            }
            Ok(())
        }

        fn read(&mut self, addr: u16) -> Result<u8, Error> {
            self.ops.push(Op::Read(addr));
            if let Some(q) = self.queued.get_mut(&addr) {
                if !q.is_empty() {
                    return Ok(q.remove(0));
                }
            }
            if let Some(v) = self.sticky.get(&addr) {
                return Ok(*v);
            }
            Ok(self.regs.get(&addr).copied().unwrap_or(0))
        }

        fn delay(&mut self, dur: Duration) {
            self.ops.push(Op::Delay(dur));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn write_word_layout() {
        assert_eq!(write_word(0x000, 0x01), 0x80_0001);
        assert_eq!(write_word(0x3DF, 0x01), 0x83_DF01);
        assert_eq!(write_word(0x23A, 0x4A), 0x82_3A4A);
    }

    #[test]
    fn read_word_layout() {
        assert_eq!(read_word(0x037), 0x00_3700);
        assert_eq!(read_word(0x247), 0x02_4700);
    }

    struct Loop(Vec<(u32, u32, bool)>);
    impl SpiMaster for Loop {
        fn transact(&mut self, word: u32, bits: u32, readback: bool) -> Result<u32, Error> {
            self.0.push((word, bits, readback));
            Ok(0xFFFF_FF0A)
        }
    }

    #[test]
    fn spi_bus_formats_transactions() {
        let mut bus = SpiBus::new(Loop(Vec::new()));
        bus.write(0x045, 0x00).unwrap();
        assert_eq!(bus.read(0x037).unwrap(), 0x0A);
        assert_eq!(
            bus.master_mut().0,
            vec![(0x80_4500, 24, false), (0x00_3700, 24, true)]
        );
    }
}
