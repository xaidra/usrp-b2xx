//! FX3 firmware upload to RAM and re-enumeration.
//!
//! The FX3 USB controller boots into a bootloader that accepts a firmware
//! image over vendor request `0xA0`: each request writes a block of bytes
//! to the RAM address carried in `wValue` (low 16 bits) and `wIndex` (high
//! 16 bits). A final zero-length request with the program entry address
//! makes the bootloader jump to it. The device then drops off the bus and
//! re-enumerates running the loaded firmware.
//!
//! The firmware image is an opaque blob. Only its container is read here,
//! to recover the (address, bytes) download records; the payload itself is
//! never interpreted or modified. Two containers are accepted:
//!
//! * Intel HEX (record types 00, 01, 04, 05), and
//! * the Cypress FX3 boot image (`"CY"` header followed by
//!   length/address/data sections and a checksum).

use crate::transport::{self, UsbDevice};
use crate::Error;
use std::time::{Duration, Instant};

/// Vendor request: write firmware bytes to RAM / jump to entry point.
pub const VREQ_FIRMWARE_LOAD: u8 = 0xA0;
/// Largest payload sent in one firmware-load request.
pub const MAX_LOAD_CHUNK: usize = 2048;
/// Time the device is given to drop off the bus after the jump request.
pub const SETTLE_TIME: Duration = Duration::from_millis(1000);
/// Default time allowed for the device to reappear after firmware upload.
pub const REENUMERATION_TIMEOUT: Duration = Duration::from_secs(10);

/// Manufacturer strings reported once the device firmware is running.
pub const FIRMWARE_MANUFACTURERS: [&str; 2] = ["Ettus Research LLC", "National Instruments Corp."];

/// One step of a firmware download.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum DownloadRecord {
    /// Write `data` to RAM starting at `addr`.
    Write {
        /// 32-bit load address.
        addr: u32,
        /// Bytes to write.
        data: Vec<u8>,
    },
    /// Transfer execution to `entry`.
    Jump {
        /// Program entry address.
        entry: u32,
    },
}

/// One parsed Intel HEX record.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum HexRecord {
    /// Type 00: data at a 16-bit offset.
    Data {
        /// Offset within the current 64 KiB segment.
        offset: u16,
        /// Record payload.
        data: Vec<u8>,
    },
    /// Type 01: end of file.
    EndOfFile,
    /// Type 04: upper 16 bits of subsequent data addresses.
    ExtendedLinearAddress(u16),
    /// Type 05: 32-bit program entry address.
    StartLinearAddress(u32),
}

fn hex_err(line: usize, what: &'static str) -> Error {
    Error::Firmware(format!("Intel HEX line {line}: {what}"))
}

/// Parse a single Intel HEX record. `line_no` is used for error messages.
///
/// The record layout is `:LLAAAATT<data>CC`, all fields hexadecimal; the
/// byte sum of everything after the colon, including the checksum, must be
/// zero modulo 256.
pub fn parse_hex_record(line: &str, line_no: usize) -> Result<HexRecord, Error> {
    let line = line.trim();
    let body = line
        .strip_prefix(':')
        .ok_or_else(|| hex_err(line_no, "missing ':' start code"))?;
    if body.len() < 10 || body.len() % 2 != 0 || !body.is_ascii() {
        return Err(hex_err(line_no, "malformed record"));
    }
    let bytes = (0..body.len() / 2)
        .map(|i| u8::from_str_radix(&body[2 * i..2 * i + 2], 16))
        .collect::<Result<Vec<u8>, _>>()
        .map_err(|_| hex_err(line_no, "non-hexadecimal character"))?;

    let len = usize::from(bytes[0]);
    if bytes.len() != len + 5 {
        return Err(hex_err(line_no, "length field does not match record size"));
    }
    if bytes.iter().fold(0u8, |a, b| a.wrapping_add(*b)) != 0 {
        return Err(hex_err(line_no, "checksum mismatch"));
    }
    let offset = u16::from_be_bytes([bytes[1], bytes[2]]);
    let data = &bytes[4..4 + len];

    match bytes[3] {
        0x00 => Ok(HexRecord::Data {
            offset,
            data: data.to_vec(),
        }),
        0x01 => {
            if len != 0 {
                return Err(hex_err(line_no, "end-of-file record with data"));
            }
            Ok(HexRecord::EndOfFile)
        }
        0x04 => {
            if len != 2 || offset != 0 {
                return Err(hex_err(line_no, "malformed extended linear address record"));
            }
            Ok(HexRecord::ExtendedLinearAddress(u16::from_be_bytes([
                data[0], data[1],
            ])))
        }
        0x05 => {
            if len != 4 || offset != 0 {
                return Err(hex_err(line_no, "malformed start linear address record"));
            }
            Ok(HexRecord::StartLinearAddress(u32::from_be_bytes([
                data[0], data[1], data[2], data[3],
            ])))
        }
        _ => Err(hex_err(line_no, "unsupported record type")),
    }
}

/// Convert an Intel HEX image into download records. Data records map
/// one-to-one to RAM writes; the start-linear-address record becomes the
/// final jump.
pub fn parse_intel_hex(text: &str) -> Result<Vec<DownloadRecord>, Error> {
    let mut records = Vec::new();
    let mut upper: u32 = 0;
    let mut finished = false;
    for (i, line) in text.lines().enumerate() {
        if line.trim().is_empty() {
            continue;
        }
        if finished {
            return Err(hex_err(i + 1, "record after end-of-file"));
        }
        match parse_hex_record(line, i + 1)? {
            HexRecord::Data { offset, data } => {
                if !data.is_empty() {
                    records.push(DownloadRecord::Write {
                        addr: (upper << 16) | u32::from(offset),
                        data,
                    });
                }
            }
            HexRecord::ExtendedLinearAddress(u) => upper = u32::from(u),
            HexRecord::StartLinearAddress(entry) => records.push(DownloadRecord::Jump { entry }),
            HexRecord::EndOfFile => finished = true,
        }
    }
    if !finished {
        return Err(Error::Firmware("Intel HEX: missing end-of-file record".into()));
    }
    Ok(records)
}

/// Convert a Cypress FX3 boot image into download records.
///
/// Layout: bytes `"CY"`, an image control byte, an image type byte
/// (`0xB0` for a normal firmware image), then sections of
/// `u32 length-in-words, u32 address, data`. A zero length terminates the
/// list and is followed by the entry address and a 32-bit checksum (the
/// wrapping sum of all data words). All fields are little-endian.
pub fn parse_fx3_image(image: &[u8]) -> Result<Vec<DownloadRecord>, Error> {
    let err = |what: &str| Error::Firmware(format!("FX3 image: {what}"));
    if image.len() < 4 || &image[..2] != b"CY" {
        return Err(err("missing \"CY\" signature"));
    }
    if image[3] != 0xB0 {
        return Err(err("not a normal firmware image (type byte is not 0xB0)"));
    }
    let word = |pos: usize| -> Result<u32, Error> {
        image
            .get(pos..pos + 4)
            .map(|b| u32::from_le_bytes([b[0], b[1], b[2], b[3]]))
            .ok_or_else(|| err("truncated"))
    };

    let mut records = Vec::new();
    let mut checksum: u32 = 0;
    let mut pos = 4;
    loop {
        let words = word(pos)? as usize;
        let addr = word(pos + 4)?;
        pos += 8;
        if words == 0 {
            let expected = word(pos)?;
            if expected != checksum {
                return Err(err("checksum mismatch"));
            }
            records.push(DownloadRecord::Jump { entry: addr });
            return Ok(records);
        }
        let len = words.checked_mul(4).ok_or_else(|| err("section too large"))?;
        let data = image
            .get(pos..pos.checked_add(len).ok_or_else(|| err("section too large"))?)
            .ok_or_else(|| err("truncated section"))?;
        for w in data.chunks_exact(4) {
            checksum = checksum.wrapping_add(u32::from_le_bytes([w[0], w[1], w[2], w[3]]));
        }
        records.push(DownloadRecord::Write {
            addr,
            data: data.to_vec(),
        });
        pos += len;
    }
}

/// Parse a firmware image in either supported container, detected from
/// its first bytes.
pub fn parse_firmware(image: &[u8]) -> Result<Vec<DownloadRecord>, Error> {
    if image.starts_with(b"CY") {
        return parse_fx3_image(image);
    }
    let first = image.iter().find(|b| !b.is_ascii_whitespace());
    if first == Some(&b':') {
        let text = std::str::from_utf8(image)
            .map_err(|_| Error::Firmware("Intel HEX image is not ASCII".into()))?;
        return parse_intel_hex(text);
    }
    Err(Error::Firmware(
        "unrecognised firmware container (expected Intel HEX or FX3 boot image)".into(),
    ))
}

/// Split a 32-bit load address into the `(wValue, wIndex)` pair of a
/// firmware-load request.
pub fn load_address_fields(addr: u32) -> (u16, u16) {
    ((addr & 0xFFFF) as u16, (addr >> 16) as u16)
}

/// Send the download records to the bootloader. Writes larger than
/// [`MAX_LOAD_CHUNK`] are split. The jump request is sent last; the
/// bootloader may leave the bus before completing its status stage, so an
/// error on that request alone is not treated as a failure.
pub fn upload_firmware(dev: &UsbDevice, records: &[DownloadRecord]) -> Result<(), Error> {
    let timeout = Duration::from_secs(5);
    let mut jumped = false;
    for record in records {
        match record {
            DownloadRecord::Write { addr, data } => {
                if jumped {
                    return Err(Error::Firmware("data record after entry point".into()));
                }
                let mut addr = *addr;
                for chunk in data.chunks(MAX_LOAD_CHUNK) {
                    let (value, index) = load_address_fields(addr);
                    let sent = dev.vendor_out(VREQ_FIRMWARE_LOAD, value, index, chunk, timeout)?;
                    if sent != chunk.len() {
                        return Err(Error::Firmware(format!(
                            "short firmware write at {addr:#010x}"
                        )));
                    }
                    addr = addr.wrapping_add(chunk.len() as u32);
                }
            }
            DownloadRecord::Jump { entry } => {
                let (value, index) = load_address_fields(*entry);
                if let Err(e) = dev.vendor_out(VREQ_FIRMWARE_LOAD, value, index, &[], timeout) {
                    tracing::debug!("jump request ended with {e} (expected when the device leaves the bus)");
                }
                jumped = true;
            }
        }
    }
    if !jumped {
        return Err(Error::Firmware("image has no entry point record".into()));
    }
    Ok(())
}

/// True when `info` describes a B2xx whose device firmware is running (as
/// opposed to its bootloader, which reports the same VID:PID).
pub fn firmware_running(info: &nusb::DeviceInfo) -> bool {
    transport::is_b2xx(info.vendor_id(), info.product_id())
        && info
            .manufacturer_string()
            .map(|m| FIRMWARE_MANUFACTURERS.contains(&m))
            .unwrap_or(false)
}

/// True when `info` describes a device waiting for a firmware upload:
/// either a bare FX3 bootloader or a B2xx-identified bootloader.
pub fn needs_firmware(info: &nusb::DeviceInfo) -> bool {
    let (vid, pid) = (info.vendor_id(), info.product_id());
    transport::is_fx3_bootloader(vid, pid) || (transport::is_b2xx(vid, pid) && !firmware_running(info))
}

/// Find the first attached device that is either running device firmware
/// or waiting for an upload.
pub fn find_device() -> Result<Option<nusb::DeviceInfo>, Error> {
    let devices: Vec<_> = nusb::list_devices()?.collect();
    if let Some(d) = devices.iter().find(|d| firmware_running(d)) {
        return Ok(Some(d.clone()));
    }
    Ok(devices.into_iter().find(needs_firmware))
}

/// Wait for a device running the device firmware to appear on the bus.
/// When `serial` is given, only a device with that serial number matches.
pub fn wait_for_reenumeration(
    serial: Option<&str>,
    timeout: Duration,
) -> Result<nusb::DeviceInfo, Error> {
    let deadline = Instant::now() + timeout;
    loop {
        // Enumeration can fail transiently while the bus is changing.
        if let Ok(devices) = nusb::list_devices() {
            for d in devices {
                if !firmware_running(&d) {
                    continue;
                }
                if serial.is_none() || d.serial_number() == serial {
                    return Ok(d);
                }
            }
        }
        if Instant::now() >= deadline {
            return Err(Error::Timeout("device re-enumeration after firmware upload"));
        }
        std::thread::sleep(Duration::from_millis(100));
    }
}

/// Upload `firmware` to the bootloader described by `info` and wait for
/// the device to re-enumerate. Returns the re-enumerated device.
pub fn boot(info: &nusb::DeviceInfo, firmware: &[u8]) -> Result<nusb::DeviceInfo, Error> {
    let records = parse_firmware(firmware)?;
    {
        let dev = UsbDevice::open(info)?;
        tracing::info!(
            "uploading firmware to {:04x}:{:04x}",
            info.vendor_id(),
            info.product_id()
        );
        upload_firmware(&dev, &records)?;
    }
    std::thread::sleep(SETTLE_TIME);
    wait_for_reenumeration(None, REENUMERATION_TIMEOUT)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn golden_data_record() {
        // Standard example record: 16 bytes at offset 0x0100.
        let r = parse_hex_record(":10010000214601360121470136007EFE09D2190140", 1).unwrap();
        assert_eq!(
            r,
            HexRecord::Data {
                offset: 0x0100,
                data: vec![
                    0x21, 0x46, 0x01, 0x36, 0x01, 0x21, 0x47, 0x01, 0x36, 0x00, 0x7E, 0xFE, 0x09,
                    0xD2, 0x19, 0x01
                ],
            }
        );
    }

    #[test]
    fn golden_control_records() {
        assert_eq!(parse_hex_record(":00000001FF", 1).unwrap(), HexRecord::EndOfFile);
        // Upper address 0x4000: 02+00+00+04+40+00 = 0x46 -> checksum 0xBA.
        assert_eq!(
            parse_hex_record(":020000044000BA", 1).unwrap(),
            HexRecord::ExtendedLinearAddress(0x4000)
        );
        // Entry 0x40013818: 04+05+40+01+38+18 = 0x9A -> checksum 0x66.
        assert_eq!(
            parse_hex_record(":040000054001381866", 1).unwrap(),
            HexRecord::StartLinearAddress(0x4001_3818)
        );
        // Lower-case digits and surrounding whitespace are accepted.
        assert_eq!(
            parse_hex_record("  :020000044000ba\r", 1).unwrap(),
            HexRecord::ExtendedLinearAddress(0x4000)
        );
    }

    #[test]
    fn rejects_bad_records() {
        // Checksum off by one.
        assert!(parse_hex_record(":00000001FE", 3).is_err());
        // No start code.
        assert!(parse_hex_record("00000001FF", 1).is_err());
        // Length field larger than the record.
        assert!(parse_hex_record(":05000000AABB96", 1).is_err());
        // Non-hex character.
        assert!(parse_hex_record(":0000000G FF", 1).is_err());
        // Unsupported type 02 (extended segment address):
        // 02+00+00+02+12+00 = 0x16 -> checksum 0xEA.
        assert!(parse_hex_record(":020000021200EA", 1).is_err());
        // Odd number of digits.
        assert!(parse_hex_record(":00000001F", 1).is_err());
        let msg = parse_hex_record(":00000001FE", 3).unwrap_err().to_string();
        assert!(msg.contains("line 3"), "{msg}");
    }

    #[test]
    fn intel_hex_to_download_records() {
        // 04 record selects 0x4000xxxx; two data records; entry; EOF.
        // :04 0100 00 DEADBEEF -> 04+01+00+00+DE+AD+BE+EF = 0x33D -> 0xC3.
        // :02 0104 00 0102     -> 02+01+04+00+01+02 = 0x0A -> 0xF6.
        let text = ":020000044000BA\n\
                    :04010000DEADBEEFC3\n\
                    :020104000102F6\n\
                    :040000054001381866\n\
                    :00000001FF\n";
        let records = parse_intel_hex(text).unwrap();
        assert_eq!(
            records,
            vec![
                DownloadRecord::Write {
                    addr: 0x4000_0100,
                    data: vec![0xDE, 0xAD, 0xBE, 0xEF]
                },
                DownloadRecord::Write {
                    addr: 0x4000_0104,
                    data: vec![0x01, 0x02]
                },
                DownloadRecord::Jump { entry: 0x4001_3818 },
            ]
        );
        assert_eq!(parse_firmware(text.as_bytes()).unwrap(), records);
    }

    #[test]
    fn intel_hex_requires_eof_and_nothing_after_it() {
        assert!(parse_intel_hex(":020000044000BA\n").is_err());
        assert!(parse_intel_hex(":00000001FF\n:020000044000BA\n").is_err());
        assert!(parse_intel_hex(":00000001FF\n\n").unwrap().is_empty());
    }

    fn fx3_image() -> Vec<u8> {
        let mut img = vec![b'C', b'Y', 0x1C, 0xB0];
        // Section 1: 2 words at 0x40003000.
        img.extend_from_slice(&2u32.to_le_bytes());
        img.extend_from_slice(&0x4000_3000u32.to_le_bytes());
        img.extend_from_slice(&[0x01, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF]);
        // Section 2: 1 word at 0x40030000.
        img.extend_from_slice(&1u32.to_le_bytes());
        img.extend_from_slice(&0x4003_0000u32.to_le_bytes());
        img.extend_from_slice(&[0x10, 0x20, 0x30, 0x40]);
        // Terminator: entry 0x40003000, checksum
        // 0x00000001 + 0xFFFFFFFF + 0x40302010 = 0x40302010 (wrapping).
        img.extend_from_slice(&0u32.to_le_bytes());
        img.extend_from_slice(&0x4000_3000u32.to_le_bytes());
        img.extend_from_slice(&0x4030_2010u32.to_le_bytes());
        img
    }

    #[test]
    fn fx3_image_to_download_records() {
        let records = parse_firmware(&fx3_image()).unwrap();
        assert_eq!(
            records,
            vec![
                DownloadRecord::Write {
                    addr: 0x4000_3000,
                    data: vec![0x01, 0x00, 0x00, 0x00, 0xFF, 0xFF, 0xFF, 0xFF]
                },
                DownloadRecord::Write {
                    addr: 0x4003_0000,
                    data: vec![0x10, 0x20, 0x30, 0x40]
                },
                DownloadRecord::Jump { entry: 0x4000_3000 },
            ]
        );
    }

    #[test]
    fn fx3_image_rejects_corruption() {
        let good = fx3_image();
        let mut bad = good.clone();
        *bad.last_mut().unwrap() ^= 0x01;
        assert!(parse_fx3_image(&bad).is_err());
        let mut bad = good.clone();
        bad[3] = 0xB2;
        assert!(parse_fx3_image(&bad).is_err());
        assert!(parse_fx3_image(&good[..good.len() - 5]).is_err());
        assert!(parse_fx3_image(&good[..14]).is_err());
        assert!(parse_firmware(b"\x7fELF").is_err());
        assert!(parse_firmware(b"").is_err());
    }

    #[test]
    fn load_address_split() {
        assert_eq!(load_address_fields(0x4001_3818), (0x3818, 0x4001));
        assert_eq!(load_address_fields(0x0000_0100), (0x0100, 0x0000));
    }
}
