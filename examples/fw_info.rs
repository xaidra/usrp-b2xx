//! Print the download records of an FX3 firmware image (Intel HEX or FX3
//! boot image) without touching any device.
//!
//! ```text
//! cargo run --example fw_info -- usrp_b200_fw.hex
//! ```
use usrp_b2xx::boot::{parse_firmware, DownloadRecord};

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let path = std::env::args().nth(1).ok_or("usage: fw_info <image>")?;
    let records = parse_firmware(&std::fs::read(&path)?)?;
    let mut writes = 0usize;
    let mut bytes = 0usize;
    let (mut lo, mut hi) = (u32::MAX, 0u32);
    for record in &records {
        match record {
            DownloadRecord::Write { addr, data } => {
                writes += 1;
                bytes += data.len();
                lo = lo.min(*addr);
                hi = hi.max(addr.wrapping_add(data.len() as u32));
            }
            DownloadRecord::Jump { entry } => println!("entry point {entry:#010x}"),
        }
    }
    println!("{writes} write records, {bytes} bytes, {lo:#010x}..{hi:#010x}");
    Ok(())
}
