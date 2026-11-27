use nusb::transfer::{ControlOut, ControlType, Recipient};
use nusb::{Interface, MaybeFuture};
use std::time::Duration;

const RW_INTERNAL: u8 = 0xA0;
const CPUCS_ADDR_FX2LP: u16 = 0xE600;

#[derive(Debug, Clone)]
pub struct HexSegment {
    pub addr: u16,
    pub data: Vec<u8>,
}

pub fn is_fx2lp_internal_ram(addr: u16, len: usize) -> bool {
    let end = usize::from(addr) + len;
    if addr <= 0x3FFF {
        end <= 0x4000
    } else if (0xE000..=0xE1FF).contains(&addr) {
        end <= 0xE200
    } else {
        false
    }
}

pub fn parse_ihex(hex: &str) -> Result<Vec<HexSegment>, String> {
    let mut segments: Vec<HexSegment> = Vec::new();
    let mut cur_addr: u16 = 0;
    let mut cur_data: Vec<u8> = Vec::new();

    for (line_no, raw_line) in hex.lines().enumerate() {
        let line = raw_line.trim();
        if line.is_empty() || line.starts_with('#') {
            continue;
        }
        if !line.starts_with(':') {
            return Err(format!("Line {}: not an Intel HEX record", line_no + 1));
        }
        let bytes = hex_decode_line(&line[1..])
            .map_err(|e| format!("Line {}: {}", line_no + 1, e))?;
        if bytes.len() < 5 {
            return Err(format!("Line {}: record too short", line_no + 1));
        }

        // Verify Intel HEX checksum (two's complement sum of all bytes == 0 mod 256)
        let checksum: u8 = bytes.iter().fold(0u8, |acc, &b| acc.wrapping_add(b));
        if checksum != 0 {
            return Err(format!("Line {}: checksum mismatch", line_no + 1));
        }

        let len = usize::from(bytes[0]);
        let offset = u16::from_be_bytes([bytes[1], bytes[2]]);
        let rec_type = bytes[3];
        if bytes.len() != len + 5 {
            return Err(format!("Line {}: length mismatch", line_no + 1));
        }

        match rec_type {
            0x00 => {
                let payload = &bytes[4..4 + len];
                if !is_fx2lp_internal_ram(offset, payload.len()) {
                    return Err(format!(
                        "Line {}: address 0x{:04X} (len {}) outside FX2LP internal RAM",
                        line_no + 1,
                        offset,
                        payload.len()
                    ));
                }
                let contiguous = !cur_data.is_empty()
                    && usize::from(cur_addr) + cur_data.len() == usize::from(offset)
                    && cur_data.len() + payload.len() <= 1023;
                if contiguous {
                    cur_data.extend_from_slice(payload);
                } else {
                    if !cur_data.is_empty() {
                        segments.push(HexSegment {
                            addr: cur_addr,
                            data: std::mem::take(&mut cur_data),
                        });
                    }
                    cur_addr = offset;
                    cur_data.extend_from_slice(payload);
                }
            }
            0x01 => break,
            other => {
                return Err(format!(
                    "Line {}: unsupported Intel HEX record type 0x{:02X}",
                    line_no + 1,
                    other
                ));
            }
        }
    }

    if !cur_data.is_empty() {
        segments.push(HexSegment {
            addr: cur_addr,
            data: cur_data,
        });
    }

    Ok(segments)
}

fn hex_decode_line(s: &str) -> Result<Vec<u8>, String> {
    if !s.len().is_multiple_of(2) {
        return Err("odd number of hex digits".to_string());
    }
    let mut out = Vec::with_capacity(s.len() / 2);
    let raw = s.as_bytes();
    for pair in raw.chunks_exact(2) {
        let hi = hex_nibble(pair[0])?;
        let lo = hex_nibble(pair[1])?;
        out.push((hi << 4) | lo);
    }
    Ok(out)
}

fn hex_nibble(b: u8) -> Result<u8, String> {
    match b {
        b'0'..=b'9' => Ok(b - b'0'),
        b'a'..=b'f' => Ok(b - b'a' + 10),
        b'A'..=b'F' => Ok(b - b'A' + 10),
        _ => Err(format!("invalid hex byte 0x{:02X}", b)),
    }
}

fn write_cpucs(interface: &Interface, run: bool) -> Result<(), String> {
    let val = [if run { 0x00 } else { 0x01 }];
    let res = interface
        .control_out(
            ControlOut {
                control_type: ControlType::Vendor,
                recipient: Recipient::Device,
                request: RW_INTERNAL,
                value: CPUCS_ADDR_FX2LP,
                index: 0,
                data: &val,
            },
            Duration::from_millis(1000),
        )
        .wait();

    match res {
        Ok(()) => Ok(()),
        // Device re-enumerates immediately on CPU reset release
        Err(_) if run => Ok(()),
        Err(e) => Err(format!("CPUCS write failed: {e}")),
    }
}

pub fn upload_fx2lp_firmware(interface: &Interface, hex: &str) -> Result<(), String> {
    let segments = parse_ihex(hex)?;
    write_cpucs(interface, false)?;

    for seg in &segments {
        let mut ok = false;
        let mut last_err = String::new();
        for _ in 0..5 {
            match interface
                .control_out(
                    ControlOut {
                        control_type: ControlType::Vendor,
                        recipient: Recipient::Device,
                        request: RW_INTERNAL,
                        value: seg.addr,
                        index: 0,
                        data: &seg.data,
                    },
                    Duration::from_millis(1000),
                )
                .wait()
            {
                Ok(()) => {
                    ok = true;
                    break;
                }
                Err(e) => {
                    last_err = e.to_string();
                }
            }
        }
        if !ok {
            return Err(format!(
                "Firmware write failed at 0x{:04X}: {last_err}",
                seg.addr
            ));
        }
    }

    write_cpucs(interface, true)?;
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parse_embedded_6022be_firmware() {
        let hex = include_str!("../../assets/dso6022be-firmware.hex");
        let segs = parse_ihex(hex).expect("valid ihex");
        assert!(!segs.is_empty(), "firmware must contain segments");
        let total_bytes: usize = segs.iter().map(|s| s.data.len()).sum();
        assert!(total_bytes > 1000, "unexpectedly tiny firmware: {total_bytes}");
        for s in &segs {
            assert!(
                is_fx2lp_internal_ram(s.addr, s.data.len()),
                "segment at 0x{:04X} out of FX2LP RAM",
                s.addr
            );
        }
    }
}
