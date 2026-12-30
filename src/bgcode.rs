//! Native Prusa Binary G-code (`.bgcode`) v1 reader.
//!
//! Implements the `prusa3d/libbgcode` v1 container format with zero external Cargo
//! dependencies:
//! - File header (`"GCDE"` magic, version 1, optional IEEE CRC32 per block)
//! - Block parsing (FileMetadata, PrinterMetadata, PrintMetadata, SlicerMetadata,
//!   GCode, Thumbnail)
//! - Compression: None (0), Deflate/zlib (1), Heatshrink 11/4 (2), Heatshrink 12/4 (3)
//! - G-code encoding: Plain ASCII/UTF-8 (0), MeatPack (1), MeatPack with comments (2)
//!
//! Reconstructs standard text G-code by prepending `; key = value` comments from the
//! INI metadata blocks (enabling automatic machine/material inference) followed by the
//! concatenated decoded G-code blocks.

use std::fs;
use std::io::{Read, Write};
use std::process::{Command, Stdio};

/// 4-byte file magic for Prusa Binary G-code (`.bgcode`).
pub const BGCODE_MAGIC: &[u8; 4] = b"GCDE";

const BLOCK_FILE_METADATA: u16 = 0;
const BLOCK_GCODE: u16 = 1;
const BLOCK_SLICER_METADATA: u16 = 2;
const BLOCK_PRINTER_METADATA: u16 = 3;
const BLOCK_PRINT_METADATA: u16 = 4;
const BLOCK_THUMBNAIL: u16 = 5;

const COMP_NONE: u16 = 0;
const COMP_DEFLATE: u16 = 1;
const COMP_HEATSHRINK_11_4: u16 = 2;
const COMP_HEATSHRINK_12_4: u16 = 3;

const GCODE_ENC_NONE: u16 = 0;
const GCODE_ENC_MEATPACK: u16 = 1;
const GCODE_ENC_MEATPACK_COMMENTS: u16 = 2;

const META_ENC_INI: u16 = 0;

/// Returns `true` if `path` has a `.bgcode` extension (case-insensitive) or begins
/// with the 4-byte `GCDE` magic header.
pub fn is_bgcode(path: &str) -> bool {
    if path.to_ascii_lowercase().ends_with(".bgcode") {
        return true;
    }
    if let Ok(mut f) = fs::File::open(path) {
        let mut magic = [0u8; 4];
        if f.read_exact(&mut magic).is_ok() && &magic == BGCODE_MAGIC {
            return true;
        }
    }
    false
}

/// Read and decode a `.bgcode` file into standard text G-code.
pub fn decode_bgcode_file(path: &str) -> Result<String, String> {
    let bytes = fs::read(path).map_err(|e| format!("Failed to read '{path}': {e}"))?;
    decode_bgcode_bytes(&bytes).map_err(|e| format!("Failed to decode .bgcode '{path}': {e}"))
}

/// Decode a Prusa Binary G-code v1 byte buffer into standard text G-code.
pub fn decode_bgcode_bytes(data: &[u8]) -> Result<String, String> {
    if data.len() < 10 {
        return Err(format!(
            "file too short ({} bytes; expected at least 10-byte GCDE header)",
            data.len()
        ));
    }
    if &data[0..4] != BGCODE_MAGIC {
        return Err("invalid magic bytes (expected 'GCDE')".to_string());
    }

    let version = read_u32_le(data, 4)?;
    if version != 1 {
        return Err(format!("unsupported bgcode version {version} (expected 1)"));
    }

    let checksum_type = read_u16_le(data, 8)?;
    if checksum_type > 1 {
        return Err(format!(
            "unsupported checksum type {checksum_type} (expected 0=None or 1=CRC32)"
        ));
    }
    let has_crc32 = checksum_type == 1;

    let mut file_meta: Vec<String> = Vec::new();
    let mut printer_meta: Vec<String> = Vec::new();
    let mut print_meta: Vec<String> = Vec::new();
    let mut slicer_meta: Vec<String> = Vec::new();
    let mut gcode_chunks: Vec<String> = Vec::new();

    let mut off = 10usize;
    let mut block_idx = 0usize;

    while off < data.len() {
        let block_start = off;
        if off + 8 > data.len() {
            return Err(format!(
                "truncated block {block_idx} header at offset {off}"
            ));
        }

        let block_type = read_u16_le(data, off)?;
        let compression = read_u16_le(data, off + 2)?;
        let uncompressed_size = read_u32_le(data, off + 4)? as usize;
        off += 8;

        let payload_size = if compression != COMP_NONE {
            if off + 4 > data.len() {
                return Err(format!(
                    "truncated block {block_idx} compressed_size at offset {off}"
                ));
            }
            let cs = read_u32_le(data, off)? as usize;
            off += 4;
            cs
        } else {
            uncompressed_size
        };

        let (params_size, encoding) = match block_type {
            BLOCK_FILE_METADATA
            | BLOCK_GCODE
            | BLOCK_SLICER_METADATA
            | BLOCK_PRINTER_METADATA
            | BLOCK_PRINT_METADATA => {
                if off + 2 > data.len() {
                    return Err(format!(
                        "truncated block {block_idx} parameters at offset {off}"
                    ));
                }
                let enc = read_u16_le(data, off)?;
                (2usize, enc)
            }
            BLOCK_THUMBNAIL => {
                if off + 6 > data.len() {
                    return Err(format!(
                        "truncated thumbnail block {block_idx} parameters at offset {off}"
                    ));
                }
                (6usize, 0u16)
            }
            other => {
                return Err(format!(
                    "unsupported block type {other} at block {block_idx} (offset {block_start})"
                ));
            }
        };
        off += params_size;

        let payload_end = off
            .checked_add(payload_size)
            .ok_or_else(|| format!("block {block_idx} payload size overflow"))?;
        if payload_end > data.len() {
            return Err(format!(
                "truncated block {block_idx} payload (need {payload_size} bytes at offset {off}, file has {} bytes)",
                data.len()
            ));
        }
        let payload = &data[off..payload_end];
        off = payload_end;

        if has_crc32 {
            if off + 4 > data.len() {
                return Err(format!("truncated block {block_idx} CRC32 at offset {off}"));
            }
            let expected_crc = read_u32_le(data, off)?;
            let actual_crc = crc32_ieee(&data[block_start..off]);
            if actual_crc != expected_crc {
                return Err(format!(
                    "CRC32 mismatch in block {block_idx} (type {block_type}): expected 0x{expected_crc:08x}, got 0x{actual_crc:08x}"
                ));
            }
            off += 4;
        }

        if block_type == BLOCK_THUMBNAIL {
            block_idx += 1;
            continue;
        }

        let raw = decompress_block(payload, compression, uncompressed_size).map_err(|e| {
            format!("block {block_idx} (type {block_type}, comp {compression}): {e}")
        })?;

        match block_type {
            BLOCK_FILE_METADATA
            | BLOCK_PRINTER_METADATA
            | BLOCK_PRINT_METADATA
            | BLOCK_SLICER_METADATA => {
                if encoding != META_ENC_INI {
                    return Err(format!(
                        "unsupported metadata encoding {encoding} in block {block_idx}"
                    ));
                }
                let text = String::from_utf8_lossy(&raw).into_owned();
                match block_type {
                    BLOCK_FILE_METADATA => file_meta.push(text),
                    BLOCK_PRINTER_METADATA => printer_meta.push(text),
                    BLOCK_PRINT_METADATA => print_meta.push(text),
                    BLOCK_SLICER_METADATA => slicer_meta.push(text),
                    _ => unreachable!(),
                }
            }
            BLOCK_GCODE => {
                let decoded_text = match encoding {
                    GCODE_ENC_NONE => String::from_utf8_lossy(&raw).into_owned(),
                    GCODE_ENC_MEATPACK | GCODE_ENC_MEATPACK_COMMENTS => {
                        let unpacked = unpack_meatpack(&raw);
                        let raw_text = String::from_utf8_lossy(&unpacked);
                        normalize_meatpack_gcode(&raw_text)
                    }
                    other => {
                        return Err(format!(
                            "unsupported G-code encoding {other} in block {block_idx}"
                        ));
                    }
                };
                gcode_chunks.push(decoded_text);
            }
            _ => unreachable!(),
        }

        block_idx += 1;
    }

    if gcode_chunks.is_empty() {
        return Err("no G-code blocks found in .bgcode container".to_string());
    }

    let estimated_cap: usize = gcode_chunks.iter().map(|s| s.len()).sum::<usize>() + 4096;
    let mut out = String::with_capacity(estimated_cap);

    // Emit INI metadata as standard G-code comments so `infer_machine_from_gcode`
    // extracts printer model, bed shape, nozzle diameter, filament type, etc.
    for group in [&file_meta, &printer_meta, &print_meta, &slicer_meta] {
        for block_text in group {
            for raw_line in block_text.lines() {
                let line = raw_line.trim();
                if line.is_empty() {
                    continue;
                }
                if let Some((k, v)) = line.split_once('=') {
                    let key = k.trim();
                    let val = v.trim();
                    if key.eq_ignore_ascii_case("Producer") && !val.is_empty() {
                        out.push_str("; generated by ");
                        out.push_str(val);
                        out.push('\n');
                    }
                }
                if line.starts_with(';') {
                    out.push_str(line);
                } else {
                    out.push_str("; ");
                    out.push_str(line);
                }
                out.push('\n');
            }
        }
    }

    for chunk in gcode_chunks {
        out.push_str(&chunk);
    }

    Ok(out)
}

fn read_u16_le(data: &[u8], off: usize) -> Result<u16, String> {
    let bytes: [u8; 2] = data
        .get(off..off + 2)
        .ok_or_else(|| format!("unexpected EOF reading u16 at offset {off}"))?
        .try_into()
        .unwrap();
    Ok(u16::from_le_bytes(bytes))
}

fn read_u32_le(data: &[u8], off: usize) -> Result<u32, String> {
    let bytes: [u8; 4] = data
        .get(off..off + 4)
        .ok_or_else(|| format!("unexpected EOF reading u32 at offset {off}"))?
        .try_into()
        .unwrap();
    Ok(u32::from_le_bytes(bytes))
}

/// Standard IEEE 802.3 CRC32 (matches `zlib.crc32` and `libbgcode`).
fn crc32_ieee(data: &[u8]) -> u32 {
    let mut crc: u32 = 0xFFFF_FFFF;
    for &b in data {
        crc ^= b as u32;
        for _ in 0..8 {
            let mask = (crc & 1).wrapping_neg();
            crc = (crc >> 1) ^ (0xEDB8_8320 & mask);
        }
    }
    !crc
}

fn decompress_block(
    payload: &[u8],
    compression: u16,
    uncompressed_size: usize,
) -> Result<Vec<u8>, String> {
    match compression {
        COMP_NONE => Ok(payload.to_vec()),
        COMP_DEFLATE => decompress_deflate(payload),
        COMP_HEATSHRINK_11_4 => decompress_heatshrink(payload, uncompressed_size, 11, 4),
        COMP_HEATSHRINK_12_4 => decompress_heatshrink(payload, uncompressed_size, 12, 4),
        other => Err(format!("unsupported compression type {other}")),
    }
}

fn decompress_deflate(payload: &[u8]) -> Result<Vec<u8>, String> {
    let mut child = Command::new("python3")
        .arg("-c")
        .arg("import sys, zlib; sys.stdout.buffer.write(zlib.decompress(sys.stdin.buffer.read()))")
        .stdin(Stdio::piped())
        .stdout(Stdio::piped())
        .stderr(Stdio::piped())
        .spawn()
        .map_err(|e| {
            if e.kind() == std::io::ErrorKind::NotFound {
                "Deflate-compressed .bgcode blocks require 'python3' (stdlib zlib) on PATH."
                    .to_string()
            } else {
                format!("failed to invoke python3 for zlib decompression: {e}")
            }
        })?;

    if let Some(mut stdin) = child.stdin.take() {
        stdin
            .write_all(payload)
            .map_err(|e| format!("failed to stream compressed payload to python3: {e}"))?;
    }

    let output = child
        .wait_with_output()
        .map_err(|e| format!("failed waiting for python3 zlib decompression: {e}"))?;

    if !output.status.success() {
        let stderr = String::from_utf8_lossy(&output.stderr);
        return Err(format!("zlib decompression failed: {}", stderr.trim()));
    }

    Ok(output.stdout)
}

/// MSB-first bit reader for Heatshrink streams.
struct BitReader<'a> {
    data: &'a [u8],
    byte_pos: usize,
    bit_pos: u8, // 0..8, where 0 is the MSB of data[byte_pos]
}

impl<'a> BitReader<'a> {
    fn new(data: &'a [u8]) -> Self {
        Self {
            data,
            byte_pos: 0,
            bit_pos: 0,
        }
    }

    fn read_bits(&mut self, count: u8) -> Option<u32> {
        let mut val: u32 = 0;
        for _ in 0..count {
            if self.byte_pos >= self.data.len() {
                return None;
            }
            let bit = (self.data[self.byte_pos] >> (7 - self.bit_pos)) & 1;
            val = (val << 1) | (bit as u32);
            self.bit_pos += 1;
            if self.bit_pos == 8 {
                self.bit_pos = 0;
                self.byte_pos += 1;
            }
        }
        Some(val)
    }
}

/// Pure-Rust Heatshrink decoder (parameterized by `window_bits` and `lookahead_bits`).
///
/// Format: MSB-first bitstream where each symbol begins with a 1-bit tag:
/// - `1` followed by 8 bits: literal byte
/// - `0` followed by `window_bits` (distance - 1) and `lookahead_bits` (length - 1): backreference
fn decompress_heatshrink(
    input: &[u8],
    expected_len: usize,
    window_bits: u8,
    lookahead_bits: u8,
) -> Result<Vec<u8>, String> {
    let mut out = Vec::with_capacity(expected_len);
    let mut bits = BitReader::new(input);

    while out.len() < expected_len {
        let Some(tag) = bits.read_bits(1) else {
            break;
        };
        if tag == 1 {
            let Some(lit) = bits.read_bits(8) else {
                break;
            };
            out.push(lit as u8);
        } else {
            let Some(raw_idx) = bits.read_bits(window_bits) else {
                break;
            };
            let Some(raw_len) = bits.read_bits(lookahead_bits) else {
                break;
            };
            let dist = (raw_idx as usize) + 1;
            let count = (raw_len as usize) + 1;
            if dist > out.len() {
                return Err(format!(
                    "heatshrink backreference distance {dist} exceeds output length {}",
                    out.len()
                ));
            }
            for _ in 0..count {
                if out.len() >= expected_len {
                    break;
                }
                let b = out[out.len() - dist];
                out.push(b);
            }
        }
    }

    if out.len() != expected_len {
        return Err(format!(
            "heatshrink decoded {} bytes, expected {expected_len}",
            out.len()
        ));
    }

    Ok(out)
}

/// Pure-Rust MeatPack decoder (Prusa `libbgcode` / Scott Mudge MeatPack protocol).
fn unpack_meatpack(input: &[u8]) -> Vec<u8> {
    const MP_CMD_ENABLE_PACKING: u8 = 0xFB;
    const MP_CMD_DISABLE_PACKING: u8 = 0xFA;
    const MP_CMD_RESET_ALL: u8 = 0xF9;
    const MP_CMD_QUERY_CONFIG: u8 = 0xF8;
    const MP_CMD_ENABLE_NO_SPACES: u8 = 0xF7;
    const MP_CMD_DISABLE_NO_SPACES: u8 = 0xF6;

    const TABLE: [u8; 15] = [
        b'0', b'1', b'2', b'3', b'4', b'5', b'6', b'7', b'8', b'9', b'.', b' ', b'\n', b'G', b'X',
    ];

    #[derive(Clone, Copy, PartialEq, Eq)]
    enum FullWidthState {
        None,
        WaitBoth,
        WaitSecond,
        WaitFirstThen(u8),
    }

    let mut out = Vec::with_capacity(input.len() * 2);
    let mut packing = false;
    let mut no_spaces = false;
    let mut cmd_count: u8 = 0;
    let mut fw_state = FullWidthState::None;

    let unpack_nibble = |nib: u8, no_sp: bool| -> u8 {
        if nib == 11 && no_sp {
            b'E'
        } else {
            TABLE[nib as usize]
        }
    };

    let handle_data = |b: u8,
                       packing: bool,
                       no_spaces: bool,
                       fw_state: &mut FullWidthState,
                       out: &mut Vec<u8>| {
        if !packing {
            out.push(b);
            return;
        }
        match *fw_state {
            FullWidthState::WaitBoth => {
                out.push(b);
                *fw_state = FullWidthState::WaitSecond;
            }
            FullWidthState::WaitSecond => {
                out.push(b);
                *fw_state = FullWidthState::None;
            }
            FullWidthState::WaitFirstThen(hi) => {
                out.push(b);
                out.push(unpack_nibble(hi, no_spaces));
                *fw_state = FullWidthState::None;
            }
            FullWidthState::None => {
                let lo = b & 0x0F;
                let hi = (b >> 4) & 0x0F;
                match (lo == 0x0F, hi == 0x0F) {
                    (true, true) => {
                        *fw_state = FullWidthState::WaitBoth;
                    }
                    (true, false) => {
                        *fw_state = FullWidthState::WaitFirstThen(hi);
                    }
                    (false, true) => {
                        out.push(unpack_nibble(lo, no_spaces));
                        *fw_state = FullWidthState::WaitSecond;
                    }
                    (false, false) => {
                        out.push(unpack_nibble(lo, no_spaces));
                        out.push(unpack_nibble(hi, no_spaces));
                    }
                }
            }
        }
    };

    for &b in input {
        if b == 0xFF {
            if cmd_count < 2 {
                cmd_count += 1;
                continue;
            }
        }

        if cmd_count == 2 {
            cmd_count = 0;
            match b {
                MP_CMD_ENABLE_PACKING => packing = true,
                MP_CMD_DISABLE_PACKING => packing = false,
                MP_CMD_RESET_ALL => {
                    packing = false;
                    no_spaces = false;
                    fw_state = FullWidthState::None;
                }
                MP_CMD_QUERY_CONFIG => {}
                MP_CMD_ENABLE_NO_SPACES => no_spaces = true,
                MP_CMD_DISABLE_NO_SPACES => no_spaces = false,
                _ => {}
            }
            continue;
        }

        if cmd_count == 1 {
            cmd_count = 0;
            handle_data(0xFF, packing, no_spaces, &mut fw_state, &mut out);
        }

        handle_data(b, packing, no_spaces, &mut fw_state, &mut out);
    }

    if cmd_count == 1 {
        handle_data(0xFF, packing, no_spaces, &mut fw_state, &mut out);
    }

    out
}

/// Re-insert spaces between packed G-code words stripped by MeatPack `EnableNoSpaces`
/// (e.g. `G1X129.954Y102.504E.02468` -> `G1 X129.954 Y102.504 E.02468`) while
/// preserving comments, quoted strings, and text-bearing M-codes verbatim.
fn normalize_meatpack_gcode(text: &str) -> String {
    let mut out = String::with_capacity(text.len() + text.len() / 8);
    for line in text.split_inclusive('\n') {
        let trimmed = line.trim_start();
        if trimmed.is_empty() || trimmed.starts_with(';') {
            out.push_str(line);
            continue;
        }
        // Only normalize numeric G/T/M commands; leave free-text M-codes verbatim.
        let bytes = trimmed.as_bytes();
        let is_g_or_t = bytes.len() >= 2
            && (bytes[0] == b'G' || bytes[0] == b'T')
            && bytes[1].is_ascii_digit();
        let is_numeric_m = bytes.len() >= 2
            && bytes[0] == b'M'
            && bytes[1].is_ascii_digit()
            && !trimmed.starts_with("M115")
            && !trimmed.starts_with("M117")
            && !trimmed.starts_with("M118")
            && !trimmed.starts_with("M486")
            && !trimmed.starts_with("M862")
            && !trimmed.starts_with("M23")
            && !trimmed.starts_with("M28")
            && !trimmed.starts_with("M32");

        if !(is_g_or_t || is_numeric_m) {
            out.push_str(line);
            continue;
        }

        let mut in_comment = false;
        let mut in_quotes = false;
        let mut prev_num = false;
        for ch in line.chars() {
            if !in_quotes && ch == ';' {
                in_comment = true;
            }
            if !in_comment && ch == '"' {
                in_quotes = !in_quotes;
            }
            if !in_comment && !in_quotes && prev_num && ch.is_ascii_uppercase() {
                out.push(' ');
            }
            out.push(ch);
            prev_num = !in_comment && !in_quotes && (ch.is_ascii_digit() || ch == '.');
        }
    }
    out
}

#[cfg(test)]
mod tests {
    use super::*;

    fn push_bits(buf: &mut Vec<u8>, bit_buf: &mut u8, bit_count: &mut u8, val: u32, count: u8) {
        for i in (0..count).rev() {
            let bit = ((val >> i) & 1) as u8;
            *bit_buf = (*bit_buf << 1) | bit;
            *bit_count += 1;
            if *bit_count == 8 {
                buf.push(*bit_buf);
                *bit_buf = 0;
                *bit_count = 0;
            }
        }
    }

    #[test]
    fn test_heatshrink_literals_and_backref() {
        // Encode "G1 X10\nG1 X10\n" using 7 literals + 1 backreference (dist=7, len=7)
        let mut encoded = Vec::new();
        let mut bb = 0u8;
        let mut bc = 0u8;
        for &ch in b"G1 X10\n" {
            push_bits(&mut encoded, &mut bb, &mut bc, 1, 1);
            push_bits(&mut encoded, &mut bb, &mut bc, ch as u32, 8);
        }
        // Backref: tag=0, idx=(7-1)=6 (11 bits), len=(7-1)=6 (4 bits)
        push_bits(&mut encoded, &mut bb, &mut bc, 0, 1);
        push_bits(&mut encoded, &mut bb, &mut bc, 6, 11);
        push_bits(&mut encoded, &mut bb, &mut bc, 6, 4);
        if bc > 0 {
            encoded.push(bb << (8 - bc));
        }

        let decoded = decompress_heatshrink(&encoded, 14, 11, 4).unwrap();
        assert_eq!(decoded, b"G1 X10\nG1 X10\n");
    }

    #[test]
    fn test_meatpack_packed_no_spaces_and_full_width() {
        // Enable packing + enable no-spaces (nibble 11 => 'E'), then pack "G1X10.5E0.2Y20\n"
        let mut stream: Vec<u8> = vec![
            0xFF, 0xFF, 0xFB, // EnablePacking
            0xFF, 0xFF, 0xF7, // EnableNoSpaces
            // 'G'(13) + '1'(1) => (1<<4)|13 = 0x1D
            0x1D,
            // 'X'(14) + '1'(1) => (1<<4)|14 = 0x1E
            0x1E,
            // '0'(0) + '.'(10) => (10<<4)|0 = 0xA0
            0xA0,
            // '5'(5) + 'E'(11) => (11<<4)|5 = 0xB5
            0xB5,
            // '0'(0) + '.'(10) => 0xA0
            0xA0,
            // '2'(2) + full-width 'Y' => (0xF<<4)|2 = 0xF2, then b'Y'
            0xF2, b'Y',
            // '2'(2) + '0'(0) => 0x02
            0x02,
            // '\n'(12) + full-width ';' => (0xF<<4)|12 = 0xFC, then b';'
            0xFC, b';',
            // Both full-width 'A','B' => 0xFF (not followed by 0xFF), b'A', b'B'
            0xFF, b'A', b'B',
            // DisablePacking + literal "\n"
            0xFF, 0xFF, 0xFA, b'\n',
        ];
        let unpacked = unpack_meatpack(&stream);
        assert_eq!(
            String::from_utf8(unpacked).unwrap(),
            "G1X10.5E0.2Y20\n;AB\n"
        );
        // Also test ResetAll
        stream.extend_from_slice(&[0xFF, 0xFF, 0xF9, b'M', b'8', b'4']);
        let unpacked2 = unpack_meatpack(&stream);
        assert!(unpacked2.ends_with(b"M84"));
    }

    #[test]
    fn test_normalize_meatpack_spaceless_gcode() {
        let input = "G1X129.954Y102.504E.02468\nG1E-.7F2100 ;retract\nM486 AShape-Box\nM104S225\n";
        let normalized = normalize_meatpack_gcode(input);
        assert_eq!(
            normalized,
            "G1 X129.954 Y102.504 E.02468\nG1 E-.7 F2100 ;retract\nM486 AShape-Box\nM104 S225\n"
        );
    }

    #[test]
    fn test_bgcode_container_roundtrip_with_crc32() {
        let mut buf = Vec::new();
        buf.extend_from_slice(BGCODE_MAGIC);
        buf.extend_from_slice(&1u32.to_le_bytes()); // version 1
        buf.extend_from_slice(&1u16.to_le_bytes()); // CRC32 enabled

        let append_block = |buf: &mut Vec<u8>, btype: u16, comp: u16, params: &[u8], payload: &[u8], uncomp_len: u32| {
            let start = buf.len();
            buf.extend_from_slice(&btype.to_le_bytes());
            buf.extend_from_slice(&comp.to_le_bytes());
            buf.extend_from_slice(&uncomp_len.to_le_bytes());
            if comp != 0 {
                buf.extend_from_slice(&(payload.len() as u32).to_le_bytes());
            }
            buf.extend_from_slice(params);
            buf.extend_from_slice(payload);
            let crc = crc32_ieee(&buf[start..]);
            buf.extend_from_slice(&crc.to_le_bytes());
        };

        // FileMetadata
        let fm = b"Producer=PrusaSlicer 2.8.1\n";
        append_block(&mut buf, BLOCK_FILE_METADATA, COMP_NONE, &0u16.to_le_bytes(), fm, fm.len() as u32);

        // PrinterMetadata
        let pm = b"printer_model=MK4S\nnozzle_diameter=0.4\nfilament_type=PLA\n";
        append_block(&mut buf, BLOCK_PRINTER_METADATA, COMP_NONE, &0u16.to_le_bytes(), pm, pm.len() as u32);

        // Thumbnail (should be skipped)
        let thumb_params = [0u8, 0, 16, 0, 16, 0];
        let thumb_data = [0x89u8, b'P', b'N', b'G'];
        append_block(&mut buf, BLOCK_THUMBNAIL, COMP_NONE, &thumb_params, &thumb_data, thumb_data.len() as u32);

        // GCode (uncompressed ASCII)
        let gc = b"G28\nG1 X10 Y10 E0.5 F1200\n";
        append_block(&mut buf, BLOCK_GCODE, COMP_NONE, &GCODE_ENC_NONE.to_le_bytes(), gc, gc.len() as u32);

        let text = decode_bgcode_bytes(&buf).unwrap();
        assert!(text.contains("; generated by PrusaSlicer 2.8.1\n"));
        assert!(text.contains("; printer_model=MK4S\n"));
        assert!(text.contains("G28\nG1 X10 Y10 E0.5 F1200\n"));

        // Corrupt a byte inside the GCode block and confirm CRC32 catches it.
        let last_payload_idx = buf.len() - 6;
        buf[last_payload_idx] ^= 0xFF;
        let err = decode_bgcode_bytes(&buf).unwrap_err();
        assert!(err.contains("CRC32 mismatch"), "unexpected err: {err}");
    }
}
