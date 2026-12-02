//! Benewake TFmini-S standard 9-byte UART frame parser.
//!
//! The parser does not own a UART or clock. The board layer timestamps the
//! sample at acquisition/delivery and converts it to robosim::Measurement.

pub const DEFAULT_BAUD: u32 = 115_200;
pub const FRAME_LEN: usize = 9;
const HEADER: u8 = 0x59;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TofSample {
    pub distance_m: f32,
    pub strength: u16,
    pub temperature_c: f32,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum FrameError {
    BadChecksum,
}

#[derive(Debug, Clone)]
pub struct TfminiSDecoder {
    bytes: [u8; FRAME_LEN],
    len: usize,
    rejected_frames: u32,
}

impl Default for TfminiSDecoder {
    fn default() -> Self { Self::new() }
}

impl TfminiSDecoder {
    pub const fn new() -> Self {
        Self { bytes: [0; FRAME_LEN], len: 0, rejected_frames: 0 }
    }

    pub const fn rejected_frames(&self) -> u32 { self.rejected_frames }\n\n    /// Drop a partial frame after a UART error without clearing diagnostics.\n    pub fn reset(&mut self) { self.len = 0; }

    /// Feed one byte from the sensor UART. Returns only checksum-valid samples.
    pub fn push(&mut self, byte: u8) -> Option<TofSample> {
        if self.len == 0 {
            if byte == HEADER { self.bytes[0] = byte; self.len = 1; }
            return None;
        }
        if self.len == 1 && byte != HEADER {
            self.len = if byte == HEADER { 1 } else { 0 };
            if self.len == 1 { self.bytes[0] = HEADER; }
            return None;
        }
        self.bytes[self.len] = byte;
        self.len += 1;
        if self.len < FRAME_LEN { return None; }

        let checksum = self.bytes[..8].iter().fold(0u8, |sum, value| sum.wrapping_add(*value));
        if checksum == self.bytes[8] {
            let distance_cm = u16::from_le_bytes([self.bytes[2], self.bytes[3]]);
            let strength = u16::from_le_bytes([self.bytes[4], self.bytes[5]]);
            let temperature_raw = u16::from_le_bytes([self.bytes[6], self.bytes[7]]);
            self.len = 0;
            return Some(TofSample {
                distance_m: distance_cm as f32 * 0.01,
                strength,
                temperature_c: temperature_raw as f32 / 8.0 - 256.0,
            });
        }

        self.rejected_frames = self.rejected_frames.saturating_add(1);
        // Shift by one and retain a possible overlapping 0x59 0x59 header.
        self.bytes.copy_within(1..FRAME_LEN, 0);
        self.len = FRAME_LEN - 1;
        while self.len > 0 && !(self.bytes[0] == HEADER && (self.len == 1 || self.bytes[1] == HEADER)) {
            self.bytes.copy_within(1..self.len, 0);
            self.len -= 1;
        }
        if self.len > 1 && self.bytes[0] == HEADER && self.bytes[1] == HEADER {
            // The retained prefix is a valid start; continue at byte two.
        } else if self.len == 1 && self.bytes[0] == HEADER {
            // Preserve the first header byte while waiting for its partner.
        } else {
            self.len = 0;
        }
        None
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn frame(distance_cm: u16, strength: u16, temp_raw: u16) -> [u8; 9] {
        let mut b = [0u8; 9];
        b[0] = HEADER; b[1] = HEADER;
        b[2..4].copy_from_slice(&distance_cm.to_le_bytes());
        b[4..6].copy_from_slice(&strength.to_le_bytes());
        b[6..8].copy_from_slice(&temp_raw.to_le_bytes());
        b[8] = b[..8].iter().fold(0u8, |s, v| s.wrapping_add(*v));
        b
    }

    #[test]
    fn parses_standard_frame_and_converts_centimetres_to_metres() {
        let mut decoder = TfminiSDecoder::new();
        let mut sample = None;
        for byte in frame(123, 900, 2048) { sample = decoder.push(byte).or(sample); }
        let sample = sample.unwrap();
        assert!((sample.distance_m - 1.23).abs() < 1e-6);
        assert_eq!(sample.strength, 900);
        assert_eq!(sample.temperature_c, 0.0);
    }

    #[test]
    fn rejects_corrupt_frame_and_recovers_on_next_header() {
        let mut bad = frame(100, 500, 2048); bad[3] ^= 0x10;
        let good = frame(250, 700, 2048);
        let mut decoder = TfminiSDecoder::new();
        for byte in bad { assert!(decoder.push(byte).is_none()); }
        let mut sample = None;
        for byte in good { sample = decoder.push(byte).or(sample); }
        assert!((sample.unwrap().distance_m - 2.5).abs() < 1e-6);
        assert_eq!(decoder.rejected_frames(), 1);
    }
}
