//! CRSF receiver channel-frame decoder for ELRS-compatible UART receivers.
//!
//! Decodes standard `RC_CHANNELS_PACKED` (0x16) frames addressed to the flight
//! controller. It does not infer RF-link state from channel values: the caller
//! must keep ticking the driver timeout, and the selected receiver's RF-loss
//! behavior must still be configured and bench-checked.

use super::ReceiverFrame;
use crate::driver::MAX_CHANNELS;

pub const CRSF_BAUD: u32 = 420_000;
pub const CRSF_DATA_BITS: u8 = 8;
pub const CRSF_STOP_BITS: u8 = 1;
pub const CRSF_FLIGHT_CONTROLLER_ADDRESS: u8 = 0xC8;
pub const CRSF_RC_CHANNELS_PACKED: u8 = 0x16;
pub const CRSF_RC_CHANNELS_PAYLOAD_LEN: usize = 22;
const CRSF_MAX_FRAME_LEN: usize = 64;
const CRSF_MIN_LENGTH: usize = 2;
const CRSF_MAX_LENGTH: usize = CRSF_MAX_FRAME_LEN - 2;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum CrsfError {
    InvalidLength,
    BadChecksum,
    InvalidChannelsFrame,
}

#[derive(Debug, Clone)]
pub struct CrsfDecoder {
    buffer: [u8; CRSF_MAX_FRAME_LEN],
    len: usize,
    frame_len: usize,
    rejected_frames: u32,
}

impl Default for CrsfDecoder {
    fn default() -> Self {
        Self::new()
    }
}

impl CrsfDecoder {
    pub const fn new() -> Self {
        Self {
            buffer: [0; CRSF_MAX_FRAME_LEN],
            len: 0,
            frame_len: 0,
            rejected_frames: 0,
        }
    }

    pub const fn rejected_frames(&self) -> u32 {
        self.rejected_frames
    }

    /// Feed one byte from the receiver UART. Only a complete channel frame
    /// with a valid DVB-S2 CRC produces a `ReceiverFrame`.
    pub fn push(&mut self, byte: u8, received_at_us: u64) -> Option<ReceiverFrame> {
        if self.len == 0 {
            if byte == CRSF_FLIGHT_CONTROLLER_ADDRESS {
                self.buffer[0] = byte;
                self.len = 1;
            }
            return None;
        }

        if self.len == 1 {
            let payload_len = byte as usize;
            if !(CRSF_MIN_LENGTH..=CRSF_MAX_LENGTH).contains(&payload_len) {
                self.rejected_frames = self.rejected_frames.saturating_add(1);
                self.reset_or_start(byte);
                return None;
            }
            self.buffer[1] = byte;
            self.frame_len = payload_len + 2;
            self.len = 2;
            return None;
        }

        self.buffer[self.len] = byte;
        self.len += 1;
        if self.len < self.frame_len {
            return None;
        }

        if !self.checksum_valid() {
            self.rejected_frames = self.rejected_frames.saturating_add(1);
            self.reset_or_start(byte);
            return None;
        }

        let decoded = if self.buffer[2] == CRSF_RC_CHANNELS_PACKED {
            self.decode_channels(received_at_us)
        } else {
            None
        };
        self.len = 0;
        self.frame_len = 0;
        decoded
    }

    fn checksum_valid(&self) -> bool {
        let crc_index = self.frame_len - 1;
        crsf_crc8_dvb_s2(&self.buffer[2..crc_index]) == self.buffer[crc_index]
    }

    fn decode_channels(&self, received_at_us: u64) -> Option<ReceiverFrame> {
        if self.buffer[1] as usize != CRSF_RC_CHANNELS_PAYLOAD_LEN + 2
            || self.frame_len != CRSF_RC_CHANNELS_PAYLOAD_LEN + 4
        {
            return None;
        }

        let payload = &self.buffer[3..3 + CRSF_RC_CHANNELS_PAYLOAD_LEN];
        let mut channels = [1500u16; MAX_CHANNELS];
        for (channel, pulse_us) in channels.iter_mut().take(16).enumerate() {
            let bit_index = channel * 11;
            let mut raw = 0i32;
            for bit in 0..11 {
                let packed_bit = bit_index + bit;
                let value = (payload[packed_bit / 8] >> (packed_bit % 8)) & 1;
                raw |= (value as i32) << bit;
            }
            // CRSF's standard packed-channel conversion, preserving 1500 us at
            // raw value 992. Keep this decoder independent of channel mapping.
            let converted = 1500 + (raw - 992) * 5 / 8;
            *pulse_us = converted as u16;
        }

        Some(ReceiverFrame {
            channels_us: channels,
            channel_count: 16,
            received_at_us,
        })
    }

    fn reset_or_start(&mut self, byte: u8) {
        self.len = 0;
        self.frame_len = 0;
        if byte == CRSF_FLIGHT_CONTROLLER_ADDRESS {
            self.buffer[0] = byte;
            self.len = 1;
        }
    }
}

/// CRSF uses CRC-8/DVB-S2 over the frame type and payload (not address/length).
pub const fn crsf_crc8_dvb_s2(bytes: &[u8]) -> u8 {
    let mut crc = 0u8;
    let mut index = 0;
    while index < bytes.len() {
        crc ^= bytes[index];
        let mut bit = 0;
        while bit < 8 {
            crc = if crc & 0x80 != 0 {
                (crc << 1) ^ 0xD5
            } else {
                crc << 1
            };
            bit += 1;
        }
        index += 1;
    }
    crc
}

#[cfg(test)]
mod tests {
    use super::*;

    fn make_channels_frame(channels: [u16; 16]) -> [u8; 26] {
        let mut frame = [0u8; 26];
        frame[0] = CRSF_FLIGHT_CONTROLLER_ADDRESS;
        frame[1] = 24; // type + 22-byte payload + CRC
        frame[2] = CRSF_RC_CHANNELS_PACKED;
        for (channel, value) in channels.iter().copied().enumerate() {
            for bit in 0..11 {
                if value & (1 << bit) != 0 {
                    let absolute_bit = channel * 11 + bit;
                    frame[3 + absolute_bit / 8] |= 1 << (absolute_bit % 8);
                }
            }
        }
        frame[25] = crsf_crc8_dvb_s2(&frame[2..25]);
        frame
    }

    #[test]
    fn decodes_lsb_first_packed_channels_and_converts_to_microseconds() {
        let mut values = [992u16; 16];
        values[0] = 172;
        values[2] = 1811;
        values[15] = 1200;
        let frame_bytes = make_channels_frame(values);
        let mut decoder = CrsfDecoder::new();
        let mut decoded = None;
        for byte in frame_bytes {
            decoded = decoder.push(byte, 84_000).or(decoded);
        }
        let frame = decoded.unwrap();
        assert_eq!(frame.channel_count, 16);
        assert_eq!(frame.channels_us[0], 988);
        assert_eq!(frame.channels_us[1], 1500);
        assert_eq!(frame.channels_us[2], 2011);
        assert_eq!(frame.channels_us[15], 1630);
        assert_eq!(frame.received_at_us, 84_000);
    }

    #[test]
    fn rejects_bad_crc_and_accepts_the_next_complete_frame() {
        let mut bad = make_channels_frame([992; 16]);
        bad[9] ^= 0x20;
        let good = make_channels_frame([1200; 16]);
        let mut decoder = CrsfDecoder::new();
        for byte in bad {
            assert!(decoder.push(byte, 1_000).is_none());
        }
        let mut decoded = None;
        for byte in good {
            decoded = decoder.push(byte, 2_000).or(decoded);
        }
        assert_eq!(decoded.unwrap().channels_us[0], 1630);
        assert_eq!(decoder.rejected_frames(), 1);
    }

    #[test]
    fn ignores_valid_non_channel_frames() {
        let mut frame = [0u8; 6];
        frame[0] = CRSF_FLIGHT_CONTROLLER_ADDRESS;
        frame[1] = 4;
        frame[2] = 0x14;
        frame[3] = 1;
        frame[4] = 2;
        frame[5] = crsf_crc8_dvb_s2(&frame[2..5]);
        let mut decoder = CrsfDecoder::new();
        for byte in frame {
            assert!(decoder.push(byte, 1_000).is_none());
        }
        assert_eq!(decoder.rejected_frames(), 0);
    }
}
