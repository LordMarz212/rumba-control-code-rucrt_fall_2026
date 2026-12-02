//! DShot packet encoder. This does not generate the timed electrical waveform.
//!
//! A Teensy timer/DMA backend must emit the 16-bit packet with the selected
//! DShot timing. Keep signed motor direction and ESC arming policy outside
//! this packet layer until the installed ESC topology/configuration is known.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DshotRate { Dshot150, Dshot300, Dshot600, Dshot1200 }

impl DshotRate {
    pub const fn bit_rate(self) -> u32 {
        match self { Self::Dshot150 => 150_000, Self::Dshot300 => 300_000, Self::Dshot600 => 600_000, Self::Dshot1200 => 1_200_000 }
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DshotPacket(pub u16);

impl DshotPacket {
    /// Encode a standard (unidirectional) DShot throttle/special command.
    /// The telemetry bit requests telemetry on a separate telemetry channel.
    /// Values 0..=2047 are preserved; the caller owns safe arming and direction policy.
    pub fn new(value: u16, telemetry_request: bool) -> Option<Self> {
        Self::encode(value, telemetry_request, false)
    }

    /// Encode a bidirectional-DShot packet, which uses an inverted CRC.
    /// This alone does not configure the ESC or generate the inverted waveform.
    pub fn new_bidirectional(value: u16, telemetry_request: bool) -> Option<Self> {
        Self::encode(value, telemetry_request, true)
    }

    fn encode(value: u16, telemetry_request: bool, invert_crc: bool) -> Option<Self> {
        if value > 2047 { return None; }
        let payload = (value << 1) | if telemetry_request { 1 } else { 0 };
        let mut checksum = (payload ^ (payload >> 4) ^ (payload >> 8)) & 0x0F;
        if invert_crc { checksum = !checksum & 0x0F; }
        Some(Self((payload << 4) | checksum))
    }

    pub const fn bits_msb_first(self) -> [bool; 16] {
        let mut bits = [false; 16];
        let mut index = 0;
        while index < 16 {
            bits[index] = (self.0 & (1 << (15 - index))) != 0;
            index += 1;
        }
        bits
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn standard_packet_uses_non_inverted_crc() {
        let packet = DshotPacket::new(48, false).unwrap();
        assert_eq!(packet.0 >> 4, 96);
        let payload = packet.0 >> 4;
        let checksum = packet.0 & 0x0F;
        assert_eq!(checksum, (payload ^ (payload >> 4) ^ (payload >> 8)) & 0x0F);
        assert_eq!(packet.bits_msb_first()[0], false);
    }
    #[test]
    fn bidirectional_packet_inverts_crc() {
        let standard = DshotPacket::new(1046, false).unwrap();
        let bidirectional = DshotPacket::new_bidirectional(1046, false).unwrap();
        assert_eq!((standard.0 ^ bidirectional.0) & 0x0F, 0x0F);
        assert_eq!(standard.0 >> 4, bidirectional.0 >> 4);
    }
    #[test]
    fn rejects_values_outside_eleven_bit_field() { assert!(DshotPacket::new(2048, false).is_none()); }
    #[test]
    fn rates_are_exact() { assert_eq!(DshotRate::Dshot600.bit_rate(), 600_000); }
}
