//! Portable DShot packet and timer-tick waveform helpers.
//!
//! `DshotWaveform` computes compare values for a supplied timer clock. A
//! Teensy FlexPWM/eDMA backend must still schedule those values on verified
//! pins, enforce reset/latch timing, and implement Drive/Coast/Brake/Disarm.
//! Signed mapping is configurable but is only valid for an ESC confirmed to
//! use the matching AM32 3D/reversible mode and calibrated neutral/deadband.

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum DshotRate { Dshot150, Dshot300, Dshot600, Dshot1200 }

impl DshotRate {
    pub const fn bit_rate(self) -> u32 {
        match self { Self::Dshot150 => 150_000, Self::Dshot300 => 300_000, Self::Dshot600 => 600_000, Self::Dshot1200 => 1_200_000 }
    }
}

/// Configurable signed-throttle mapping for an ESC confirmed to be in 3D mode.
/// Do not use until the installed ESC's neutral and endpoint behavior is verified.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReversibleDshotConfig {
    pub reverse_min: u16,
    pub neutral: u16,
    pub forward_max: u16,
    pub deadband_counts: u16,
}

impl ReversibleDshotConfig {
    pub fn valid(self) -> bool {
        self.reverse_min >= 48
            && self.reverse_min < self.neutral
            && self.neutral < self.forward_max
            && self.forward_max <= 2047
            && self.deadband_counts < self.neutral - self.reverse_min
            && self.deadband_counts < self.forward_max - self.neutral
    }

    /// Convert signed robosim motor duty (-1..=1) to a reversible DShot value.
    /// None means invalid config or non-finite input; the caller must fail safe.
    pub fn map_signed(self, duty: f32) -> Option<u16> {
        if !self.valid() || !duty.is_finite() { return None; }
        let duty = duty.clamp(-1.0, 1.0);
        if duty == 0.0 { return Some(self.neutral); }
        if duty < 0.0 {
            let usable = self.neutral - self.deadband_counts - self.reverse_min;
            let magnitude = -duty;
            Some(self.neutral - self.deadband_counts - (magnitude * usable as f32 + 0.5) as u16)
        } else {
            let usable = self.forward_max - self.neutral - self.deadband_counts;
            Some(self.neutral + self.deadband_counts + (duty * usable as f32 + 0.5) as u16)
        }
    }
}

/// Timer compare values for one MSB-first DShot packet.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct DshotWaveform {
    pub period_ticks: u32,
    pub high_ticks: [u32; 16],
}

impl DshotWaveform {
    /// Convert a packet into timer high-time values for a known timer clock.
    /// The hardware layer feeds high_ticks to a timer/DMA channel and uses
    /// period_ticks as the repeating bit period.
    pub fn from_packet(packet: DshotPacket, rate: DshotRate, timer_hz: u32) -> Option<Self> {
        let bitrate = rate.bit_rate();
        if timer_hz == 0 || timer_hz < bitrate { return None; }
        let period_ticks = (timer_hz + bitrate / 2) / bitrate;
        let zero_high = (period_ticks * 3 + 4) / 8;
        let one_high = (period_ticks * 3 + 2) / 4;
        let bits = packet.bits_msb_first();
        let mut high_ticks = [0u32; 16];
        for index in 0..16 { high_ticks[index] = if bits[index] { one_high } else { zero_high }; }
        Some(Self { period_ticks, high_ticks })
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
    fn waveform_uses_configured_timer_ticks_and_msb_first_bits() {
        let packet = DshotPacket::new(1024, false).unwrap();
        let waveform = DshotWaveform::from_packet(packet, DshotRate::Dshot600, 150_000_000).unwrap();
        assert_eq!(waveform.period_ticks, 250);
        assert!(waveform.high_ticks[0] > waveform.high_ticks[1]);
        assert!(DshotWaveform::from_packet(packet, DshotRate::Dshot600, 0).is_none());
    }

    #[test]
    fn reversible_mapping_is_configurable_and_preserves_neutral() {
        let config = ReversibleDshotConfig { reverse_min: 48, neutral: 1048, forward_max: 2047, deadband_counts: 8 };
        assert!(config.valid());
        assert_eq!(config.map_signed(-1.0), Some(48));
        assert_eq!(config.map_signed(0.0), Some(1048));
        assert!(config.map_signed(-0.01).unwrap() < 1048);
        assert!(config.map_signed(0.01).unwrap() > 1048);
        assert_eq!(config.map_signed(1.0), Some(2047));
        assert!(config.map_signed(f32::NAN).is_none());
    }

    #[test]
    fn rejects_values_outside_eleven_bit_field() { assert!(DshotPacket::new(2048, false).is_none()); }
    #[test]
    fn rates_are_exact() { assert_eq!(DshotRate::Dshot600.bit_rate(), 600_000); }
}
