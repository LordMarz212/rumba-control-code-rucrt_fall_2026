//! Radio receiver protocol adapters.

pub mod ibus;
pub mod crsf;

use crate::driver::MAX_CHANNELS;

/// A successfully decoded receiver snapshot. Channel values are pulse-width
/// equivalents in microseconds, regardless of the serial wire protocol.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct ReceiverFrame {
    pub channels_us: [u16; MAX_CHANNELS],
    pub channel_count: usize,
    pub received_at_us: u64,
}

impl ReceiverFrame {
    pub const EMPTY: Self = Self {
        channels_us: [1500; MAX_CHANNELS],
        channel_count: 0,
        received_at_us: 0,
    };
}

/// Receiver byte protocol selected at firmware construction time.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReceiverProtocol {
    Ibus,
    Crsf,
}

/// Small allocation-free dispatch over the supported serial receiver decoders.
#[derive(Debug, Clone)]
pub enum ReceiverDecoder {
    Ibus(ibus::IbusDecoder),
    Crsf(crsf::CrsfDecoder),
}

impl ReceiverDecoder {
    pub const fn new(protocol: ReceiverProtocol) -> Self {
        match protocol {
            ReceiverProtocol::Ibus => Self::Ibus(ibus::IbusDecoder::new()),
            ReceiverProtocol::Crsf => Self::Crsf(crsf::CrsfDecoder::new()),
        }
    }

    pub fn push(&mut self, byte: u8, received_at_us: u64) -> Option<ReceiverFrame> {
        match self {
            Self::Ibus(decoder) => decoder.push(byte, received_at_us),
            Self::Crsf(decoder) => decoder.push(byte, received_at_us),
        }
    }

    pub const fn protocol(&self) -> ReceiverProtocol {
        match self {
            Self::Ibus(_) => ReceiverProtocol::Ibus,
            Self::Crsf(_) => ReceiverProtocol::Crsf,
        }
    }

    pub fn reset(&mut self) {
        *self = Self::new(self.protocol());
    }
}
