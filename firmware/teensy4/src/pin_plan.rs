//! Candidate Teensy 4.0 resource map.
//!
//! Pin numbers are centralized here and are not proof of the physical wiring.
//! Verify peripheral mux/DMA routing before enabling any output.

pub const RECEIVER_UART_RX_PIN: u8 = 0; // Serial1 RX; candidate, protocol-dependent wiring remains unverified
pub const TFMINI_RX_PIN: u8 = 7; // Serial2 RX

pub const ACCEL_I2C_SDA_PIN: u8 = 18; // Wire SDA
pub const ACCEL_I2C_SCL_PIN: u8 = 19; // Wire SCL
pub const ACCEL_I2C_HZ: u32 = 400_000;
pub const ACCEL_LEFT_I2C_ADDRESS: u8 = 0x18;
pub const ACCEL_RIGHT_I2C_ADDRESS: u8 = 0x19;

pub const SK9822_SCK_PIN: u8 = 13; // SPI0 SCK
pub const SK9822_MOSI_PIN: u8 = 11; // SPI0 MOSI

pub const ESC_LEFT_SIGNAL_PIN: u8 = 2; // candidate FlexPWM output
pub const ESC_RIGHT_SIGNAL_PIN: u8 = 3; // candidate FlexPWM output

pub const BATTERY_ADC_PIN: u8 = 14; // A0; measurement disabled until divider calibration

/// Pin 13 is also the onboard LED. It is not available for heartbeat use when
/// SPI0 clock is assigned to SK9822.
pub const BUILTIN_LED_PIN_CONFLICTS_WITH_SK9822_CLOCK: bool = true;
