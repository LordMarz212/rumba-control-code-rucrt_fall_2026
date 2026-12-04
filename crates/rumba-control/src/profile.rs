//! Centralized Rumba defaults.
//!
//! These values are a buildable starting profile, not claims about the exact
//! installed board. See docs/ASSUMPTIONS.md for confidence and validation.

use crate::actuators::dshot::{DshotRate, ReversibleDshotConfig};
use crate::driver::{AuxiliaryControlMap, ChannelMap, DriverConfig};
use crate::failsafe::FailsafeConfig;
use crate::leds::{LedConfig, Rgb};
use crate::receiver::ReceiverProtocol;

/// Control task target. 1 kHz matches the robosim H3LIS331DL profile.
pub const CONTROL_LOOP_HZ: u32 = 1_000;
/// ELRS UART receivers typically use CRSF; verify against the selected RX.
pub const RECEIVER_PROTOCOL: ReceiverProtocol = ReceiverProtocol::Crsf;
/// UART baud for the currently selected receiver protocol.
pub const RECEIVER_BAUD: u32 = match RECEIVER_PROTOCOL {
    ReceiverProtocol::Ibus => IBUS_BAUD,
    ReceiverProtocol::Crsf => crate::receiver::crsf::CRSF_BAUD,
};
/// iBUS conventional baud; not a selected receiver setting while CRSF is active.
pub const IBUS_BAUD: u32 = 115_200;
/// Standard TFmini-S default UART baud.
pub const TOF_BAUD: u32 = 115_200;
/// Conservative default DShot rate pending ESC confirmation.
pub const ESC_DSHOT_RATE: DshotRate = DshotRate::Dshot600;
/// Candidate timer clock used only for offline waveform calculations.
/// The real FlexPWM clock/divider must be measured/configured by the BSP layer.
pub const DSHOT_TIMER_CLOCK_HZ_CANDIDATE: u32 = 150_000_000;
/// robosim Rumba target speed.
pub const MAX_SPIN_RPM: f32 = 3_000.0;
/// Old BOM estimate, not confirmed for the selected SK9822 product.
pub const LED_STRIP_DENSITY_PER_M_CANDIDATE: usize = 144;
/// Candidate only: assumes the rough four-inch estimate applies to each face.
pub const LED_STRIP_LENGTH_MM_PER_FACE_CANDIDATE: usize = 102;
/// Rounded pixel estimate from candidate density/length; count the real cut strip.
pub const LED_PIXELS_PER_FACE: usize =
    (LED_STRIP_DENSITY_PER_M_CANDIDATE * LED_STRIP_LENGTH_MM_PER_FACE_CANDIDATE + 500) / 1_000;
/// Conservative initial SK9822 global brightness (0..31).
pub const LED_GLOBAL_BRIGHTNESS: u8 = 8;
/// Default reversible DShot range for a confirmed AM32 3D-mode ESC.
/// Neutral and deadband are provisional and must be bench calibrated.
pub const REVERSIBLE_DSHOT: ReversibleDshotConfig = ReversibleDshotConfig {
    reverse_min: 48,
    neutral: 1_048,
    forward_max: 2_047,
    deadband_counts: 8,
};

/// Main driver profile. AETR channel order is a remappable starting assumption.
pub const fn driver_config() -> DriverConfig {
    DriverConfig {
        channels: ChannelMap {
            throttle: 2,
            translation_x: 0,
            translation_y: 1,
            enable: 4,
            invert_translation_x: false,
            invert_translation_y: true,
            invert_throttle: false,
        },
        auxiliary: AuxiliaryControlMap { led_switches: [None; crate::driver::MAX_AUX_SWITCHES] },
        max_rpm: MAX_SPIN_RPM,
        translation_dead_zone: 0.05,
        stopped_threshold_rpm: 10.0,
        failsafe: FailsafeConfig {
            frame_timeout_us: 100_000,
            min_channel_us: 750,
            max_channel_us: 2_250,
        },
    }
}

/// Provisional LED calibration. Mechanical phase alignment is intentionally
/// zero until calibrated on the assembled robot.
pub const fn led_config() -> LedConfig {
    LedConfig {
        phase_offset_rad: 0.0,
        reverse_direction: false,
        marker_width: 3,
        marker_color: Rgb::VIRTUAL_FRONT,
        global_brightness: LED_GLOBAL_BRIGHTNESS,
    }
}
