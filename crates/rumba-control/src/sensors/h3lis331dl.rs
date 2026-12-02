//! H3LIS331DL register setup and raw-sample conversion.
//!
//! This module intentionally does not select SPI/I2C pins or perform bus I/O.
//! The board driver must read six consecutive output bytes and timestamp the
//! acquisition. Samples are 12-bit signed values left-justified in 16 bits.

pub const WHO_AM_I: u8 = 0x0F;
pub const WHO_AM_I_VALUE: u8 = 0x32;
pub const CTRL_REG1: u8 = 0x20;
pub const CTRL_REG4: u8 = 0x23;
pub const OUT_X_L: u8 = 0x28;
pub const AUTO_INCREMENT: u8 = 0x80;

/// 1 kHz normal mode, all three axes enabled.
pub const CTRL_REG1_1KHZ_XYZ: u8 = 0b0011_1111;
/// Block-data-update enabled, little-endian, ±400 g, 4-wire SPI.
pub const CTRL_REG4_BDU_400G: u8 = 0b1011_0000;
/// Typical ±400 g sensitivity: 195 mg per 12-bit output digit.
pub const SENSITIVITY_MG_PER_DIGIT_400G: f32 = 195.0;
pub const STANDARD_GRAVITY_M_S2: f32 = 9.80665;

/// Signed axis permutation from the sensor's native axes into robot-body axes.
/// Each sensor axis maps to exactly one body axis; signs must be +1 or -1.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct AxisTransform {
    pub body_axis_for_sensor: [u8; 3],
    pub sign: [i8; 3],
}

impl AxisTransform {
    pub const IDENTITY: Self = Self { body_axis_for_sensor: [0, 1, 2], sign: [1, 1, 1] };

    pub fn apply(self, sensor_axes: [f32; 3]) -> Option<[f32; 3]> {
        let mut body = [0.0; 3];
        let mut used = [false; 3];
        for sensor_axis in 0..3 {
            let body_axis = self.body_axis_for_sensor[sensor_axis] as usize;
            if body_axis >= 3 || used[body_axis] || (self.sign[sensor_axis] != 1 && self.sign[sensor_axis] != -1) {
                return None;
            }
            used[body_axis] = true;
            body[body_axis] = sensor_axes[sensor_axis] * self.sign[sensor_axis] as f32;
        }
        Some(body)
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct AccelSample {
    /// Acceleration in m/s² in the sensor's native X/Y/Z axes.
    pub m_s2: [f32; 3],
    /// Raw signed 12-bit values, useful for diagnostics.
    pub raw: [i16; 3],
}

pub const fn configuration_writes() -> [(u8, u8); 2] {
    [(CTRL_REG1, CTRL_REG1_1KHZ_XYZ), (CTRL_REG4, CTRL_REG4_BDU_400G)]
}

/// Decode OUT_X_L..OUT_Z_H bytes (little-endian, 12-bit left-justified).
pub fn decode_sample(bytes: [u8; 6]) -> AccelSample {
    let mut raw = [0i16; 3];
    let mut m_s2 = [0.0f32; 3];
    let sensitivity_m_s2 = (SENSITIVITY_MG_PER_DIGIT_400G / 1000.0) * STANDARD_GRAVITY_M_S2;
    for axis in 0..3 {
        let word = i16::from_le_bytes([bytes[axis * 2], bytes[axis * 2 + 1]]);
        let value = word >> 4;
        raw[axis] = value;
        m_s2[axis] = value as f32 * sensitivity_m_s2;
    }
    AccelSample { m_s2, raw }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn configuration_selects_1khz_xyz_and_400g_with_bdu() {
        assert_eq!(configuration_writes(), [(0x20, 0x3F), (0x23, 0xB0)]);
    }

    #[test]
    fn axis_transform_maps_and_signs_sensor_axes_into_body_frame() {
        let transform = AxisTransform { body_axis_for_sensor: [1, 0, 2], sign: [-1, 1, -1] };
        assert_eq!(transform.apply([1.0, 2.0, 3.0]), Some([2.0, -1.0, -3.0]));
        let invalid = AxisTransform { body_axis_for_sensor: [0, 0, 2], sign: [1, 1, 1] };
        assert_eq!(invalid.apply([1.0, 2.0, 3.0]), None);
    }

    #[test]
    fn decodes_left_justified_signed_12_bit_values() {
        let sample = decode_sample([0x60, 0x00, 0xA0, 0xFF, 0x00, 0x10]);
        assert_eq!(sample.raw, [6, -6, 256]);
        let one_digit = 195.0 / 1000.0 * STANDARD_GRAVITY_M_S2;
        assert!((sample.m_s2[0] - 6.0 * one_digit).abs() < 1e-6);
        assert!((sample.m_s2[1] + 6.0 * one_digit).abs() < 1e-6);
    }
}
