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
pub const SETTLE_TIME_US_1KHZ: u32 = 2_000;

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

    struct FakeBus { registers: [u8; 128], writes: std::vec::Vec<(u8, u8)> }

    impl Default for FakeBus {
        fn default() -> Self { Self { registers: [0; 128], writes: std::vec::Vec::new() } }
    }

    impl RegisterBus for FakeBus {
        type Error = ();
        fn read_registers(&mut self, first: u8, output: &mut [u8]) -> Result<(), Self::Error> {
            let start = (first & 0x7F) as usize;
            output.copy_from_slice(&self.registers[start..start + output.len()]);
            Ok(())
        }
        fn write_register(&mut self, register: u8, value: u8) -> Result<(), Self::Error> {
            self.writes.push((register, value));
            self.registers[register as usize] = value;
            Ok(())
        }
    }

    #[test]
    fn bus_driver_checks_identity_configures_and_reads_xyz() {
        let mut bus = FakeBus::default();
        bus.registers[WHO_AM_I as usize] = WHO_AM_I_VALUE;
        bus.registers[OUT_X_L as usize..OUT_X_L as usize + 6].copy_from_slice(&[0x60, 0, 0xA0, 0xFF, 0, 0x10]);
        let mut driver = H3lis331dl::new(bus);
        driver.initialize().unwrap();
        assert_eq!(driver.bus.writes.as_slice(), &configuration_writes());
        assert_eq!(driver.read_sample().unwrap().raw, [6, -6, 256]);
    }

    #[test]
    fn driver_rejects_unexpected_device_id() {
        let mut driver = H3lis331dl::new(FakeBus::default());
        assert_eq!(driver.initialize(), Err(DriverError::UnexpectedDeviceId(0)));
    }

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


/// Minimal register bus contract implemented by a Teensy SPI or I²C adapter.
pub trait RegisterBus {
    type Error;
    /// Read consecutive registers. Set bit 7 of first_register for auto-increment.
    fn read_registers(&mut self, first_register: u8, output: &mut [u8]) -> Result<(), Self::Error>;
    fn write_register(&mut self, register: u8, value: u8) -> Result<(), Self::Error>;
}

#[derive(Debug, PartialEq, Eq)]
pub enum DriverError<E> {
    Bus(E),
    UnexpectedDeviceId(u8),
}

/// H3LIS331DL driver core, independent of the concrete SPI/I²C implementation.
pub struct H3lis331dl<B> { bus: B }

impl<B: RegisterBus> H3lis331dl<B> {
    pub const fn new(bus: B) -> Self { Self { bus } }

    pub fn initialize(&mut self) -> Result<(), DriverError<B::Error>> {
        let mut id = [0u8; 1];
        self.bus.read_registers(WHO_AM_I, &mut id).map_err(DriverError::Bus)?;
        if id[0] != WHO_AM_I_VALUE { return Err(DriverError::UnexpectedDeviceId(id[0])); }
        for (register, value) in configuration_writes() {
            self.bus.write_register(register, value).map_err(DriverError::Bus)?;
        }
        Ok(())
    }

    /// Read all axes in one burst; caller timestamps acquisition immediately around this call.
    pub fn read_sample(&mut self) -> Result<AccelSample, DriverError<B::Error>> {
        let mut bytes = [0u8; 6];
        self.bus.read_registers(OUT_X_L | AUTO_INCREMENT, &mut bytes).map_err(DriverError::Bus)?;
        Ok(decode_sample(bytes))
    }

    pub fn into_inner(self) -> B { self.bus }
}
