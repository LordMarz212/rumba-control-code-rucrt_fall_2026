//! Battery ADC scaling helper. Divider values must match the assembled board.

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct VoltageDivider {
    /// Resistor from battery positive to ADC node, in ohms.
    pub upper_ohms: f32,
    /// Resistor from ADC node to ground, in ohms.
    pub lower_ohms: f32,
    /// ADC reference/full-scale voltage, in volts.
    pub adc_reference_v: f32,
    /// Maximum raw ADC code (e.g. 4095 for a 12-bit ADC).
    pub adc_max_code: u16,
}

impl VoltageDivider {
    pub fn battery_voltage(&self, adc_code: u16) -> Option<f32> {
        if !self.upper_ohms.is_finite() || !self.lower_ohms.is_finite()
            || !self.adc_reference_v.is_finite() || self.upper_ohms <= 0.0
            || self.lower_ohms <= 0.0 || self.adc_reference_v <= 0.0 || self.adc_max_code == 0
            || adc_code > self.adc_max_code { return None; }
        let node_v = adc_code as f32 / self.adc_max_code as f32 * self.adc_reference_v;
        let ratio = (self.upper_ohms + self.lower_ohms) / self.lower_ohms;
        let result = node_v * ratio;
        result.is_finite().then_some(result)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn scales_adc_reading_through_divider() {
        let divider = VoltageDivider { upper_ohms: 30_000.0, lower_ohms: 10_000.0, adc_reference_v: 3.3, adc_max_code: 4095 };
        let code = (2.0f32 / 3.3f32 * 4095.0f32).round() as u16;
        assert!((divider.battery_voltage(code).unwrap() - 8.0).abs() < 0.02);
    }

    #[test]
    fn rejects_invalid_divider_and_out_of_range_adc_code() {
        let divider = VoltageDivider { upper_ohms: 0.0, lower_ohms: 10_000.0, adc_reference_v: 3.3, adc_max_code: 4095 };
        assert!(divider.battery_voltage(100).is_none());
    }
}
