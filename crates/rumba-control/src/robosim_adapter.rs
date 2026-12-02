//! Concrete bridge to the pinned robosim `control-core` controller.
//!
//! Board code owns sensor acquisition and output scheduling through
//! [`RobosimHardware`]. State estimation, phase, and motor control remain in
//! robosim; this module only transfers the operator and diagnostics.

use control_core::{Config, Controller, Fault, Input, Operator, Output, State};

use crate::firmware::RobotControlPort;
use crate::robot_interface::{RobotFeedback, RobotOperator, RobotState};

pub trait RobosimHardware {
    type Error;

    /// Return the latest measurements without aborting the control tick.
    ///
    /// If a sensor read fails, return an `Input` with the affected
    /// `Measurement.valid` fields false and set `transport_ok = false` for a
    /// bus/transport failure. Keep this operation bounded and non-blocking.
    /// The controller must still run so it can produce a safe motor output.
    fn measurements(&mut self, logical_us: u64) -> Input;

    /// Schedule both motor outputs for `output.apply_at_us`.
    /// This is the critical hardware operation: failure is propagated to the
    /// caller, and the board watchdog must force safe outputs if scheduling
    /// fails or the control loop stops running.
    fn schedule_escs(&mut self, output: Output) -> Result<(), Self::Error>;

    /// Non-critical indicator output. Implementations should be bounded and
    /// must not prevent the next control tick.
    fn heading_indicator(&mut self, on: bool);

    /// Non-critical diagnostics output. Implementations should be bounded,
    /// non-blocking, and must not prevent the next control tick.
    fn debug_output(&mut self, output: Output);
}

pub struct RobosimControlPort<H> {
    pub hardware: H,
    controller: Controller,
    latest_output: Output,
}

impl<H: RobosimHardware> RobosimControlPort<H> {
    pub fn new(hardware: H, config: Config) -> Result<Self, &'static str> {
        Ok(Self {
            hardware,
            controller: Controller::new(config)?,
            latest_output: Output::default(),
        })
    }

    pub fn latest_output(&self) -> Output {
        self.latest_output
    }
}

impl<H: RobosimHardware> RobotControlPort for RobosimControlPort<H> {
    type Error = H::Error;

    fn update(&mut self, command: RobotOperator) -> Result<RobotFeedback, Self::Error> {
        // Sensor transport errors are represented in Input rather than
        // returning early. This guarantees that robosim still evaluates the
        // fault and schedules its safe motor output for this control tick.
        let mut input = self.hardware.measurements(command.timestamp_us);
        input.now_us = command.timestamp_us;
        input.operator = Operator {
            timestamp_us: command.timestamp_us,
            enable: command.enable,
            stop: command.stop,
            brake: command.brake,
            target_rpm: command.target_rpm,
            translation: command.translation,
            heading_trim_rad: command.heading_trim_rad,
            reference_id: command.reference_id,
            reference_heading_rad: command.reference_heading_rad,
            clear_fault: command.clear_fault,
        };
        let output = self.controller.update(input);
        self.hardware.schedule_escs(output)?;
        self.latest_output = output;

        // Indicator and debug output are deliberately non-critical; their
        // failure must not interrupt the motor-control loop.
        self.hardware.heading_indicator(output.indicator);
        self.hardware.debug_output(output);

        Ok(RobotFeedback {
            state: map_state(output.state),
            spin_rpm: control_core::rad_s_to_rpm(output.diagnostics.spin_rad_s),
            phase_rad: output.diagnostics.phase_rad,
            spin_valid: output.diagnostics.spin_valid,
        })
    }

    fn predicted_phase_rad(&self) -> f32 {
        self.latest_output.diagnostics.predicted_phase_rad
    }
}

fn map_state(state: State) -> RobotState {
    match state {
        State::Disarmed => RobotState::Disarmed,
        State::Calibrating => RobotState::Calibrating,
        State::SpinUp => RobotState::SpinUp,
        State::Running => RobotState::Running,
        State::Stopping => RobotState::Stopping,
        State::Fault => RobotState::Fault,
        State::Recovering => RobotState::Recovering,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[derive(Default)]
    struct FakeHardware {
        scheduled: Option<Output>,
        indicator: bool,
    }

    impl RobosimHardware for FakeHardware {
        type Error = ();

        fn measurements(&mut self, _logical_us: u64) -> Input {
            // Simulate a failed sensor/transport read. The controller must
            // still run and schedule its safe output rather than returning
            // early with the previous ESC command left active.
            Input {
                transport_ok: false,
                ..Input::default()
            }
        }

        fn schedule_escs(&mut self, output: Output) -> Result<(), Self::Error> {
            self.scheduled = Some(output);
            Ok(())
        }

        fn heading_indicator(&mut self, on: bool) {
            self.indicator = on;
        }

        fn debug_output(&mut self, _output: Output) {}
    }

    #[test]
    fn sensor_transport_failure_still_schedules_safe_controller_output() {
        let hardware = FakeHardware::default();
        let mut port = RobosimControlPort::new(hardware, Config::default()).unwrap();
        let command = RobotOperator {
            timestamp_us: 10_000,
            enable: true,
            target_rpm: 1500.0,
            ..RobotOperator::disarmed(10_000)
        };

        let feedback = port.update(command).unwrap();
        let output = port.latest_output();

        assert_eq!(feedback.state, RobotState::Fault);
        assert_eq!(output.diagnostics.fault, Fault::Transport);
        assert_eq!(output.motors, [0.0, 0.0]);
        assert_eq!(port.hardware.scheduled, Some(output));
    }
}
