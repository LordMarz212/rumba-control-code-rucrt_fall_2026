//! Teensy 4.0 firmware application shell.
//!
//! This milestone proves the BSP/runtime/workspace integration and boots a
//! heartbeat task. It intentionally does not touch ESC outputs. UART/SPI/ADC,
//! sensor acquisition, DShot waveform generation, SK9822 DMA, and watchdog
//! integration are added in subsequent hardware-specific milestones.

#![no_std]
#![no_main]

use teensy4_panic as _;

#[allow(dead_code)]
mod pin_plan;

#[rtic::app(device = teensy4_bsp, peripherals = true, dispatchers = [KPP])]
mod app {
    use bsp::board;
    use rtic_monotonics::systick::{Systick, *};
    use rumba_control::{profile, RumbaFirmware};
    use teensy4_bsp as bsp;

    #[shared]
    struct Shared {}

    #[local]
    struct Local {
        heartbeat: board::Led,
        // Constructed here to prove the portable driver/control layer is part
        // of the board image. Hardware adapters are deliberately not armed.
        _firmware: RumbaFirmware,
    }

    #[init]
    fn init(cx: init::Context) -> (Shared, Local) {
        let board::Resources { mut gpio2, pins, .. } = board::t40(cx.device);
        let heartbeat = board::led(&mut gpio2, pins.p13);

        Systick::start(
            cx.core.SYST,
            board::ARM_FREQUENCY,
            rtic_monotonics::create_systick_token!(),
        );

        heartbeat_task::spawn().unwrap();
        (
            Shared {},
            Local {
                heartbeat,
                _firmware: RumbaFirmware::new_with_protocol(
                    profile::driver_config(),
                    profile::RECEIVER_PROTOCOL,
                ),
            },
        )
    }

    /// Slow boot heartbeat only. This is not the robot control loop.
    #[task(local = [heartbeat])]
    async fn heartbeat_task(cx: heartbeat_task::Context) {
        loop {
            cx.local.heartbeat.toggle();
            Systick::delay(250.millis()).await;
        }
    }
}
