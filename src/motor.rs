//! Pololu DRV8838 motor driver.
//!
//! Wiring and the 63% run duty cycle below match what was confirmed to
//! actually spin the motor in the standalone Arduino bring-up test at
//! `hardware/arduino/motor-test/motor_test.ino` (EN=[`pins::MOTOR_EN`],
//! PH=[`pins::MOTOR_PH`], nSLEEP=[`pins::MOTOR_NSLEEP`]; see
//! `docs/project-recap.md` for the full bring-up history). Re-verify on
//! hardware before changing the duty cycle or PWM frequency.

use esp_hal::gpio::{Level, Output};
use esp_hal::ledc::LowSpeed;
use esp_hal::ledc::channel::{Channel, ChannelIFace};

/// PWM duty cycle used to run the motor, matching the Arduino test's
/// `analogWrite(MOTOR_EN, 160)` (160/255 is ~63%).
pub const RUN_DUTY_PCT: u8 = 63;

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Direction {
    Forward,
    Reverse,
}

/// A single DRV8838-driven brushed motor: PH selects direction, EN is PWM'd
/// for speed, nSLEEP gates the driver asleep (coast, low power) or awake.
pub struct Motor<'a> {
    en: Channel<'a, LowSpeed>,
    ph: Output<'a>,
    nsleep: Output<'a>,
}

impl<'a> Motor<'a> {
    /// `en` must already be configured against a running LEDC timer (see
    /// `esp_hal::ledc`); `ph`/`nsleep` are plain digital outputs. Starts
    /// stopped and asleep, matching the Arduino test's boot state.
    pub fn new(en: Channel<'a, LowSpeed>, ph: Output<'a>, nsleep: Output<'a>) -> Self {
        let mut motor = Self { en, ph, nsleep };
        motor.stop();
        motor
    }

    /// Wakes the driver and runs the motor at [`RUN_DUTY_PCT`] in the given
    /// direction.
    pub fn run(&mut self, direction: Direction) {
        self.nsleep.set_high();
        self.ph.set_level(match direction {
            Direction::Forward => Level::Low,
            Direction::Reverse => Level::High,
        });
        let _ = self.en.set_duty(RUN_DUTY_PCT);
    }

    /// Disables drive (EN low dynamically brakes the motor) and puts the
    /// driver to sleep.
    pub fn stop(&mut self) {
        let _ = self.en.set_duty(0);
        self.nsleep.set_low();
    }
}
