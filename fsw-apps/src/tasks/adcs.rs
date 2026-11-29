//! ADCS task loop, from `flight/tasks/adcs.py`.
//!
//! Each cycle senses the satellite's state (magnetic field, angular rate, sun vector or eclipse),
//! updates the mode, then runs the controller on the coils:
//!
//! ```text
//! read mag, gyro, light sensors ─▶ modes::next ─┬─ AcsOff / VeryFastTumbling: coils off, power cut
//!                                               ├─ B-dot:  6 mag samples 80 ms apart ─▶ coils 0.5 s ─▶ off
//!                                               └─ others: every 50 ms for 1 s, read gyro ─▶ coils ─▶ off
//! ```
//!
//! The task is generic over the `fsw-hal` traits and a delay, so it has no idea which board or chip
//! it runs on: the gyro and the magnetometer may be one chip (v4) or two. Embassy `#[task]` functions cannot be generic, so a binary wraps it in a small task
//! with concrete types.
//!
//! Not ported yet: the satellite state machine (low power keeps the coils off, detumbling and
//! nominal set the gyro range) and loading the controller and the magnetometer bias from the SD
//! card.

use fsw_hal::actuators::{COILS, Magnetorquers};
use fsw_hal::sensors::{Gyro, LIGHT_SENSORS, LightSensors, Magnetometer};
use fsw_hal::{DelayNs, Vec3};

use crate::adcs::control::{self, BDOT_SAMPLES, bdot};
use crate::adcs::modes::{self, Controller, Mode};
use crate::adcs::sensors::{check_gyro, check_mag};
use crate::adcs::sun::sun_vector;
use crate::adcs::{MagCalibration, Reading, Status, coils};

/// ADCS runs at 1 Hz.
pub const PERIOD_MS: u32 = 1000;

/// B-dot: time between magnetometer samples.
pub const BDOT_SAMPLE_MS: u32 = 80;
/// B-dot: how long the coils run on each command.
pub const BDOT_COIL_ON_MS: u32 = 500;

/// B-cross and sun pointing: how often the gyro is read and the coils updated.
pub const CONTROL_STEP_MS: u32 = 50;
/// B-cross and sun pointing: how long the coils run each cycle.
pub const CONTROL_MS: u32 = 1000;

/// The controller to start with (`CONTROLLER_MODE` in the flight config).
pub const DEFAULT_CONTROLLER: Controller = Controller::Bdot;

/// One cycle's state, for logging and telemetry.
#[derive(Debug, Clone, Copy, PartialEq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct Cycle {
    /// Mode after this cycle's update.
    pub mode: Mode,
    pub controller: Controller,
    /// Angular rate in rad/s: the last reading of the cycle.
    pub gyro: Reading,
    /// Magnetic field in T, calibrated: the last reading of the cycle.
    pub mag: Reading,
    /// Unit sun vector, body frame.
    pub sun: Reading,
    /// Illuminance per light sensor in lux, `None` for a failed read.
    pub lux: [Option<f32>; LIGHT_SENSORS],
    /// Which coils were available at the last command.
    pub coils: [bool; COILS],
    /// The last throttle sent to the coils during the cycle; zero if they did not run.
    pub throttles: [f32; COILS],
}

pub struct AdcsTask<G, M, L, C, D> {
    gyro: G,
    mag: M,
    light: L,
    coils: C,
    delay: D,
    mag_cal: MagCalibration,
    controller: Controller,
    mode: Mode,
    /// False once the coils may be driving, until they are next stopped.
    coils_off: bool,
    /// Whether the coil power line has been cut.
    coils_unpowered: bool,
}

impl<G, M, L, C, D> AdcsTask<G, M, L, C, D>
where
    G: Gyro,
    M: Magnetometer,
    L: LightSensors,
    C: Magnetorquers,
    D: DelayNs,
{
    /// Starts in `Tumbling` with [`DEFAULT_CONTROLLER`], assuming the coils are stopped and powered
    /// (as the board leaves them after boot).
    pub fn new(gyro: G, mag: M, light: L, coils: C, mag_cal: MagCalibration, delay: D) -> Self {
        Self {
            gyro,
            mag,
            light,
            coils,
            delay,
            mag_cal,
            controller: DEFAULT_CONTROLLER,
            mode: Mode::Tumbling,
            coils_off: true,
            coils_unpowered: false,
        }
    }

    pub fn mode(&self) -> Mode {
        self.mode
    }

    /// Switch controller (ground command). Takes effect next cycle.
    pub fn set_controller(&mut self, controller: Controller) {
        self.controller = controller;
    }

    /// Replace the magnetometer calibration (ground command). Takes effect on the next reading.
    pub fn set_mag_calibration(&mut self, cal: MagCalibration) {
        self.mag_cal = cal;
    }

    /// Run one cycle: sense, update the mode, then control. Returns the cycle's state and how long
    /// it spent waiting, in ms.
    pub async fn step(&mut self) -> (Cycle, u32) {
        let mag = self.read_mag().await;
        let gyro = check_gyro(self.gyro.angular_rate().await);
        let lux = self.light.lux().await.map(Result::ok);
        let sun = sun_vector(&lux);

        self.mode = modes::next(self.mode, self.controller, &gyro, &sun);

        let mut cycle = Cycle {
            mode: self.mode,
            controller: self.controller,
            gyro,
            mag,
            sun,
            lux,
            coils: [false; COILS],
            throttles: [0.0; COILS],
        };

        let waited = match self.mode {
            Mode::AcsOff | Mode::VeryFastTumbling => {
                self.coils_off(true).await;
                0
            }
            _ => {
                if self.coils_unpowered {
                    self.coils.set_power(true).await;
                    self.coils_unpowered = false;
                }
                match self.controller {
                    Controller::Bdot => self.bdot_cycle(&mut cycle).await,
                    _ => self.control_cycle(&mut cycle).await,
                }
            }
        };
        (cycle, waited)
    }

    /// Run forever, one [`Self::step`] per [`PERIOD_MS`], handing each cycle to `on_cycle`
    /// (logging, telemetry). The time a step spends waiting counts towards the period; its I/O
    /// time does not, so the period drifts by that.
    pub async fn run(&mut self, mut on_cycle: impl FnMut(&Cycle)) -> ! {
        loop {
            let (cycle, waited) = self.step().await;
            on_cycle(&cycle);
            self.delay.delay_ms(PERIOD_MS.saturating_sub(waited)).await;
        }
    }

    async fn read_mag(&mut self) -> Reading {
        check_mag(self.mag.magnetic_field().await, &self.mag_cal)
    }

    /// B-dot: sample the field [`BDOT_SAMPLES`] times, run the coils for [`BDOT_COIL_ON_MS`], then
    /// stop them. Any failed sample leaves the coils off for the cycle.
    async fn bdot_cycle(&mut self, cycle: &mut Cycle) -> u32 {
        let mut samples = [[0.0; 3]; BDOT_SAMPLES];
        let mut good = 0;
        let mut last_ok = None;
        let mut waited = 0;
        for (k, sample) in samples.iter_mut().enumerate() {
            let r = self.read_mag().await;
            if r.status == Status::Ok {
                *sample = r.value;
                good += 1;
                last_ok = Some(r);
            }
            if k < BDOT_SAMPLES - 1 {
                self.delay.delay_ms(BDOT_SAMPLE_MS).await;
                waited += BDOT_SAMPLE_MS;
            }
        }
        // The cycle's field is the last good sample, failed if none was.
        cycle.mag = last_ok.unwrap_or(Reading {
            status: Status::MagFail,
            value: [0.0; 3],
        });

        if good == BDOT_SAMPLES {
            let u = bdot(&samples, BDOT_SAMPLE_MS as f32 / 1000.0);
            self.drive(u, cycle).await;
        } else {
            self.coils_off(false).await;
        }

        self.delay.delay_ms(BDOT_COIL_ON_MS).await;
        self.coils_off(false).await;
        waited + BDOT_COIL_ON_MS
    }

    /// B-cross / sun pointing: every [`CONTROL_STEP_MS`] for [`CONTROL_MS`], read the gyro and
    /// update the coils, then stop them.
    async fn control_cycle(&mut self, cycle: &mut Cycle) -> u32 {
        for _ in 0..CONTROL_MS / CONTROL_STEP_MS {
            cycle.gyro = check_gyro(self.gyro.angular_rate().await);
            let u = control::throttle(
                self.controller,
                self.mode,
                &cycle.gyro,
                &cycle.mag,
                &cycle.sun,
            );
            self.drive(u, cycle).await;
            self.delay.delay_ms(CONTROL_STEP_MS).await;
        }
        self.coils_off(false).await;
        CONTROL_MS
    }

    /// Split `u` across the available coils and send it.
    async fn drive(&mut self, u: Vec3, cycle: &mut Cycle) {
        let available = self.coils.available().await;
        let throttles = coils::allocate(u, cycle.mag.value, available);
        self.coils.set_throttles(throttles).await;
        self.coils_off = false;
        cycle.coils = available;
        cycle.throttles = throttles;
    }

    /// Stop the coils if they may be running. With `cut_power`, also switch off their power line,
    /// stopping the coils first even if they already are (as `zero_all_coils` does).
    async fn coils_off(&mut self, cut_power: bool) {
        let cut = cut_power && !self.coils_unpowered;
        if !self.coils_off || cut {
            self.coils.set_throttles([0.0; COILS]).await;
            self.coils_off = true;
        }
        if cut {
            self.coils.set_power(false).await;
            self.coils_unpowered = true;
        }
    }
}
