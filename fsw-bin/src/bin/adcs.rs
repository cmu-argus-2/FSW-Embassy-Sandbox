//! Runs the full ADCS task on mainboard v4 with each device behind its own device task. At 1 Hz ADCS
//! reads the BMX160 gyro and magnetometer and the nine light sensors, updates its mode, runs the
//! controller on the six magnetorquer coils, and logs each cycle over USB (defmt).
//!
//! **This drives the coils.** On the bench the satellite is not free to rotate, so the controller
//! will not converge; it stays in its current mode and keeps commanding the coils.
//!
//! ```text
//! high-priority executor (SWI_IRQ_0)       thread-mode executor
//! ──────────────────────────────────       ────────────────────
//! imu_task:   owns the IMU    ◀── GYRO_REQ ── adcs_task: gyro   = GyroClient
//!                             ◀── MAG_REQ ───            mag    = MagClient
//!                             ── ADCS_VEC ─────▶ (one slot per reply type)
//! light_task: owns 9 OPT4003  ◀── LIGHT_REQ ─            light  = LightClient
//!                             ── ADCS_LUX ─────▶
//! coil_task:  owns 6 DRV8235  ◀── COIL_REQ ──            coils  = CoilClient
//!             and COIL_EN     ── ADCS_COIL ────▶
//! ```
//!
//! On v4 one chip serves both channels. On a board with a separate magnetometer, a magnetometer
//! task would serve `MAG_REQ` instead and nothing else here would change.
//!
//! Run with `cargo run --release --bin adcs`, then read the logs with defmt-print.

#![no_std]
#![no_main]

use defmt::info;
use embassy_executor::{InterruptExecutor, Spawner};
use embassy_rp::interrupt;
use embassy_rp::interrupt::{InterruptExt, Priority};
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{Delay, Timer};
use panic_probe as _;

use fsw_apps::adcs::MagCalibration;
use fsw_apps::adcs::modes::Controller;
use fsw_apps::tasks::adcs::AdcsTask;
use fsw_board::gpio::Watchdog;
use fsw_board::hardware::Hardware;
use fsw_board::services::clients::{CoilClient, GyroClient, LightClient, MagClient};
use fsw_board::services::coils::{self, Coils};
use fsw_board::services::imu::{self, Imu};
use fsw_board::services::light::{self, Lights};
use fsw_board::services::{
    CoilChannel, CoilSlot, GyroChannel, LightChannel, LuxSlot, MagChannel, VecSlot,
};

/// Controller to run: `Controller::Bdot` (the flight default) or `Controller::Bcross`.
const CONTROLLER: Controller = Controller::Bdot;

/// Angular rate requests, served by the IMU.
static GYRO_REQ: GyroChannel = Channel::new();
/// Magnetic field requests, served by the IMU.
static MAG_REQ: MagChannel = Channel::new();
/// Light sensor requests, served by the light sensor service.
static LIGHT_REQ: LightChannel = Channel::new();
/// Coil requests, served by the coil service.
static COIL_REQ: CoilChannel = Channel::new();
/// ADCS's reply slots, one per reply type, shared by its clients of that type: ADCS waits for each
/// reply before sending its next request.
static ADCS_VEC: VecSlot = Signal::new();
static ADCS_LUX: LuxSlot = Signal::new();
static ADCS_COIL: CoilSlot = Signal::new();

type Adcs = AdcsTask<GyroClient, MagClient, LightClient, CoilClient, Delay>;

/// Executor for device tasks. It runs from a software interrupt, so its tasks preempt everything on
/// the thread-mode executor (`main`'s) as soon as they have work.
static EXECUTOR_HIGH: InterruptExecutor = InterruptExecutor::new();

#[interrupt]
unsafe fn SWI_IRQ_0() {
    unsafe { EXECUTOR_HIGH.on_interrupt() }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let r = fsw_board::init();

    // Enable the external hardware watchdog and kick it from its own task, before anything else.
    // Left unconfigured, WDT_EN can leave it enabled with nothing kicking it, and the board resets
    // about 30 s after boot.
    spawner
        .spawn(watchdog_task(Watchdog::new(r.watchdog, true)))
        .unwrap();
    spawner
        .spawn(fsw_board::usb_log::usb_logger(r.usb))
        .unwrap();
    // Give the host time to open the USB serial port before logging.
    Timer::after_secs(3).await;

    let Hardware {
        power,
        imu,
        lights,
        coils,
        ..
    } = Hardware::init(r.power, r.i2c0, r.i2c1).await;

    interrupt::SWI_IRQ_0.set_priority(Priority::P2);
    let high_spawner = EXECUTOR_HIGH.start(interrupt::SWI_IRQ_0);

    // The IMU moves into its service task, which is now its only owner. It serves both channels.
    high_spawner.spawn(imu_task(imu)).unwrap();
    high_spawner.spawn(light_task(lights)).unwrap();
    high_spawner.spawn(coil_task(coils)).unwrap();

    // ADCS gets one client per trait. `AdcsTask` only needs a `Gyro` and a `Magnetometer`, so it
    // cannot tell that both come from the same chip.
    let gyro = GyroClient::new(&GYRO_REQ, &ADCS_VEC);
    let mag = MagClient::new(&MAG_REQ, &ADCS_VEC);
    let light = LightClient::new(&LIGHT_REQ, &ADCS_LUX);
    let coils = CoilClient::new(&COIL_REQ, &ADCS_COIL);
    let mut adcs = AdcsTask::new(gyro, mag, light, coils, MagCalibration::NONE, Delay);
    adcs.set_controller(CONTROLLER);
    spawner.spawn(adcs_task(adcs)).unwrap();

    // `power` holds the power-line enable pins. Dropping it would switch the lines off, so `main`
    // keeps it and never returns.
    let _power = power;
    core::future::pending::<()>().await;
}

#[embassy_executor::task]
async fn watchdog_task(mut wdt: Watchdog) {
    loop {
        wdt.kick();
        Timer::after_millis(200).await;
    }
}

#[embassy_executor::task]
async fn imu_task(imu: Imu) {
    imu::run(imu, &GYRO_REQ, &MAG_REQ).await
}

#[embassy_executor::task]
async fn light_task(lights: Lights) {
    light::run(lights, &LIGHT_REQ).await
}

#[embassy_executor::task]
async fn coil_task(coils: Coils) {
    coils::run(coils, &COIL_REQ).await
}

#[embassy_executor::task]
async fn adcs_task(mut task: Adcs) {
    task.run(|c| {
        // The task keeps the field in T; log it in µT, where Earth's field is about 25-65.
        let mag_ut = c.mag.value.map(|b| b * 1e6);
        info!(
            "{} ({}) | mag [{=f32}, {=f32}, {=f32}] uT ({}) | gyro [{=f32}, {=f32}, {=f32}] rad/s ({})",
            c.mode,
            c.controller,
            mag_ut[0],
            mag_ut[1],
            mag_ut[2],
            c.mag.status,
            c.gyro.value[0],
            c.gyro.value[1],
            c.gyro.value[2],
            c.gyro.status,
        );
        info!(
            "  sun [{=f32}, {=f32}, {=f32}] ({}) | coils {} throttle {}",
            c.sun.value[0], c.sun.value[1], c.sun.value[2], c.sun.status, c.coils, c.throttles,
        );
    })
    .await
}
