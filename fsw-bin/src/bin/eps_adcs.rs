//! Runs the EPS task and the ADCS task together on mainboard v4, each device behind its own device
//! task: the union of the `eps` and `adcs` binaries.
//!
//! - EPS reads the four rail power monitors at 1 Hz and the fuel gauge every 5 s.
//! - ADCS reads the BMX160 gyro and magnetometer and the nine light sensors at 1 Hz, updates its
//!   mode, and runs the controller ([`CONTROLLER`]) on the six magnetorquer coils.
//!
//! Both log over USB (defmt), each line prefixed `EPS` or `ADCS`.
//!
//! RAM use is reported every 10 s as `BENCH` rows: static RAM, the stack's high-water mark and their
//! sum (see `fsw_board::stack`), labelled `eps_adcs`. Filter them with `grep BENCH`; the last report
//! of a run is its peak. Static RAM per task: `./mem.sh eps_adcs`.
//!
//! **This drives the coils.** On the bench the satellite is not free to rotate, so the controller
//! will not converge; it follows the board's motion and keeps commanding the coils.
//!
//! ```text
//! high-priority executor (SWI_IRQ_0)               thread-mode executor
//! ──────────────────────────────────               ────────────────────
//! power_monitor_task ×4  ◀── *_PWR_REQ ──────────  eps_task:  monitors   = [PowerMonitorClient; 4]
//!                        ── EPS_POWER_REPLY ─────▶            fuel_gauge = FuelGaugeClient
//! fuel_gauge_task        ◀── BATTERY_REQ ────────
//!                        ── EPS_BATTERY_REPLY ───▶
//! imu_task               ◀── GYRO_REQ / MAG_REQ ─  adcs_task: gyro, mag  = GyroClient, MagClient
//!                        ── ADCS_VEC ────────────▶
//! light_task             ◀── LIGHT_REQ ──────────            light      = LightClient
//!                        ── ADCS_LUX ────────────▶
//! coil_task              ◀── COIL_REQ ───────────            coils      = CoilClient
//!                        ── ADCS_COIL ───────────▶
//! watchdog_task (thread-mode): kicks the external watchdog every 200 ms
//! ```
//!
//! Each app has its own reply slots, so the two never read each other's replies. The device tasks
//! share I2C1 (power monitors, fuel gauge, half the light sensors and coils) through the bus mutex,
//! so a slow transfer from one only delays the other. Both apps wait with async timers, so neither
//! blocks the thread-mode executor.
//!
//! Run with `cargo run --release --bin eps_adcs`, then read the logs with defmt-print
//! (`./log.sh ../target/thumbv8m.main-none-eabihf/release/eps_adcs`).

#![no_std]
#![no_main]

use defmt::{info, warn};
use embassy_executor::{InterruptExecutor, Spawner};
use embassy_rp::interrupt;
use embassy_rp::interrupt::{InterruptExt, Priority};
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{Delay, Timer};
use panic_probe as _;

use fsw_lib::bench::PORT;

use fsw_apps::adcs::MagCalibration;
use fsw_apps::adcs::modes::Controller;
use fsw_apps::eps::Rail;
use fsw_apps::tasks::adcs::AdcsTask;
use fsw_apps::tasks::eps::{EpsTask, Readings};
use fsw_board::gpio::Watchdog;
use fsw_board::hardware::Hardware;
use fsw_board::services::clients::{
    CoilClient, FuelGaugeClient, GyroClient, LightClient, MagClient, PowerMonitorClient,
};
use fsw_board::services::coils::{self, Coils};
use fsw_board::services::fuel_gauge::{self, Gauge};
use fsw_board::services::imu::{self, Imu};
use fsw_board::services::light::{self, Lights};
use fsw_board::services::power_monitor::{self, Monitor};
use fsw_board::services::{
    BatteryChannel, BatterySlot, CoilChannel, CoilSlot, GyroChannel, LightChannel, LuxSlot,
    MagChannel, PowerChannel, PowerSlot, VecSlot,
};
use fsw_board::stack;

/// How often RAM use is reported.
const RAM_REPORT_SECS: u64 = 2;

/// ADCS controller: `Controller::Bdot` (the flight default) or `Controller::Bcross`.
const CONTROLLER: Controller = Controller::Bdot;

// ---- EPS channels and reply slots

/// Power requests, one channel per rail, each served by that rail's monitor.
static BOARD_PWR_REQ: PowerChannel = Channel::new();
static GPS_PWR_REQ: PowerChannel = Channel::new();
static RADIO_PWR_REQ: PowerChannel = Channel::new();
static JETSON_PWR_REQ: PowerChannel = Channel::new();
/// Battery requests, served by the fuel gauge.
static BATTERY_REQ: BatteryChannel = Channel::new();
/// EPS's reply slots, one per reply type: EPS waits for each reply before sending its next request.
static EPS_POWER_REPLY: PowerSlot = Signal::new();
static EPS_BATTERY_REPLY: BatterySlot = Signal::new();

// ---- ADCS channels and reply slots

/// Angular rate and magnetic field requests, both served by the IMU.
static GYRO_REQ: GyroChannel = Channel::new();
static MAG_REQ: MagChannel = Channel::new();
/// Light sensor requests, served by the light sensor service.
static LIGHT_REQ: LightChannel = Channel::new();
/// Coil requests, served by the coil service.
static COIL_REQ: CoilChannel = Channel::new();
/// ADCS's reply slots, one per reply type, shared by its clients of that type.
static ADCS_VEC: VecSlot = Signal::new();
static ADCS_LUX: LuxSlot = Signal::new();
static ADCS_COIL: CoilSlot = Signal::new();

type Adcs = AdcsTask<GyroClient, MagClient, LightClient, CoilClient, Delay>;
type Eps = EpsTask<FuelGaugeClient, PowerMonitorClient, Delay>;

/// Executor for device tasks. It runs from a software interrupt, so its tasks preempt everything on
/// the thread-mode executor (`main`'s) as soon as they have work.
static EXECUTOR_HIGH: InterruptExecutor = InterruptExecutor::new();

#[interrupt]
unsafe fn SWI_IRQ_0() {
    unsafe { EXECUTOR_HIGH.on_interrupt() }
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    // First, so the stack high-water mark covers everything after it.
    stack::paint();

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
    spawner.spawn(ram_task()).unwrap();
    // Give the host time to open the USB serial port before logging.
    Timer::after_secs(3).await;
    info!("STACK after boot: {=usize} B", stack::peak());

    let Hardware {
        power,
        imu,
        lights,
        coils,
        board_pwr,
        gps_pwr,
        radio_pwr,
        jetson_pwr,
        fuel_gauge,
    } = Hardware::init(r.power, r.i2c0, r.i2c1).await;
    info!("STACK after Hardware::init: {=usize} B", stack::peak());

    interrupt::SWI_IRQ_0.set_priority(Priority::P2);
    let high_spawner = EXECUTOR_HIGH.start(interrupt::SWI_IRQ_0);

    // Each device moves into its service task, which is now its only owner.
    for (monitor, requests) in [
        (board_pwr, &BOARD_PWR_REQ),
        (gps_pwr, &GPS_PWR_REQ),
        (radio_pwr, &RADIO_PWR_REQ),
        (jetson_pwr, &JETSON_PWR_REQ),
    ] {
        high_spawner
            .spawn(power_monitor_task(monitor, requests))
            .unwrap();
    }
    high_spawner.spawn(fuel_gauge_task(fuel_gauge)).unwrap();
    high_spawner.spawn(imu_task(imu)).unwrap();
    high_spawner.spawn(light_task(lights)).unwrap();
    high_spawner.spawn(coil_task(coils)).unwrap();

    // EPS: one client per rail, in `Rail` order, all sharing one reply slot.
    let monitors = [
        PowerMonitorClient::new(&BOARD_PWR_REQ, &EPS_POWER_REPLY),
        PowerMonitorClient::new(&GPS_PWR_REQ, &EPS_POWER_REPLY),
        PowerMonitorClient::new(&RADIO_PWR_REQ, &EPS_POWER_REPLY),
        PowerMonitorClient::new(&JETSON_PWR_REQ, &EPS_POWER_REPLY),
    ];
    let fuel_gauge = FuelGaugeClient::new(&BATTERY_REQ, &EPS_BATTERY_REPLY);
    spawner
        .spawn(eps_task(EpsTask::new(fuel_gauge, monitors, Delay)))
        .unwrap();

    // ADCS: one client per trait. Gyro and magnetometer come from the same chip, which it cannot
    // tell.
    let gyro = GyroClient::new(&GYRO_REQ, &ADCS_VEC);
    let mag = MagClient::new(&MAG_REQ, &ADCS_VEC);
    let light = LightClient::new(&LIGHT_REQ, &ADCS_LUX);
    let coils = CoilClient::new(&COIL_REQ, &ADCS_COIL);
    let mut adcs = AdcsTask::new(gyro, mag, light, coils, MagCalibration::NONE, Delay);
    adcs.set_controller(CONTROLLER);
    spawner.spawn(adcs_task(adcs)).unwrap();
    info!("STACK after spawning every task: {=usize} B", stack::peak());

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

/// Report RAM use: static RAM (fixed), the stack's high-water mark so far, and their sum. Both
/// executors run on the one main stack, so the peak covers every task and interrupt. The peak only
/// grows, so the last report of a run is the run's peak.
#[embassy_executor::task]
async fn ram_task() {
    let static_ram = stack::static_ram();
    loop {
        Timer::after_secs(RAM_REPORT_SECS).await;
        let peak = stack::peak();
        info!("STACK periodic: {=usize} B", peak);
        info!(
            "BENCH,{=str},memory,static_ram,eps_adcs,total,{=usize},B,1",
            PORT, static_ram
        );
        info!(
            "BENCH,{=str},memory,stack_peak,eps_adcs,max,{=usize},B,1",
            PORT, peak
        );
        info!(
            "BENCH,{=str},memory,ram_used,eps_adcs,max,{=usize},B,1",
            PORT,
            static_ram + peak
        );
        info!(
            "BENCH,{=str},memory,ram_used,eps_adcs,max,{=f32},%,1",
            PORT,
            stack::percent_of_ram(static_ram + peak)
        );
        info!(
            "RAM: {=usize} B static ({=f32} %) + {=usize} B stack peak ({=f32} %) = {=usize} B, {=f32} % of {=usize} KiB",
            static_ram,
            stack::percent_of_ram(static_ram),
            peak,
            stack::percent_of_ram(peak),
            static_ram + peak,
            stack::percent_of_ram(static_ram + peak),
            stack::ram_size() / 1024
        );
    }
}

// ---- device tasks (high-priority executor)

#[embassy_executor::task(pool_size = Rail::COUNT)]
async fn power_monitor_task(monitor: Monitor, requests: &'static PowerChannel) {
    power_monitor::run(monitor, requests).await
}

#[embassy_executor::task]
async fn fuel_gauge_task(gauge: Gauge) {
    fuel_gauge::run(gauge, &BATTERY_REQ).await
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

// ---- app tasks (thread-mode executor)

#[embassy_executor::task]
async fn eps_task(mut task: Eps) {
    task.run(log_eps).await
}

#[embassy_executor::task]
async fn adcs_task(mut task: Adcs) {
    task.run(|c| {
        // The task keeps the field in T; log it in µT, where Earth's field is about 25-65.
        let mag_ut = c.mag.value.map(|b| b * 1e6);
        info!(
            "ADCS {} ({}) | mag [{=f32}, {=f32}, {=f32}] uT ({}) | gyro [{=f32}, {=f32}, {=f32}] rad/s ({})",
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
            "ADCS   sun [{=f32}, {=f32}, {=f32}] ({}) | coils {} throttle {}",
            c.sun.value[0], c.sun.value[1], c.sun.value[2], c.sun.status, c.coils, c.throttles,
        );
    })
    .await
}

fn log_eps(r: &Readings) {
    for rail in &r.rails {
        match rail.value {
            Some(p) if rail.over_limit => warn!(
                "EPS {} {=f32} V {=f32} A: over power limit",
                rail.rail, p.voltage, p.current
            ),
            Some(p) => info!("EPS {} {=f32} V {=f32} A", rail.rail, p.voltage, p.current),
            None => warn!("EPS {} read failed", rail.rail),
        }
    }
    match r.battery {
        Some(Ok(b)) => info!(
            "EPS battery {=f32} % {=f32} Ah {=f32} V {=f32} A | {=f32} / {=f32} / {=f32} C | flag {}",
            b.soc,
            b.capacity,
            b.voltage,
            b.current,
            b.temperature_ain1,
            b.temperature_ain2,
            b.temperature_die,
            r.flag
        ),
        Some(Err(_)) => warn!("EPS battery read failed | flag {}", r.flag),
        None => {}
    }
}
