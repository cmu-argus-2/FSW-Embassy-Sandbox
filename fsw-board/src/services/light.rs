//! Light sensor service: the nine OPT4003s and the task that owns them. Each request reads every
//! sensor in turn.
//!
//! The X-, Y- and Z- sensors are on I2C0; the X+, Y+ and the four Z+ pyramid sensors are on I2C1.

use defmt::{error, info};
use fsw_hal::SensorFault;
use fsw_hal::sensors::LIGHT_SENSORS;
use fsw_lib::drivers::opt4003::OPT4003;

use super::{LightChannel, LightRequest};
use crate::addresses::{i2c0, i2c1};
use crate::i2c_bus::{I2c0Device, I2c1Device};

// ── Device ──────────────────────────────────────────────────────────────────────────────────────

/// One light sensor, on whichever bus it is wired to.
pub enum Sensor {
    I2c0(OPT4003<I2c0Device>),
    I2c1(OPT4003<I2c1Device>),
}

/// The light sensors, indexed by [`fsw_hal::sensors::LightSensor`]. `ok[i]` is false for a sensor that failed to
/// start; it is not read.
pub struct Lights {
    sensors: [Sensor; LIGHT_SENSORS],
    ok: [bool; LIGHT_SENSORS],
}

/// Set up every light sensor. `bus0` and `bus1` make a new device handle on each bus. A sensor
/// that fails to start is logged and reported as [`SensorFault`] from then on, so the board still
/// boots.
pub async fn init(
    mut bus0: impl FnMut() -> I2c0Device,
    mut bus1: impl FnMut() -> I2c1Device,
) -> Lights {
    let mut on0 = |addr| Sensor::I2c0(OPT4003::new(bus0(), addr));
    let mut on1 = |addr| Sensor::I2c1(OPT4003::new(bus1(), addr));
    // Same order as `fsw_hal::sensors::LightSensor`.
    let mut sensors = [
        on1(i2c1::LIGHT_XP),
        on0(i2c0::LIGHT_XM),
        on1(i2c1::LIGHT_YP),
        on0(i2c0::LIGHT_YM),
        on1(i2c1::LIGHT_ZP_XP),
        on1(i2c1::LIGHT_ZP_YM),
        on1(i2c1::LIGHT_ZP_XM),
        on1(i2c1::LIGHT_ZP_YP),
        on0(i2c0::LIGHT_ZM),
    ];
    let mut ok = [false; LIGHT_SENSORS];
    for (i, s) in sensors.iter_mut().enumerate() {
        let result = match s {
            Sensor::I2c0(d) => d
                .init()
                .await
                .map_err(|e| error!("light {} init failed: {}", i, e)),
            Sensor::I2c1(d) => d
                .init()
                .await
                .map_err(|e| error!("light {} init failed: {}", i, e)),
        };
        ok[i] = result.is_ok();
    }
    info!("light sensors up: {}", ok);
    Lights { sensors, ok }
}

impl Lights {
    async fn lux(&mut self) -> [Result<f32, SensorFault>; LIGHT_SENSORS] {
        let mut out = [Err(SensorFault); LIGHT_SENSORS];
        for (i, s) in self.sensors.iter_mut().enumerate() {
            if !self.ok[i] {
                continue;
            }
            out[i] = match s {
                Sensor::I2c0(d) => d
                    .lux()
                    .await
                    .map_err(|e| error!("light {} read failed: {}", i, e)),
                Sensor::I2c1(d) => d
                    .lux()
                    .await
                    .map_err(|e| error!("light {} read failed: {}", i, e)),
            }
            .map_err(|()| SensorFault);
        }
        out
    }
}

// ── Service task ────────────────────────────────────────────────────────────────────────────────

/// Own the light sensors and answer requests one at a time, forever.
pub async fn run(mut lights: Lights, requests: &'static LightChannel) -> ! {
    loop {
        let LightRequest { reply } = requests.receive().await;
        reply.signal(lights.lux().await);
    }
}
