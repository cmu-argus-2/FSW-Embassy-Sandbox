//! Magnetorquer service: the six DRV8235 coil drivers, their shared enable line (`COIL_EN`) and
//! the task that owns them.
//!
//! The X+, Y+ and Z+ drivers are on I2C1; the X-, Y- and Z- drivers are on I2C0. A driver that
//! fails to start, or fails a command, is reported unavailable until the next power-on, which
//! retries it.

use defmt::{error, info};
use embassy_rp::gpio::Output;
use embassy_time::Timer;
use fsw_hal::actuators::COILS;
use fsw_lib::drivers::drv8235::DRV8235;

use super::{CoilChannel, CoilOp, CoilRequest};
use crate::addresses::{i2c0, i2c1};
use crate::i2c_bus::{I2c0Device, I2c1Device};

/// Time for the drivers to wake after `COIL_EN` goes high.
pub const POWER_ON_SETTLE_MS: u64 = 10;

// ── Device ──────────────────────────────────────────────────────────────────────────────────────

/// One coil driver, on whichever bus it is wired to.
pub enum Driver {
    I2c0(DRV8235<I2c0Device>),
    I2c1(DRV8235<I2c1Device>),
}

impl Driver {
    async fn init(&mut self) -> bool {
        let result = match self {
            Self::I2c0(d) => d
                .init()
                .await
                .map_err(|e| error!("coil init failed: {}", e)),
            Self::I2c1(d) => d
                .init()
                .await
                .map_err(|e| error!("coil init failed: {}", e)),
        };
        result.is_ok()
    }

    async fn set_throttle(&mut self, throttle: f32) -> bool {
        let result = match self {
            Self::I2c0(d) => d
                .set_throttle(Some(throttle))
                .await
                .map_err(|e| error!("coil command failed: {}", e)),
            Self::I2c1(d) => d
                .set_throttle(Some(throttle))
                .await
                .map_err(|e| error!("coil command failed: {}", e)),
        };
        result.is_ok()
    }
}

/// The coil drivers, indexed by [`fsw_hal::actuators::Coil`], and their enable line.
pub struct Coils {
    drivers: [Driver; COILS],
    /// Started and has not failed since the last power-on.
    ok: [bool; COILS],
    enable: Output<'static>,
}

/// Set up every coil driver. `enable` is the `COIL_EN` line, already high from the boot sequence.
/// `bus0` and `bus1` make a new device handle on each bus.
pub async fn init(
    enable: Output<'static>,
    mut bus0: impl FnMut() -> I2c0Device,
    mut bus1: impl FnMut() -> I2c1Device,
) -> Coils {
    let mut on0 = |addr| Driver::I2c0(DRV8235::new(bus0(), addr));
    let mut on1 = |addr| Driver::I2c1(DRV8235::new(bus1(), addr));
    // Same order as `fsw_hal::actuators::Coil`.
    let drivers = [
        on1(i2c1::TORQUE_XP),
        on0(i2c0::TORQUE_XM),
        on1(i2c1::TORQUE_YP),
        on0(i2c0::TORQUE_YM),
        on1(i2c1::TORQUE_ZP),
        on0(i2c0::TORQUE_ZM),
    ];
    let mut coils = Coils {
        drivers,
        ok: [false; COILS],
        enable,
    };
    coils.start_all().await;
    coils
}

impl Coils {
    fn available(&self) -> [bool; COILS] {
        let powered = self.enable.is_set_high();
        self.ok.map(|ok| ok && powered)
    }

    async fn start_all(&mut self) {
        for (d, ok) in self.drivers.iter_mut().zip(self.ok.iter_mut()) {
            *ok = d.init().await;
        }
        info!("coil drivers up: {}", self.ok);
    }

    async fn set_throttles(&mut self, throttles: [f32; COILS]) {
        let available = self.available();
        for (i, d) in self.drivers.iter_mut().enumerate() {
            if available[i] && !d.set_throttle(throttles[i]).await {
                self.ok[i] = false;
            }
        }
    }

    async fn set_power(&mut self, on: bool) {
        if on == self.enable.is_set_high() {
            return;
        }
        if on {
            self.enable.set_high();
            Timer::after_millis(POWER_ON_SETTLE_MS).await;
            self.start_all().await;
        } else {
            self.enable.set_low();
        }
    }
}

// ── Service task ────────────────────────────────────────────────────────────────────────────────

/// Own the coils and answer requests one at a time, forever. Every reply is the coils'
/// availability after the request.
pub async fn run(mut coils: Coils, requests: &'static CoilChannel) -> ! {
    loop {
        let CoilRequest { op, reply } = requests.receive().await;
        match op {
            CoilOp::Available => {}
            CoilOp::SetThrottles(t) => coils.set_throttles(t).await,
            CoilOp::SetPower(on) => coils.set_power(on).await,
        }
        reply.signal(coils.available());
    }
}
