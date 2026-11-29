//! ADCS mode logic, from `update_mode` in `sensors.py`.
//!
//! Every threshold pair is a hysteresis band: a mode is entered at the `_LO` side and left at the
//! `_HI` side, so noise near a threshold does not make the mode flicker.

use fsw_hal::Vec3;

use super::control::{INERTIA, MAJOR_AXIS, MOMENTUM_TARGET};
use super::math::{mat_vec, norm, scale, sub};
use super::{Reading, Status};

/// ADCS mode. Discriminants are the telemetry codes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Mode {
    /// Spinning outside the stable bounds.
    Tumbling = 0,
    /// Spinning inside the stable bounds.
    Stable = 1,
    /// Roughly pointed at the sun.
    SunPointing = 2,
    /// Done: the coils can be switched off.
    AcsOff = 3,
    /// Spinning too fast for the coils to help.
    VeryFastTumbling = 4,
}

/// Which control law runs outside tumbling. Discriminants are the command and telemetry codes.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
#[repr(u8)]
pub enum Controller {
    /// B-dot detumbling only.
    Bdot = 0,
    /// B-cross detumbling only.
    Bcross = 1,
    /// Spin stabilisation, then sun pointing.
    SunPointing = 2,
}

/// Enter very-fast tumbling above this rate with B-dot, in rad/s (150 deg/s).
pub const VF_TUMBLING_TOL_BDOT: f32 = 2.62;
/// Enter very-fast tumbling above this rate with the other controllers, in rad/s (175 deg/s).
pub const VF_TUMBLING_TOL: f32 = 3.05;
/// Leave tumbling for stable below this rate, in rad/s (30 deg/s).
pub const TUMBLING_TOL: f32 = 0.54;

/// Detumbling controllers: switch off below this rate, in rad/s (4 deg/s).
pub const DETUMBLED_TOL_LO: f32 = 0.070;
/// Detumbling controllers: switch back on above this rate, in rad/s (5 deg/s).
pub const DETUMBLED_TOL_HI: f32 = 0.087;

/// Move on to sun pointing once the momentum is within about 15° of the major axis.
pub const STABLE_TOL_LO: f32 = 0.26;
/// Fall back to stable once the momentum is more than about 20° off the major axis.
pub const STABLE_TOL_HI: f32 = 0.34;

/// Switch off once the momentum is within about 10° of the sun.
pub const SUN_POINTED_TOL_LO: f32 = 0.176;
/// Resume sun pointing once the momentum is more than about 15° off the sun.
pub const SUN_POINTED_TOL_HI: f32 = 0.26;

/// The next mode, from the current one, the controller, this cycle's gyro reading and sun vector.
///
/// A failed gyro forces `Stable`, the safe mode. The tumbling checks apply to every controller;
/// the rest depends on whether the controller only detumbles or also points at the sun.
pub fn next(current: Mode, controller: Controller, gyro: &Reading, sun: &Reading) -> Mode {
    if gyro.status != Status::Ok {
        return Mode::Stable;
    }

    let omega = gyro.value;
    let rate = norm(omega);
    let vf_tol = match controller {
        Controller::Bdot => VF_TUMBLING_TOL_BDOT,
        _ => VF_TUMBLING_TOL,
    };

    match current {
        Mode::VeryFastTumbling => {
            return if rate < vf_tol {
                Mode::Tumbling
            } else {
                Mode::VeryFastTumbling
            };
        }
        Mode::Tumbling => {
            return if rate <= TUMBLING_TOL {
                Mode::Stable
            } else if rate >= vf_tol {
                Mode::VeryFastTumbling
            } else {
                Mode::Tumbling
            };
        }
        _ if rate >= TUMBLING_TOL => return Mode::Tumbling,
        _ => {}
    }

    if controller != Controller::SunPointing {
        return detumbled(current, rate);
    }
    pointing(current, omega, sun)
}

/// `Stable` / `AcsOff` for the detumbling-only controllers. `SunPointing` cannot happen with them
/// and is treated like `AcsOff`.
fn detumbled(current: Mode, rate: f32) -> Mode {
    let off = if current == Mode::Stable {
        rate < DETUMBLED_TOL_LO
    } else {
        rate < DETUMBLED_TOL_HI
    };
    if off { Mode::AcsOff } else { Mode::Stable }
}

/// `Stable` / `SunPointing` / `AcsOff` for the sun-pointing controller.
fn pointing(current: Mode, omega: Vec3, sun: &Reading) -> Mode {
    let h = mat_vec(&INERTIA, omega);
    // How far the momentum is from the target spin, as a fraction of the target.
    let momentum_error = norm(sub(MAJOR_AXIS, scale(h, 1.0 / norm(MOMENTUM_TARGET))));
    let sun_ok = sun.status == Status::Ok;

    if current == Mode::Stable {
        return if momentum_error <= STABLE_TOL_LO && sun_ok {
            Mode::SunPointing
        } else {
            Mode::Stable
        };
    }

    // Without a sun vector there is nothing to judge pointing by, so stay put.
    if !sun_ok {
        return current;
    }
    let h_norm = norm(h);
    if h_norm == 0.0 {
        return Mode::SunPointing;
    }
    let sun_error = norm(sub(sun.value, scale(h, 1.0 / h_norm)));

    if current == Mode::SunPointing {
        return if momentum_error >= STABLE_TOL_LO {
            Mode::Stable
        } else if sun_error <= SUN_POINTED_TOL_LO {
            Mode::AcsOff
        } else {
            Mode::SunPointing
        };
    }

    // AcsOff
    if momentum_error >= STABLE_TOL_HI {
        Mode::Stable
    } else if sun_error >= SUN_POINTED_TOL_HI {
        Mode::SunPointing
    } else {
        Mode::AcsOff
    }
}
