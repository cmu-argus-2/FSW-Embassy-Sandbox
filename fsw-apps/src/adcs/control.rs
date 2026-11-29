//! Control laws, from `acs.py`. Each returns a magnetorquer throttle in the body frame with every
//! axis in [-1, 1], to be split across the coils by [`super::coils::allocate`].
//!
//! The caller decides whether a law may run (a reading's status must be `Ok`); the laws only fall
//! back to [`FALLBACK`] for inputs they cannot use.

use fsw_hal::Vec3;

use super::math::{Mat3, cross, mat_vec, norm, scale, soft_clip, sub};
use super::modes::{Controller, Mode};
use super::{Reading, Status};

/// Throttle when a law cannot run: coils off.
pub const FALLBACK: Vec3 = [0.0; 3];

/// Inertia matrix in kg·m², body frame.
pub const INERTIA: Mat3 = [
    [3.544e-03, -1.8729e-05, -5.2467e-06],
    [-1.8729e-05, 3.590e-03, 1.9134e-05],
    [-5.2467e-06, 1.9134e-05, 4.120e-03],
];

/// Unit vector along the major principal axis of [`INERTIA`]: the axis the satellite spins about.
pub const MAJOR_AXIS: Vec3 = [-0.01027212, 0.03638753, 0.99928496];

/// Target spin rate for spin stabilisation, in rad/s (20 deg/s).
pub const OMEGA_TARGET: f32 = 0.35;

/// Target angular momentum in N·m·s: [`INERTIA`] times a spin of [`OMEGA_TARGET`] about
/// [`MAJOR_AXIS`].
pub const MOMENTUM_TARGET: Vec3 = {
    let w = [
        MAJOR_AXIS[0] * OMEGA_TARGET,
        MAJOR_AXIS[1] * OMEGA_TARGET,
        MAJOR_AXIS[2] * OMEGA_TARGET,
    ];
    let j = INERTIA;
    [
        j[0][0] * w[0] + j[0][1] * w[1] + j[0][2] * w[2],
        j[1][0] * w[0] + j[1][1] * w[1] + j[1][2] * w[2],
        j[2][0] * w[0] + j[2][1] * w[1] + j[2][2] * w[2],
    ]
};

pub const SPIN_STABILIZING_GAIN: f32 = 2.0e7;
pub const DETUMBLE_GAIN: f32 = 1.0e5;

/// Number of magnetometer samples B-dot differentiates over.
pub const BDOT_SAMPLES: usize = 6;

/// Least-squares slope weights for [`BDOT_SAMPLES`] evenly spaced samples, oldest first.
const DERIVATIVE_WEIGHTS: [f32; BDOT_SAMPLES] = [
    -5.0 / 35.0,
    -3.0 / 35.0,
    -1.0 / 35.0,
    1.0 / 35.0,
    3.0 / 35.0,
    5.0 / 35.0,
];

/// Spin stabilisation (B-cross on momentum error): drives the angular momentum to
/// [`MOMENTUM_TARGET`], soft-clipped.
///
/// `omega` in rad/s, `mag` in T.
pub fn spin_stabilizing(omega: Vec3, mag: Vec3) -> Vec3 {
    let error = sub(MOMENTUM_TARGET, mat_vec(&INERTIA, omega));
    soft_clip(scale(cross(mag, error), SPIN_STABILIZING_GAIN))
}

/// Sun pointing: turns the angular momentum direction towards the sun. Bang-bang, so the throttle
/// is a unit vector, or [`FALLBACK`] when the sun vector or the rate is zero or the torque
/// direction is degenerate.
///
/// `sun` is a unit vector, `omega` in rad/s, `mag` in T.
pub fn sun_pointing(sun: Vec3, omega: Vec3, mag: Vec3) -> Vec3 {
    if norm(sun) == 0.0 || norm(omega) == 0.0 {
        return FALLBACK;
    }
    let h = mat_vec(&INERTIA, omega);
    let error = sub(sun, scale(h, 1.0 / norm(h)));
    let u = cross(mag, error);
    let u_norm = norm(u);
    if u_norm < 1e-8 {
        return FALLBACK;
    }
    scale(u, 1.0 / u_norm)
}

/// B-dot detumbling: opposes the rate of change of the field, soft-clipped.
///
/// `mag` holds [`BDOT_SAMPLES`] fields in T, oldest first, `dt` s apart. A non-positive `dt` gives
/// [`FALLBACK`].
pub fn bdot(mag: &[Vec3; BDOT_SAMPLES], dt: f32) -> Vec3 {
    // Written as `!(dt > 0)` so NaN falls back.
    if !(dt > 0.0) {
        return FALLBACK;
    }
    let mut b_dot = [0.0; 3];
    for (b, w) in mag.iter().zip(DERIVATIVE_WEIGHTS) {
        for i in 0..3 {
            b_dot[i] += b[i] * w;
        }
    }
    soft_clip(scale(b_dot, -DETUMBLE_GAIN / dt))
}

/// B-cross detumbling: opposes the rate using `-k (B × ω)`, soft-clipped.
///
/// `mag` in T, `omega` in rad/s.
pub fn bcross(mag: Vec3, omega: Vec3) -> Vec3 {
    soft_clip(scale(cross(mag, omega), -DETUMBLE_GAIN))
}

/// This cycle's throttle for the B-cross and sun-pointing controllers, from `_apply_control` in the
/// flight task: the law that fits `controller` and `mode`, or [`FALLBACK`] when a reading it needs
/// failed. B-dot runs its own sampling cycle through [`bdot`] and gets [`FALLBACK`] here.
pub fn throttle(
    controller: Controller,
    mode: Mode,
    gyro: &Reading,
    mag: &Reading,
    sun: &Reading,
) -> Vec3 {
    let imu_ok = gyro.status == Status::Ok && mag.status == Status::Ok;
    match (controller, mode) {
        (Controller::Bcross, _) if imu_ok => bcross(mag.value, gyro.value),
        (Controller::SunPointing, Mode::Tumbling | Mode::Stable) if imu_ok => {
            spin_stabilizing(gyro.value, mag.value)
        }
        (Controller::SunPointing, Mode::SunPointing) if imu_ok && sun.status == Status::Ok => {
            sun_pointing(sun.value, gyro.value, mag.value)
        }
        _ => FALLBACK,
    }
}
