//! Magnetorquer coil allocation, from `mcm_coil_allocator` in `acs.py`.
//!
//! Argus has one coil on each face. The two coils of an axis share that axis's throttle; if both
//! coils of one axis are down, the throttle is projected so that axis needs no dipole.

use fsw_hal::Vec3;

pub use fsw_hal::actuators::{COILS, Coil};

/// Split a body-frame throttle across the coils.
///
/// `available` says which coils can be driven, indexed by [`Coil`]. `mag` (T) is only used when one
/// axis has no working coil: the throttle then loses the component along `mag` that cancels that
/// axis, which changes the dipole but not the torque `m × B`. With two or more dead axes the
/// throttle is used as is.
///
/// The result is one throttle per coil, zero for unavailable coils, scaled down so the coil vector
/// stays within the power limit.
pub fn allocate(u: Vec3, mag: Vec3, available: [bool; COILS]) -> [f32; COILS] {
    let both = |axis: usize| available[2 * axis] && available[2 * axis + 1];
    let any = |axis: usize| available[2 * axis] || available[2 * axis + 1];

    // Only a single failed axis is compensated.
    let mut dead = (0..3).filter(|&axis| !any(axis));
    let dead_axis = match (dead.next(), dead.next()) {
        (Some(axis), None) => Some(axis),
        _ => None,
    };

    let mut u = u;
    if let Some(axis) = dead_axis
        && libm::fabsf(mag[axis]) > 1e-9
    {
        let k = u[axis] / mag[axis];
        for i in 0..3 {
            u[i] -= k * mag[i];
        }
    }

    // Both coils on an axis each take half its throttle (0.5 v² to the norm²); a lone coil takes
    // all of it (v²).
    let mut norm_sq = 0.0;
    for axis in 0..3 {
        let v = u[axis];
        if both(axis) {
            norm_sq += 0.5 * v * v;
        } else if any(axis) {
            norm_sq += v * v;
        }
    }
    let scale = f32::max(1.0, libm::sqrtf(norm_sq) * 0.707);

    let mut throttle = [0.0; COILS];
    for axis in 0..3 {
        let v = u[axis] / scale;
        let (p, m) = (2 * axis, 2 * axis + 1);
        match (available[p], available[m]) {
            (true, true) => {
                throttle[p] = 0.5 * v;
                throttle[m] = 0.5 * v;
            }
            (true, false) => throttle[p] = v,
            (false, true) => throttle[m] = v,
            (false, false) => {}
        }
    }
    throttle
}
