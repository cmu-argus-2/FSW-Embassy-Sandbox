//! Sun vector from the light sensors, from `compute_body_sun_vector_from_lux` in `sun.py`.
//!
//! Argus has a light sensor on each of the X+, X-, Y+, Y- and Z- faces and a pyramid of four on
//! the Z+ face, each tilted 45° towards one of the side faces. A lit sensor reads roughly
//! `lux = I · (n · s)` for its normal `n` and the sun direction `s`, so the sun vector is the
//! weighted least-squares solution of `N q = lux` over the lit sensors, normalised.

use super::{Reading, Status};

pub use fsw_hal::sensors::{LIGHT_SENSORS, LightSensor};

/// A sensor reading at or below this many lux is treated as unlit.
pub const ILLUMINATION_THRESHOLD_LUX: f32 = 3000.0;

/// `1/√2`: the normal components of the 45° Z+ sensors.
const INV_SQRT2: f32 = core::f32::consts::FRAC_1_SQRT_2;

/// Unit sun vector in the body frame from one lux reading per sensor (`None` for a sensor that
/// failed to read), indexed by [`LightSensor`].
///
/// Fails with a zero vector and:
/// - `SunNoReadings` if every sensor failed;
/// - `SunEclipse` if no sensor is lit;
/// - `SunNotEnoughReadings` if the lit sensors do not pin down all three axes;
/// - `ZeroNorm` if the solution is too short to normalise.
pub fn sun_vector(lux: &[Option<f32>; LIGHT_SENSORS]) -> Reading {
    let fail = |status| Reading {
        status,
        value: [0.0; 3],
    };

    if lux.iter().all(Option::is_none) {
        return fail(Status::SunNoReadings);
    }

    // A failed sensor counts as unlit. `r` is its reading, `w` its weight (1 if lit, 0 if not).
    let sensor = |s: LightSensor| -> (f32, f32) {
        match lux[s as usize] {
            Some(r) if r > ILLUMINATION_THRESHOLD_LUX => (r, 1.0),
            Some(r) => (r, 0.0),
            None => (0.0, 0.0),
        }
    };
    let (r_xp, w_xp) = sensor(LightSensor::XP);
    let (r_xm, w_xm) = sensor(LightSensor::XM);
    let (r_yp, w_yp) = sensor(LightSensor::YP);
    let (r_ym, w_ym) = sensor(LightSensor::YM);
    let (r_zm, w_zm) = sensor(LightSensor::ZM);
    let (r_zxp, w_zxp) = sensor(LightSensor::ZpXp);
    let (r_zxm, w_zxm) = sensor(LightSensor::ZpXm);
    let (r_zyp, w_zyp) = sensor(LightSensor::ZpYp);
    let (r_zym, w_zym) = sensor(LightSensor::ZpYm);

    // Nᵀ W N = [[a, 0, c], [0, b, d], [c, d, e]]: the X-Y term is zero by the sensor geometry.
    let a = w_xp + w_xm + 0.5 * (w_zxp + w_zxm);
    let b = w_yp + w_ym + 0.5 * (w_zyp + w_zym);
    let e = w_zm + 0.5 * (w_zxp + w_zxm + w_zyp + w_zym);
    let c = 0.5 * (w_zxp - w_zxm);
    let d = 0.5 * (w_zyp - w_zym);

    // The trace is the number of lit sensors.
    if a + b + e < 1e-8 {
        return fail(Status::SunEclipse);
    }
    // Nᵀ W N is invertible exactly when a, b and the Schur complement s are all positive.
    if a < 1e-8 || b < 1e-8 {
        return fail(Status::SunNotEnoughReadings);
    }
    let s = e - c * c / a - d * d / b;
    if s < 1e-8 {
        return fail(Status::SunNotEnoughReadings);
    }

    // g = Nᵀ W lux
    let gx = w_xp * r_xp - w_xm * r_xm + INV_SQRT2 * (w_zxp * r_zxp - w_zxm * r_zxm);
    let gy = w_yp * r_yp - w_ym * r_ym + INV_SQRT2 * (w_zyp * r_zyp - w_zym * r_zym);
    let gz =
        -w_zm * r_zm + INV_SQRT2 * (w_zxp * r_zxp + w_zxm * r_zxm + w_zyp * r_zyp + w_zym * r_zym);

    // Solve (Nᵀ W N) q = g by eliminating x and y.
    let qz = (gz - c * gx / a - d * gy / b) / s;
    let qx = (gx - c * qz) / a;
    let qy = (gy - d * qz) / b;

    let norm_sq = qx * qx + qy * qy + qz * qz;
    if norm_sq < 1e-9 {
        return fail(Status::ZeroNorm);
    }
    let inv = 1.0 / libm::sqrtf(norm_sq);
    Reading {
        status: Status::Ok,
        value: [qx * inv, qy * inv, qz * inv],
    }
}
