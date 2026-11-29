//! Small vector helpers for [`Vec3`]. `no_std` has no float `sqrt`, so it comes from `libm`.

use fsw_hal::Vec3;

/// 3x3 matrix, row-major.
pub type Mat3 = [[f32; 3]; 3];

pub fn dot(a: Vec3, b: Vec3) -> f32 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub fn cross(a: Vec3, b: Vec3) -> Vec3 {
    [
        a[1] * b[2] - a[2] * b[1],
        a[2] * b[0] - a[0] * b[2],
        a[0] * b[1] - a[1] * b[0],
    ]
}

pub fn norm(a: Vec3) -> f32 {
    libm::sqrtf(dot(a, a))
}

pub fn sub(a: Vec3, b: Vec3) -> Vec3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub fn scale(a: Vec3, k: f32) -> Vec3 {
    [a[0] * k, a[1] * k, a[2] * k]
}

pub fn mat_vec(m: &Mat3, v: Vec3) -> Vec3 {
    [dot(m[0], v), dot(m[1], v), dot(m[2], v)]
}

/// `u / sqrt(|u|² + 1)`: keeps the direction of `u` and smoothly bounds its norm below 1.
pub fn soft_clip(u: Vec3) -> Vec3 {
    scale(u, 1.0 / libm::sqrtf(dot(u, u) + 1.0))
}
