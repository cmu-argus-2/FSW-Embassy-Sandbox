//! Actuators.

/// The magnetorquer coils, one per face. Discriminants index the per-coil arrays of
/// [`Magnetorquers`].
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Coil {
    XP = 0,
    XM = 1,
    YP = 2,
    YM = 3,
    ZP = 4,
    ZM = 5,
}

impl Coil {
    /// Every coil, in index order.
    pub const ALL: [Self; COILS] = [Self::XP, Self::XM, Self::YP, Self::YM, Self::ZP, Self::ZM];
}

pub const COILS: usize = 6;

/// The magnetorquer coils and their shared power line.
///
/// A coil that fails is reported unavailable rather than as an error: the controller works around
/// missing coils, so all it needs to know is which ones it can use.
#[allow(async_fn_in_trait)]
pub trait Magnetorquers {
    /// Which coils can be driven, indexed by [`Coil`]. All false while the power line is off.
    async fn available(&mut self) -> [bool; COILS];

    /// Drive each coil at a throttle in [-1, 1] of its full voltage, indexed by [`Coil`]; 0 stops
    /// it. Unavailable coils are skipped.
    async fn set_throttles(&mut self, throttles: [f32; COILS]);

    /// Switch the coil drivers' power line. Off cuts their quiescent draw; on brings them back up,
    /// coils stopped, and retries any that had failed.
    async fn set_power(&mut self, on: bool);
}
