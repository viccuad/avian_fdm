//! Timers and counters of the FDM systems.
//!
//! [`FdmDiagnostics`] uses the diagnostics pattern of Avian. Avian resets the
//! resource before each physics step, and each FDM system writes its own
//! field. Refer to the crate docs, section "Diagnostics".

use crate::_bevy::*;
use avian3d::diagnostics::PhysicsDiagnostics;
use bevy_diagnostic::DiagnosticPath;
use core::time::Duration;

/// Time of each FDM system in the last physics step, and counters.
///
/// `AircraftFdmPlugin` inserts this resource. Avian resets it to the default
/// before each physics step. Thus, each value is for one physics step and for
/// all aircraft together. In a frame with no physics step, the values are
/// from the last step.
///
/// If the app has the avian3d feature `bevy_diagnostic` and the Avian
/// `PhysicsDiagnosticsPlugin`, Avian also writes the values to the Bevy
/// `DiagnosticsStore`, with the paths of the associated constants. The timers
/// are in milliseconds there.
#[derive(Resource, Debug, Default, Reflect)]
#[reflect(Resource, Debug)]
pub struct FdmDiagnostics {
    /// Time of `update_planet_gravity`.
    pub gravity: Duration,
    /// Time of `update_atmosphere`.
    pub atmosphere: Duration,
    /// Time of `update_flight_state`.
    pub flight_state: Duration,
    /// Time of `compute_engine_zone_forces`.
    pub engine_forces: Duration,
    /// Time of `compute_aero_forces`.
    pub aero_forces: Duration,
    /// Number of `AeroZone` entities with a force in `compute_aero_forces`.
    ///
    /// A zone has no force if the airspeed of its aircraft is near zero, if
    /// its `Failure::remaining` is 0, or if its force is not finite.
    pub aero_zone_count: u32,
}

impl FdmDiagnostics {
    /// Diagnostic path of [`FdmDiagnostics::gravity`].
    pub const GRAVITY: &'static DiagnosticPath = &DiagnosticPath::const_new("avian_fdm/gravity");
    /// Diagnostic path of [`FdmDiagnostics::atmosphere`].
    pub const ATMOSPHERE: &'static DiagnosticPath =
        &DiagnosticPath::const_new("avian_fdm/atmosphere");
    /// Diagnostic path of [`FdmDiagnostics::flight_state`].
    pub const FLIGHT_STATE: &'static DiagnosticPath =
        &DiagnosticPath::const_new("avian_fdm/flight_state");
    /// Diagnostic path of [`FdmDiagnostics::engine_forces`].
    pub const ENGINE_FORCES: &'static DiagnosticPath =
        &DiagnosticPath::const_new("avian_fdm/engine_forces");
    /// Diagnostic path of [`FdmDiagnostics::aero_forces`].
    pub const AERO_FORCES: &'static DiagnosticPath =
        &DiagnosticPath::const_new("avian_fdm/aero_forces");
    /// Diagnostic path of [`FdmDiagnostics::aero_zone_count`].
    pub const AERO_ZONE_COUNT: &'static DiagnosticPath =
        &DiagnosticPath::const_new("avian_fdm/aero_zone_count");

    /// Sum of the time of all FDM systems.
    pub fn total(&self) -> Duration {
        self.gravity + self.atmosphere + self.flight_state + self.engine_forces + self.aero_forces
    }
}

impl PhysicsDiagnostics for FdmDiagnostics {
    fn timer_paths(&self) -> Vec<(&'static DiagnosticPath, Duration)> {
        vec![
            (Self::GRAVITY, self.gravity),
            (Self::ATMOSPHERE, self.atmosphere),
            (Self::FLIGHT_STATE, self.flight_state),
            (Self::ENGINE_FORCES, self.engine_forces),
            (Self::AERO_FORCES, self.aero_forces),
        ]
    }

    fn counter_paths(&self) -> Vec<(&'static DiagnosticPath, u32)> {
        vec![(Self::AERO_ZONE_COUNT, self.aero_zone_count)]
    }
}
