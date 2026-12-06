//! Engine zone component.

use crate::_bevy::*;
use serde::{Deserialize, Serialize};

/// Configuration of a piston engine. Attach it to an engine entity that is a
/// direct child of the aircraft root entity, like an `AeroZone`.
///
/// The engine mass comes from an Avian collider. The collider can be on the
/// engine entity or on a descendant of it, for example on the mesh entity of
/// a glTF node.
///
/// In each physics step, `compute_engine_zone_forces` writes the thrust and
/// the world position of the engine into the `ZoneForce` of this entity.
/// Then `compute_aero_forces` adds the thrust to the root entity. It also
/// adds the torque from the moment arm between the CG and the engine.
///
/// If the same entity has a [`crate::components::Failure`], the crate reads
/// the damage state from it. If it has no `Failure`, the engine is fully
/// intact.
///
/// It is on the **engine child entity**.
///
/// ## Required components
///
/// - ZoneForce: the FDM writes it in each physics step. Do not change it.
///
/// Insert a `Transform` too: the position and orientation of the zone in the
/// body frame of the root. The crate does not insert a default, because a zone
/// at the root origin gives wrong forces with no sign of the error. Without a
/// `Transform`, the FDM skips the zone, and `AircraftFdmPlugin` reports
/// [`FdmError::ZoneWithoutTransform`](crate::error::FdmError::ZoneWithoutTransform).
#[derive(Component, Reflect, Serialize, Deserialize, Clone, Debug)]
#[reflect(Component, Serialize, Deserialize)]
#[require(crate::components::zone_force::ZoneForce)]
pub struct EngineZone {
    /// Maximum static thrust at sea level (N).
    pub max_thrust_n: f32,
    /// Table from the throttle position to the thrust fraction. Each entry is
    /// `[throttle, fraction]`. `throttle` is in [0, 1]. The throttle values
    /// must be strictly increasing.
    pub throttle_curve: Vec<[f32; 2]>,
    /// Thrust direction in the body frame (unit vector). Usually `Vec3::X` (forward).
    pub thrust_axis_body: Vec3,

    /// Airspeed at which the propeller makes zero net thrust (m/s).
    ///
    /// It models how the thrust of a fixed-pitch propeller changes with
    /// speed. The thrust multiplier is `max(0, 1 − (V / V_zero)²)`:
    ///
    /// - At V = 0: factor = 1.0 (full static thrust)
    /// - At V = V_zero: factor = 0.0 (the propeller windmills)
    ///
    /// `None` disables the speed dependence (constant-thrust model).
    /// Typical values for light general-aviation aircraft: 70–90 m/s
    /// (J-3 Cub: approximately 80 m/s).
    pub zero_thrust_speed_ms: Option<f32>,
}

impl Default for EngineZone {
    fn default() -> Self {
        Self {
            max_thrust_n: 0.0,
            throttle_curve: vec![[0.0, 0.0], [1.0, 1.0]],
            thrust_axis_body: Vec3::X,
            zero_thrust_speed_ms: None,
        }
    }
}
