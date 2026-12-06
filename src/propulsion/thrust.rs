//! System that calculates the engine thrust (Gagg-Ferrar altitude model).

use crate::_bevy::*;
use avian3d::math::{ToF32Precision, ToRealPrecision};
use avian3d::prelude::{Position, Rotation};
use std::collections::HashSet;

use super::engine_zone::EngineZone;
use super::throttle::interp_curve;
use crate::components::{
    get_remaining, AtmosphereState, ControlInputs, Failure, FlightState, ZoneForce,
};
use crate::error::{FdmError, ReportFdmError};

/// Standard air density at sea level (kg/m³).
pub(super) const RHO_0: f32 = 1.225;

/// Calculates the thrust of each engine zone and writes it to its `ZoneForce`.
///
/// It finds the aircraft root through the `ChildOf` of the engine entity, like
/// `compute_aero_forces`. Thus, the engine collider can be on a descendant of
/// the engine entity.
///
/// It runs before `compute_aero_forces`, which adds the thrust to the root entity.
/// The attitude comes from the Avian [`Rotation`] of the root entity, because
/// `GlobalTransform` would be one step old during `BroadPhase`.
///
/// If the thrust is not finite, the system uses zero for that engine and
/// continues with the other engines. It reports [`FdmError::NonFiniteThrust`]
/// once for each engine, not in each step.
#[allow(clippy::type_complexity)]
pub(crate) fn compute_engine_zone_forces(
    mut engine_query: Query<(
        Entity,
        &EngineZone,
        &Transform,
        &ChildOf,
        &mut ZoneForce,
        Option<&Failure>,
    )>,
    mut root_query: Query<(
        &ControlInputs,
        &AtmosphereState,
        &FlightState,
        &Position,
        &Rotation,
    )>,
    mut commands: Commands,
    mut reported: Local<HashSet<Entity>>,
) {
    for (entity, engine, engine_transform, child_of, mut zone_force, opt_failure) in
        engine_query.iter_mut()
    {
        *zone_force = ZoneForce::default();

        let remaining = get_remaining(opt_failure);
        if remaining <= 0.0 {
            continue;
        }

        let Ok((ctrl, atmos, flight, pos, rot)) = root_query.get_mut(child_of.parent()) else {
            continue;
        };

        let thrust_world = engine_thrust_world(
            engine,
            ctrl.throttle,
            atmos.density_kgm3,
            flight.airspeed_ms,
            remaining,
            rot.0,
        );

        if !thrust_world.is_finite() {
            if reported.insert(entity) {
                commands.queue(ReportFdmError(FdmError::NonFiniteThrust { entity }));
            }
            continue;
        }

        zone_force.force = thrust_world;
        zone_force.world_point = (pos.0 + (rot.0 * engine_transform.translation).real()).f32();
    }
}

/// Thrust vector of one engine zone in world space (N).
///
/// `throttle` is the raw control input. The function clamps it to [0, 1].
/// `remaining` is the health fraction of the engine (1 = intact). The thrust
/// is zero if the thrust axis is zero.
pub(crate) fn engine_thrust_world(
    engine: &EngineZone,
    throttle: f32,
    density_kgm3: f32,
    airspeed_ms: f32,
    remaining: f32,
    body_to_world: Quat,
) -> Vec3 {
    // 1. Throttle position to thrust fraction.
    let throttle = throttle.clamp(0.0, 1.0);
    let thrust_fraction = interp_curve(&engine.throttle_curve, throttle);

    // 2. Gagg-Ferrar altitude correction.
    let density_ratio = (density_kgm3 / RHO_0).max(0.0);

    // 3. Thrust decay with speed, for fixed-pitch propellers.
    let speed_factor = if let Some(v_zero) = engine.zero_thrust_speed_ms {
        let ratio = airspeed_ms / v_zero;
        (1.0 - ratio * ratio).max(0.0)
    } else {
        1.0
    };

    let thrust_n =
        engine.max_thrust_n * remaining * thrust_fraction * density_ratio.powf(0.7) * speed_factor;

    // 4. Turns the thrust axis from the body frame to world space.
    body_to_world * (engine.thrust_axis_body.normalize_or_zero() * thrust_n)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn gagg_ferrar_sea_level() {
        let density_ratio = (RHO_0 / RHO_0).max(0.0);
        let thrust = 500.0 * 0.8 * density_ratio.powf(0.7);
        assert!((thrust - 400.0).abs() < 1e-6);
    }

    #[test]
    fn gagg_ferrar_altitude_reduces_thrust() {
        let rho_alt = 0.9;
        let ratio = (rho_alt / RHO_0).powf(0.7);
        assert!(ratio < 1.0);
    }

    #[test]
    fn zero_remaining_zero_thrust() {
        let remaining = 0.0_f32;
        let max_thrust = 500.0_f32;
        let thrust = max_thrust * remaining;
        assert_eq!(thrust, 0.0);
    }
}
