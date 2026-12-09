//! System that calculates the engine thrust.

use crate::_bevy::*;
use avian3d::math::{ToF32Precision, ToRealPrecision};
use avian3d::prelude::{Position, Rotation};
use std::collections::HashSet;

use super::engine_zone::EngineZone;
use super::throttle::interp_curve;
use crate::atmosphere::RHO0;
use crate::components::{
    get_remaining, AtmosphereState, ControlInputs, Failure, FlightState, ZoneForce,
};
use crate::diagnostics::FdmDiagnostics;
use crate::error::{FdmError, ReportFdmError};
use bevy_platform::time::Instant;

/// Exponent of the density ratio in the thrust: T ~ (rho / rho_0)^0.7.
///
/// It is not the Gagg-Farrar formula. The module docs of `propulsion` compare
/// the two.
const DENSITY_EXPONENT: f32 = sourced!(
    0.7,
    "Estimate: first avian_fdm design (2026-03), no published source; not validated"
);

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
    mut diagnostics: ResMut<FdmDiagnostics>,
) {
    let start = Instant::now();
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
    diagnostics.engine_forces = start.elapsed();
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

    // 2. Altitude correction.
    let density_ratio = (density_kgm3 / RHO0).max(0.0);

    // 3. Thrust decay with speed, for fixed-pitch propellers.
    let speed_factor = if let Some(v_zero) = engine.zero_thrust_speed_ms {
        let ratio = airspeed_ms / v_zero;
        (1.0 - ratio * ratio).max(0.0)
    } else {
        1.0
    };

    let thrust_n = engine.max_thrust_n
        * remaining
        * thrust_fraction
        * density_ratio.powf(DENSITY_EXPONENT)
        * speed_factor;

    // 4. Turns the thrust axis from the body frame to world space.
    body_to_world * (engine.thrust_axis_body.normalize_or_zero() * thrust_n)
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f32::consts::FRAC_PI_2;

    // Relative to the thrust, which is about 500 N in f32.
    const REL_TOL: f32 = 1e-6;
    const MAX_THRUST_N: f32 = 500.0;
    const ZERO_THRUST_SPEED_MS: f32 = 80.0;
    const FULL_THROTTLE: f32 = 1.0;
    const INTACT: f32 = 1.0;
    const STATIC_MS: f32 = 0.0;

    fn engine() -> EngineZone {
        EngineZone {
            max_thrust_n: MAX_THRUST_N,
            zero_thrust_speed_ms: Some(ZERO_THRUST_SPEED_MS),
            ..Default::default()
        }
    }

    fn thrust(
        engine: &EngineZone,
        throttle: f32,
        density_kgm3: f32,
        airspeed_ms: f32,
        remaining: f32,
    ) -> Vec3 {
        engine_thrust_world(
            engine,
            throttle,
            density_kgm3,
            airspeed_ms,
            remaining,
            Quat::IDENTITY,
        )
    }

    fn assert_close(actual: Vec3, expected: Vec3) {
        assert!(
            (actual - expected).length() <= REL_TOL * expected.length(),
            "{actual:?} != {expected:?}"
        );
    }

    #[test]
    fn sea_level_full_throttle_static_gives_max_thrust_along_the_axis() {
        let t = thrust(&engine(), FULL_THROTTLE, RHO0, STATIC_MS, INTACT);
        assert_close(t, Vec3::X * MAX_THRUST_N);
    }

    #[test]
    fn lower_density_scales_thrust_by_the_density_ratio_power() {
        let density_kgm3 = 0.9;
        let t = thrust(&engine(), FULL_THROTTLE, density_kgm3, STATIC_MS, INTACT);
        let expected_n = MAX_THRUST_N * (density_kgm3 / RHO0).powf(DENSITY_EXPONENT);
        assert_close(t, Vec3::X * expected_n);
    }

    #[test]
    fn half_the_zero_thrust_speed_gives_three_quarters_of_the_thrust() {
        let speed_factor = 0.75;
        let t = thrust(
            &engine(),
            FULL_THROTTLE,
            RHO0,
            0.5 * ZERO_THRUST_SPEED_MS,
            INTACT,
        );
        assert_close(t, Vec3::X * MAX_THRUST_N * speed_factor);
    }

    #[test]
    fn zero_thrust_speed_gives_zero_thrust() {
        let t = thrust(&engine(), FULL_THROTTLE, RHO0, ZERO_THRUST_SPEED_MS, INTACT);
        assert_eq!(t, Vec3::ZERO);
    }

    #[test]
    fn detached_engine_gives_zero_thrust() {
        let detached = 0.0;
        let t = thrust(&engine(), FULL_THROTTLE, RHO0, STATIC_MS, detached);
        assert_eq!(t, Vec3::ZERO);
    }

    #[test]
    fn throttle_above_one_gives_full_throttle_thrust() {
        let over_throttle = 1.5;
        let e = engine();
        assert_eq!(
            thrust(&e, over_throttle, RHO0, STATIC_MS, INTACT),
            thrust(&e, FULL_THROTTLE, RHO0, STATIC_MS, INTACT)
        );
    }

    #[test]
    fn zero_thrust_axis_gives_zero_thrust_not_nan() {
        let e = EngineZone {
            thrust_axis_body: Vec3::ZERO,
            ..engine()
        };
        assert_eq!(
            thrust(&e, FULL_THROTTLE, RHO0, STATIC_MS, INTACT),
            Vec3::ZERO
        );
    }

    /// A rotation of 90 deg about +Y turns body +X into world -Z.
    #[test]
    fn body_to_world_turns_the_thrust() {
        let body_to_world = Quat::from_rotation_y(FRAC_PI_2);
        let t = engine_thrust_world(
            &engine(),
            FULL_THROTTLE,
            RHO0,
            STATIC_MS,
            INTACT,
            body_to_world,
        );
        assert_close(t, -Vec3::Z * MAX_THRUST_N);
    }
}
