//! Flight kinematics: calculates [`FlightState`] from the velocity, attitude, wind, and atmosphere.
//!
//! This module connects two sides. One side is the rigid-body state that
//! Avian owns (position, linear and angular velocity, orientation). The
//! other side is the aerodynamic state that the FDM uses (alpha, beta, V,
//! qbar, Mach, and the body rates p, q, r).
//!
//! It is intentionally *not* part of [`crate::atmosphere`]. It uses only two
//! atmospheric inputs: the density (for qbar) and the speed of sound (for
//! Mach). It reads both from an [`AtmosphereState`] that another system
//! calculated before. All other calculations are pure kinematics, quaternion
//! rotations and `atan2` calls. They do not depend on an atmosphere model.

use crate::_bevy::*;
use crate::atmosphere::WindResource;
use crate::components::{AtmosphereState, FlightState};
use crate::diagnostics::FdmDiagnostics;
#[cfg(not(feature = "f64"))]
use crate::error::{FdmError, ReportFdmError};
use crate::math::world_to_body;
use crate::planet::{altitude_m, PlanetResource};
use avian3d::prelude::{Position, Rotation};
use bevy_platform::time::Instant;
#[cfg(not(feature = "f64"))]
use std::collections::HashSet;

/// Airspeed (m/s) below which the FDM calculates no flow angles and no
/// aerodynamic forces. Near zero airspeed, the direction of the velocity, and
/// thus alpha and beta, are not defined.
pub(crate) const MIN_AIRSPEED_MS: f32 = 1e-4;

/// Updates [`FlightState`] on each aircraft from the velocity and the atmosphere.
///
/// It reads [`avian3d::prelude::LinearVelocity`],
/// [`avian3d::prelude::AngularVelocity`], the Avian [`Rotation`], and the wind
/// from [`WindResource`] (if present). Then it calls [`flight_state`].
///
/// The altitude comes from the Avian [`Position`], through
/// [`crate::planet::altitude_m`]. This is the same value that
/// [`crate::atmosphere::update_atmosphere`] uses. If a [`PlanetResource`]
/// exists, the altitude is the distance from the planet center minus
/// `radius_m`. If not, the altitude is the `y` component of `Position`.
///
/// In an `f32` build, it also reports [`FdmError::FarFromOrigin`] once for each
/// aircraft that is too far from the world origin for `f32` positions (see
/// `F32_POSITION_LIMIT_M`).
pub(crate) fn update_flight_state(
    mut query: Query<(
        Entity,
        &Position,
        &Rotation,
        &avian3d::prelude::LinearVelocity,
        &avian3d::prelude::AngularVelocity,
        &AtmosphereState,
        &mut FlightState,
    )>,
    wind: Option<Res<WindResource>>,
    planet: Option<Res<PlanetResource>>,
    mut diagnostics: ResMut<FdmDiagnostics>,
    #[cfg(not(feature = "f64"))] mut commands: Commands,
    #[cfg(not(feature = "f64"))] mut reported: Local<HashSet<Entity>>,
) {
    let start = Instant::now();
    let wind_world = wind.map(|w| w.velocity_world_ms).unwrap_or(Vec3::ZERO);

    for (entity, pos, rot, lin_vel, ang_vel, atm, mut fs) in &mut query {
        #[cfg(not(feature = "f64"))]
        report_if_far_from_origin(entity, pos, &mut commands, &mut reported);
        #[cfg(feature = "f64")]
        let _ = entity;

        let altitude_m = altitude_m(pos, planet.as_deref());

        *fs = flight_state(
            &fs, rot.0, lin_vel.0, ang_vel.0, wind_world, atm, altitude_m,
        );
    }
    diagnostics.flight_state = start.elapsed();
}

/// Calculates the flight state from the rigid-body state, the wind, and the atmosphere.
///
/// The function subtracts the wind from the velocity and turns the result into
/// the body frame with `rotation`. Then it calculates alpha, beta, V, qbar,
/// Mach, and the body rates p, q, r.
///
/// If the airspeed is below [`MIN_AIRSPEED_MS`], alpha and beta are not
/// defined. The function then keeps alpha, beta, and Mach of `prev`, and sets
/// qbar to 0.
pub(crate) fn flight_state(
    prev: &FlightState,
    rotation: Quat,
    linear_velocity_world: Vec3,
    angular_velocity_world: Vec3,
    wind_world: Vec3,
    atm: &AtmosphereState,
    altitude_m: f32,
) -> FlightState {
    let omega_body = rotation.inverse() * angular_velocity_world;
    let p_rads = omega_body.x;
    let q_rads = omega_body.y;
    let r_rads = omega_body.z;

    // Velocity in world space, relative to the air mass.
    let vel_world = linear_velocity_world - wind_world;

    let airspeed_ms = vel_world.length();

    if airspeed_ms < MIN_AIRSPEED_MS {
        return FlightState {
            alpha_rad: prev.alpha_rad,
            beta_rad: prev.beta_rad,
            airspeed_ms,
            mach: prev.mach,
            dynamic_pressure_pa: 0.0,
            altitude_m,
            p_rads,
            q_rads,
            r_rads,
        };
    }

    let vel_body = world_to_body(rotation, vel_world);

    // Angle of attack, alpha: atan2(w, u)
    let u = vel_body.x; // forward
    let v = vel_body.y; // right
    let w = vel_body.z; // down
    let alpha_rad = w.atan2(u);

    // Sideslip angle, beta: atan2(v, sqrt(u^2 + w^2))
    let beta_rad = v.atan2((u * u + w * w).sqrt());

    let dynamic_pressure_pa = 0.5 * atm.density_kgm3 * airspeed_ms * airspeed_ms;
    let mach = airspeed_ms / atm.speed_of_sound_ms;

    FlightState {
        alpha_rad,
        beta_rad,
        airspeed_ms,
        mach,
        dynamic_pressure_pa,
        altitude_m,
        p_rads,
        q_rads,
        r_rads,
    }
}

/// Distance from the world origin (m) where `f32` positions become too coarse
/// for the physics. Here, an `f32` position has steps of about 8 mm. The step
/// doubles with each doubling of the distance: 6 cm at 1,000 km, and 0.5 m at
/// 6,360 km (an aircraft at sea level, with the origin at the planet center).
#[cfg(not(feature = "f64"))]
const F32_POSITION_LIMIT_M: f32 = 100_000.0;

/// Reports [`FdmError::FarFromOrigin`] once for each aircraft that is farther
/// than [`F32_POSITION_LIMIT_M`] from the world origin in an `f32` build.
///
/// Avian adds the movement of each physics step to [`Position`] in one
/// addition. Far from the origin, `f32` rounds this movement, and the physics
/// is wrong. The `f64` conversion in [`altitude_m`] cannot fix this, because
/// `Position` already lost the precision.
#[cfg(not(feature = "f64"))]
fn report_if_far_from_origin(
    entity: Entity,
    pos: &Position,
    commands: &mut Commands,
    reported: &mut HashSet<Entity>,
) {
    let distance_m = pos.0.length();
    if distance_m > F32_POSITION_LIMIT_M && reported.insert(entity) {
        commands.queue(ReportFdmError(FdmError::FarFromOrigin {
            entity,
            distance_m,
        }));
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::atmosphere::isa::atmosphere_at;
    use std::f32::consts::FRAC_PI_2;

    const EPS: f32 = 1e-5;
    const AIRSPEED_MS: f32 = 50.0;
    const ALTITUDE_M: f32 = 0.0;

    fn sea_level() -> AtmosphereState {
        atmosphere_at(ALTITUDE_M)
    }

    fn still_air(rotation: Quat, velocity_world: Vec3) -> FlightState {
        flight_state(
            &FlightState::default(),
            rotation,
            velocity_world,
            Vec3::ZERO,
            Vec3::ZERO,
            &sea_level(),
            ALTITUDE_M,
        )
    }

    #[test]
    fn level_flight_along_body_x_has_zero_angles() {
        let fs = still_air(Quat::IDENTITY, Vec3::X * AIRSPEED_MS);
        assert!(fs.alpha_rad.abs() < EPS, "alpha {}", fs.alpha_rad);
        assert!(fs.beta_rad.abs() < EPS, "beta {}", fs.beta_rad);
        assert!((fs.airspeed_ms - AIRSPEED_MS).abs() < EPS);
    }

    #[test]
    fn body_z_velocity_gives_alpha() {
        let w_ms: f32 = 5.0;
        let fs = still_air(Quat::IDENTITY, Vec3::new(AIRSPEED_MS, 0.0, w_ms));
        assert!(fs.alpha_rad > 0.0);
        assert!((fs.alpha_rad - w_ms.atan2(AIRSPEED_MS)).abs() < EPS);
        assert!(fs.beta_rad.abs() < EPS);
    }

    #[test]
    fn body_y_velocity_gives_positive_beta() {
        let v_ms: f32 = 4.0;
        let fs = still_air(Quat::IDENTITY, Vec3::new(AIRSPEED_MS, v_ms, 0.0));
        assert!(fs.beta_rad > 0.0);
        assert!((fs.beta_rad - v_ms.atan2(AIRSPEED_MS)).abs() < EPS);
        assert!(fs.alpha_rad.abs() < EPS);
    }

    #[test]
    fn velocity_is_turned_into_the_body_frame() {
        let rotation = Quat::from_rotation_y(0.7) * Quat::from_rotation_x(-0.2);
        let vel_body = Vec3::new(AIRSPEED_MS, 3.0, 5.0);
        let rotated = still_air(rotation, rotation * vel_body);
        let expected = still_air(Quat::IDENTITY, vel_body);
        assert!((rotated.alpha_rad - expected.alpha_rad).abs() < EPS);
        assert!((rotated.beta_rad - expected.beta_rad).abs() < EPS);
    }

    /// The wind is the velocity of the air mass. A head wind moves against the
    /// aircraft.
    #[test]
    fn head_wind_increases_airspeed_and_tail_wind_decreases_it() {
        let wind_speed_ms = 10.0;
        let velocity_world = Vec3::X * AIRSPEED_MS;
        let with_wind = |wind_world| {
            flight_state(
                &FlightState::default(),
                Quat::IDENTITY,
                velocity_world,
                Vec3::ZERO,
                wind_world,
                &sea_level(),
                ALTITUDE_M,
            )
        };
        let head = with_wind(-Vec3::X * wind_speed_ms);
        let tail = with_wind(Vec3::X * wind_speed_ms);
        assert!((head.airspeed_ms - (AIRSPEED_MS + wind_speed_ms)).abs() < EPS);
        assert!((tail.airspeed_ms - (AIRSPEED_MS - wind_speed_ms)).abs() < EPS);
    }

    #[test]
    fn dynamic_pressure_and_mach_follow_the_atmosphere() {
        let atm = sea_level();
        let fs = still_air(Quat::IDENTITY, Vec3::X * AIRSPEED_MS);
        let qbar_pa = 0.5 * atm.density_kgm3 * AIRSPEED_MS * AIRSPEED_MS;
        let mach = AIRSPEED_MS / atm.speed_of_sound_ms;
        assert!((fs.dynamic_pressure_pa - qbar_pa).abs() <= EPS * qbar_pa);
        assert!((fs.mach - mach).abs() < EPS);
    }

    #[test]
    fn body_rates_are_the_world_angular_velocity_in_the_body_frame() {
        let rotation = Quat::from_rotation_z(FRAC_PI_2);
        let omega_body = Vec3::new(0.1, -0.2, 0.3);
        let fs = flight_state(
            &FlightState::default(),
            rotation,
            Vec3::X * AIRSPEED_MS,
            rotation * omega_body,
            Vec3::ZERO,
            &sea_level(),
            ALTITUDE_M,
        );
        assert!((fs.p_rads - omega_body.x).abs() < EPS, "p {}", fs.p_rads);
        assert!((fs.q_rads - omega_body.y).abs() < EPS, "q {}", fs.q_rads);
        assert!((fs.r_rads - omega_body.z).abs() < EPS, "r {}", fs.r_rads);
    }

    #[test]
    fn zero_airspeed_keeps_the_previous_angles() {
        let prev = FlightState {
            alpha_rad: 0.1,
            beta_rad: -0.05,
            mach: 0.2,
            dynamic_pressure_pa: 1000.0,
            ..Default::default()
        };
        let omega_world = Vec3::new(0.0, 0.5, 0.0);
        let fs = flight_state(
            &prev,
            Quat::IDENTITY,
            Vec3::ZERO,
            omega_world,
            Vec3::ZERO,
            &sea_level(),
            ALTITUDE_M,
        );
        assert_eq!(fs.alpha_rad, prev.alpha_rad);
        assert_eq!(fs.beta_rad, prev.beta_rad);
        assert_eq!(fs.mach, prev.mach);
        assert_eq!(fs.dynamic_pressure_pa, 0.0);
        assert_eq!(fs.airspeed_ms, 0.0);
        assert_eq!(fs.q_rads, omega_world.y);
    }
}
