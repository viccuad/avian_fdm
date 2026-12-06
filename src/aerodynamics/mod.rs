//! Aerodynamic force pipeline.
//!
//! The pipeline has small, documented, pure functions. Each function does one
//! step of the aerodynamic calculation. The Bevy system
//! [`compute_aero_forces`] calls them in this order:
//!
//! ```text
//! For each aircraft root entity:
//!   For each AeroZone child:
//!     0. zone_rate_corrected_angles    - local alpha and beta of the zone, from the body rates
//!     1. evaluate_zone_coefficients    - evaluate the CL, CD, ... tables, apply scaling and damage
//!     2. zone_force_world              - turn the stability-frame forces into the world frame
//!   For each EngineZone child:
//!     3. engine_wrench                 - the thrust and the torque from its moment arm
//!   Once per aircraft:
//!     4. induced_drag                  - full-aircraft CD_i = CL^2 / (pi * e * AR)
//!     5. damping_torque (LOD fallback) - only when LodDamping is present
//! ```
//!
//! ## Detail modes
//!
//! | `LodDamping` | Step 0 | Step 5 | Best for |
//! |---|---|---|---|
//! | `None` (default) | local alpha and beta for each zone | skipped | full-zone aircraft |
//! | `Some(LodDamping)` | global alpha and beta only | derivatives applied | sparse-zone bodies |
//!
//! The module of each step documents the physics of that step.

pub(crate) mod coefficients;
pub(crate) mod damping;
pub(crate) mod engine_coupling;
pub(crate) mod induced_drag;
pub(crate) mod local_angles;
pub(crate) mod world_forces;

pub(crate) use coefficients::evaluate_zone_coefficients;
pub(crate) use damping::damping_torque;
pub(crate) use local_angles::zone_rate_corrected_angles;
pub(crate) use world_forces::zone_force_world;

use crate::_bevy::*;
use avian3d::math::{ToF32Precision, ToRealPrecision};
use avian3d::prelude::{ComputedCenterOfMass, ConstantForce, ConstantTorque, Position, Rotation};

use std::collections::HashSet;

use crate::components::EngineZone;
use crate::components::{
    get_remaining, AeroZone, AircraftGeometry, AtmosphereState, ControlInputs, Failure,
    FlightState, InducedDrag, LodDamping, ZoneForce,
};
use crate::error::{FdmError, ReportFdmError};
use crate::kinematics::MIN_AIRSPEED_MS;
use crate::math::velocity_unit_from_angles;

use engine_coupling::engine_wrench;
use induced_drag::apply_induced_drag;
use local_angles::zone_flow_angles;

/// Force and torque.
///
/// The doc comment of each function that returns a `Wrench` states the frame
/// and the reference point of the torque.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub(crate) struct Wrench {
    /// Force (N).
    pub force: Vec3,
    /// Torque (N*m).
    pub torque: Vec3,
}

impl std::ops::AddAssign for Wrench {
    #[inline]
    fn add_assign(&mut self, rhs: Self) {
        self.force += rhs.force;
        self.torque += rhs.torque;
    }
}

/// Bevy system that runs the aerodynamic pipeline in each physics step.
///
/// If the force or torque of a zone is not finite, the system uses zero for
/// that zone and continues with the other zones. It reports
/// [`FdmError::NonFiniteAeroForce`] once for each zone, not in each step.
#[allow(clippy::type_complexity)]
pub(crate) fn compute_aero_forces(
    mut root_query: Query<(
        &mut ConstantForce,
        &mut ConstantTorque,
        &Position,
        &Rotation,
        &ComputedCenterOfMass,
        &FlightState,
        &AtmosphereState,
        &AircraftGeometry,
        &ControlInputs,
        &Children,
        Option<&LodDamping>,
        Option<&InducedDrag>,
    )>,
    mut zone_query: Query<(
        Entity,
        &AeroZone,
        &Transform,
        &mut ZoneForce,
        Option<&Failure>,
    )>,
    engine_zone_query: Query<(&ZoneForce, &Transform), (With<EngineZone>, Without<AeroZone>)>,
    mut commands: Commands,
    mut reported: Local<HashSet<Entity>>,
) {
    for (
        mut cf,
        mut ct,
        pos,
        rot,
        com,
        flight,
        atm,
        geo,
        ctrl,
        children,
        lod_damping,
        induced_drag,
    ) in root_query.iter_mut()
    {
        cf.0 = Vec3::ZERO;
        ct.0 = Vec3::ZERO;

        if flight.airspeed_ms < MIN_AIRSPEED_MS {
            continue;
        }

        let alpha = flight.alpha_rad;
        let beta = flight.beta_rad;
        let qbar = flight.dynamic_pressure_pa;
        let v = flight.airspeed_ms;
        let p = flight.p_rads;
        let q = flight.q_rads;
        let r = flight.r_rads;
        let s = geo.wing_area_m2;
        let b = geo.wing_span_m;

        let mu = crate::atmosphere::sutherland_viscosity(atm.temperature_k);
        let rho = atm.density_kgm3;

        let body_to_world = rot.0;
        let com_body = com.0;

        let vel_body_unit_global = velocity_unit_from_angles(alpha, beta);
        let use_lod = lod_damping.is_some();

        let mut total_cl_x_area: f32 = 0.0;
        let mut sum = Wrench::default();

        for child in children.iter() {
            if let Ok((zone_entity, zone, zone_transform, mut zone_force, opt_failure)) =
                zone_query.get_mut(child)
            {
                *zone_force = ZoneForce::default();

                let remaining = get_remaining(opt_failure);
                if remaining <= 0.0 {
                    continue;
                }

                let zone_body_from_cg = zone_transform.translation - com_body;
                let zone_q = zone_transform.rotation;

                // Step 0: local alpha and beta for the zone (skipped in LOD mode).
                let (alpha_local, beta_local, vel_zone_unit_local, zone_to_world) = if use_lod {
                    (alpha, beta, vel_body_unit_global, body_to_world)
                } else {
                    let (alpha_zone, beta_zone) = zone_flow_angles(zone_q, vel_body_unit_global);
                    let (al, bl) = zone_rate_corrected_angles(
                        alpha_zone,
                        beta_zone,
                        p,
                        q,
                        r,
                        zone_body_from_cg.x,
                        zone_body_from_cg.y,
                        v,
                    );
                    (
                        al,
                        bl,
                        velocity_unit_from_angles(al, bl),
                        body_to_world * zone_q,
                    )
                };

                // Step 1: coefficient evaluation.
                let re_zone = if zone.chord_m > 0.0 {
                    rho * v * zone.chord_m / mu
                } else {
                    0.0
                };
                let coeffs = evaluate_zone_coefficients(
                    zone,
                    ctrl,
                    alpha_local,
                    beta_local,
                    re_zone,
                    qbar,
                    remaining,
                );

                // Step 2: force and torque in world space.
                let wf = zone_force_world(
                    &coeffs,
                    qbar,
                    zone.area_m2,
                    b,
                    zone.chord_m,
                    alpha_local,
                    vel_zone_unit_local,
                    zone_to_world,
                );

                if !wf.force.is_finite() || !wf.torque.is_finite() {
                    if reported.insert(zone_entity) {
                        commands.queue(ReportFdmError(FdmError::NonFiniteAeroForce {
                            entity: zone_entity,
                        }));
                    }
                    continue;
                }

                let force = wf.force;
                let torque = wf.torque;
                let ac_body = zone_transform.translation + zone.ac_offset;
                // The arm is calculated in body frame and then rotated. A
                // difference of two world positions loses precision far from
                // the origin.
                let ac_from_cg_world = body_to_world * (ac_body - com_body);

                zone_force.force = force;
                zone_force.world_point = (pos.0 + (body_to_world * ac_body).real()).f32();

                total_cl_x_area += coeffs.cl * zone.area_m2;
                sum += Wrench {
                    force,
                    torque: ac_from_cg_world.cross(force) + torque,
                };
                continue;
            }

            // Step 3: adds the thrust of the engine zone.
            if let Ok((zf, engine_transform)) = engine_zone_query.get(child) {
                let arm_world = body_to_world * (engine_transform.translation - com_body);
                sum += engine_wrench(zf.force, arm_world);
                continue;
            }
        }

        // Step 4: induced drag.
        if let Some(id) = induced_drag {
            sum.force += apply_induced_drag(
                id,
                total_cl_x_area,
                s,
                b,
                qbar,
                vel_body_unit_global,
                body_to_world,
            );
        }

        // Step 5: LOD damping (mutually exclusive with step 0).
        if let Some(lod) = lod_damping {
            let damp = damping_torque(flight, lod, geo, body_to_world);
            if damp.is_finite() {
                sum.torque += damp;
            }
        }

        cf.0 = sum.force;
        ct.0 = sum.torque;
    }
}
