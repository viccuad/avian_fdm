//! Aerodynamic force pipeline.
//!
//! The pipeline has small, documented, pure functions. Each function does one
//! step of the aerodynamic calculation. The functions of [`aircraft`] call the
//! steps for one zone and for one aircraft. The Bevy system
//! [`compute_aero_forces`] reads the components, calls [`aircraft`], and
//! writes the results:
//!
//! ```text
//! For each aircraft root entity:
//!   AeroStep::new                      - values for all zones; None below MIN_AIRSPEED_MS
//!   For each AeroZone child, zone_wrench:
//!     0. zone_flow_angles              - alpha and beta in the zone frame (dihedral, sweep)
//!        zone_rate_corrected_angles    - add the body rates at the zone position
//!     1. evaluate_zone_coefficients    - evaluate the CL, CD, ... tables, apply scaling and damage
//!     2. zone_force_world              - turn the stability-frame forces into the world frame
//!   For each EngineZone child:
//!     3. engine_wrench                 - the thrust and the torque from its moment arm
//!   Once per aircraft, finish_aircraft_wrench:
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

pub(crate) mod aircraft;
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
    get_remaining, AeroZone, AircraftGeometry, AtmosphereState, CoeffField, ControlInputs, Failure,
    FlightState, InducedDrag, LodDamping, ZoneForce,
};
use crate::diagnostics::FdmDiagnostics;
use crate::error::{FdmError, ReportFdmError};

use aircraft::{finish_aircraft_wrench, zone_wrench, AeroStep, ZoneOutcome, ZoneWrench};
use bevy_log::warn;
use bevy_platform::time::Instant;
use coefficients::clamp_message;
use engine_coupling::engine_wrench;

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
///
/// If the inputs of a coefficient table are outside the table, the table
/// clamps them. The system logs a warning once for each zone and coefficient,
/// not in each step. A clamp is not an error: it tells the user how far to
/// trust the result.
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
        Option<&Name>,
    )>,
    engine_zone_query: Query<(&ZoneForce, &Transform), (With<EngineZone>, Without<AeroZone>)>,
    mut commands: Commands,
    mut reported_non_finite: Local<HashSet<Entity>>,
    mut logged_clamps: Local<HashSet<(Entity, CoeffField)>>,
    mut diagnostics: ResMut<FdmDiagnostics>,
) {
    let start = Instant::now();
    let mut zone_count: u32 = 0;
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

        let Some(step) = AeroStep::new(flight, atm, geo, ctrl, rot.0, com.0, lod_damping) else {
            continue;
        };

        let mut total_cl_x_area: f32 = 0.0;
        let mut sum = Wrench::default();

        for child in children.iter() {
            if let Ok((zone_entity, zone, zone_transform, mut zone_force, opt_failure, name)) =
                zone_query.get_mut(child)
            {
                *zone_force = ZoneForce::default();

                match zone_wrench(
                    &step,
                    zone,
                    zone_transform.translation,
                    zone_transform.rotation,
                    get_remaining(opt_failure),
                ) {
                    ZoneOutcome::Detached => {}
                    ZoneOutcome::NonFinite => {
                        if reported_non_finite.insert(zone_entity) {
                            commands.queue(ReportFdmError(FdmError::NonFiniteAeroForce {
                                entity: zone_entity,
                            }));
                        }
                    }
                    ZoneOutcome::Force(zw) => {
                        zone_force.force = zw.wrench.force;
                        zone_force.world_point =
                            (pos.0 + (step.body_to_world * zw.ac_body).real()).f32();
                        total_cl_x_area += zw.cl_x_area;
                        sum += zw.wrench;
                        zone_count += 1;
                        log_new_clamps(&mut logged_clamps, zone_entity, name, zone, &zw);
                    }
                }
                continue;
            }

            // Step 3: adds the thrust of the engine zone.
            if let Ok((zf, engine_transform)) = engine_zone_query.get(child) {
                sum += engine_wrench(zf.force, step.arm_world(engine_transform.translation));
                continue;
            }
        }

        let total = finish_aircraft_wrench(&step, sum, total_cl_x_area, induced_drag);
        cf.0 = total.force;
        ct.0 = total.torque;
    }
    diagnostics.aero_zone_count = zone_count;
    diagnostics.aero_forces = start.elapsed();
}

/// Logs each clamp of a zone that is not in `logged` yet. Then adds it to
/// `logged`.
fn log_new_clamps(
    logged: &mut HashSet<(Entity, CoeffField)>,
    entity: Entity,
    name: Option<&Name>,
    zone: &AeroZone,
    zw: &ZoneWrench,
) {
    for field in CoeffField::ALL {
        let flags = zw.coeff_flags[field as usize];
        if flags.is_empty() || !logged.insert((entity, field)) {
            continue;
        }
        let message = clamp_message(field, zone.coefficient(field), flags, zw.table_inputs);
        match name {
            Some(name) => warn!("AeroZone {entity} (Name \"{name}\"): {message}"),
            None => warn!("AeroZone {entity}: {message}"),
        }
    }
}
