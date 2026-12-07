//! The pure aerodynamic pipeline of one aircraft.
//!
//! [`compute_aero_forces`](super::compute_aero_forces) reads the components,
//! calls these functions, and writes the results. The functions do not read
//! the ECS, so unit tests can call them without a Bevy app.

use bevy_math::{Quat, Vec3};

use super::coefficients::TableInputs;
use super::induced_drag::apply_induced_drag;
use super::local_angles::zone_flow_angles;
use super::{
    damping_torque, evaluate_zone_coefficients, zone_force_world, zone_rate_corrected_angles,
    Wrench,
};
use crate::atmosphere::sutherland_viscosity;
use crate::components::aero_coeff::CoeffFlags;
use crate::components::{
    AeroZone, AircraftGeometry, AtmosphereState, ControlInputs, FlightState, InducedDrag,
    LodDamping,
};
use crate::kinematics::MIN_AIRSPEED_MS;
use crate::math::velocity_unit_from_angles;

/// Values that are the same for all zones of one aircraft in one physics step.
pub(crate) struct AeroStep<'a> {
    /// Flight state of the aircraft.
    pub flight: &'a FlightState,
    /// Reference geometry of the aircraft.
    pub geo: &'a AircraftGeometry,
    /// Control inputs of the aircraft.
    pub ctrl: &'a ControlInputs,
    /// Air density (kg/m^3).
    pub density_kgm3: f32,
    /// Dynamic viscosity of the air (kg/(m*s)).
    pub viscosity: f32,
    /// Attitude of the aircraft (body to world).
    pub body_to_world: Quat,
    /// Center of mass in the body frame (m).
    pub com_body: Vec3,
    /// Unit vector of the airflow velocity of the aircraft, in the body frame.
    pub vel_body_unit: Vec3,
    /// If present, the zones use the alpha and beta of the aircraft, and the
    /// damping comes from the derivatives of `LodDamping`.
    pub lod_damping: Option<&'a LodDamping>,
}

impl<'a> AeroStep<'a> {
    /// Returns `None` if the airspeed is below [`MIN_AIRSPEED_MS`]. Then the
    /// flow angles are not defined, and the aircraft has no aerodynamic force.
    pub(crate) fn new(
        flight: &'a FlightState,
        atm: &AtmosphereState,
        geo: &'a AircraftGeometry,
        ctrl: &'a ControlInputs,
        body_to_world: Quat,
        com_body: Vec3,
        lod_damping: Option<&'a LodDamping>,
    ) -> Option<Self> {
        if flight.airspeed_ms < MIN_AIRSPEED_MS {
            return None;
        }
        Some(Self {
            flight,
            geo,
            ctrl,
            density_kgm3: atm.density_kgm3,
            viscosity: sutherland_viscosity(atm.temperature_k),
            body_to_world,
            com_body,
            vel_body_unit: velocity_unit_from_angles(flight.alpha_rad, flight.beta_rad),
            lod_damping,
        })
    }

    /// Moment arm from the CG to `point_body`, in world orientation.
    ///
    /// The arm is calculated in the body frame and then rotated. A difference
    /// of two world positions loses precision far from the origin.
    #[inline]
    pub(crate) fn arm_world(&self, point_body: Vec3) -> Vec3 {
        self.body_to_world * (point_body - self.com_body)
    }
}

/// Result of one aerodynamic zone.
pub(crate) enum ZoneOutcome {
    /// `remaining <= 0`. The zone makes no force.
    Detached,
    /// The force or the torque is not finite. The caller reports it and uses
    /// zero for the zone.
    NonFinite,
    /// The zone makes this force and torque.
    Force(ZoneWrench),
}

/// Force and torque of one zone, with the values that the caller needs.
pub(crate) struct ZoneWrench {
    /// Force in world orientation, and torque about the CG in world orientation.
    pub wrench: Wrench,
    /// CL * area, for the induced drag.
    pub cl_x_area: f32,
    /// Aerodynamic center in the body frame. The caller uses it for
    /// `ZoneForce::world_point`.
    pub ac_body: Vec3,
    /// The problems of the six table evaluations, indexed by
    /// [`CoeffField`](crate::components::CoeffField). The caller logs them.
    pub coeff_flags: [CoeffFlags; 6],
    /// The inputs of the table evaluations, for the clamp log.
    pub table_inputs: TableInputs,
}

/// Steps 0 to 2 for one zone, and the torque about the CG.
///
/// `zone_translation` and `zone_rotation` are the local transform of the zone
/// in the body frame. `remaining` is the health fraction of the zone.
pub(crate) fn zone_wrench(
    step: &AeroStep,
    zone: &AeroZone,
    zone_translation: Vec3,
    zone_rotation: Quat,
    remaining: f32,
) -> ZoneOutcome {
    if remaining <= 0.0 {
        return ZoneOutcome::Detached;
    }

    let flight = step.flight;
    let qbar = flight.dynamic_pressure_pa;
    let v = flight.airspeed_ms;
    let zone_body_from_cg = zone_translation - step.com_body;

    // Step 0: local alpha and beta for the zone (skipped in LOD mode).
    let (alpha_local, beta_local, vel_zone_unit_local, zone_to_world) =
        if step.lod_damping.is_some() {
            (
                flight.alpha_rad,
                flight.beta_rad,
                step.vel_body_unit,
                step.body_to_world,
            )
        } else {
            let (alpha_zone, beta_zone) = zone_flow_angles(zone_rotation, step.vel_body_unit);
            let (al, bl) = zone_rate_corrected_angles(
                alpha_zone,
                beta_zone,
                flight.p_rads,
                flight.q_rads,
                flight.r_rads,
                zone_body_from_cg.x,
                zone_body_from_cg.y,
                v,
            );
            (
                al,
                bl,
                velocity_unit_from_angles(al, bl),
                step.body_to_world * zone_rotation,
            )
        };

    // Step 1: coefficient evaluation.
    let re_zone = if zone.chord_m > 0.0 {
        step.density_kgm3 * v * zone.chord_m / step.viscosity
    } else {
        0.0
    };
    let table_inputs = TableInputs {
        alpha_local,
        beta_local,
        re: re_zone,
    };
    let coeffs = evaluate_zone_coefficients(
        zone,
        step.ctrl,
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
        step.geo.wing_span_m,
        zone.chord_m,
        alpha_local,
        vel_zone_unit_local,
        zone_to_world,
    );

    if !wf.force.is_finite() || !wf.torque.is_finite() {
        return ZoneOutcome::NonFinite;
    }

    let ac_body = zone_translation + zone.ac_offset;
    ZoneOutcome::Force(ZoneWrench {
        wrench: Wrench {
            force: wf.force,
            torque: step.arm_world(ac_body).cross(wf.force) + wf.torque,
        },
        cl_x_area: coeffs.cl * zone.area_m2,
        ac_body,
        coeff_flags: coeffs.flags,
        table_inputs,
    })
}

/// Steps 4 and 5, once for each aircraft.
///
/// `sum` is the sum of the wrenches of the zones and the engines: the force in
/// world orientation, and the torque about the CG in world orientation.
/// `total_cl_x_area` is the sum of [`ZoneWrench::cl_x_area`] of the zones with
/// a force. The function adds the induced drag if `induced_drag` is present.
/// It adds the LOD damping torque if `step.lod_damping` is present and the
/// torque is finite. The result has the same frame and reference point as
/// `sum`.
pub(crate) fn finish_aircraft_wrench(
    step: &AeroStep,
    sum: Wrench,
    total_cl_x_area: f32,
    induced_drag: Option<&InducedDrag>,
) -> Wrench {
    let mut total = sum;

    // Step 4: induced drag.
    if let Some(id) = induced_drag {
        total.force += apply_induced_drag(
            id,
            total_cl_x_area,
            step.geo.wing_area_m2,
            step.geo.wing_span_m,
            step.flight.dynamic_pressure_pa,
            step.vel_body_unit,
            step.body_to_world,
        );
    }

    // Step 5: LOD damping (mutually exclusive with step 0).
    if let Some(lod) = step.lod_damping {
        let damp = damping_torque(step.flight, lod, step.geo, step.body_to_world);
        if damp.is_finite() {
            total.torque += damp;
        }
    }

    total
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::atmosphere::isa::atmosphere_at;
    use crate::components::aero_coeff::AeroCoeff;

    const EPS: f32 = 1e-4;
    const AIRSPEED_MS: f32 = 50.0;
    const QBAR_PA: f32 = 1500.0;
    const ALPHA_RAD: f32 = 0.1;
    const ZONE_AREA_M2: f32 = 4.0;
    const ZONE_CHORD_M: f32 = 1.6;
    const INTACT: f32 = 1.0;

    fn flight(p_rads: f32) -> FlightState {
        FlightState {
            alpha_rad: ALPHA_RAD,
            airspeed_ms: AIRSPEED_MS,
            dynamic_pressure_pa: QBAR_PA,
            p_rads,
            ..Default::default()
        }
    }

    fn geo() -> AircraftGeometry {
        AircraftGeometry {
            wing_area_m2: 16.0,
            wing_span_m: 10.0,
            chord_m: ZONE_CHORD_M,
        }
    }

    fn lifting_zone() -> AeroZone {
        AeroZone {
            cl: AeroCoeff::Table1D {
                breakpoints: vec![-0.5, 0.5],
                values: vec![-2.5, 2.5],
            },
            cd: AeroCoeff::Scalar(0.0),
            area_m2: ZONE_AREA_M2,
            chord_m: ZONE_CHORD_M,
            ..Default::default()
        }
    }

    fn step<'a>(
        flight: &'a FlightState,
        geo: &'a AircraftGeometry,
        ctrl: &'a ControlInputs,
        lod_damping: Option<&'a LodDamping>,
    ) -> AeroStep<'a> {
        AeroStep::new(
            flight,
            &atmosphere_at(0.0),
            geo,
            ctrl,
            Quat::IDENTITY,
            Vec3::ZERO,
            lod_damping,
        )
        .expect("the airspeed is above the minimum")
    }

    fn force_of(outcome: ZoneOutcome) -> ZoneWrench {
        match outcome {
            ZoneOutcome::Force(zw) => zw,
            ZoneOutcome::Detached => panic!("expected a force, got Detached"),
            ZoneOutcome::NonFinite => panic!("expected a force, got NonFinite"),
        }
    }

    #[test]
    fn zero_airspeed_gives_no_step() {
        let still = FlightState::default();
        let (geo, ctrl) = (geo(), ControlInputs::default());
        let atm = atmosphere_at(0.0);
        let step = AeroStep::new(&still, &atm, &geo, &ctrl, Quat::IDENTITY, Vec3::ZERO, None);
        assert!(step.is_none());
    }

    #[test]
    fn detached_zone_makes_no_force() {
        let (flight, geo, ctrl) = (flight(0.0), geo(), ControlInputs::default());
        let step = step(&flight, &geo, &ctrl, None);
        let detached = 0.0;
        let outcome = zone_wrench(&step, &lifting_zone(), Vec3::ZERO, Quat::IDENTITY, detached);
        assert!(matches!(outcome, ZoneOutcome::Detached));
    }

    #[test]
    fn nan_coefficient_gives_non_finite() {
        let (flight, geo, ctrl) = (flight(0.0), geo(), ControlInputs::default());
        let step = step(&flight, &geo, &ctrl, None);
        let zone = AeroZone {
            cl: AeroCoeff::Scalar(f32::NAN),
            ..lifting_zone()
        };
        let outcome = zone_wrench(&step, &zone, Vec3::ZERO, Quat::IDENTITY, INTACT);
        assert!(matches!(outcome, ZoneOutcome::NonFinite));
    }

    /// A zone with its aerodynamic center at the CG, and no moment
    /// coefficients, makes a force and no torque.
    #[test]
    fn zone_at_cg_without_moment_gives_zero_torque() {
        let (flight, geo, ctrl) = (flight(0.0), geo(), ControlInputs::default());
        let step = step(&flight, &geo, &ctrl, None);
        let zw = force_of(zone_wrench(
            &step,
            &lifting_zone(),
            Vec3::ZERO,
            Quat::IDENTITY,
            INTACT,
        ));
        assert!(zw.wrench.force.length() > EPS);
        assert!(
            zw.wrench.torque.length() < EPS,
            "torque {:?}",
            zw.wrench.torque
        );
    }

    /// In LOD mode, the zones use the alpha of the aircraft. Thus, a zone
    /// rotation does not change the force. Without LOD, it does.
    #[test]
    fn lod_mode_ignores_the_zone_rotation() {
        let (flight, geo, ctrl) = (flight(0.0), geo(), ControlInputs::default());
        let lod = LodDamping {
            cl_p: 0.0,
            cm_q: 0.0,
            cn_r: 0.0,
        };
        let incidence = Quat::from_rotation_y(0.05);
        let force = |step: &AeroStep, rotation| {
            force_of(zone_wrench(
                step,
                &lifting_zone(),
                Vec3::ZERO,
                rotation,
                INTACT,
            ))
            .wrench
            .force
        };

        let lod_step = step(&flight, &geo, &ctrl, Some(&lod));
        assert_eq!(
            force(&lod_step, incidence),
            force(&lod_step, Quat::IDENTITY)
        );

        let zone_step = step(&flight, &geo, &ctrl, None);
        assert!((force(&zone_step, incidence) - force(&zone_step, Quat::IDENTITY)).length() > EPS);
    }

    /// Emergent roll damping: two symmetric zones at +-y make different lift
    /// under a roll rate. The difference opposes the roll, with no explicit
    /// derivative.
    #[test]
    fn emergent_roll_damping_from_symmetric_zones() {
        let roll_rate_rads = 1.0;
        let (flight, geo, ctrl) = (flight(roll_rate_rads), geo(), ControlInputs::default());
        let step = step(&flight, &geo, &ctrl, None);
        let half_span_m = 4.0;
        let zone_at = |y_m: f32| {
            force_of(zone_wrench(
                &step,
                &lifting_zone(),
                Vec3::new(0.0, y_m, 0.0),
                Quat::IDENTITY,
                INTACT,
            ))
        };
        let starboard = zone_at(half_span_m);
        let port = zone_at(-half_span_m);

        assert!(
            starboard.cl_x_area > port.cl_x_area,
            "the down-going starboard tip has more CL: {:.3} vs {:.3}",
            starboard.cl_x_area,
            port.cl_x_area
        );
        let net_roll = starboard.wrench.torque.x + port.wrench.torque.x;
        assert!(
            net_roll < 0.0,
            "emergent roll damping must oppose p > 0, net = {net_roll:.2} N*m"
        );
    }

    #[test]
    fn finish_without_induced_drag_and_lod_returns_the_sum() {
        let (flight, geo, ctrl) = (flight(0.0), geo(), ControlInputs::default());
        let step = step(&flight, &geo, &ctrl, None);
        let sum = Wrench {
            force: Vec3::new(1.0, 2.0, 3.0),
            torque: Vec3::new(-4.0, 5.0, -6.0),
        };
        let total_cl_x_area = 8.0;
        assert_eq!(
            finish_aircraft_wrench(&step, sum, total_cl_x_area, None),
            sum
        );
    }

    /// With CL > 0, the induced drag opposes the velocity (body +X here).
    #[test]
    fn finish_adds_induced_drag_against_the_velocity() {
        let (flight, geo, ctrl) = (flight(0.0), geo(), ControlInputs::default());
        let step = step(&flight, &geo, &ctrl, None);
        let induced_drag = InducedDrag { oswald_factor: 0.8 };
        let total_cl_x_area = 8.0;
        let total = finish_aircraft_wrench(
            &step,
            Wrench::default(),
            total_cl_x_area,
            Some(&induced_drag),
        );
        let along_velocity = total.force.dot(step.vel_body_unit);
        assert!(along_velocity < 0.0, "force {:?}", total.force);
        assert_eq!(total.torque, Vec3::ZERO);
    }

    #[test]
    fn finish_lod_damping_opposes_the_roll_rate() {
        let roll_rate_rads = 1.0;
        let (flight, geo, ctrl) = (flight(roll_rate_rads), geo(), ControlInputs::default());
        let lod = LodDamping {
            cl_p: sourced!(-0.45, "Nelson 1998, Table B1: typical Cl_p"),
            cm_q: 0.0,
            cn_r: 0.0,
        };
        let step = step(&flight, &geo, &ctrl, Some(&lod));
        let total = finish_aircraft_wrench(&step, Wrench::default(), 0.0, None);
        assert!(total.torque.x < 0.0, "torque {:?}", total.torque);
    }
}
