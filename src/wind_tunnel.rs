//! Headless wind tunnel: measure the aerodynamic coefficients of a whole
//! aircraft.
//!
//! The stability derivatives of a zone model are not inputs. They come from
//! the zone tables, areas, and positions, and from the center of mass. To
//! compare a model with reference data (Datcom, wind-tunnel or flight-test
//! data, or a JSBSim model), measure them. This module does this without a
//! renderer, for example in a test.
//!
//! [`measure`] holds an aircraft in a commanded flow (airspeed, angle of
//! attack, sideslip, body rates, and control inputs). It runs the app for a few
//! frames and reads the FDM force and torque on the root. Then it divides them
//! by `qbar` (the dynamic pressure, `0.5 * rho * V^2`) and the reference
//! geometry of the aircraft ([`AircraftGeometry`]). The result is an
//! [`AircraftCoefficients`] about the center of mass. The symbols are in the
//! crate section "Terms and Symbols".
//!
//! `measure` holds the flow and the attitude in each physics step, also in a
//! frame with two fixed steps. Thus, do not read `ConstantForce` and
//! `ConstantTorque` by hand.
//!
//! ## Example
//!
//! A derivative is the difference of two measurements, divided by the
//! difference of the flow:
//!
//! ```rust,no_run
//! # use avian_fdm::prelude::*;
//! # use bevy::prelude::*;
//! use avian_fdm::wind_tunnel::{self, FlowCondition};
//!
//! /// CM_alpha (per radian) of `aircraft` at 30 m/s.
//! fn cm_alpha(app: &mut App, aircraft: Entity) -> f32 {
//!     let flow = FlowCondition { airspeed_m_s: 30.0, ..Default::default() };
//!     let a = wind_tunnel::measure(app, aircraft, &flow);
//!     let b = wind_tunnel::measure(app, aircraft, &FlowCondition { alpha_rad: 0.03, ..flow });
//!     (b.cm - a.cm) / (b.alpha_rad - a.alpha_rad)
//! }
//! ```
//!
//! For a rate derivative, divide by the non-dimensional rate, for example
//! `q * c_bar / (2 * V)` for CM_q.
//!
//! ## Requirements
//!
//! 1. The app has `PhysicsPlugins` and `AircraftFdmPlugin`. `AircraftFdmPlugin`
//!    adds the system that holds the flow before each physics step.
//! 2. The app has a manual time step (`TimeUpdateStrategy::ManualDuration`).
//!    Without it, the frames of a test do not advance the physics.
//! 3. The app has `Gravity::ZERO` (the plane is "held"). Gravity is part of the
//!    root force.
//! 4. The aircraft root has `AircraftGeometry`, `FlightState`, `ControlInputs`,
//!    `Rotation`, `ConstantForce`, and `ConstantTorque`. `AircraftCoreBundle`
//!    and `AircraftFdmPlugin` add them.
//! 5. For aerodynamic coefficients, the throttle in [`FlowCondition::controls`]
//!    is zero (the [`ControlInputs`] default). The engine force is part of the
//!    root force.
//!
//! ## Calibration
//!
//! The force of a zone is linear in each of its coefficients. Thus, to find the
//! coefficient that gives a target derivative, measure once with the
//! coefficient at zero and once at one, and scale. For a worked example, see
//! `tests/datcom_calibration.rs` in `avian_fdm_j3cub_jsbsim`. It calibrates the
//! tail and the controls of the J-3 Cub against the Datcom tables of JSBSim.
//!
//! ## Compare like with like
//!
//! - Use the same center of mass as the reference data. The moments are about
//!   the center of mass.
//! - Use the same reference area, span, and chord as the reference data, or
//!   convert the coefficients.
//! - If the two lift curves have an offset, compare at the same CL, not at the
//!   same angle of attack. The performance depends on CL.

use avian3d::prelude::{AngularVelocity, ConstantForce, ConstantTorque, LinearVelocity, Rotation};

use crate::_bevy::*;
use crate::components::{AircraftGeometry, ControlInputs, FlightState};

/// Frames that [`measure`] runs before it reads the force. The first frames
/// let Avian and the FDM take the commanded velocity.
const FRAMES: usize = 3;

/// The flow in which [`measure`] holds the aircraft. Angles and rates are in
/// the body frame (SAE: +X forward, +Y right, +Z down).
#[derive(Clone, Debug, Default)]
pub struct FlowCondition {
    /// True airspeed (m/s). It must be greater than zero.
    pub airspeed_m_s: f32,
    /// Angle of attack (rad).
    pub alpha_rad: f32,
    /// Sideslip (rad). Positive: the wind comes from the right.
    pub beta_rad: f32,
    /// Body rates p, q, r (rad/s).
    pub body_rates_rad_s: Vec3,
    /// Control inputs during the measurement.
    pub controls: ControlInputs,
}

/// Measured coefficients of the whole aircraft, about its center of mass.
///
/// CL and CD are in wind axes. CY and the moments are in body axes (SAE).
/// For the coefficients of one zone, `AircraftFdmPlugin` uses an internal type
/// with the same fields, but with the zone area and lengths, and about the
/// zone origin. The two kinds of coefficients cannot be added or compared.
///
/// `qbar` is the dynamic pressure that the FDM measured. `S`, `b`, and `c_bar`
/// are the `wing_area_m2`, `wing_span_m`, and `chord_m` of
/// [`AircraftGeometry`]:
///
/// ```text
/// cl    = lift             / (qbar * S)
/// cd    = drag             / (qbar * S)
/// cy    = side force       / (qbar * S)
/// croll = rolling moment   / (qbar * S * b)
/// cm    = pitching moment  / (qbar * S * c_bar)
/// cn    = yawing moment    / (qbar * S * b)
/// ```
#[derive(Clone, Copy, Debug)]
pub struct AircraftCoefficients {
    /// Angle of attack that the FDM measured (rad).
    pub alpha_rad: f32,
    /// Sideslip that the FDM measured (rad).
    pub beta_rad: f32,
    /// `qbar` that the FDM measured (Pa).
    pub dynamic_pressure_pa: f32,
    /// Lift coefficient, positive up.
    pub cl: f32,
    /// Drag coefficient, positive against the motion.
    pub cd: f32,
    /// Side-force coefficient, positive to the right.
    pub cy: f32,
    /// Rolling-moment coefficient, positive right wing down.
    pub croll: f32,
    /// Pitching-moment coefficient, positive nose up.
    pub cm: f32,
    /// Yawing-moment coefficient, positive nose right.
    pub cn: f32,
}

/// Holds `aircraft` in `flow` and measures its coefficients.
///
/// The function inserts the control inputs and holds the flow for a few
/// frames: before each physics step, `hold_flow` sets the attitude, the linear
/// velocity, and the angular velocity from the commanded flow. Thus, each
/// physics step starts from the commanded flow, also the second step of a
/// frame with two fixed steps. The coefficients use the angles and the `qbar`
/// that the FDM measured in the last step, and the attitude that the FDM used.
/// After the measurement, the aircraft flies free again.
///
/// # Panics
///
/// Panics if `aircraft` does not have the components in the module
/// documentation.
pub fn measure(app: &mut App, aircraft: Entity, flow: &FlowCondition) -> AircraftCoefficients {
    debug_assert!(
        flow.airspeed_m_s > 0.0,
        "the airspeed must be greater than zero"
    );
    let world = app.world_mut();
    let rotation = world.get::<Rotation>(aircraft).expect("Rotation").0;
    world.entity_mut(aircraft).insert((
        HeldFlow {
            rotation,
            velocity_body: wind_axis(flow.alpha_rad, flow.beta_rad) * flow.airspeed_m_s,
            rates_body: flow.body_rates_rad_s,
        },
        flow.controls.clone(),
    ));
    for _ in 0..FRAMES {
        app.update();
    }
    app.world_mut().entity_mut(aircraft).remove::<HeldFlow>();

    // The physics step after the FDM turns the aircraft. The force and the
    // torque are in world axes with the held attitude.
    let world = app.world();
    let state = world.get::<FlightState>(aircraft).expect("FlightState");
    let geometry = world
        .get::<AircraftGeometry>(aircraft)
        .expect("AircraftGeometry");
    let force = rotation.inverse()
        * world
            .get::<ConstantForce>(aircraft)
            .expect("ConstantForce")
            .0;
    let torque = rotation.inverse()
        * world
            .get::<ConstantTorque>(aircraft)
            .expect("ConstantTorque")
            .0;

    let (a, b) = (state.alpha_rad, state.beta_rad);
    let qs = state.dynamic_pressure_pa * geometry.wing_area_m2;
    let lift_axis = Vec3::new(a.sin(), 0.0, -a.cos());
    AircraftCoefficients {
        alpha_rad: a,
        beta_rad: b,
        dynamic_pressure_pa: state.dynamic_pressure_pa,
        cl: force.dot(lift_axis) / qs,
        cd: -force.dot(wind_axis(a, b)) / qs,
        cy: force.y / qs,
        croll: torque.x / (qs * geometry.wing_span_m),
        cm: torque.y / (qs * geometry.chord_m),
        cn: torque.z / (qs * geometry.wing_span_m),
    }
}

/// Unit vector of the relative wind velocity in the body frame (the direction
/// of motion through the air) for the angle of attack `alpha` and the
/// sideslip `beta`.
fn wind_axis(alpha: f32, beta: f32) -> Vec3 {
    Vec3::new(
        alpha.cos() * beta.cos(),
        beta.sin(),
        alpha.sin() * beta.cos(),
    )
}

/// The flow that [`measure`] holds on an aircraft.
#[derive(Component, Clone, Copy, Debug)]
pub(crate) struct HeldFlow {
    /// Attitude of the aircraft (body to world).
    rotation: Quat,
    /// Velocity of the aircraft through the air, in the body frame (m/s).
    velocity_body: Vec3,
    /// Body rates p, q, r (rad/s).
    rates_body: Vec3,
}

/// Sets the attitude and the velocities of each aircraft with [`HeldFlow`]
/// from the held flow, before the FDM systems of each physics step.
/// `AircraftFdmPlugin` adds it in `PhysicsStepSystems::BroadPhase`, before
/// `AircraftFdmSystems::Gravity`.
pub(crate) fn hold_flow(
    mut aircraft: Query<(
        &HeldFlow,
        &mut Rotation,
        &mut LinearVelocity,
        &mut AngularVelocity,
    )>,
) {
    for (flow, mut rotation, mut velocity, mut angular_velocity) in &mut aircraft {
        rotation.0 = flow.rotation;
        velocity.0 = flow.rotation * flow.velocity_body;
        angular_velocity.0 = flow.rotation * flow.rates_body;
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The wind axis is +X in still air, and it tilts down (+Z) with alpha
    /// and right (+Y) with beta.
    #[test]
    fn wind_axis_follows_the_body_angles() {
        assert!(wind_axis(0.0, 0.0).abs_diff_eq(Vec3::X, 1e-6));
        assert!(wind_axis(0.1, 0.0).z > 0.0);
        assert!(wind_axis(0.0, 0.1).y > 0.0);
        assert!((wind_axis(0.3, 0.2).length() - 1.0).abs() < 1e-6);
    }
}
