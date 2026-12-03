//! Piper J-3 Cub reference preset.
//!
//! The zone shapes come from the Blender file
//! `assets/blender/J3Cub_fdm.blend`. [`spawn`] loads them from the embedded
//! glTF export. [`super::j3cub_scene::J3CubPlugin`] adds the avian_fdm
//! components and the zone masses ([`zone_start_mass_kg`]) to it with the
//! functions of this module.
//!
//! The aerodynamic coefficients of the tail, the controls, and the fuselage
//! are placeholders (`AeroCoeff::Placeholder`) until they are calibrated. The
//! zone masses are the start masses of the mass budget. The source values are
//! in [`super::j3cub_source`], in their source units. This module converts
//! them to SI with `uom` where it calls avian_fdm.
//!
//! Extraction of this preset aided by LLM.
//!
//! ## Coordinate frame
//!
//! Positions are in the **body frame** (SAE). The origin is the origin of the
//! JSBSim structural frame (the wing leading edge):
//!
//! ```text
//! +X  forward (nose)     +Y  right wing (starboard)     +Z  belly (down)
//! ```

use avian3d::prelude::{CcdFilter, RigidBody, SweptCcd};
use bevy_asset::AssetServer;
use bevy_ecs::prelude::*;
use bevy_gltf::GltfAssetLabel;
use bevy_math::prelude::*;
use bevy_transform::prelude::*;
use bevy_world_serialization::WorldAssetRoot;

use avian_fdm::components::{
    AeroCoeff, AeroZone, AircraftCoreBundle, AircraftGeometry, ControlSurfaceRole, EngineZone,
    InducedDrag,
};
use avian_fdm::sourced;
use uom::si::angular_velocity::revolution_per_second;
use uom::si::area::square_meter;
use uom::si::length::meter;
use uom::si::mass::kilogram;

use super::j3cub_scene::SCENE_PATH;
use super::j3cub_source::{datcom, jsbsim, mass_budget};

// -- Aircraft reference values ------------------------------------------------

/// JSBSim J3Cub reference wing area (m^2).
fn wing_area_m2() -> f32 {
    jsbsim::wing_area().get::<square_meter>()
}

/// JSBSim J3Cub wing span (m).
fn wing_span_m() -> f32 {
    jsbsim::wing_span().get::<meter>()
}

/// JSBSim J3Cub mean aerodynamic chord (m).
fn chord_m() -> f32 {
    jsbsim::chord().get::<meter>()
}

// -- Spawn --------------------------------------------------------------------

/// Spawns a Piper J-3 Cub from the embedded glTF zone set. Returns the scene
/// root entity.
///
/// Add [`J3CubPlugin`](super::j3cub_scene::J3CubPlugin) to the app.
/// `transform` places the body frame of the aircraft in the world. The scene
/// loads asynchronously. When the aircraft is ready, `J3CubPlugin` moves it to
/// the top level with this world transform, despawns the scene root, and
/// triggers [`J3CubReady`](super::j3cub_scene::J3CubReady) on it. Set the start
/// velocity and the controls in an observer of that event.
///
/// # Example
/// ```rust,no_run
/// # use avian3d::prelude::LinearVelocity;
/// # use bevy::prelude::*;
/// # use avian_fdm_j3cub_jsbsim::presets::{j3cub, j3cub_scene::J3CubReady};
/// fn startup(mut commands: Commands, asset_server: Res<AssetServer>) {
///     let level = Quat::from_rotation_x(std::f32::consts::FRAC_PI_2);
///     j3cub::spawn(
///         &mut commands,
///         &asset_server,
///         Transform::from_xyz(0.0, 300.0, 0.0).with_rotation(level),
///     );
/// }
///
/// fn on_ready(ready: On<J3CubReady>, mut commands: Commands) {
///     commands
///         .entity(ready.entity)
///         .insert(LinearVelocity(Vec3::new(27.0, 0.0, 0.0)));
/// }
/// ```
pub fn spawn(commands: &mut Commands, asset_server: &AssetServer, transform: Transform) -> Entity {
    let scene = asset_server.load(GltfAssetLabel::Scene(0).from_asset(SCENE_PATH));
    // In the scene, the root `J3Cub_FDM` has a 180 deg rotation about Y (the
    // Blender frame is +X aft, +Z up). This rotation cancels it.
    let scene_transform =
        transform * Transform::from_rotation(Quat::from_rotation_y(std::f32::consts::PI));
    commands
        .spawn((WorldAssetRoot(scene), scene_transform))
        .id()
}

// -- Zone coefficients --------------------------------------------------------
//
// The tail, the controls, and the fuselage have placeholder coefficients
// (`AeroCoeff::Placeholder`): avian_fdm warns about them and uses zero. A
// calibration against the Datcom tables will set them.

/// Drag coefficient of one gear part that carries `share` of the JSBSim gear drag.
pub fn gear_cd(area_m2: f32, share: f32) -> f32 {
    datcom::CD_GEAR * wing_area_m2() * share / area_m2
}

/// Wing zone that gets the USA-35B data (CL, CD, and CM) by name from the
/// `AirfoilLibrary`.
///
/// [`J3CubPlugin`](super::j3cub_scene::J3CubPlugin) registers the airfoil.
pub fn wing_aero(area_m2: f32, chord_m: f32) -> AeroZone {
    AeroZone {
        airfoil_name: crate::airfoils::USA35B_WING_NAME.to_string(),
        cm: AeroCoeff::Placeholder,
        area_m2,
        chord_m,
        ..Default::default()
    }
}

/// Aileron zone. The wing zones carry the lift of the full chord. This zone
/// adds only the control increment. Its drag is in the wing drag.
pub fn aileron_aero(role: ControlSurfaceRole, area_m2: f32, chord_m: f32) -> AeroZone {
    AeroZone {
        cl: AeroCoeff::Placeholder,
        cd: AeroCoeff::Scalar(0.0),
        control_role: Some(role),
        area_m2,
        chord_m,
        ..Default::default()
    }
}

/// H-stab zone.
pub fn hstab_aero(area_m2: f32, chord_m: f32) -> AeroZone {
    AeroZone {
        cl: AeroCoeff::Placeholder,
        cd: AeroCoeff::Placeholder,
        area_m2,
        chord_m,
        ..Default::default()
    }
}

/// Elevator zone.
pub fn elevator_aero(area_m2: f32, chord_m: f32) -> AeroZone {
    AeroZone {
        cl: AeroCoeff::Placeholder,
        cd: AeroCoeff::Scalar(0.0),
        control_role: Some(ControlSurfaceRole::Elevator),
        area_m2,
        chord_m,
        ..Default::default()
    }
}

/// Fin zone.
pub fn vfin_aero(area_m2: f32, chord_m: f32) -> AeroZone {
    AeroZone {
        cl: AeroCoeff::Scalar(0.0),
        cd: AeroCoeff::Placeholder,
        cy: AeroCoeff::Placeholder,
        area_m2,
        chord_m,
        ..Default::default()
    }
}

/// Rudder zone.
pub fn rudder_aero(area_m2: f32, chord_m: f32) -> AeroZone {
    AeroZone {
        cl: AeroCoeff::Scalar(0.0),
        cd: AeroCoeff::Scalar(0.0),
        cy: AeroCoeff::Placeholder,
        control_role: Some(ControlSurfaceRole::Rudder),
        area_m2,
        chord_m,
        ..Default::default()
    }
}

/// Landing gear zone with drag only. `share` is the part of the JSBSim gear
/// drag that this zone carries.
pub fn gear_aero(area_m2: f32, share: f32) -> AeroZone {
    AeroZone {
        cl: AeroCoeff::Scalar(0.0),
        cd: AeroCoeff::Scalar(gear_cd(area_m2, share)),
        area_m2,
        ..Default::default()
    }
}

/// Fuselage zone with drag only. `area_m2` is the frontal area of the fuselage.
pub fn fuselage_aero(area_m2: f32) -> AeroZone {
    AeroZone {
        cl: AeroCoeff::Scalar(0.0),
        cd: AeroCoeff::Placeholder,
        area_m2,
        ..Default::default()
    }
}

// -- Zone masses --------------------------------------------------------------

/// The start mass of the zone `name` (kg): its part of the mass budget and
/// its JSBSim pointmass ([`mass_budget::ZONES`]). `None` if the zone is not in
/// the budget.
pub fn zone_start_mass_kg(name: &str) -> Option<f32> {
    mass_budget::zone_composition(name)
        .map(|zone| (zone.start_mass() + zone.point_mass()).get::<kilogram>())
}

// -- Root and engine ----------------------------------------------------------

/// Lift-induced drag of the J3Cub (high-wing, strut-braced).
///
/// The Oswald factor is the span efficiency of the lifting-line correction of
/// the wing data ([`crate::airfoils::WING_LIFT_SPAN_EFFICIENCY`]).
pub fn induced_drag() -> InducedDrag {
    InducedDrag {
        oswald_factor: crate::airfoils::WING_LIFT_SPAN_EFFICIENCY,
    }
}

/// Core [`AircraftCoreBundle`] for the J-3 Cub root entity.
///
/// Mass, CoG, and inertia are computed by Avian from child zone colliders.
///
/// Pair with [`InducedDrag`] (`J3CubPlugin` adds [`induced_drag`]) for lift-induced
/// drag.  No [`LodDamping`](avian_fdm::components::LodDamping). Roll/pitch/yaw
/// damping emerges from per-zone local α/β physics.
///
/// The bundle includes [`SweptCcd`] with [`CcdFilter::DYNAMIC`]. By default,
/// Avian sweeps fast bodies only against static and kinematic bodies, so two
/// aircraft that fly into each other would pass through each other.
pub fn j3cub_core_bundle(transform: Transform) -> impl Bundle {
    (
        AircraftCoreBundle {
            geometry: AircraftGeometry {
                wing_area_m2: wing_area_m2(),
                wing_span_m: wing_span_m(),
                chord_m: chord_m(),
            },
            rigid_body: RigidBody::Dynamic,
            transform,
            ..Default::default()
        },
        SweptCcd::default().with_filter(CcdFilter::DEFAULT | CcdFilter::DYNAMIC),
    )
}

/// The Continental A-65 engine with the 74 in fixed-pitch propeller.
///
/// Max thrust ≈ 990 N (65 hp engine at sea level, actuator-disk estimate).
/// Throttle curve is nonlinear to match JSBSim thrust response.
pub fn engine() -> EngineZone {
    // Zero-thrust speed of a fixed-pitch propeller: V_zero = J_zero * n * D.
    let advance_ratio_zero_thrust: f32 = sourced!(
        1.1,
        "Estimate: prop_74in_2f_NACA, J at zero thrust for a pitch of about 22 deg"
    );
    let rev_per_s = jsbsim::engine_max_rpm().get::<revolution_per_second>();
    let zero_thrust_speed_ms =
        advance_ratio_zero_thrust * rev_per_s * jsbsim::propeller_diameter().get::<meter>();
    EngineZone {
        max_thrust_n:    sourced!(990.0, "Calibration:JSBSim: Continental A-65 (65 hp); peak thrust calibrated to match JSBSim trim at 50 kts / 1000 ft"),
        throttle_curve:  sourced!(
            vec![[0.0, 0.0], [0.5, 0.42], [0.75, 0.64], [1.0, 1.0]],
            "Calibration:JSBSim: nonlinear throttle response matching JSBSim thrust vs throttle setting (prop efficiency drop at low opening)"
        ),
        thrust_axis_body: Vec3::X, // +X = forward
        zero_thrust_speed_ms: Some(zero_thrust_speed_ms),
    }
}

// ─────────────────────────────────────────────────────────────────────────────
#[cfg(test)]
mod tests {
    use super::*;

    /// The two main gear zones together carry the JSBSim gear drag.
    #[test]
    fn gear_drag_matches_jsbsim() {
        let both = 2.0 * gear_cd(0.134, 0.5) * 0.134;
        let jsbsim = datcom::CD_GEAR * wing_area_m2();
        assert!((both - jsbsim).abs() / jsbsim < 1e-5);
    }

    /// The wing zones get CL, CD, and CM from the airfoil library.
    #[test]
    fn wing_takes_cm_from_the_airfoil() {
        let zone = wing_aero(2.0, chord_m());
        assert!(zone.cl.is_placeholder() && zone.cd.is_placeholder() && zone.cm.is_placeholder());
    }
}
