//! Piper J-3 Cub reference preset.
//!
//! The zone shapes come from the Blender file
//! `assets/blender/J3Cub_fdm.blend`. [`spawn`] loads them from the embedded
//! glTF export. [`super::j3cub_scene::J3CubPlugin`] adds the avian_fdm
//! components and the zone masses ([`ZONE_MASSES`]) to it with the functions
//! of this module.
//!
//! The zone masses and the aerodynamic coefficients of the tail, the
//! controls, and the fuselage are calibrated values. The masses agree with
//! the JSBSim mass, CG, and inertia. The coefficients agree with the Datcom
//! tables that JSBSim runs (`J3Cub_Datcom_aero.xml`). The source values are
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

use super::j3cub_scene::{J3CubMassLayout, SCENE_PATH};
use super::j3cub_source::{datcom, jsbsim};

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
// The whole zone model is calibrated against the Datcom tables that JSBSim
// runs (`j3cub_source::datcom`), at 27 m/s and alpha = -2 deg to 4 deg. The test
// `tests/datcom_calibration.rs` (`calibrate`) measures each calibrated zone in
// a headless wind tunnel. The forces of a zone are linear in its coefficient,
// so one measurement gives the exact value. The wing and fuselage
// contributions come from the zone model itself and are not counted twice.
//
// The values depend on the zone set in `assets/j3cub_fdm.glb`. After a change
// of the zone geometry or the masses, run the calibration again. The test
// `datcom_wind_tunnel` fails when the model leaves the tolerance.
//
// Control coefficients are the values at full input (|input| = 1). JSBSim maps
// the full input to the control travel in `Systems/Conventional Controls.xml`.

/// H-stab lift curve slope (per radian of local angle of attack).
pub const HSTAB_CL_ALPHA: f32 = sourced!(
    5.3715,
    "Calibration: tests/datcom_calibration.rs, 2026-12-01; Datcom CM_q at 27 m/s"
);

/// H-stab lift coefficient at zero local angle of attack (tail incidence and camber).
pub const HSTAB_CL_0: f32 = sourced!(
    -0.5106,
    "Calibration: tests/datcom_calibration.rs, 2026-12-01; Datcom CM at the trim CL, 27 m/s"
);

/// Elevator lift coefficient at full nose-up input. Negative: a nose-up input
/// makes a downward tail force.
pub const ELEVATOR_CL_FULL: f32 = sourced!(
    -1.3867,
    "Calibration: tests/datcom_calibration.rs, 2026-12-01; Datcom CM_de over the elevator travel"
);

/// Aileron lift coefficient of the left aileron at full roll-right input.
pub const AILERON_CL_FULL: f32 = sourced!(
    0.5074,
    "Calibration: tests/datcom_calibration.rs, 2026-12-01; Datcom Croll due to the ailerons over the aileron travel"
);

/// Fin side-force slope (per radian of sideslip). Negative: positive sideslip
/// (wind from the right) makes a leftward force at the tail.
pub const VFIN_CY_BETA: f32 = sourced!(
    -1.8424,
    "Calibration: tests/datcom_calibration.rs, 2026-12-01; Datcom Cn_beta at 27 m/s"
);

/// Rudder side-force coefficient at full nose-right input. Negative: the
/// tail force is to the left.
pub const RUDDER_CY_FULL: f32 = sourced!(
    -1.4370,
    "Calibration: tests/datcom_calibration.rs, 2026-12-01; Datcom Cn_dr * rudder travel"
);

/// Fuselage drag coefficient, referenced to the frontal area of the fuselage zone.
///
/// The fit holds the induced drag at the span efficiency of the lifting-line
/// correction ([`crate::airfoils::WING_LIFT_SPAN_EFFICIENCY`]): one lift
/// distribution gives both the induced angle and the induced drag.
pub const FUSELAGE_CD: f32 = sourced!(
    0.0688,
    "Calibration: tests/datcom_calibration.rs, 2026-12-01; Datcom drag polar at 27 m/s"
);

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
        cl: AeroCoeff::Scalar(AILERON_CL_FULL),
        cd: AeroCoeff::Scalar(0.0),
        control_role: Some(role),
        area_m2,
        chord_m,
        ..Default::default()
    }
}

/// H-stab zone with a linear CL (symmetric section), extended to +-180 deg with
/// the Viterna-Corrigan post-stall model. At alpha > 0, the upward tail force
/// makes a nose-down restoring moment.
pub fn hstab_aero(area_m2: f32, chord_m: f32) -> AeroZone {
    AeroZone {
        cl: AeroCoeff::Table1D {
            breakpoints: vec![-0.35, 0.0, 0.35],
            values: vec![
                HSTAB_CL_0 - 0.35 * HSTAB_CL_ALPHA,
                HSTAB_CL_0,
                HSTAB_CL_0 + 0.35 * HSTAB_CL_ALPHA,
            ],
        },
        cd: AeroCoeff::Scalar(sourced!(
            0.01,
            "Estimate: symmetric airfoil profile drag at low alpha"
        )),
        area_m2,
        chord_m,
        ..Default::default()
    }
    .with_post_stall_extension()
}

/// Elevator zone.
pub fn elevator_aero(area_m2: f32, chord_m: f32) -> AeroZone {
    AeroZone {
        cl: AeroCoeff::Scalar(ELEVATOR_CL_FULL),
        cd: AeroCoeff::Scalar(0.0),
        control_role: Some(ControlSurfaceRole::Elevator),
        area_m2,
        chord_m,
        ..Default::default()
    }
}

/// Fin zone with a linear CY, extended to +-180 deg with the Viterna-Corrigan
/// post-stall model.
pub fn vfin_aero(area_m2: f32, chord_m: f32) -> AeroZone {
    use std::f32::consts::FRAC_PI_2;
    AeroZone {
        cl: AeroCoeff::Scalar(0.0),
        cd: AeroCoeff::Scalar(sourced!(
            0.01,
            "Estimate: symmetric airfoil profile drag at low beta"
        )),
        cy: AeroCoeff::Table1D {
            breakpoints: vec![-FRAC_PI_2, 0.0, FRAC_PI_2],
            values: vec![-VFIN_CY_BETA * FRAC_PI_2, 0.0, VFIN_CY_BETA * FRAC_PI_2],
        },
        area_m2,
        chord_m,
        ..Default::default()
    }
    .with_post_stall_extension()
}

/// Rudder zone.
pub fn rudder_aero(area_m2: f32, chord_m: f32) -> AeroZone {
    AeroZone {
        cl: AeroCoeff::Scalar(0.0),
        cd: AeroCoeff::Scalar(0.0),
        cy: AeroCoeff::Scalar(RUDDER_CY_FULL),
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
        cd: AeroCoeff::Scalar(FUSELAGE_CD),
        area_m2,
        ..Default::default()
    }
}

// -- Zone masses --------------------------------------------------------------
//
// The masses are calibrated against the JSBSim mass, CG, and inertia
// (`j3cub_source::jsbsim::loaded()`). The test `tests/mass_calibration.rs`
// (`calibrate`) reads the Avian mass properties of each zone shape and solves
// a bounded least-squares problem for each layout. It prints this table.
//
// The masses depend on the zone shapes in `assets/j3cub_fdm.glb`. After a
// change of the shapes, run the mass calibration, and then the Datcom
// calibration: the Datcom constants depend on the CG.

/// The masses of one zone in each [`J3CubMassLayout`].
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ZoneMass {
    /// Name of the zone in `J3Cub_fdm.blend` and in the glTF file.
    pub zone: &'static str,
    /// Mass in the [`J3CubMassLayout::Realistic`] layout (kg).
    pub realistic_kg: f32,
    /// Mass in the [`J3CubMassLayout::MatchJsbsim`] layout (kg).
    pub jsbsim_kg: f32,
}

impl ZoneMass {
    /// The mass of this zone in `layout` (kg).
    pub fn kg(&self, layout: J3CubMassLayout) -> f32 {
        match layout {
            J3CubMassLayout::Realistic => self.realistic_kg,
            J3CubMassLayout::MatchJsbsim => self.jsbsim_kg,
        }
    }
}

const fn zone_mass(zone: &'static str, realistic_kg: f32, jsbsim_kg: f32) -> ZoneMass {
    ZoneMass {
        zone,
        realistic_kg,
        jsbsim_kg,
    }
}

/// The masses of all zones of `assets/j3cub_fdm.glb`. The gear zones contain
/// the JSBSim wheels. The pilot and fuel zones have the JSBSim masses.
pub const ZONE_MASSES: [ZoneMass; 22] = sourced!(
    [
        zone_mass("FDM_Engine", 109.7694, 78.9420),
        zone_mass("FDM_Fuselage_Fwd", 106.7757, 169.6385),
        zone_mass("FDM_Fuselage_Aft", 28.8322, 9.8755),
        zone_mass("FDM_Wing1_L", 13.0275, 11.1842),
        zone_mass("FDM_Wing1_R", 13.0275, 11.1842),
        zone_mass("FDM_Wing2_L", 9.5882, 8.0821),
        zone_mass("FDM_Wing2_R", 9.5882, 8.0821),
        zone_mass("FDM_Wing3_L", 9.6924, 7.4264),
        zone_mass("FDM_Wing3_R", 9.6924, 7.4264),
        zone_mass("FDM_Wing4_L", 3.0370, 3.3855),
        zone_mass("FDM_Wing4_R", 3.0370, 3.3855),
        zone_mass("FDM_Aileron_L", 2.4249, 3.2766),
        zone_mass("FDM_Aileron_R", 2.4249, 3.2766),
        zone_mass("FDM_HStab", 3.8569, 2.8184),
        zone_mass("FDM_Elevator", 2.6701, 2.2547),
        zone_mass("FDM_VFin", 1.4834, 1.8415),
        zone_mass("FDM_Rudder", 2.1954, 2.0648),
        zone_mass("FDM_Gear_L", 11.9592, 10.3319),
        zone_mass("FDM_Gear_R", 11.9592, 10.3319),
        zone_mass("FDM_TailWheel", 0.9777, 1.4699),
        zone_mass("FDM_Pilot", 81.6466, 81.6466),
        zone_mass("FDM_Fuel", 29.4835, 29.4835),
    ],
    "Calibration: tests/mass_calibration.rs, 2026-12-01; JSBSim loaded mass, CG, and inertia"
);

/// The masses of the zone `name`, or `None` if the zone is not in [`ZONE_MASSES`].
pub fn zone_masses(name: &str) -> Option<&'static ZoneMass> {
    ZONE_MASSES.iter().find(|m| m.zone == name)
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

    /// H-stab CL is HSTAB_CL_0 at zero alpha, and it grows with alpha
    /// (upward tail force, nose-down restoring moment).
    #[test]
    fn hstab_cl_shape() {
        let zone = hstab_aero(2.0, 0.5);
        assert!((zone.cl.evaluate(0.0, 1.0e6) - HSTAB_CL_0).abs() < 1e-6);
        assert!(zone.cl.evaluate(0.1, 1.0e6) > zone.cl.evaluate(0.0, 1.0e6));
    }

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
