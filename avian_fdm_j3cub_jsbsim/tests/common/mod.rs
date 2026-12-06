//! Shared test helpers: a headless app with the glTF J3Cub, and an error
//! handler that records the `J3CubSceneError` values.

#![allow(dead_code)]

use std::sync::{Mutex, MutexGuard, PoisonError};
use std::time::Duration;

use avian3d::prelude::*;
use avian_fdm::prelude::*;
use avian_fdm_j3cub_jsbsim::presets::j3cub;
use avian_fdm_j3cub_jsbsim::presets::j3cub_scene::{
    J3CubMassLayout, J3CubPlugin, J3CubReady, J3CubSceneError,
};
use bevy::ecs::error::{match_severity, BevyError, ErrorContext, Severity};
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;

static ERRORS: Mutex<Vec<(J3CubSceneError, Severity)>> = Mutex::new(Vec::new());
static SERIAL: Mutex<()> = Mutex::new(());

/// Error handler for `App::set_error_handler`. It records each
/// `J3CubSceneError`. It sends all other errors to the default handler.
pub fn record(error: BevyError, ctx: ErrorContext) {
    match error.downcast_ref::<J3CubSceneError>() {
        Some(scene_error) => ERRORS
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .push((scene_error.clone(), error.severity())),
        None => match_severity(error, ctx),
    }
}

/// Locks the store of recorded errors and clears it. The tests of one binary
/// run in parallel, and two apps can have the same entity IDs. Hold the guard
/// for the whole test.
pub fn serial() -> MutexGuard<'static, ()> {
    let guard = SERIAL.lock().unwrap_or_else(PoisonError::into_inner);
    ERRORS
        .lock()
        .unwrap_or_else(PoisonError::into_inner)
        .clear();
    guard
}

/// Takes all recorded errors out of the store.
pub fn take_errors() -> Vec<(J3CubSceneError, Severity)> {
    std::mem::take(&mut *ERRORS.lock().unwrap_or_else(PoisonError::into_inner))
}

/// Number of zones in the J3Cub zone set.
pub const ZONES: usize = 22;
/// Number of aerodynamic zones in the J3Cub zone set.
pub const AERO_ZONES: usize = 17;

/// Headless app with physics, avian_fdm, and `J3CubPlugin`. `J3CubPlugin`
/// adds the asset, image, mesh, scene, glTF, and Skein plugins.
pub fn j3cub_app(dt_s: f64, layout: J3CubMassLayout) -> App {
    let mut app = App::new();
    app.add_plugins((
        MinimalPlugins,
        TransformPlugin,
        PhysicsPlugins::default(),
        AircraftFdmPlugin::default(),
        J3CubPlugin,
    ))
    .insert_resource(layout)
    .insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_secs_f64(
        dt_s,
    )));
    app.finish();
    app
}

/// The aircraft entity of the last `J3CubReady` event.
#[derive(Resource, Default)]
struct ReadyAircraft(Option<Entity>);

/// Spawns the embedded glTF J3Cub and runs frames until `J3CubReady`.
/// Returns the aircraft entity (with `J3CubAircraft`).
pub fn load_j3cub(app: &mut App, transform: Transform) -> Entity {
    app.init_resource::<ReadyAircraft>();
    app.add_observer(
        |ready: On<J3CubReady>, mut aircraft: ResMut<ReadyAircraft>| {
            aircraft.0 = Some(ready.entity);
        },
    );
    let world = app.world_mut();
    let asset_server = world.resource::<AssetServer>().clone();
    j3cub::spawn(&mut world.commands(), &asset_server, transform);
    world.flush();
    for _ in 0..2000 {
        app.update();
        if let Some(root) = app.world().resource::<ReadyAircraft>().0 {
            // Let Avian calculate the mass properties.
            for _ in 0..3 {
                app.update();
            }
            return root;
        }
        std::thread::sleep(Duration::from_millis(2));
    }
    panic!("the glTF J3Cub did not load");
}

/// Mass properties of the aircraft in the body frame.
pub struct MassProperties {
    /// Total mass.
    pub mass_kg: f32,
    /// CG in the body frame, relative to the origin of the JSBSim structural frame.
    pub cg_body_m: Vec3,
    /// Ixx, Iyy, Izz in the body frame.
    pub inertia_kg_m2: Vec3,
}

/// Avian mass properties of the aircraft root.
pub fn mass_properties(app: &App, root: Entity) -> MassProperties {
    let world = app.world();
    let mass = world
        .get::<ComputedMass>(root)
        .expect("ComputedMass")
        .value();
    let com = world
        .get::<ComputedCenterOfMass>(root)
        .expect("ComputedCenterOfMass")
        .0;
    let inertia = world
        .get::<ComputedAngularInertia>(root)
        .expect("ComputedAngularInertia");
    let (principal, frame) = inertia.principal_angular_inertia_with_local_frame();
    let r = Mat3::from_quat(frame);
    let tensor = r * Mat3::from_diagonal(principal) * r.transpose();
    MassProperties {
        mass_kg: mass,
        cg_body_m: com,
        inertia_kg_m2: Vec3::new(tensor.x_axis.x, tensor.y_axis.y, tensor.z_axis.z),
    }
}

/// Datcom targets for the whole zone model.
pub mod datcom_targets {
    use avian_fdm_j3cub_jsbsim::presets::j3cub_source::datcom;
    use uom::si::angle::{degree, radian};
    use uom::si::f32::{Angle, Velocity};
    use uom::si::velocity::meter_per_second;

    fn at(table: &datcom::AlphaSpeedTable, alpha_deg: f32, speed: f32) -> f32 {
        let u = Velocity::new::<meter_per_second>(speed * alpha_deg.to_radians().cos());
        datcom::at(table, Angle::new::<degree>(alpha_deg), u)
    }

    pub fn cl(alpha_deg: f32, speed: f32) -> f32 {
        at(&datcom::CL, alpha_deg, speed)
    }

    pub fn cd(alpha_deg: f32, speed: f32) -> f32 {
        at(&datcom::CD, alpha_deg, speed)
    }

    pub fn cm(alpha_deg: f32, speed: f32) -> f32 {
        at(&datcom::CM, alpha_deg, speed)
    }

    /// Datcom angle of attack (degrees) where the Datcom CL equals `cl`.
    pub fn alpha_at_cl(cl: f32, speed: f32) -> f32 {
        let (mut lo, mut hi) = (-4.0_f32, 12.0_f32);
        for _ in 0..60 {
            let mid = 0.5 * (lo + hi);
            if self::cl(mid, speed) < cl {
                lo = mid;
            } else {
                hi = mid;
            }
        }
        0.5 * (lo + hi)
    }

    /// Datcom CD at the lift coefficient `cl` (the Datcom drag polar).
    pub fn cd_at_cl(cl: f32, speed: f32) -> f32 {
        cd(alpha_at_cl(cl, speed), speed)
    }

    /// Datcom CM at the lift coefficient `cl`.
    pub fn cm_at_cl(cl: f32, speed: f32) -> f32 {
        cm(alpha_at_cl(cl, speed), speed)
    }

    /// Datcom CM_q per radian of q * c_bar / (2 * V).
    pub fn cm_q(alpha_deg: f32, speed: f32) -> f32 {
        let u = Velocity::new::<meter_per_second>(speed * alpha_deg.to_radians().cos());
        datcom::cm_q_at(u)
    }

    /// Cn per radian of sideslip.
    pub fn cn_beta(alpha_deg: f32, speed: f32) -> f32 {
        at(&datcom::CN_BETA, alpha_deg, speed)
    }

    /// Croll per radian of sideslip.
    pub fn croll_beta(alpha_deg: f32, speed: f32) -> f32 {
        at(&datcom::CL_BETA, alpha_deg, speed)
    }

    /// Least-squares slope through the origin of (input, value) points.
    fn slope(points: &[(f32, f32)]) -> f32 {
        let num: f32 = points.iter().map(|(u, v)| u * v).sum();
        let den: f32 = points.iter().map(|(u, _)| u * u).sum();
        num / den
    }

    /// CM per unit of avian_fdm elevator input (+1 = full nose up).
    ///
    /// JSBSim maps the input -1 (stick back) to the travel minimum (trailing
    /// edge up) and +1 to the maximum. avian_fdm uses +1 for nose up. The value
    /// is the least-squares slope through the origin over the Datcom table
    /// points inside the travel and the two travel ends.
    pub fn cm_per_elevator_input() -> f32 {
        let (up, down) = datcom::elevator_travel();
        let (up, down) = (up.get::<degree>(), down.get::<degree>());
        let to_input = |d: f32| if d < 0.0 { d / up } else { -d / down };
        let mut points: Vec<(f32, f32)> = datcom::CM_ELEVATOR
            .iter()
            .filter(|(d, _)| *d > up && *d < down)
            .map(|&(d, cm)| (to_input(d), cm))
            .collect();
        for end in [up, down] {
            let cm = datcom::deflection_at(&datcom::CM_ELEVATOR, Angle::new::<degree>(end));
            points.push((to_input(end), cm));
        }
        slope(&points)
    }

    /// Croll per unit of avian_fdm aileron input (+1 = full roll right).
    ///
    /// JSBSim deflects the left aileron by +travel * input and the right
    /// aileron by -travel * input. The Datcom table uses the differential
    /// deflection (right - left).
    pub fn croll_per_aileron_input() -> f32 {
        let travel = datcom::aileron_travel().get::<degree>();
        let full = -2.0 * travel;
        let to_input = |d: f32| d / full;
        let mut points: Vec<(f32, f32)> = datcom::CL_AILERON
            .iter()
            .filter(|(d, _)| d.abs() < 2.0 * travel)
            .map(|&(d, cl)| (to_input(d), cl))
            .collect();
        for end in [full, -full] {
            let cl = datcom::deflection_at(&datcom::CL_AILERON, Angle::new::<degree>(end));
            points.push((to_input(end), cl));
        }
        slope(&points)
    }

    /// Cn per unit of avian_fdm rudder input (+1 = full nose right).
    ///
    /// In the JSBSim file, a positive rudder angle moves the tail to the right
    /// (`Side_rudder` > 0) and the nose to the left (`Cn_dr` < 0). Thus, a
    /// nose-right input is a negative rudder angle: Cn = Cn_dr * (-travel).
    pub fn cn_per_rudder_input() -> f32 {
        datcom::CN_RUDDER_PER_RAD * -datcom::rudder_travel().get::<radian>()
    }
}
