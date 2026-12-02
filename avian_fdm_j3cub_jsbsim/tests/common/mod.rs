//! Shared test helpers: a headless app with the glTF J3Cub.

#![allow(dead_code)]

use std::time::Duration;

use avian3d::prelude::*;
use avian_fdm::prelude::*;
use avian_fdm_j3cub_jsbsim::presets::j3cub;
use avian_fdm_j3cub_jsbsim::presets::j3cub_scene::{J3CubMassLayout, J3CubPlugin, J3CubReady};
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;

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
