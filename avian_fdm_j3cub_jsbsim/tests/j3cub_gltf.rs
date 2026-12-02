//! Loads the J3Cub zone set that Blender exports (`assets/j3cub_fdm.glb`) in a
//! headless app, and checks the result in avian_fdm.
//!
//! This is the authoritative check of the mass properties. The zone masses
//! are the start masses of the mass budget (`j3cub_source::mass_budget::ZONES`).

mod common;

use avian3d::prelude::*;
use avian_fdm::components::{AeroZone, AircraftGeometry};
use avian_fdm::prelude::*;
use avian_fdm_j3cub_jsbsim::presets::j3cub;
use avian_fdm_j3cub_jsbsim::presets::j3cub_scene::{J3CubHullCollider, J3CubZone};
use avian_fdm_j3cub_jsbsim::presets::j3cub_source::{jsbsim, mass_budget, StructuralLocation};
use bevy::prelude::*;
use common::{j3cub_app, load_j3cub, mass_properties, MassProperties, AERO_ZONES, ZONES};
use uom::si::mass::kilogram;
use uom::si::moment_of_inertia::kilogram_square_meter;

fn app() -> App {
    let mut app = j3cub_app(1.0 / 60.0);
    app.insert_resource(Gravity::ZERO);
    app
}

fn print(label: &str, p: &MassProperties) {
    let loaded = jsbsim::loaded();
    let cg = loaded
        .cg
        .body_offset_from_m(StructuralLocation::inches(0.0, 0.0, 0.0));
    let i = loaded.inertia;
    let target = Vec3::new(
        i.ixx.get::<kilogram_square_meter>(),
        i.iyy.get::<kilogram_square_meter>(),
        i.izz.get::<kilogram_square_meter>(),
    );
    println!("-- {label} (loaded, body frame) --");
    println!(
        "  mass  {:8.2} kg    JSBSim {:8.2} kg",
        p.mass_kg,
        loaded.mass.get::<kilogram>()
    );
    println!("  CG    {:?} m    JSBSim {:?} m", p.cg_body_m, cg);
    println!(
        "  I     {:?}    JSBSim {:?}    ratio {:?}",
        p.inertia_kg_m2,
        target,
        p.inertia_kg_m2 / target
    );
}

#[test]
fn gltf_zone_set_loads_and_matches_jsbsim_mass() {
    let mut app = app();
    let root = load_j3cub(&mut app, Transform::default());
    let world = app.world_mut();

    assert!(world.get::<RigidBody>(root).is_some(), "root RigidBody");
    assert!(
        world.get::<AircraftGeometry>(root).is_some(),
        "root geometry"
    );
    let children: Vec<Entity> = world
        .get::<Children>(root)
        .expect("root children")
        .iter()
        .collect();
    assert_eq!(
        children.len(),
        ZONES,
        "zones are direct children of the root"
    );

    let aero = world
        .query_filtered::<&ChildOf, With<AeroZone>>()
        .iter(world)
        .filter(|c| c.parent() == root)
        .count();
    assert_eq!(aero, AERO_ZONES, "AeroZone on the zone nodes");
    let engines = world
        .query_filtered::<&ChildOf, With<EngineZone>>()
        .iter(world)
        .filter(|c| c.parent() == root)
        .count();
    assert_eq!(engines, 1, "EngineZone on the engine node");
    let markers = world.query::<&J3CubZone>().iter(world).count();
    assert_eq!(markers, AERO_ZONES + 1);

    // Each zone hull has exactly one zone in the mass budget, and each budget
    // zone has a hull.
    let mut hull_names: Vec<String> = world
        .query_filtered::<&Name, With<J3CubHullCollider>>()
        .iter(world)
        .map(|n| n.to_string())
        .collect();
    hull_names.sort();
    let mut budget_names: Vec<String> = mass_budget::ZONES
        .iter()
        .map(|z| z.zone.to_string())
        .collect();
    budget_names.sort();
    assert_eq!(hull_names.len(), ZONES);
    assert_eq!(hull_names, budget_names, "zone hulls vs mass_budget::ZONES");
    for left in mass_budget::ZONES.iter().filter(|z| z.zone.ends_with("_L")) {
        let right_name = format!("{}_R", left.zone.trim_end_matches("_L"));
        assert_eq!(
            j3cub::zone_start_mass_kg(left.zone),
            j3cub::zone_start_mass_kg(&right_name),
            "{} vs {right_name}",
            left.zone
        );
    }

    // The zone transforms are in the body frame (+X forward, +Z down).
    // The glTF mesh entity has the same name as its node. Search the zone nodes only.
    let mut by_name = world.query::<(&Name, &Transform, &ChildOf)>();
    let mut find = |world: &World, name: &str| -> Transform {
        *by_name
            .iter(world)
            .find(|(n, _, c)| n.as_str() == name && c.parent() == root)
            .unwrap_or_else(|| panic!("zone {name}"))
            .1
    };
    let hstab = find(world, "FDM_HStab");
    assert!(hstab.translation.x < -4.0, "h-stab is aft: {hstab:?}");
    assert!(
        hstab.translation.z > 0.0,
        "h-stab is below the wing: {hstab:?}"
    );
    let engine = find(world, "FDM_Engine");
    assert!(engine.translation.x > 1.0, "engine is forward: {engine:?}");
    let left = find(world, "FDM_Wing2_L");
    let right = find(world, "FDM_Wing2_R");
    assert!(left.translation.y < 0.0 && right.translation.y > 0.0);
    assert!(
        (left.translation.y + right.translation.y).abs() < 1e-5,
        "mirror"
    );

    // The start masses sum to the JSBSim loaded mass. The CG and the inertia
    // need the mass calibration.
    let target_mass = jsbsim::loaded().mass.get::<kilogram>();
    let start = mass_properties(&app, root);
    print("Start masses", &start);
    assert!(
        (start.mass_kg / target_mass - 1.0).abs() < 0.01,
        "start mass"
    );
}

/// The `transform` of `j3cub::spawn` places the body frame of the aircraft. When
/// the aircraft is ready, it is a top-level entity, and the scene root is gone.
#[test]
fn spawn_transform_places_the_body_frame() {
    let transform = Transform::from_xyz(10.0, 300.0, -5.0)
        .with_rotation(Quat::from_rotation_x(std::f32::consts::FRAC_PI_2));
    let mut app = app();
    let root = load_j3cub(&mut app, transform);
    let world = app.world();
    let global = world
        .get::<GlobalTransform>(root)
        .expect("root GlobalTransform");
    let (_, rotation, translation) = global.to_scale_rotation_translation();
    assert!(
        translation.distance(transform.translation) < 1e-4,
        "{translation:?}"
    );
    assert!(
        rotation.abs_diff_eq(transform.rotation, 1e-5),
        "{rotation:?} != {:?}",
        transform.rotation
    );
    let avian_rotation = world.get::<Rotation>(root).expect("root Rotation").0;
    assert!(avian_rotation.abs_diff_eq(transform.rotation, 1e-5));
    assert!(
        world.get::<ChildOf>(root).is_none(),
        "the aircraft is a top-level entity"
    );
    let local = world.get::<Transform>(root).expect("root Transform");
    assert!(local.translation.distance(transform.translation) < 1e-4);
    let mut scene_roots = app
        .world_mut()
        .query_filtered::<(), With<bevy::world_serialization::WorldAssetRoot>>();
    assert_eq!(
        scene_roots.iter(app.world()).count(),
        0,
        "scene root despawned"
    );
}
