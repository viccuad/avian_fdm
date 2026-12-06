//! An `EngineZone` finds the aircraft root through `ChildOf`. Thus, its collider
//! can be on the engine entity or on a child entity, as on the mesh entity of a
//! glTF node. Both layouts make the same thrust.
//!
//! The zone components do not insert a default `Transform`. A zone without one
//! makes no force. `tests/fdm_errors.rs` tests the error that the plugin
//! reports.

use std::time::Duration;

use avian3d::prelude::*;
use avian_fdm::components::*;
use avian_fdm::plugin::AircraftFdmPlugin;
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;

/// The root force of an aircraft with one engine and no aerodynamic zone.
/// `collider_on_child`: the engine collider is on a child entity of the engine.
fn root_force(collider_on_child: bool) -> Vec3 {
    let mut app = App::new();
    app.add_plugins((
        MinimalPlugins,
        TransformPlugin,
        PhysicsPlugins::default(),
        AircraftFdmPlugin::default(),
    ))
    .insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_secs_f64(
        1.0 / 60.0,
    )))
    .insert_resource(Gravity::ZERO);
    app.finish();

    let world = app.world_mut();
    let root = world
        .spawn(AircraftCoreBundle {
            controls: ControlInputs {
                throttle: 1.0,
                ..Default::default()
            },
            linear_velocity: LinearVelocity(Vec3::new(30.0, 0.0, 0.0)),
            ..Default::default()
        })
        .id();
    let engine = world
        .spawn((
            EngineZone {
                max_thrust_n: 1000.0,
                ..Default::default()
            },
            Transform::from_xyz(2.0, 0.0, 0.0),
            ChildOf(root),
        ))
        .id();
    let collider = Collider::cuboid(0.5, 0.5, 0.5);
    if collider_on_child {
        world.spawn((collider, ChildOf(engine)));
    } else {
        world.entity_mut(engine).insert(collider);
    }

    for _ in 0..2 {
        app.update();
    }
    app.world()
        .get::<ConstantForce>(root)
        .expect("ConstantForce")
        .0
}

#[test]
fn engine_collider_place_does_not_change_the_thrust() {
    let own = root_force(false);
    let child = root_force(true);
    assert!(
        own.x > 0.0,
        "no thrust with the collider on the engine: {own:?}"
    );
    assert_eq!(own, child, "the collider place changes the thrust");
}
