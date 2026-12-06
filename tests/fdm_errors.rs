//! The FDM reports each problem as an `FdmError` through the Bevy error
//! handler. These tests record the errors with a test handler.

mod common;

use std::time::Duration;

use avian3d::prelude::*;
use avian_fdm::components::*;
use avian_fdm::error::ZoneKind;
use avian_fdm::plugin::AircraftFdmPlugin;
use avian_fdm::prelude::FdmError;
use bevy::ecs::error::Severity;
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;

fn test_app() -> App {
    let mut app = App::new();
    app.set_error_handler(common::record);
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
    app
}

fn spawn_root(app: &mut App) -> Entity {
    app.world_mut()
        .spawn(AircraftCoreBundle {
            controls: ControlInputs {
                throttle: 1.0,
                ..Default::default()
            },
            linear_velocity: LinearVelocity(Vec3::new(30.0, 0.0, 0.0)),
            ..Default::default()
        })
        .id()
}

fn run(app: &mut App) {
    for _ in 0..2 {
        app.update();
    }
}

fn spawn_zone(app: &mut App, root: Entity, kind: ZoneKind, transform: bool) -> Entity {
    let world = app.world_mut();
    let zone = match kind {
        ZoneKind::AeroZone => world.spawn((AeroZone::default(), ChildOf(root))).id(),
        ZoneKind::EngineZone => world
            .spawn((
                EngineZone {
                    max_thrust_n: 1000.0,
                    ..Default::default()
                },
                ChildOf(root),
            ))
            .id(),
    };
    // A collider on the zone entity would require a Transform.
    world.spawn((Collider::cuboid(0.5, 0.5, 0.5), ChildOf(zone)));
    if transform {
        world.entity_mut(zone).insert(Transform::default());
    }
    zone
}

#[test]
fn zone_with_a_transform_is_not_reported() {
    let _guard = common::serial();
    for kind in [ZoneKind::AeroZone, ZoneKind::EngineZone] {
        let mut app = test_app();
        let root = spawn_root(&mut app);
        let world = app.world_mut();
        match kind {
            ZoneKind::AeroZone => {
                world.spawn((AeroZone::default(), Transform::default(), ChildOf(root)))
            }
            ZoneKind::EngineZone => {
                world.spawn((EngineZone::default(), Transform::default(), ChildOf(root)))
            }
        };
        run(&mut app);
    }
    assert_eq!(common::take_errors(), vec![]);
}

#[test]
fn zone_with_a_transform_in_a_later_insert_is_not_reported() {
    let _guard = common::serial();
    for kind in [ZoneKind::AeroZone, ZoneKind::EngineZone] {
        let mut app = test_app();
        let root = spawn_root(&mut app);
        spawn_zone(&mut app, root, kind, true);
        run(&mut app);
    }
    assert_eq!(common::take_errors(), vec![]);
}

#[test]
fn aero_zone_without_a_transform_is_reported() {
    let _guard = common::serial();
    let mut app = test_app();
    let root = spawn_root(&mut app);
    let zone = spawn_zone(&mut app, root, ZoneKind::AeroZone, false);
    run(&mut app);
    assert_eq!(
        common::take_errors(),
        vec![(
            FdmError::ZoneWithoutTransform {
                entity: zone,
                kind: ZoneKind::AeroZone
            },
            Severity::Panic
        )]
    );
}

#[test]
fn engine_zone_without_a_transform_is_reported_and_makes_no_force() {
    let _guard = common::serial();
    let mut app = test_app();
    let root = spawn_root(&mut app);
    let zone = spawn_zone(&mut app, root, ZoneKind::EngineZone, false);
    run(&mut app);
    assert_eq!(
        common::take_errors(),
        vec![(
            FdmError::ZoneWithoutTransform {
                entity: zone,
                kind: ZoneKind::EngineZone
            },
            Severity::Panic
        )]
    );
    let force = app
        .world()
        .get::<ConstantForce>(root)
        .expect("ConstantForce")
        .0;
    assert_eq!(force, Vec3::ZERO, "no Transform, but thrust: {force:?}");
}

// PR B: setup checks (WP-B1)

// PR B: runtime checks (WP-B2)
