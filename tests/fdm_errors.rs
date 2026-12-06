//! The FDM reports each problem as an `FdmError` through the Bevy error
//! handler. These tests record the errors with a test handler.

mod common;

use std::time::Duration;

use avian3d::prelude::*;
use avian_fdm::components::aero_coeff::AeroCoeff;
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

/// A zone with data, so that the placeholder check does not report it.
fn valid_aero_zone() -> AeroZone {
    AeroZone {
        cl: AeroCoeff::Scalar(0.0),
        cd: AeroCoeff::Scalar(0.0),
        ..Default::default()
    }
}

fn run(app: &mut App) {
    for _ in 0..2 {
        app.update();
    }
}

fn spawn_zone(app: &mut App, root: Entity, kind: ZoneKind, transform: bool) -> Entity {
    let world = app.world_mut();
    let zone = match kind {
        ZoneKind::AeroZone => world.spawn((valid_aero_zone(), ChildOf(root))).id(),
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
                world.spawn((valid_aero_zone(), Transform::default(), ChildOf(root)))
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

// Setup checks

fn spawn_aero_zone(app: &mut App, root: Entity, zone: AeroZone) -> Entity {
    app.world_mut()
        .spawn((zone, Transform::default(), ChildOf(root)))
        .id()
}

#[test]
fn root_without_a_dynamic_body_is_reported() {
    let _guard = common::serial();
    let mut app = test_app();
    let root = spawn_root(&mut app);
    app.world_mut().entity_mut(root).insert(RigidBody::Static);
    run(&mut app);
    assert_eq!(
        common::take_errors(),
        vec![(FdmError::RootNotDynamic { entity: root }, Severity::Panic)]
    );
}

#[test]
fn dynamic_root_is_not_reported() {
    let _guard = common::serial();
    let mut app = test_app();
    let root = spawn_root(&mut app);
    assert!(app.world().get::<RigidBody>(root).unwrap().is_dynamic());
    run(&mut app);
    assert_eq!(common::take_errors(), vec![]);
}

#[test]
fn aero_zone_with_a_bad_table_is_reported_once() {
    let _guard = common::serial();
    let mut app = test_app();
    let root = spawn_root(&mut app);
    let zone = spawn_aero_zone(
        &mut app,
        root,
        AeroZone {
            cl: AeroCoeff::Table1D {
                breakpoints: vec![0.3, 0.0, -0.3],
                values: vec![1.0, 0.0, -1.0],
            },
            ..valid_aero_zone()
        },
    );
    for _ in 0..4 {
        app.update();
    }
    let errors = common::take_errors();
    assert_eq!(errors.len(), 1, "{errors:?}");
    let (error, severity) = &errors[0];
    assert_eq!(*severity, Severity::Panic);
    let FdmError::InvalidAeroZone { entity, problems } = error else {
        panic!("{error:?}");
    };
    assert_eq!(*entity, zone);
    assert!(!problems.is_empty());
}

#[test]
fn aero_zone_with_two_bad_fields_gives_one_error() {
    let _guard = common::serial();
    let mut app = test_app();
    let root = spawn_root(&mut app);
    spawn_aero_zone(
        &mut app,
        root,
        AeroZone {
            area_m2: -1.0,
            chord_m: -1.0,
            ..valid_aero_zone()
        },
    );
    run(&mut app);
    let errors = common::take_errors();
    assert_eq!(errors.len(), 1, "{errors:?}");
    let FdmError::InvalidAeroZone { problems, .. } = &errors[0].0 else {
        panic!("{:?}", errors[0]);
    };
    assert_eq!(problems.len(), 2, "{problems:?}");
}

#[test]
fn placeholder_fields_are_reported_with_their_names() {
    let _guard = common::serial();
    let mut app = test_app();
    let root = spawn_root(&mut app);
    let zone = spawn_aero_zone(
        &mut app,
        root,
        AeroZone {
            cy: AeroCoeff::Placeholder,
            ..Default::default()
        },
    );
    for _ in 0..4 {
        app.update();
    }
    assert_eq!(
        common::take_errors(),
        vec![(
            FdmError::PlaceholderCoefficient {
                entity: zone,
                fields: vec!["cl".into(), "cd".into(), "cy".into()]
            },
            Severity::Warning
        )]
    );
}

#[test]
fn unknown_airfoil_is_reported() {
    let _guard = common::serial();
    let mut app = test_app();
    let root = spawn_root(&mut app);
    let zone = spawn_aero_zone(
        &mut app,
        root,
        AeroZone {
            airfoil_name: "NoSuchFoil".into(),
            ..Default::default()
        },
    );
    run(&mut app);
    let errors = common::take_errors();
    assert!(
        errors.contains(&(
            FdmError::UnknownAirfoil {
                entity: zone,
                airfoil: "NoSuchFoil".into()
            },
            Severity::Panic
        )),
        "{errors:?}"
    );
}

#[test]
fn a_changed_coefficient_runs_the_check_again() {
    let _guard = common::serial();
    let mut app = test_app();
    let root = spawn_root(&mut app);
    let zone = spawn_aero_zone(&mut app, root, valid_aero_zone());
    run(&mut app);
    assert_eq!(common::take_errors(), vec![]);

    app.world_mut().get_mut::<AeroZone>(zone).unwrap().cl = AeroCoeff::Placeholder;
    run(&mut app);
    assert_eq!(
        common::take_errors(),
        vec![(
            FdmError::PlaceholderCoefficient {
                entity: zone,
                fields: vec!["cl".into()]
            },
            Severity::Warning
        )]
    );

    app.world_mut().get_mut::<AeroZone>(zone).unwrap().cl = AeroCoeff::Table1D {
        breakpoints: vec![],
        values: vec![],
    };
    run(&mut app);
    let errors = common::take_errors();
    assert_eq!(errors.len(), 1, "{errors:?}");
    assert!(matches!(errors[0].0, FdmError::InvalidAeroZone { .. }));
}
