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

// Runtime checks

fn spawn_aero_zone_with_cl(app: &mut App, root: Entity, cl: AeroCoeff) -> Entity {
    let world = app.world_mut();
    let zone = world
        .spawn((
            AeroZone {
                cl,
                cd: AeroCoeff::Scalar(0.05),
                area_m2: 1.0,
                chord_m: 1.0,
                ..Default::default()
            },
            Transform::default(),
            ChildOf(root),
        ))
        .id();
    world.spawn((Collider::cuboid(0.5, 0.5, 0.5), ChildOf(zone)));
    zone
}

fn spawn_engine_zone(app: &mut App, root: Entity, max_thrust_n: f32) -> Entity {
    let world = app.world_mut();
    let zone = world
        .spawn((
            EngineZone {
                max_thrust_n,
                ..Default::default()
            },
            Transform::default(),
            ChildOf(root),
        ))
        .id();
    world.spawn((Collider::cuboid(0.5, 0.5, 0.5), ChildOf(zone)));
    zone
}

fn recorded(f: impl Fn(&FdmError) -> bool) -> Vec<(FdmError, Severity)> {
    common::take_errors()
        .into_iter()
        .filter(|(error, _)| f(error))
        .collect()
}

#[test]
fn planet_with_gravity_is_reported_once() {
    let _guard = common::serial();
    let mut app = test_app();
    let gravity = Vec3::new(0.0, -9.81, 0.0);
    app.insert_resource(PlanetResource::earth())
        .insert_resource(Gravity(gravity));
    for _ in 0..5 {
        app.update();
    }
    assert_eq!(
        recorded(|e| matches!(e, FdmError::PlanetWithGravity { .. })),
        vec![(FdmError::PlanetWithGravity { gravity }, Severity::Panic)]
    );
}

#[test]
fn planet_with_zero_gravity_is_not_reported() {
    let _guard = common::serial();
    let mut app = test_app();
    app.insert_resource(PlanetResource::earth());
    run(&mut app);
    assert_eq!(common::take_errors(), vec![]);
}

#[test]
fn a_gravity_change_after_the_planet_is_reported() {
    let _guard = common::serial();
    let mut app = test_app();
    app.insert_resource(PlanetResource::earth());
    run(&mut app);
    let gravity = Vec3::new(0.0, -9.81, 0.0);
    app.insert_resource(Gravity(gravity));
    run(&mut app);
    assert_eq!(
        recorded(|e| matches!(e, FdmError::PlanetWithGravity { .. })),
        vec![(FdmError::PlanetWithGravity { gravity }, Severity::Panic)]
    );
}

#[test]
fn non_finite_aero_force_is_reported_once_for_each_zone() {
    let _guard = common::serial();
    let mut app = test_app();
    let root = spawn_root(&mut app);
    let bad = spawn_aero_zone_with_cl(&mut app, root, AeroCoeff::Scalar(f32::NAN));
    spawn_aero_zone_with_cl(&mut app, root, AeroCoeff::Scalar(0.5));
    for _ in 0..10 {
        app.update();
    }
    assert_eq!(
        recorded(|e| matches!(e, FdmError::NonFiniteAeroForce { .. })),
        vec![(
            FdmError::NonFiniteAeroForce { entity: bad },
            Severity::Error
        )]
    );
    let root_force = app
        .world()
        .get::<ConstantForce>(root)
        .expect("ConstantForce")
        .0;
    assert!(
        root_force.is_finite() && root_force != Vec3::ZERO,
        "the other zone must keep its force: {root_force:?}"
    );
}

/// The induced drag adds up the CL of all zones. A zone with a non-finite
/// force must not add its CL there, or the force of the whole aircraft is NaN.
#[test]
fn non_finite_aero_zone_does_not_affect_the_induced_drag() {
    let _guard = common::serial();
    let mut app = test_app();
    let root = spawn_root(&mut app);
    let oswald_factor = 0.8;
    let geometry = AircraftGeometry {
        wing_area_m2: 10.0,
        wing_span_m: 10.0,
        chord_m: 1.0,
    };
    app.world_mut()
        .entity_mut(root)
        .insert((InducedDrag { oswald_factor }, geometry));
    spawn_aero_zone_with_cl(&mut app, root, AeroCoeff::Scalar(f32::NAN));
    spawn_aero_zone_with_cl(&mut app, root, AeroCoeff::Scalar(0.5));
    for _ in 0..10 {
        app.update();
    }
    common::take_errors();
    let root_force = app
        .world()
        .get::<ConstantForce>(root)
        .expect("ConstantForce")
        .0;
    assert!(
        root_force.is_finite() && root_force != Vec3::ZERO,
        "the other zone must keep its force: {root_force:?}"
    );
}

#[test]
fn non_finite_thrust_is_reported_once_for_each_engine() {
    let _guard = common::serial();
    let mut app = test_app();
    let root = spawn_root(&mut app);
    let bad = spawn_engine_zone(&mut app, root, f32::NAN);
    spawn_engine_zone(&mut app, root, 1000.0);
    for _ in 0..10 {
        app.update();
    }
    assert_eq!(
        recorded(|e| matches!(e, FdmError::NonFiniteThrust { .. })),
        vec![(FdmError::NonFiniteThrust { entity: bad }, Severity::Error)]
    );
    let root_force = app
        .world()
        .get::<ConstantForce>(root)
        .expect("ConstantForce")
        .0;
    assert!(
        root_force.is_finite() && root_force != Vec3::ZERO,
        "the other engine must keep its thrust: {root_force:?}"
    );
}

const FAR_M: f32 = 200_000.0;

fn spawn_root_at(app: &mut App, x_m: f32) -> Entity {
    app.world_mut()
        .spawn(AircraftCoreBundle {
            transform: Transform::from_xyz(x_m, 0.0, 0.0),
            ..Default::default()
        })
        .id()
}

#[cfg(not(feature = "f64"))]
#[test]
fn aircraft_far_from_the_origin_is_reported_once_for_each_root() {
    let _guard = common::serial();
    let mut app = test_app();
    let far = spawn_root_at(&mut app, FAR_M);
    spawn_root_at(&mut app, 0.0);
    for _ in 0..5 {
        app.update();
    }
    let errors = recorded(|e| matches!(e, FdmError::FarFromOrigin { .. }));
    assert_eq!(errors.len(), 1, "{errors:?}");
    let (error, severity) = &errors[0];
    assert_eq!(*severity, Severity::Warning);
    match error {
        FdmError::FarFromOrigin { entity, distance_m } => {
            assert_eq!(*entity, far);
            assert!(*distance_m > 0.9 * FAR_M, "{distance_m}");
        }
        other => panic!("unexpected error {other:?}"),
    }
}

#[cfg(feature = "f64")]
#[test]
fn aircraft_far_from_the_origin_is_not_reported_in_an_f64_build() {
    let _guard = common::serial();
    let mut app = test_app();
    spawn_root_at(&mut app, FAR_M);
    run(&mut app);
    assert_eq!(
        recorded(|e| matches!(e, FdmError::FarFromOrigin { .. })),
        vec![]
    );
}
