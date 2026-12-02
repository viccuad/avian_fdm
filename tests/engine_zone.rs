//! An `EngineZone` finds the aircraft root through `ChildOf`. Thus, its collider
//! can be on the engine entity or on a child entity, as on the mesh entity of a
//! glTF node. Both layouts make the same thrust.
//!
//! The zone components do not insert a default `Transform`. A zone without one
//! makes no force, and `AircraftFdmPlugin` logs a warning.

use std::sync::{Arc, Mutex, OnceLock};
use std::time::Duration;

use avian3d::prelude::*;
use avian_fdm::components::*;
use avian_fdm::plugin::AircraftFdmPlugin;
use bevy::log::tracing::{self, field::Field, field::Visit, Event, Level, Subscriber};
use bevy::log::tracing_subscriber::{layer::Context, prelude::*, registry, Layer};
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;

/// The messages of the warnings that the apps log.
#[derive(Clone, Default)]
struct Warnings(Arc<Mutex<Vec<String>>>);

impl<S: Subscriber> Layer<S> for Warnings {
    fn on_event(&self, event: &Event<'_>, _: Context<'_, S>) {
        struct Message(String);
        impl Visit for Message {
            fn record_debug(&mut self, field: &Field, value: &dyn std::fmt::Debug) {
                if field.name() == "message" {
                    self.0 = format!("{value:?}");
                }
            }
        }
        if *event.metadata().level() == Level::WARN {
            let mut message = Message(String::new());
            event.record(&mut message);
            self.0.lock().unwrap().push(message.0);
        }
    }
}

/// The warnings of all apps in this test binary. The FDM systems run on the
/// threads of the task pool, so the subscriber must be the global default.
fn warnings() -> &'static Warnings {
    static WARNINGS: OnceLock<Warnings> = OnceLock::new();
    WARNINGS.get_or_init(|| {
        let warnings = Warnings::default();
        tracing::subscriber::set_global_default(registry().with(warnings.clone()))
            .expect("no other global subscriber");
        warnings
    })
}

/// The root force of an aircraft with one engine and no aerodynamic zone.
/// `collider_on_child`: the engine collider is on a child entity of the engine.
/// `engine_transform`: the `Transform` of the engine entity, if the test sets one.
/// `name`: the `Name` of the engine entity.
fn root_force(collider_on_child: bool, engine_transform: Option<Transform>, name: &str) -> Vec3 {
    warnings();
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
            Name::new(name.to_string()),
            ChildOf(root),
        ))
        .id();
    if let Some(transform) = engine_transform {
        world.entity_mut(engine).insert(transform);
    }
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
    let at = Some(Transform::from_xyz(2.0, 0.0, 0.0));
    let own = root_force(false, at, "engine with its collider");
    let child = root_force(true, at, "engine with a child collider");
    assert!(
        own.x > 0.0,
        "no thrust with the collider on the engine: {own:?}"
    );
    assert_eq!(own, child, "the collider place changes the thrust");
}

/// An engine with no `Transform` makes no thrust, and the app logs a warning
/// that names it.
#[test]
fn engine_without_a_transform_is_reported() {
    let name = "engine without a Transform";
    let force = root_force(true, None, name);
    assert_eq!(force, Vec3::ZERO, "no Transform, but thrust: {force:?}");
    let warnings = warnings().0.lock().unwrap().clone();
    assert!(
        warnings
            .iter()
            .any(|w| w.contains("EngineZone") && w.contains(name) && w.contains("no Transform")),
        "no warning: {warnings:?}"
    );
}
