//! The FDM logs each table clamp once for each zone and coefficient.
//!
//! The test installs a global `tracing` subscriber that records the warnings.
//! The subscriber is global for the process, so this file has its own test
//! binary and only one test.

mod common;

use std::fmt;
use std::sync::{Mutex, PoisonError};
use std::time::Duration;

use avian3d::prelude::*;
use avian_fdm::components::aero_coeff::AeroCoeff;
use avian_fdm::components::*;
use avian_fdm::plugin::AircraftFdmPlugin;
use bevy::log::tracing::field::{Field, Visit};
use bevy::log::tracing::{self, Event, Level, Subscriber};
use bevy::log::tracing_subscriber::layer::{Context, Layer, SubscriberExt};
use bevy::log::tracing_subscriber::registry;
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;

static WARNINGS: Mutex<Vec<String>> = Mutex::new(Vec::new());

struct WarningRecorder;

impl<S: Subscriber> Layer<S> for WarningRecorder {
    fn on_event(&self, event: &Event<'_>, _ctx: Context<'_, S>) {
        if *event.metadata().level() != Level::WARN {
            return;
        }
        let mut message = Message(String::new());
        event.record(&mut message);
        WARNINGS
            .lock()
            .unwrap_or_else(PoisonError::into_inner)
            .push(message.0);
    }
}

struct Message(String);

impl Visit for Message {
    fn record_debug(&mut self, field: &Field, value: &dyn fmt::Debug) {
        if field.name() == "message" {
            self.0 = format!("{value:?}");
        }
    }
}

fn clamp_warnings() -> Vec<String> {
    WARNINGS
        .lock()
        .unwrap_or_else(PoisonError::into_inner)
        .iter()
        .filter(|line| line.contains("table is clamped"))
        .cloned()
        .collect()
}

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

/// A table that starts above the alpha of the test aircraft (about 0).
fn table_above_alpha() -> AeroCoeff {
    let values = vec![0.1, 0.1];
    AeroCoeff::Table1D {
        breakpoints: vec![0.2, 0.4],
        values,
    }
}

fn spawn_clamping_zone(app: &mut App, root: Entity) -> Entity {
    let world = app.world_mut();
    let zone = world
        .spawn((
            AeroZone {
                cl: table_above_alpha(),
                cd: table_above_alpha(),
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

#[test]
fn each_clamp_is_logged_once_for_each_zone_and_coefficient() {
    tracing::subscriber::set_global_default(registry().with(WarningRecorder))
        .expect("no other global subscriber in this test binary");

    let mut app = test_app();
    let airspeed_ms = 30.0;
    let root = app
        .world_mut()
        .spawn(AircraftCoreBundle {
            linear_velocity: LinearVelocity(Vec3::new(airspeed_ms, 0.0, 0.0)),
            ..Default::default()
        })
        .id();
    let named = spawn_clamping_zone(&mut app, root);
    app.world_mut()
        .entity_mut(named)
        .insert(Name::new("left_wing"));
    let unnamed = spawn_clamping_zone(&mut app, root);

    let updates = 10;
    for _ in 0..updates {
        app.update();
    }

    let lines = clamp_warnings();
    assert_eq!(lines.len(), 4, "{lines:#?}");
    for (zone, label) in [
        (named, format!("AeroZone {named} (Name \"left_wing\"): ")),
        (unnamed, format!("AeroZone {unnamed}: ")),
    ] {
        for field in ["cl", "cd"] {
            let count = lines
                .iter()
                .filter(|line| line.starts_with(&label))
                .filter(|line| line.contains(&format!("the {field} table")))
                .count();
            assert_eq!(count, 1, "{field} of {zone}: {lines:#?}");
        }
    }
    assert_eq!(common::take_errors(), vec![]);
}
