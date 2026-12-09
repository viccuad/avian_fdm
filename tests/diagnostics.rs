//! `FdmDiagnostics` has the time and the zone count of the last physics step.

mod common;

use std::time::Duration;

use avian3d::prelude::*;
use avian_fdm::components::aero_coeff::AeroCoeff;
use avian_fdm::components::*;
use avian_fdm::plugin::AircraftFdmPlugin;
use avian_fdm::prelude::FdmDiagnostics;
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

/// Spawns an aircraft with `zone_count` aerodynamic zones at the root origin.
fn spawn_aircraft(app: &mut App, zone_count: u32) -> Vec<Entity> {
    let airspeed_ms = 30.0;
    let cl = 0.5;
    let cd = 0.05;
    // The default density gives 0.125 kg for each zone. Then the lift
    // accelerates the aircraft by about 2,000 m/s^2, the flight diverges, and
    // the zone forces are not finite after a few steps.
    let density_kgm3 = 1000.0;

    let world = app.world_mut();
    let root = world
        .spawn(AircraftCoreBundle {
            linear_velocity: LinearVelocity(Vec3::new(airspeed_ms, 0.0, 0.0)),
            ..Default::default()
        })
        .id();
    (0..zone_count)
        .map(|_| {
            world
                .spawn((
                    AeroZone {
                        cl: AeroCoeff::Scalar(cl),
                        cd: AeroCoeff::Scalar(cd),
                        area_m2: 1.0,
                        chord_m: 1.0,
                        ..Default::default()
                    },
                    Transform::default(),
                    Collider::cuboid(0.5, 0.5, 0.5),
                    ColliderDensity(density_kgm3),
                    ChildOf(root),
                ))
                .id()
        })
        .collect()
}

#[test]
fn diagnostics_count_the_zones_of_the_last_step() {
    let _guard = common::serial();
    let mut app = test_app();
    let zone_count = 3;
    let updates = 10;
    let zones = spawn_aircraft(&mut app, zone_count);

    for _ in 0..updates {
        app.update();
    }
    let diagnostics = app.world().resource::<FdmDiagnostics>();
    assert_eq!(diagnostics.aero_zone_count, zone_count, "{diagnostics:?}");
    assert!(diagnostics.aero_forces > Duration::ZERO, "{diagnostics:?}");

    for zone in zones {
        app.world_mut()
            .entity_mut(zone)
            .insert(Failure { remaining: 0.0 });
    }
    for _ in 0..updates {
        app.update();
    }
    let diagnostics = app.world().resource::<FdmDiagnostics>();
    assert_eq!(diagnostics.aero_zone_count, 0, "{diagnostics:?}");

    assert_eq!(common::take_errors(), vec![]);
}
