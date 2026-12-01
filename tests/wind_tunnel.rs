//! Integration tests of `avian_fdm::wind_tunnel`.
//!
//! The test aircraft has two zones at the root origin, which is also its center
//! of mass. Each zone has the wing area and the chord of the aircraft. Thus,
//! the moment arms are zero, and the measured coefficients of the aircraft
//! equal the table values of the zones. This makes exact checks possible:
//!
//! - `WING`: linear CL and CY, constant CD, CM, Croll, and Cn.
//! - `ELEVATOR`: constant CL at full elevator input, zero at neutral.
//!
//! The aircraft has no `InducedDrag` and no engine.

use std::time::Duration;

use avian3d::prelude::*;
use avian_fdm::components::*;
use avian_fdm::plugin::AircraftFdmPlugin;
use avian_fdm::wind_tunnel::{self, AircraftCoefficients, FlowCondition};
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;

// ---------------------------------------------------------------------------
// Test aircraft
// ---------------------------------------------------------------------------

const WING_AREA: f32 = 10.0; // m²
const WING_SPAN: f32 = 10.0; // m
const CHORD: f32 = 1.0; // m

const CL_ALPHA: f32 = 5.0; // per rad
const CD: f32 = 0.02;
const CY_BETA: f32 = -1.5; // per rad: positive sideslip pushes the aircraft left
const CM: f32 = -0.05;
const CROLL: f32 = 0.01;
const CN: f32 = 0.02;
const CL_ELEVATOR: f32 = 0.3; // at full elevator input

const SPEED: f32 = 30.0; // m/s
const ALTITUDE: f32 = 500.0; // m

/// A linear table through zero with `slope` per radian, for |angle| ≤ 0.5 rad.
fn linear(slope: f32) -> AeroCoeff {
    AeroCoeff::Table1D {
        breakpoints: vec![-0.5, 0.0, 0.5],
        values: vec![-0.5 * slope, 0.0, 0.5 * slope],
    }
}

/// Spawns the test aircraft level at `ALTITUDE`: body +X along world +X, body
/// +Z (down) along world −Y.
fn spawn_aircraft(mut commands: Commands) {
    let root = commands
        .spawn(AircraftCoreBundle {
            geometry: AircraftGeometry {
                wing_area_m2: WING_AREA,
                wing_span_m: WING_SPAN,
                chord_m: CHORD,
            },
            transform: Transform::from_xyz(0.0, ALTITUDE, 0.0)
                .with_rotation(Quat::from_rotation_x(std::f32::consts::FRAC_PI_2)),
            ..Default::default()
        })
        .id();
    commands.entity(root).with_children(|parent| {
        parent.spawn((
            AeroZoneBundle {
                zone: AeroZone {
                    cl: linear(CL_ALPHA),
                    cd: AeroCoeff::Scalar(CD),
                    cy: linear(CY_BETA),
                    cm: AeroCoeff::Scalar(CM),
                    croll: AeroCoeff::Scalar(CROLL),
                    cn: AeroCoeff::Scalar(CN),
                    area_m2: WING_AREA,
                    chord_m: CHORD,
                    ..Default::default()
                },
                collider: Collider::cuboid(1.0, 10.0, 0.2),
                ..Default::default()
            },
            Mass(200.0),
            Name::new("WING"),
        ));
        parent.spawn((
            AeroZoneBundle {
                zone: AeroZone {
                    cl: AeroCoeff::Scalar(CL_ELEVATOR),
                    cd: AeroCoeff::Scalar(0.0),
                    control_role: Some(ControlSurfaceRole::Elevator),
                    area_m2: WING_AREA,
                    chord_m: CHORD,
                    ..Default::default()
                },
                collider: Collider::cuboid(0.5, 2.0, 0.1),
                ..Default::default()
            },
            Mass(50.0),
            Name::new("ELEVATOR"),
        ));
    });
}

/// Physics steps since the start of the app.
#[derive(Resource, Default)]
struct PhysicsSteps(u32);

fn count_physics_steps(mut steps: ResMut<PhysicsSteps>) {
    steps.0 += 1;
}

/// A headless app with the test aircraft and `Gravity::ZERO`. Each frame
/// advances the time by `frame_dt`. Returns the app and the aircraft root.
fn tunnel(frame_dt: Duration) -> (App, Entity) {
    let mut app = App::new();
    app.add_plugins((
        MinimalPlugins,
        TransformPlugin,
        bevy::asset::AssetPlugin::default(),
        PhysicsPlugins::default(),
        AircraftFdmPlugin::default(),
    ))
    .insert_resource(TimeUpdateStrategy::ManualDuration(frame_dt))
    .insert_resource(Gravity::ZERO)
    .init_resource::<PhysicsSteps>()
    .add_systems(
        PhysicsSchedule,
        count_physics_steps.in_set(PhysicsStepSystems::First),
    )
    .add_systems(Startup, spawn_aircraft);
    app.finish();
    // Let Avian calculate the mass properties.
    for _ in 0..3 {
        app.update();
    }
    let world = app.world_mut();
    let root = world
        .query_filtered::<Entity, With<AircraftGeometry>>()
        .single(world)
        .expect("one aircraft");
    (app, root)
}

fn one_step_per_frame() -> (App, Entity) {
    tunnel(Duration::from_secs_f64(1.0 / 64.0))
}

fn flow(alpha_deg: f32, beta_deg: f32) -> FlowCondition {
    FlowCondition {
        airspeed_m_s: SPEED,
        alpha_rad: alpha_deg.to_radians(),
        beta_rad: beta_deg.to_radians(),
        ..Default::default()
    }
}

fn assert_close(name: &str, value: f32, expected: f32, tolerance: f32) {
    assert!(
        (value - expected).abs() <= tolerance,
        "{name}: {value} (expected {expected} ± {tolerance})"
    );
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

/// The coefficients are the force and torque divided by qbar and the
/// `AircraftGeometry` reference values. The angles and qbar are the commanded
/// flow. The pitching moment of the test aircraft is large for its inertia,
/// so the aircraft turns during the physics step. `measure` must convert the
/// force with the attitude that the FDM used, or the lift tilts into `cd`.
#[test]
fn normalizes_with_qbar_and_the_reference_geometry() {
    let (mut app, root) = one_step_per_frame();
    let alpha_deg = 4.0;
    let c = wind_tunnel::measure(&mut app, root, &flow(alpha_deg, 0.0));

    let rho = app
        .world()
        .get::<AtmosphereState>(root)
        .expect("AtmosphereState")
        .density_kgm3;
    let alpha = alpha_deg.to_radians();
    assert_close("alpha", c.alpha_rad, alpha, 1e-5);
    assert_close("beta", c.beta_rad, 0.0, 1e-5);
    assert_close(
        "qbar",
        c.dynamic_pressure_pa,
        0.5 * rho * SPEED * SPEED,
        0.1,
    );
    assert_close("cl", c.cl, CL_ALPHA * alpha, 1e-4);
    assert_close("cd", c.cd, CD, 1e-4);
    assert_close("cy", c.cy, 0.0, 1e-4);
    assert_close("croll", c.croll, CROLL, 1e-4);
    assert_close("cm", c.cm, CM, 1e-4);
    assert_close("cn", c.cn, CN, 1e-4);
}

/// Positive sideslip (wind from the right) gives the sign of `cy` that the
/// zone table gives: a positive `cy` is a force to the right. `cy` is in body
/// axes, so it also contains the side component of the drag, which acts along
/// the velocity: `cy = CY_BETA * beta - CD * sin(beta)`.
#[test]
fn side_force_follows_the_body_axes() {
    let (mut app, root) = one_step_per_frame();
    let beta_deg = 3.0;
    let c = wind_tunnel::measure(&mut app, root, &flow(0.0, beta_deg));

    let beta = beta_deg.to_radians();
    assert_close("beta", c.beta_rad, beta, 1e-5);
    assert_close("cy", c.cy, CY_BETA * beta - CD * beta.sin(), 1e-4);
    assert!(
        c.cy < 0.0,
        "the wind from the right pushes the aircraft left"
    );
}

/// `measure` applies the control inputs of the flow condition.
#[test]
fn applies_the_control_inputs() {
    let (mut app, root) = one_step_per_frame();
    let neutral = wind_tunnel::measure(&mut app, root, &flow(2.0, 0.0));
    let full = wind_tunnel::measure(
        &mut app,
        root,
        &FlowCondition {
            controls: ControlInputs {
                elevator: 1.0,
                ..Default::default()
            },
            ..flow(2.0, 0.0)
        },
    );
    assert_close("delta cl", full.cl - neutral.cl, CL_ELEVATOR, 1e-4);
}

/// With two fixed physics steps in each frame, each step still starts from
/// the commanded flow. Thus, the measured angle is the commanded angle, and
/// repeated measurements are equal. A flow that is set once per frame fails
/// this test: the second step starts after the force and the torque of the
/// first step.
#[test]
fn holds_the_flow_in_each_physics_step() {
    let fixed_dt = Time::<Fixed>::default().timestep();
    let (mut app, root) = tunnel(2 * fixed_dt);

    let before = app.world().resource::<PhysicsSteps>().0;
    app.update();
    let steps = app.world().resource::<PhysicsSteps>().0 - before;
    assert_eq!(steps, 2, "the test needs two physics steps in each frame");

    let alpha = 4.0_f32.to_radians();
    let results: Vec<AircraftCoefficients> = (0..3)
        .map(|_| wind_tunnel::measure(&mut app, root, &flow(4.0, 0.0)))
        .collect();
    for c in &results {
        assert_close("alpha", c.alpha_rad, alpha, 1e-5);
        assert_close("cl", c.cl, results[0].cl, 1e-6);
        assert_close("cm", c.cm, results[0].cm, 1e-6);
    }
    assert_close("cl", results[0].cl, CL_ALPHA * alpha, 1e-4);
}

/// After `measure`, the aircraft flies free. While `measure` holds the flow,
/// the angular velocity is the commanded body rate (zero here). After it, the
/// pitching moment of the zones turns the aircraft.
#[test]
fn releases_the_aircraft_after_the_measurement() {
    let (mut app, root) = one_step_per_frame();
    wind_tunnel::measure(&mut app, root, &flow(0.0, 0.0));
    for _ in 0..10 {
        app.update();
    }
    let rate = app
        .world()
        .get::<AngularVelocity>(root)
        .expect("AngularVelocity")
        .length();
    assert!(rate > 0.1, "the aircraft does not turn: {rate} rad/s");
}
