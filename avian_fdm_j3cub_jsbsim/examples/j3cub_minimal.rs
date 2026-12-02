//! Minimal J-3 Cub simulation — headless, 60 seconds, prints flight state.
//!
//! Demonstrates the full FDM pipeline with the J-3 Cub zone set from Blender
//! (embedded glTF) and the coefficients derived from the JSBSim J3Cub model.
//!
//! **Run with:**
//! ```sh
//! cargo run -p avian_fdm_j3cub_jsbsim --example j3cub_minimal
//! ```
//!
//! Expected output: the aircraft holds ~27 m/s cruise speed as throttle ramps
//! from 50% to 75%, enters a phugoid oscillation (the natural long-period pitch
//! mode), and gradually converges on trim.

use avian3d::prelude::{LinearVelocity, PhysicsPlugins};
use avian_fdm::prelude::*;
use avian_fdm_j3cub_jsbsim::presets::j3cub;
use avian_fdm_j3cub_jsbsim::presets::j3cub_scene::{J3CubPlugin, J3CubReady};
use bevy::ecs::message::MessageWriter;
use bevy::prelude::*;

/// Elapsed time when the aircraft was ready. The flight starts at this time.
#[derive(Resource)]
struct StartTime(f64);

fn main() {
    App::new()
        // Headless: MinimalPlugins supplies the time, task-pool, and schedule loop.
        // TransformPlugin is needed for GlobalTransform propagation on zone children.
        // J3CubPlugin adds the plugins that load the embedded glTF zone set.
        .add_plugins(MinimalPlugins)
        .add_plugins(bevy::transform::TransformPlugin)
        .add_plugins(PhysicsPlugins::default())
        .add_plugins(AircraftFdmPlugin::default())
        .add_plugins(J3CubPlugin)
        .add_systems(Startup, spawn_aircraft)
        .add_observer(start_flight)
        .add_systems(
            Update,
            (ramp_throttle, print_state, check_done).run_if(resource_exists::<StartTime>),
        )
        .run();
}

fn spawn_aircraft(mut commands: Commands, asset_server: Res<AssetServer>) {
    // Quat::from_rotation_x(FRAC_PI_2) aligns the FDM body frame with Bevy's world frame:
    //   body X (forward) → world +X   (matches initial velocity)
    //   body Y (right)   → world +Z
    //   body Z (down)    → world −Y   (gravity direction)
    // Without this rotation, body Z = world +Z and lift forces are horizontal.
    let level = Quat::from_rotation_x(std::f32::consts::FRAC_PI_2);
    j3cub::spawn(
        &mut commands,
        &asset_server,
        Transform::from_xyz(0.0, 300.0, 0.0).with_rotation(level),
    );
}

/// The zone set has loaded: start the flight at cruise airspeed.
fn start_flight(ready: On<J3CubReady>, mut commands: Commands, time: Res<Time>) {
    commands
        .entity(ready.entity)
        .insert(LinearVelocity(Vec3::new(27.0, 0.0, 0.0)));
    commands.insert_resource(StartTime(time.elapsed_secs_f64()));
}

/// Linearly ramp throttle from 50% → 75% over the first 12.5 seconds.
/// Starting at 50% avoids the zoom-climb that occurs at zero throttle.
fn ramp_throttle(
    mut query: Query<&mut ControlInputs, With<AircraftGeometry>>,
    time: Res<Time>,
    start: Res<StartTime>,
) {
    let t = time.elapsed_secs_f64() - start.0;
    let throttle = (0.5 + t / 50.0).min(0.75) as f32;
    for mut ctrl in &mut query {
        ctrl.throttle = throttle;
    }
}

/// Print a one-line flight summary every 0.5 s of simulation time.
fn print_state(
    query: Query<&FlightState, With<AircraftGeometry>>,
    time: Res<Time>,
    start: Res<StartTime>,
    mut last_print: Local<f64>,
) {
    let t = time.elapsed_secs_f64() - start.0;
    if t - *last_print < 0.5 {
        return;
    }
    *last_print = t;

    for state in &query {
        println!(
            "t={t:5.1}s  alt={alt:6.1}m  TAS={tas:5.1}m/s  AoA={aoa:+5.2}deg  q={q:.0}Pa",
            alt = state.altitude_m,
            tas = state.airspeed_ms,
            aoa = state.alpha_rad.to_degrees(),
            q = state.dynamic_pressure_pa,
        );
    }
}

/// Exit cleanly after 60 seconds of simulation time.
fn check_done(time: Res<Time>, start: Res<StartTime>, mut exit: MessageWriter<AppExit>) {
    if time.elapsed_secs_f64() - start.0 >= 60.0 {
        println!("\nSimulation complete after 60 s.");
        exit.write(AppExit::Success);
    }
}
