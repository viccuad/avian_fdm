//! J-3 Cub fleet: headless performance baseline.
//!
//! Spawns a fleet of glTF J3Cubs, measures 10 s of physics time, and
//! prints the time of each FDM system and each Avian stage. Each frame has
//! exactly one physics step at the default `Time<Fixed>` tick (64 Hz). Each
//! aircraft gets its own altitude, airspeed, attitude, throttle, and control
//! inputs, so that the FDM does not calculate the same numbers for each
//! aircraft.
//!
//! **Run with:**
//! ```sh
//! cargo run --release -p avian_fdm_j3cub_jsbsim --example j3cub_fleet -- [FLEET_SIZE] [SETUP]
//! ```
//!
//! The default fleet size is 300. Run it on an idle machine. The output is the
//! load time and a table of the timers, sorted by their median, the largest
//! first.
//!
//! `SETUP` selects the colliders of each aircraft:
//! - none: the collision hull collides. The zone colliders give only the mass
//!   (`ColliderDisabled`). This is the setup of `J3CubPlugin`.
//! - `--zone-colliders`: the zone colliders collide, and the example despawns
//!   the collision hull.
//! - `--zone-hitboxes`: the collision hull collides. The zone colliders are in
//!   a layer with no filters: they make no contact, but spatial queries find
//!   them.

use std::collections::BTreeSet;
use std::f32::consts::{FRAC_PI_2, TAU};
use std::process::ExitCode;
use std::time::{Duration, Instant};

use avian3d::collider_tree::ColliderTreeDiagnostics;
use avian3d::collision::CollisionDiagnostics;
use avian3d::diagnostics::{PhysicsTotalDiagnostics, PhysicsTotalDiagnosticsPlugin};
use avian3d::dynamics::solver::SolverDiagnostics;
use avian3d::prelude::{
    Collider, ColliderDisabled, CollisionLayers, LayerMask, LinearVelocity, Physics, PhysicsLayer,
    PhysicsPlugins, PhysicsTime, Position,
};
use avian_fdm::prelude::*;
use avian_fdm::sourced;
use avian_fdm_j3cub_jsbsim::presets::j3cub;
use avian_fdm_j3cub_jsbsim::presets::j3cub_scene::{
    J3CubCollisionHull, J3CubPlugin, J3CubReady, J3CubZoneCollider,
};
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;

const DEFAULT_FLEET_SIZE: usize = 300;
/// The aircraft spawn in a grid. The rows are along the flight direction
/// (world X), and the columns are across it (world Z).
const GRID_COLUMNS: usize = 20;
const ROW_SPACING_M: f32 = 200.0;
const COLUMN_SPACING_M: f32 = 100.0;

const LOAD_TIMEOUT: Duration = Duration::from_secs(300);
/// One second at 64 Hz. The first physics steps also compute the mass
/// properties and fill the collider tree.
const WARM_UP_FRAMES: usize = 64;
const MEASURED_FRAMES: usize = 640;

const ALTITUDE_M: (f32, f32) = (300.0, 1_500.0);
const AIRSPEED_MS: (f32, f32) = (22.0, 35.0);
const PITCH_DEG: (f32, f32) = (-5.0, 5.0);
const BANK_DEG: (f32, f32) = (-10.0, 10.0);
const THROTTLE: (f32, f32) = (0.4, 0.9);
const CONTROL_FREQUENCY_HZ: (f32, f32) = (0.1, 0.5);
const ELEVATOR_AMPLITUDE: f32 = 0.2;
const AILERON_AMPLITUDE: f32 = 0.3;
const RUDDER_AMPLITUDE: f32 = 0.3;

fn main() -> ExitCode {
    let options = match Options::parse(std::env::args().skip(1)) {
        Ok(options) => options,
        Err(message) => {
            eprintln!("{message}");
            eprintln!("Usage: j3cub_fleet [FLEET_SIZE] [--zone-colliders | --zone-hitboxes]");
            return ExitCode::FAILURE;
        }
    };
    match run(options) {
        Ok(()) => ExitCode::SUCCESS,
        Err(message) => {
            eprintln!("Error: {message}");
            ExitCode::FAILURE
        }
    }
}

#[derive(Clone, Copy, Debug, PartialEq)]
struct Options {
    fleet_size: usize,
    setup: ColliderSetup,
}

#[derive(Clone, Copy, Debug, PartialEq)]
enum ColliderSetup {
    Hull,
    ZoneColliders,
    ZoneHitboxes,
}

impl ColliderSetup {
    fn description(self) -> &'static str {
        match self {
            Self::Hull => "collision hull, disabled zone colliders",
            Self::ZoneColliders => "enabled zone colliders, no collision hull (--zone-colliders)",
            Self::ZoneHitboxes => {
                "collision hull, zone colliders with no filters (--zone-hitboxes)"
            }
        }
    }
}

impl Options {
    fn parse(args: impl Iterator<Item = String>) -> Result<Self, String> {
        let mut fleet_size = None;
        let mut setup = None;
        for arg in args {
            let new_setup = match arg.as_str() {
                "--zone-colliders" => ColliderSetup::ZoneColliders,
                "--zone-hitboxes" => ColliderSetup::ZoneHitboxes,
                _ => match (arg.parse::<usize>(), fleet_size) {
                    (Ok(n), None) if n > 0 => {
                        fleet_size = Some(n);
                        continue;
                    }
                    (Ok(_), None) => {
                        return Err(format!("The fleet size must be more than 0: {arg}"));
                    }
                    _ => return Err(format!("Unknown argument: {arg}")),
                },
            };
            if setup.replace(new_setup).is_some() {
                return Err("Use --zone-colliders or --zone-hitboxes, not both".to_string());
            }
        }
        Ok(Self {
            fleet_size: fleet_size.unwrap_or(DEFAULT_FLEET_SIZE),
            setup: setup.unwrap_or(ColliderSetup::Hull),
        })
    }
}

#[derive(PhysicsLayer, Clone, Copy, Debug, Default)]
enum GameLayer {
    #[default]
    Default,
    ZoneHitbox,
}

/// Changes the colliders of all aircraft from the setup of `J3CubPlugin` to
/// `setup`. The collision hull has `Mass(0.0)`, and a disabled zone collider
/// still gives its mass. Thus, the mass properties do not change.
fn apply_collider_setup(
    In(setup): In<ColliderSetup>,
    mut commands: Commands,
    zone_colliders: Query<Entity, J3CubZoneCollider>,
    hulls: Query<Entity, With<J3CubCollisionHull>>,
) {
    if setup == ColliderSetup::Hull {
        return;
    }
    for entity in &zone_colliders {
        let mut zone = commands.entity(entity);
        zone.remove::<ColliderDisabled>();
        if setup == ColliderSetup::ZoneHitboxes {
            zone.insert(CollisionLayers::new(GameLayer::ZoneHitbox, LayerMask::NONE));
        }
    }
    if setup == ColliderSetup::ZoneColliders {
        for hull in &hulls {
            commands.entity(hull).despawn();
        }
    }
}

fn run(Options { fleet_size, setup }: Options) -> Result<(), String> {
    let mut app = App::new();
    let timestep = Time::<Fixed>::default().timestep();
    app.add_plugins((
        MinimalPlugins,
        TransformPlugin,
        PhysicsPlugins::default(),
        PhysicsTotalDiagnosticsPlugin,
        AircraftFdmPlugin::default(),
        J3CubPlugin,
    ))
    .insert_resource(TimeUpdateStrategy::ManualDuration(timestep))
    .insert_resource(ReadyAircraft::new(fleet_size))
    .add_observer(start_flight)
    .add_systems(FixedUpdate, move_controls);
    app.finish();
    app.cleanup();

    // The physics runs only after all aircraft are ready. Thus, the aircraft
    // that load first do not fly while the others load.
    app.world_mut().resource_mut::<Time<Physics>>().pause();
    let asset_server = app.world().resource::<AssetServer>().clone();
    for index in 0..fleet_size {
        j3cub::spawn(
            &mut app.world_mut().commands(),
            &asset_server,
            spawn_transform(index, &variation(index)),
        );
    }
    app.world_mut().flush();

    let load_start = Instant::now();
    loop {
        let ready = app.world().resource::<ReadyAircraft>();
        if !ready.invalid.is_empty() {
            return Err(format!(
                "Aircraft with a duplicate grid index or an index outside the fleet: {:?}",
                ready.invalid
            ));
        }
        if ready.indices.len() == fleet_size {
            break;
        }
        if load_start.elapsed() > LOAD_TIMEOUT {
            return Err(format!(
                "{} of {fleet_size} aircraft were ready after {LOAD_TIMEOUT:?}",
                ready.indices.len()
            ));
        }
        app.update();
    }
    let load_time = load_start.elapsed();

    app.world_mut()
        .run_system_cached_with(apply_collider_setup, setup)
        .map_err(|error| error.to_string())?;
    app.world_mut().resource_mut::<Time<Physics>>().unpause();
    for _ in 0..WARM_UP_FRAMES {
        app.update();
    }

    let mut timers = Timers::default();
    let mut step_number = app
        .world()
        .resource::<PhysicsTotalDiagnostics>()
        .step_number;
    let mut max_contacts = 0;
    let mut aero_zone_counts = Vec::with_capacity(MEASURED_FRAMES);
    for frame in 0..MEASURED_FRAMES {
        let start = Instant::now();
        app.update();
        let frame_time = start.elapsed();

        let world = app.world();
        let total = world.resource::<PhysicsTotalDiagnostics>();
        if total.step_number != step_number + 1 {
            return Err(format!(
                "Frame {frame} had {} physics steps, not 1",
                total.step_number.wrapping_sub(step_number)
            ));
        }
        step_number = total.step_number;
        let collision = world.resource::<CollisionDiagnostics>();
        max_contacts = max_contacts.max(collision.contact_count);
        aero_zone_counts.push(world.resource::<FdmDiagnostics>().aero_zone_count);
        timers.record(world, frame_time);
    }

    let mut positions = app
        .world_mut()
        .query_filtered::<&Position, With<AircraftGeometry>>();
    let not_finite = positions
        .iter(app.world())
        .filter(|position| !position.0.is_finite())
        .count();

    let mut enabled = app
        .world_mut()
        .query_filtered::<(), (With<Collider>, Without<ColliderDisabled>)>();
    let enabled_colliders = enabled.iter(app.world()).count();

    aero_zone_counts.sort_unstable();
    let fdm_median_us = timers.median_ms(FDM_ALL) * 1000.0;
    println!("Fleet size:        {fleet_size} aircraft");
    println!("Collider setup:    {}", setup.description());
    println!("Enabled colliders: {enabled_colliders}");
    println!("Load time:         {:.2} s", load_time.as_secs_f64());
    println!("Measured frames:   {MEASURED_FRAMES} (after {WARM_UP_FRAMES} warm-up frames)");
    println!(
        "Physics tick:      {:.3} ms, 1 step in each frame",
        timestep.as_secs_f64() * 1000.0
    );
    println!(
        "AeroZone forces:   {} (median for each step)",
        aero_zone_counts[aero_zone_counts.len() / 2]
    );
    println!("Contacts:          {max_contacts} (maximum)");
    println!(
        "FDM per aircraft:  {:.2} us (median FDM time / fleet size)",
        fdm_median_us / fleet_size as f64
    );
    println!();
    timers.print();

    if not_finite > 0 {
        return Err(format!(
            "{not_finite} aircraft have a position that is not finite"
        ));
    }
    if max_contacts > 0 {
        return Err(format!(
            "The aircraft touched each other ({max_contacts} contacts). Increase the grid spacing."
        ));
    }
    Ok(())
}

// -- Variation ----------------------------------------------------------------

/// The flight values of one aircraft. [`variation`] makes them from the index
/// of the aircraft.
#[derive(Component, Clone, Copy, Debug, PartialEq)]
struct Variation {
    altitude_m: f32,
    airspeed_ms: f32,
    pitch_rad: f32,
    bank_rad: f32,
    throttle: f32,
    elevator: Wave,
    aileron: Wave,
    rudder: Wave,
}

/// A control input: `amplitude * sin(2 * pi * frequency_hz * t + phase_rad)`.
#[derive(Clone, Copy, Debug, PartialEq)]
struct Wave {
    amplitude: f32,
    frequency_hz: f32,
    phase_rad: f32,
}

impl Wave {
    fn at(self, t_s: f32) -> f32 {
        self.amplitude * (TAU * self.frequency_hz * t_s + self.phase_rad).sin()
    }
}

/// The same index always gives the same values, so each run flies the same
/// fleet.
fn variation(index: usize) -> Variation {
    let mut rng = SplitMix64(index as u64);
    let mut wave = |amplitude| Wave {
        amplitude,
        frequency_hz: rng.between(CONTROL_FREQUENCY_HZ),
        phase_rad: rng.between((0.0, TAU)),
    };
    let elevator = wave(ELEVATOR_AMPLITUDE);
    let aileron = wave(AILERON_AMPLITUDE);
    let rudder = wave(RUDDER_AMPLITUDE);
    Variation {
        altitude_m: rng.between(ALTITUDE_M),
        airspeed_ms: rng.between(AIRSPEED_MS),
        pitch_rad: rng.between(PITCH_DEG).to_radians(),
        bank_rad: rng.between(BANK_DEG).to_radians(),
        throttle: rng.between(THROTTLE),
        elevator,
        aileron,
        rudder,
    }
}

/// SplitMix64, a small integer hash with a good spread.
struct SplitMix64(u64);

impl SplitMix64 {
    const GAMMA: u64 = sourced!(
        0x9E37_79B9_7F4A_7C15,
        "Steele, Lea, and Flood 2014, Fast splittable pseudorandom number generators: SplitMix64"
    );
    const MIX: (u64, u64) = sourced!(
        (0xBF58_476D_1CE4_E5B9, 0x94D0_49BB_1331_11EB),
        "Steele, Lea, and Flood 2014, Fast splittable pseudorandom number generators: SplitMix64"
    );

    fn next(&mut self) -> u64 {
        self.0 = self.0.wrapping_add(Self::GAMMA);
        let mut z = self.0;
        z = (z ^ (z >> 30)).wrapping_mul(Self::MIX.0);
        z = (z ^ (z >> 27)).wrapping_mul(Self::MIX.1);
        z ^ (z >> 31)
    }

    /// A value in `[low, high)`.
    fn between(&mut self, (low, high): (f32, f32)) -> f32 {
        // The 24 high bits fill the mantissa of an f32 in [0, 1).
        let unit = (self.next() >> 40) as f32 / (1u32 << 24) as f32;
        low + (high - low) * unit
    }
}

// -- Spawn and flight ---------------------------------------------------------

/// The spawn pose of aircraft `index`: its grid cell, its altitude, and its
/// attitude. All aircraft fly toward world +X.
fn spawn_transform(index: usize, variation: &Variation) -> Transform {
    let row = (index / GRID_COLUMNS) as f32;
    let column = (index % GRID_COLUMNS) as f32;
    // Quat::from_rotation_x(FRAC_PI_2) aligns the FDM body frame (X forward,
    // Z down) with the world (X forward, Y up). Pitch is about body Y, bank
    // about body X.
    let attitude = Quat::from_rotation_x(FRAC_PI_2)
        * Quat::from_rotation_y(variation.pitch_rad)
        * Quat::from_rotation_x(variation.bank_rad);
    Transform::from_xyz(
        row * ROW_SPACING_M,
        variation.altitude_m,
        column * COLUMN_SPACING_M,
    )
    .with_rotation(attitude)
}

/// The index of the aircraft at the grid cell of `translation`. `J3CubReady`
/// gives a new entity, so the example finds the index from the spawn
/// position. The physics is paused until all aircraft are ready, so the
/// position does not change.
fn grid_index(translation: Vec3) -> usize {
    let row = (translation.x / ROW_SPACING_M).round() as usize;
    let column = (translation.z / COLUMN_SPACING_M).round() as usize;
    row * GRID_COLUMNS + column
}

/// The grid indices of the aircraft that are ready. `invalid` has each index
/// that is a duplicate or that is not below `fleet_size`.
#[derive(Resource)]
struct ReadyAircraft {
    fleet_size: usize,
    indices: BTreeSet<usize>,
    invalid: Vec<usize>,
}

impl ReadyAircraft {
    fn new(fleet_size: usize) -> Self {
        Self {
            fleet_size,
            indices: BTreeSet::new(),
            invalid: Vec::new(),
        }
    }

    /// Records `index`. Returns `false` if the index is invalid.
    fn add(&mut self, index: usize) -> bool {
        let valid = index < self.fleet_size && self.indices.insert(index);
        if !valid {
            self.invalid.push(index);
        }
        valid
    }
}

fn start_flight(
    ready: On<J3CubReady>,
    mut commands: Commands,
    transforms: Query<&Transform>,
    mut aircraft: ResMut<ReadyAircraft>,
) {
    let Ok(transform) = transforms.get(ready.entity) else {
        return;
    };
    let index = grid_index(transform.translation);
    if !aircraft.add(index) {
        return;
    }
    let variation = variation(index);
    let velocity = transform.rotation * Vec3::X * variation.airspeed_ms;
    commands
        .entity(ready.entity)
        .insert((variation, LinearVelocity(velocity)));
}

/// `Time<Physics>` does not run while the aircraft load, so t = 0 is the first
/// physics step in each run.
fn move_controls(mut aircraft: Query<(&Variation, &mut ControlInputs)>, time: Res<Time<Physics>>) {
    let t_s = time.elapsed_secs();
    for (variation, mut controls) in &mut aircraft {
        controls.throttle = variation.throttle;
        controls.elevator = variation.elevator.at(t_s);
        controls.aileron = variation.aileron.at(t_s);
        controls.rudder = variation.rudder.at(t_s);
    }
}

// -- Measurement --------------------------------------------------------------

const FRAME: &str = "frame";
const PHYSICS_STEP: &str = "physics step (all)";
const FDM_ALL: &str = "fdm (all)";
const AVIAN_OTHER: &str = "avian: other";
const OUTSIDE_PHYSICS: &str = "outside physics";

/// The samples of each timer, in milliseconds, one for each measured frame.
#[derive(Default)]
struct Timers(Vec<(&'static str, Vec<f64>)>);

impl Timers {
    fn record(&mut self, world: &World, frame_time: Duration) {
        let step = world.resource::<PhysicsTotalDiagnostics>().step_time;
        let fdm = world.resource::<FdmDiagnostics>();
        let collision = world.resource::<CollisionDiagnostics>();
        let tree = world.resource::<ColliderTreeDiagnostics>();
        let solver = world.resource::<SolverDiagnostics>();

        let fdm_timers = [
            ("fdm: gravity", fdm.gravity),
            ("fdm: atmosphere", fdm.atmosphere),
            ("fdm: flight_state", fdm.flight_state),
            ("fdm: engine_forces", fdm.engine_forces),
            ("fdm: aero_forces", fdm.aero_forces),
        ];
        let avian_timers = [
            ("avian: broad_phase", collision.broad_phase),
            ("avian: narrow_phase", collision.narrow_phase),
            ("avian: collider_tree update", tree.update),
            ("avian: collider_tree optimize", tree.optimize),
            (
                "avian: solver prepare_constraints",
                solver.prepare_constraints,
            ),
            (
                "avian: solver update_velocity_increments",
                solver.update_velocity_increments,
            ),
            (
                "avian: solver integrate_velocities",
                solver.integrate_velocities,
            ),
            ("avian: solver warm_start", solver.warm_start),
            ("avian: solver solve_constraints", solver.solve_constraints),
            (
                "avian: solver integrate_positions",
                solver.integrate_positions,
            ),
            ("avian: solver relax_velocities", solver.relax_velocities),
            ("avian: solver apply_restitution", solver.apply_restitution),
            ("avian: solver finalize", solver.finalize),
            ("avian: solver store_impulses", solver.store_impulses),
            ("avian: solver swept_ccd", solver.swept_ccd),
        ];
        let fdm_all = fdm.total();
        let measured: Duration = avian_timers.iter().map(|(_, time)| *time).sum();
        let ms = |time: Duration| time.as_secs_f64() * 1000.0;

        let mut samples = vec![
            (FRAME, ms(frame_time)),
            (PHYSICS_STEP, ms(step)),
            (FDM_ALL, ms(fdm_all)),
            // The Avian timers can overlap, so this value can be negative.
            (AVIAN_OTHER, ms(step) - ms(fdm_all) - ms(measured)),
            (OUTSIDE_PHYSICS, ms(frame_time) - ms(step)),
        ];
        samples.extend(fdm_timers.iter().map(|(name, time)| (*name, ms(*time))));
        samples.extend(avian_timers.iter().map(|(name, time)| (*name, ms(*time))));

        if self.0.is_empty() {
            self.0 = samples
                .iter()
                .map(|(name, _)| (*name, Vec::new()))
                .collect();
        }
        for ((row, values), (name, sample)) in self.0.iter_mut().zip(samples) {
            debug_assert_eq!(*row, name);
            values.push(sample);
        }
    }

    fn median_ms(&mut self, name: &str) -> f64 {
        self.0
            .iter_mut()
            .find(|(row, _)| *row == name)
            .map_or(0.0, |(_, values)| Summary::of(values).p50)
    }

    /// Prints the hot-spot table, sorted by the median, the largest first.
    fn print(&mut self) {
        let frame_ms = self.median_ms(FRAME);
        let mut rows: Vec<_> = self
            .0
            .iter_mut()
            .map(|(name, values)| (*name, Summary::of(values)))
            .collect();
        rows.sort_by(|a, b| b.1.p50.total_cmp(&a.1.p50));

        let width = rows.iter().map(|(name, _)| name.len()).max().unwrap_or(0);
        println!(
            "{:width$}  {:>9}  {:>9}  {:>9}  {:>7}",
            "timer", "p50 (ms)", "p95 (ms)", "max (ms)", "share"
        );
        for (name, summary) in rows {
            println!(
                "{name:width$}  {:9.3}  {:9.3}  {:9.3}  {:6.1}%",
                summary.p50,
                summary.p95,
                summary.max,
                100.0 * summary.p50 / frame_ms
            );
        }
        println!();
        println!("share: the median of the timer / the median frame time.");
        println!("The rows with \"(all)\" are sums of other rows.");
    }
}

struct Summary {
    p50: f64,
    p95: f64,
    max: f64,
}

impl Summary {
    /// Sorts `values` and returns the nearest-rank percentiles.
    fn of(values: &mut [f64]) -> Self {
        values.sort_by(f64::total_cmp);
        Self {
            p50: percentile(values, 50.0),
            p95: percentile(values, 95.0),
            max: values.last().copied().unwrap_or(0.0),
        }
    }
}

/// The nearest-rank percentile `p` (0 to 100) of the sorted `values`.
fn percentile(sorted: &[f64], p: f64) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    let rank = (p / 100.0 * sorted.len() as f64).ceil() as usize;
    sorted[rank.clamp(1, sorted.len()) - 1]
}

#[cfg(test)]
mod tests {
    use super::*;

    const INDICES: usize = 1_000;

    fn within(value: f32, (low, high): (f32, f32)) -> bool {
        (low..high).contains(&value)
    }

    #[test]
    fn variation_is_deterministic() {
        for index in 0..INDICES {
            assert_eq!(variation(index), variation(index));
        }
        assert_ne!(variation(0), variation(1));
    }

    #[test]
    fn variation_is_in_range() {
        for index in 0..INDICES {
            let v = variation(index);
            assert!(within(v.altitude_m, ALTITUDE_M), "{v:?}");
            assert!(within(v.airspeed_ms, AIRSPEED_MS), "{v:?}");
            assert!(within(v.pitch_rad.to_degrees(), PITCH_DEG), "{v:?}");
            assert!(within(v.bank_rad.to_degrees(), BANK_DEG), "{v:?}");
            assert!(within(v.throttle, THROTTLE), "{v:?}");
            for (wave, amplitude) in [
                (v.elevator, ELEVATOR_AMPLITUDE),
                (v.aileron, AILERON_AMPLITUDE),
                (v.rudder, RUDDER_AMPLITUDE),
            ] {
                assert_eq!(wave.amplitude, amplitude);
                assert!(within(wave.frequency_hz, CONTROL_FREQUENCY_HZ), "{v:?}");
                assert!(within(wave.phase_rad, (0.0, TAU)), "{v:?}");
            }
        }
    }

    #[test]
    fn grid_index_finds_the_spawn_cell() {
        for index in 0..INDICES {
            let translation = spawn_transform(index, &variation(index)).translation;
            assert_eq!(grid_index(translation), index);
        }
    }

    #[test]
    fn percentile_uses_the_nearest_rank() {
        let values: Vec<f64> = (1..=20).map(f64::from).collect();
        assert_eq!(percentile(&values, 50.0), 10.0);
        assert_eq!(percentile(&values, 95.0), 19.0);
        assert_eq!(percentile(&values, 100.0), 20.0);
        assert_eq!(percentile(&[], 50.0), 0.0);
    }

    #[test]
    fn ready_aircraft_rejects_duplicate_and_outside_indices() {
        let mut ready = ReadyAircraft::new(3);
        assert!(ready.add(0));
        assert!(ready.add(2));
        assert!(!ready.add(0));
        assert!(!ready.add(3));
        assert_eq!(ready.indices, BTreeSet::from([0, 2]));
        assert_eq!(ready.invalid, [0, 3]);
    }

    fn parse(list: &[&str]) -> Result<Options, String> {
        Options::parse(list.iter().map(|arg| arg.to_string()))
    }

    #[test]
    fn options_have_defaults() {
        let defaults = Options {
            fleet_size: DEFAULT_FLEET_SIZE,
            setup: ColliderSetup::Hull,
        };
        assert_eq!(parse(&[]), Ok(defaults));
    }

    #[test]
    fn options_read_the_fleet_size_and_the_setup() {
        let options = |fleet_size, setup| Ok(Options { fleet_size, setup });
        assert_eq!(parse(&["12"]), options(12, ColliderSetup::Hull));
        assert_eq!(
            parse(&["12", "--zone-colliders"]),
            options(12, ColliderSetup::ZoneColliders)
        );
        assert_eq!(
            parse(&["--zone-hitboxes", "12"]),
            options(12, ColliderSetup::ZoneHitboxes)
        );
    }

    #[test]
    fn options_reject_bad_arguments() {
        assert!(parse(&["0"]).is_err());
        assert!(parse(&["12", "13"]).is_err());
        assert!(parse(&["x"]).is_err());
        assert!(parse(&["--zone-colliders", "--zone-hitboxes"]).is_err());
    }
}
