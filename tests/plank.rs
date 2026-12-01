//! Plank validation aircraft.
//!
//! A synthetic aircraft with rectangular surfaces and symmetric thin-airfoil
//! coefficients. Every stability derivative has an exact closed-form answer,
//! so any discrepancy between the simulation and the analytical value is a
//! bug in avian_fdm, not a data problem.
//!
//! Development aided by LLM.
//!
//! Geometry (all rectangular, no sweep/taper/twist):
//!   Wing:   b=10m, c=1.5m, S=15m^2, AR=6.667
//!   H-stab: bt=3m, ct=1.0m, St=3m^2, ARt=3.0, arm lt=4.0m
//!   V-stab: bv=1.5m, cv=1.0m, Sv=1.5m^2, ARv=1.5, arm lv=4.0m
//!
//! All lift slopes use the Helmbold finite-wing correction:
//!   a = a0 * AR / (AR + 2), where a0 = 2*pi.

use avian3d::prelude::*;
use avian_fdm::components::*;
use avian_fdm::plugin::AircraftFdmPlugin;
use avian_fdm::wind_tunnel::{self, FlowCondition};
use bevy::prelude::*;

use bevy::time::TimeUpdateStrategy;
use std::time::Duration;

// ---------------------------------------------------------------------------
// Geometry constants
// ---------------------------------------------------------------------------

const A0: f32 = 2.0 * std::f32::consts::PI; // 2D thin-airfoil lift slope

// Wing
const WING_SPAN: f32 = 10.0; // m
const WING_CHORD: f32 = 1.5; // m
const WING_AREA: f32 = WING_SPAN * WING_CHORD; // 15.0 m^2
const WING_AR: f32 = WING_SPAN / WING_CHORD; // 6.667
const WING_CL_ALPHA: f32 = A0 * WING_AR / (WING_AR + 2.0); // 4.833 /rad
const WING_CD0: f32 = 0.008;

// Horizontal stabilizer
const HSTAB_SPAN: f32 = 3.0;
const HSTAB_CHORD: f32 = 1.0;
const HSTAB_AREA: f32 = HSTAB_SPAN * HSTAB_CHORD; // 3.0 m^2
const HSTAB_AR: f32 = HSTAB_SPAN / HSTAB_CHORD; // 3.0
const HSTAB_CL_ALPHA: f32 = A0 * HSTAB_AR / (HSTAB_AR + 2.0); // 3.770 /rad
const HSTAB_ARM: f32 = 4.0; // m aft of wing AC

// Vertical stabilizer
const VSTAB_SPAN: f32 = 1.5;
const VSTAB_CHORD: f32 = 1.0;
const VSTAB_AREA: f32 = VSTAB_SPAN * VSTAB_CHORD; // 1.5 m^2
const VSTAB_AR: f32 = VSTAB_SPAN / VSTAB_CHORD; // 1.5
                                                // Fin lift slope (magnitude). CY_beta on the aircraft is NEGATIVE because
                                                // positive beta (wind from starboard) produces a port-ward side force.
const VSTAB_FIN_SLOPE: f32 = A0 * VSTAB_AR / (VSTAB_AR + 2.0); // 2.693 /rad
const VSTAB_ARM: f32 = 4.0;

// Derived non-dimensional parameters
//
// Tail volume ratio: VH = lt * St / (c * S)
const V_H: f32 = HSTAB_ARM * HSTAB_AREA / (WING_CHORD * WING_AREA);
// Vertical tail volume: VV = lv * Sv / (b * S)
const V_V: f32 = VSTAB_ARM * VSTAB_AREA / (WING_SPAN * WING_AREA);

// ---------------------------------------------------------------------------
// Analytical targets (Nelson 1998 formulas, no downwash)
// ---------------------------------------------------------------------------

// Total lift curve slope:
//   CL_alpha = aw + at * (St/S) = 4.833 + 3.770 * 0.2 = 5.587 /rad
const TARGET_CL_ALPHA: f32 = WING_CL_ALPHA + HSTAB_CL_ALPHA * (HSTAB_AREA / WING_AREA);

// Pitch stiffness (CG at wing AC, no wing pitching moment contribution):
//   Cm_alpha = -at * VH = -3.770 * 0.533 = -2.010 /rad
const TARGET_CM_ALPHA: f32 = -HSTAB_CL_ALPHA * V_H;

// Pitch damping:
//   Cm_q = -2 * at * VH * (lt/c) = -2 * 3.770 * 0.533 * 2.667 = -10.72 /rad
const TARGET_CM_Q: f32 = -2.0 * HSTAB_CL_ALPHA * V_H * (HSTAB_ARM / WING_CHORD);

// Roll damping (discrete: 2 zones at y = +/-WING_SPAN/4):
//   For n discrete zones, Cl_p = -CL_alpha * 2 * sum(S_i * y_i^2) / (S * b^2).
//   With 2 zones at y = +/-2.5, each S/2:
//   Cl_p = -aw * 2 * (2 * (S/2) * (b/4)^2) / (S * b^2) = -aw * 2 * y^2 / b^2 = -aw/8
const WING_ZONE_Y: f32 = WING_SPAN / 4.0; // 2.5 m, center of each half-wing
const TARGET_CL_P: f32 = -WING_CL_ALPHA * 2.0 * WING_ZONE_Y * WING_ZONE_Y / (WING_SPAN * WING_SPAN);

// Weathercock stability:
//   The vtail has CY_beta = -a_v (negative: positive beta -> port force).
//   The cross product at x = -l_v gives positive (restoring) yaw torque.
//   Cn_beta = a_v * VV = 2.693 * 0.04 = 0.1077 /rad
const TARGET_CN_BETA: f32 = VSTAB_FIN_SLOPE * V_V;

// Yaw damping:
//   Cn_r = -2 * a_v * VV * (lv/b) = -2 * 2.693 * 0.04 * 0.4 = -0.0862 /rad
const TARGET_CN_R: f32 = -2.0 * VSTAB_FIN_SLOPE * V_V * (VSTAB_ARM / WING_SPAN);

// ---------------------------------------------------------------------------
// AeroCoeff helpers (linear Table1D from slope)
// ---------------------------------------------------------------------------

/// Build a symmetric linear Table1D from a slope over +/-20 degrees.
fn linear_cl(slope: f32) -> AeroCoeff {
    let alpha_max: f32 = 20.0_f32.to_radians();
    AeroCoeff::Table1D {
        breakpoints: vec![-alpha_max, 0.0, alpha_max],
        values: vec![-alpha_max * slope, 0.0, alpha_max * slope],
    }
}

// ---------------------------------------------------------------------------
// Mass layout
// ---------------------------------------------------------------------------

// Target: CG at x = 0.0 (wing AC).
// We use fuselage + engine point-mass to balance.
//
// Body frame: +X forward, +Y starboard, +Z down.
//
// Fuselage box: 5.0 m long, 0.5 m wide, 0.5 m tall, centered at x = -1.5 m.
//   Avian cuboid(hx, hy, hz) uses half-extents -> cuboid(2.5, 0.25, 0.25).
//   Volume for mass: hx * hy * hz = 2.5 * 0.25 * 0.25 = 0.15625 m^3.
//
// Engine mass block: small cube at x = +2.0 m.
//   cuboid(0.25, 0.25, 0.25), volume = 0.015625 m^3.
//
// Wing colliders: thin boxes, density chosen for realistic wing mass.
// Tail colliders: thin boxes, low density.
//
// We want:
//   sum(m_i * x_i) = 0  =>  CG_x = 0
//   sum(m_i) ~ 400 kg
//
// Wing: 2 panels at x=0, mass negligible for CG but contributes to inertia.
//   Each: cuboid(0.75, 2.5, 0.05), density such that wing total ~ 30 kg.
//   Volume per panel = 0.75 * 2.5 * 0.05 = 0.09375 m^3
//   density = 15 / 0.09375 = 160 kg/m^3 per panel -> 30 kg wing total.
//   At x = 0.0, contributes nothing to CG_x.
//
// H-stab: cuboid(0.5, 1.5, 0.03), at x = -4.0.
//   Volume = 0.5 * 1.5 * 0.03 = 0.0225, density = 10/0.0225 = 444 -> ~10 kg at x=-4.
//
// V-stab: cuboid(0.5, 0.03, 0.75), at x = -4.0.
//   Volume = 0.5 * 0.03 * 0.75 = 0.01125, density = 5/0.01125 = 444 -> ~5 kg at x=-4.
//
// Tail mass: 15 kg at x = -4.0, moment = -60.
// Need engine moment to cancel: engine at x = +2.0 needs mass = 30 kg.
//   Volume = 0.015625, density = 30/0.015625 = 1920.
//
// Fuselage carries the rest: 400 - 30 - 15 - 30 = 325 kg.
//   At x = -1.5, moment = -487.5.
//   Total non-fuse moment: wing 0 + tail (-60) + engine (+60) = 0.
//   Fuselage moment: -487.5. That breaks CG = 0.
//
// Let me recalculate. Move fuselage center to x = 0 to keep CG at 0.
//   Fuselage: 5.0 m long centered at x = 0 => from x = +2.5 to x = -2.5.
//   cuboid(2.5, 0.25, 0.25), at x = 0.0. Moment = 0.
//   Tail moment: -60. Engine at x = +2 needs mass = 30 kg. Moment = +60. Balanced.
//   Fuselage mass: 400 - 30 - 15 - 30 = 325 kg.
//   Density = 325 / 0.15625 = 2080.

const WING_PANEL_DENSITY: f32 = 160.0;
const HSTAB_DENSITY: f32 = 444.0;
const VSTAB_DENSITY: f32 = 444.0;
const FUSELAGE_DENSITY: f32 = 2080.0;
const ENGINE_DENSITY: f32 = 1920.0;

// ---------------------------------------------------------------------------
// Spawn helper
// ---------------------------------------------------------------------------

/// Spawn the Plank validation aircraft, returning the root entity.
///
/// The aircraft is oriented in Avian convention: entity +X = forward,
/// but the world orientation must be set via `transform` (typically
/// `Quat::from_rotation_x(PI/2)` to fly in world +X with world +Y = up).
pub fn spawn_plank(commands: &mut Commands, transform: Transform) -> Entity {
    let root = commands
        .spawn((
            AircraftCoreBundle {
                geometry: AircraftGeometry {
                    wing_area_m2: WING_AREA,
                    wing_span_m: WING_SPAN,
                    chord_m: WING_CHORD,
                },
                transform,
                ..Default::default()
            },
            InducedDrag {
                oswald_factor: 0.85,
            },
        ))
        .id();

    // -- Left wing (y < 0 in body frame) --
    commands.entity(root).with_children(|parent| {
        parent.spawn((
            AeroZoneBundle {
                zone: AeroZone {
                    cl: linear_cl(WING_CL_ALPHA),
                    cd: AeroCoeff::Scalar(WING_CD0),
                    area_m2: WING_AREA / 2.0,
                    chord_m: WING_CHORD,
                    ..Default::default()
                },
                collider: Collider::cuboid(0.75, 2.5, 0.05),
                transform: Transform::from_xyz(0.0, -2.5, -0.3),
                ..Default::default()
            },
            ColliderDensity(WING_PANEL_DENSITY),
        ));
    });

    // -- Right wing (y > 0) --
    commands.entity(root).with_children(|parent| {
        parent.spawn((
            AeroZoneBundle {
                zone: AeroZone {
                    cl: linear_cl(WING_CL_ALPHA),
                    cd: AeroCoeff::Scalar(WING_CD0),
                    area_m2: WING_AREA / 2.0,
                    chord_m: WING_CHORD,
                    ..Default::default()
                },
                collider: Collider::cuboid(0.75, 2.5, 0.05),
                transform: Transform::from_xyz(0.0, 2.5, -0.3),
                ..Default::default()
            },
            ColliderDensity(WING_PANEL_DENSITY),
        ));
    });

    // -- Horizontal stabilizer --
    commands.entity(root).with_children(|parent| {
        parent.spawn((
            AeroZoneBundle {
                zone: AeroZone {
                    cl: linear_cl(HSTAB_CL_ALPHA),
                    cd: AeroCoeff::Scalar(0.006),
                    area_m2: HSTAB_AREA,
                    chord_m: HSTAB_CHORD,
                    ..Default::default()
                }
                .with_post_stall_extension(),
                collider: Collider::cuboid(0.5, 1.5, 0.03),
                transform: Transform::from_xyz(-HSTAB_ARM, 0.0, 0.0),
                ..Default::default()
            },
            ColliderDensity(HSTAB_DENSITY),
        ));
    });

    // -- Vertical stabilizer --
    // CY vs beta (sideforce from sideslip). Negative slope: positive beta
    // (wind from starboard) produces port-ward force (vane effect).
    commands.entity(root).with_children(|parent| {
        parent.spawn((
            AeroZoneBundle {
                zone: AeroZone {
                    cl: AeroCoeff::Absent,
                    cd: AeroCoeff::Scalar(0.006),
                    cy: linear_cl(-VSTAB_FIN_SLOPE),
                    area_m2: VSTAB_AREA,
                    chord_m: VSTAB_CHORD,
                    ..Default::default()
                }
                .with_post_stall_extension(),
                collider: Collider::cuboid(0.5, 0.03, 0.75),
                transform: Transform::from_xyz(-VSTAB_ARM, 0.0, -0.75),
                ..Default::default()
            },
            ColliderDensity(VSTAB_DENSITY),
        ));
    });

    // -- Fuselage (mass only) --
    commands.entity(root).with_children(|parent| {
        parent.spawn((
            AeroZoneBundle {
                zone: AeroZone {
                    cl: AeroCoeff::Absent,
                    cd: AeroCoeff::Absent,
                    area_m2: 0.0,
                    ..Default::default()
                },
                collider: Collider::cuboid(2.5, 0.25, 0.25),
                transform: Transform::from_xyz(0.0, 0.0, 0.0),
                ..Default::default()
            },
            ColliderDensity(FUSELAGE_DENSITY),
        ));
    });

    // -- Engine mass block --
    commands.entity(root).with_children(|parent| {
        parent.spawn((
            AeroZoneBundle {
                zone: AeroZone {
                    cl: AeroCoeff::Absent,
                    cd: AeroCoeff::Absent,
                    area_m2: 0.0,
                    ..Default::default()
                },
                collider: Collider::cuboid(0.25, 0.25, 0.25),
                transform: Transform::from_xyz(2.0, 0.0, 0.0),
                ..Default::default()
            },
            ColliderDensity(ENGINE_DENSITY),
        ));
    });

    root
}

// ---------------------------------------------------------------------------
// Test infrastructure
// ---------------------------------------------------------------------------

const PHYSICS_DT: f32 = 1.0 / 60.0;

/// Run a minimal Bevy app for `n_frames` update cycles.
/// Returns the app after stepping.
fn run_plank_app(n_frames: u32, spawn_fn: fn(Commands)) -> App {
    let mut app = App::new();
    app.add_plugins(MinimalPlugins)
        .add_plugins(bevy::transform::TransformPlugin)
        .add_plugins(bevy::asset::AssetPlugin::default())
        .add_plugins(PhysicsPlugins::default())
        .add_plugins(AircraftFdmPlugin::default());
    app.insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_secs_f64(
        PHYSICS_DT as f64,
    )));
    app.insert_resource(Gravity::ZERO);
    app.add_systems(Startup, spawn_fn);
    app.finish();

    for _ in 0..n_frames {
        app.update();
    }
    app
}

/// Standard Plank orientation: flying in world +X, world +Y = up.
/// Body +X (fwd) -> world +X, body +Z (down) -> world -Y.
fn plank_transform(altitude: f32, speed: f32) -> Transform {
    let _ = speed; // speed is set via LinearVelocity, not transform
    Transform::from_xyz(0.0, altitude, 0.0)
        .with_rotation(Quat::from_rotation_x(std::f32::consts::FRAC_PI_2))
}

// ---------------------------------------------------------------------------
// Wind tunnel
// ---------------------------------------------------------------------------

/// Airspeed of the wind-tunnel measurements (m/s).
const TUNNEL_SPEED: f32 = 50.0;

/// A level Plank at 500 m in an app with `Gravity::ZERO`, ready for
/// `wind_tunnel::measure`. Returns the app and the aircraft root.
fn plank_tunnel() -> (App, Entity) {
    fn spawn(mut commands: Commands) {
        spawn_plank(&mut commands, plank_transform(500.0, TUNNEL_SPEED));
    }
    let mut app = run_plank_app(2, spawn);
    let world = app.world_mut();
    let root = world
        .query_filtered::<Entity, With<AircraftGeometry>>()
        .iter(world)
        .next()
        .expect("no aircraft found");
    (app, root)
}

/// Level flow at `TUNNEL_SPEED`.
fn level_flow() -> FlowCondition {
    FlowCondition {
        airspeed_m_s: TUNNEL_SPEED,
        ..Default::default()
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

/// Verify mass, CG, and inertia tensor from collider geometry.
#[test]
fn plank_inertia() {
    fn spawn(mut commands: Commands) {
        let root = spawn_plank(&mut commands, plank_transform(500.0, 50.0));
        commands
            .entity(root)
            .insert(LinearVelocity(Vec3::new(50.0, 0.0, 0.0)));
    }

    let mut app = run_plank_app(2, spawn);

    let world = app.world_mut();
    let mut query = world.query::<(&ComputedMass, &ComputedCenterOfMass)>();
    let (mass, com) = query.iter(world).next().expect("no aircraft found");

    let total_mass = mass.value();
    let cg_x = com.x;

    // Mass should be ~400 kg
    let mass_error = (total_mass - 400.0).abs() / 400.0;
    assert!(
        mass_error < 0.05,
        "mass {total_mass:.1} kg, expected ~400, error {:.1}%",
        mass_error * 100.0
    );

    // CG should be at x ~ 0.0 (wing AC)
    assert!(cg_x.abs() < 0.05, "CG_x = {cg_x:.4} m, expected ~0.0");

    eprintln!("Plank: mass = {total_mass:.1} kg, CG_x = {cg_x:.4} m");
}

/// Verify emergent CL_alpha matches the analytical value.
///
/// Method: measure CL in the wind tunnel at alpha = 0 and 2 deg.
#[test]
fn plank_cl_alpha() {
    let (mut app, root) = plank_tunnel();
    let a0 = wind_tunnel::measure(&mut app, root, &level_flow());
    let a2 = wind_tunnel::measure(
        &mut app,
        root,
        &FlowCondition {
            alpha_rad: 2.0_f32.to_radians(),
            ..level_flow()
        },
    );
    let cl_alpha_emergent = (a2.cl - a0.cl) / (a2.alpha_rad - a0.alpha_rad);

    let error = (cl_alpha_emergent - TARGET_CL_ALPHA).abs() / TARGET_CL_ALPHA;
    eprintln!(
        "Plank CL_alpha: emergent = {cl_alpha_emergent:.3}, target = {TARGET_CL_ALPHA:.3}, error = {:.1}%",
        error * 100.0
    );
    eprintln!(
        "  CL0 = {:.4}, CL2 = {:.4}, qbar = {:.1} Pa",
        a0.cl, a2.cl, a0.dynamic_pressure_pa
    );

    assert!(
        error < 0.10,
        "CL_alpha error {:.1}% exceeds 10% tolerance",
        error * 100.0
    );
}

/// Verify emergent Cm_alpha matches the analytical value.
///
/// Method: measure CM in the wind tunnel at alpha = 0 and 2 deg.
#[test]
fn plank_cm_alpha() {
    let (mut app, root) = plank_tunnel();
    let a0 = wind_tunnel::measure(&mut app, root, &level_flow());
    let a2 = wind_tunnel::measure(
        &mut app,
        root,
        &FlowCondition {
            alpha_rad: 2.0_f32.to_radians(),
            ..level_flow()
        },
    );
    let cm_alpha_emergent = (a2.cm - a0.cm) / (a2.alpha_rad - a0.alpha_rad);

    let error = (cm_alpha_emergent - TARGET_CM_ALPHA).abs() / TARGET_CM_ALPHA.abs();
    eprintln!(
        "Plank Cm_alpha: emergent = {cm_alpha_emergent:.3}, target = {TARGET_CM_ALPHA:.3}, error = {:.1}%",
        error * 100.0
    );
    eprintln!("  CM0 = {:.4}, CM2 = {:.4}", a0.cm, a2.cm);

    assert!(
        error < 0.10,
        "Cm_alpha error {:.1}% exceeds 10% tolerance",
        error * 100.0
    );
}

/// Verify emergent Cm_q (pitch damping) matches the analytical value.
///
/// Method: measure CM in the wind tunnel at zero and nonzero pitch rate.
/// Cm_q = delta CM / (q * c / (2V)).
#[test]
fn plank_cm_q() {
    let q_rate: f32 = 5.0_f32.to_radians(); // 5 deg/s pitch rate
    let (mut app, root) = plank_tunnel();
    let q0 = wind_tunnel::measure(&mut app, root, &level_flow());
    let q5 = wind_tunnel::measure(
        &mut app,
        root,
        &FlowCondition {
            body_rates_rad_s: Vec3::new(0.0, q_rate, 0.0),
            ..level_flow()
        },
    );
    let q_hat = q_rate * WING_CHORD / (2.0 * TUNNEL_SPEED); // non-dimensional pitch rate
    let cm_q_emergent = (q5.cm - q0.cm) / q_hat;

    let error = (cm_q_emergent - TARGET_CM_Q).abs() / TARGET_CM_Q.abs();
    eprintln!(
        "Plank Cm_q: emergent = {cm_q_emergent:.3}, target = {TARGET_CM_Q:.3}, error = {:.1}%",
        error * 100.0
    );

    assert!(
        error < 0.15,
        "Cm_q error {:.1}% exceeds 15% tolerance",
        error * 100.0
    );
}

/// Verify emergent Cl_p (roll damping) matches the analytical value.
///
/// Method: measure the rolling moment in the wind tunnel at zero and nonzero
/// roll rate. Cl_p = delta Croll / (p * b / (2V)).
#[test]
fn plank_cl_p() {
    let p_rate: f32 = 10.0_f32.to_radians(); // 10 deg/s roll rate
    let (mut app, root) = plank_tunnel();
    let p0 = wind_tunnel::measure(&mut app, root, &level_flow());
    let p10 = wind_tunnel::measure(
        &mut app,
        root,
        &FlowCondition {
            body_rates_rad_s: Vec3::new(p_rate, 0.0, 0.0),
            ..level_flow()
        },
    );
    let p_hat = p_rate * WING_SPAN / (2.0 * TUNNEL_SPEED); // non-dimensional roll rate
    let cl_p_emergent = (p10.croll - p0.croll) / p_hat;

    let error = (cl_p_emergent - TARGET_CL_P).abs() / TARGET_CL_P.abs();
    eprintln!(
        "Plank Cl_p: emergent = {cl_p_emergent:.3}, target = {TARGET_CL_P:.3}, error = {:.1}%",
        error * 100.0
    );

    assert!(
        error < 0.15,
        "Cl_p error {:.1}% exceeds 15% tolerance",
        error * 100.0
    );
}

/// Verify emergent Cn_beta (weathercock stability) matches the analytical value.
///
/// Method: measure the yawing moment in the wind tunnel at beta = 0 and 3 deg.
#[test]
fn plank_cn_beta() {
    let (mut app, root) = plank_tunnel();
    let b0 = wind_tunnel::measure(&mut app, root, &level_flow());
    let b3 = wind_tunnel::measure(
        &mut app,
        root,
        &FlowCondition {
            beta_rad: 3.0_f32.to_radians(),
            ..level_flow()
        },
    );
    let cn_beta_emergent = (b3.cn - b0.cn) / (b3.beta_rad - b0.beta_rad);

    let error = (cn_beta_emergent - TARGET_CN_BETA).abs() / TARGET_CN_BETA.abs();
    eprintln!(
        "Plank Cn_beta: emergent = {cn_beta_emergent:.3}, target = {TARGET_CN_BETA:.3}, error = {:.1}%",
        error * 100.0
    );

    assert!(
        error < 0.15,
        "Cn_beta error {:.1}% exceeds 15% tolerance",
        error * 100.0
    );
}

/// Verify emergent Cn_r (yaw damping) matches the analytical value.
///
/// Method: measure the yawing moment in the wind tunnel at zero and nonzero
/// yaw rate. Cn_r = delta Cn / (r * b / (2V)).
#[test]
fn plank_cn_r() {
    let r_rate: f32 = 5.0_f32.to_radians(); // 5 deg/s yaw rate
    let (mut app, root) = plank_tunnel();
    let r0 = wind_tunnel::measure(&mut app, root, &level_flow());
    let r5 = wind_tunnel::measure(
        &mut app,
        root,
        &FlowCondition {
            body_rates_rad_s: Vec3::new(0.0, 0.0, r_rate),
            ..level_flow()
        },
    );
    let r_hat = r_rate * WING_SPAN / (2.0 * TUNNEL_SPEED); // non-dimensional yaw rate
    let cn_r_emergent = (r5.cn - r0.cn) / r_hat;

    let error = (cn_r_emergent - TARGET_CN_R).abs() / TARGET_CN_R.abs();
    eprintln!(
        "Plank Cn_r: emergent = {cn_r_emergent:.3}, target = {TARGET_CN_R:.3}, error = {:.1}%",
        error * 100.0
    );

    assert!(
        error < 0.20,
        "Cn_r error {:.1}% exceeds 20% tolerance",
        error * 100.0
    );
}

/// Verify the Plank holds alpha ≈ 0 over a 10-second simulation.
///
/// The Plank has a symmetric airfoil (CL0 = 0) and CG exactly at the wing
/// aerodynamic centre, so there is zero pitching moment at alpha = 0.  No
/// perturbation is applied.  Alpha should not drift beyond 0.5 deg due to
/// numerical asymmetry or integration error.
#[test]
fn plank_trim() {
    fn spawn(mut commands: Commands) {
        let root = spawn_plank(&mut commands, plank_transform(500.0, 50.0));
        commands
            .entity(root)
            .insert(LinearVelocity(Vec3::new(50.0, 0.0, 0.0)));
    }

    // 10 seconds at PHYSICS_DT frames.
    let n_frames = (10.0 / PHYSICS_DT).round() as u32;
    let mut app = run_plank_app(n_frames, spawn);

    let world = app.world_mut();
    let mut q = world.query::<&FlightState>();
    let fs = q.iter(world).next().expect("no FlightState");
    let alpha_rad = fs.alpha_rad;

    eprintln!(
        "Plank trim: alpha after 10s = {:.4} rad ({:.3} deg)",
        alpha_rad,
        alpha_rad.to_degrees()
    );

    assert!(
        alpha_rad.abs() < 0.5_f32.to_radians(),
        "Alpha drifted to {:.3} deg (limit 0.5 deg)",
        alpha_rad.to_degrees()
    );
}
