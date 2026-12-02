//! Calibration of the J3Cub zone model against the Datcom tables that JSBSim
//! runs (`J3Cub_Datcom_aero.xml`).
//!
//! The test `calibrate` measures the whole zone model in a headless wind
//! tunnel at 27 m/s. The forces of a zone are linear in its coefficient. Thus,
//! one measurement with a unit coefficient gives the exact value. The test
//! prints the constants for `src/presets/j3cub.rs`. Run it after a change of
//! the zone set, the masses, or the airfoil data:
//!
//! ```sh
//! cargo test -p avian_fdm_j3cub_jsbsim --test datcom_calibration -- --ignored --nocapture
//! ```
//!
//! The model and Datcom are compared at the same lift coefficient, not at the
//! same angle of attack. The wing zones use the USA-35B section data with the
//! lifting-line correction. At the same angle, they lift about 0.1 more than
//! Datcom. Thus, the model trims at a lower angle of attack than JSBSim.
//!
//! Targets:
//!
//! - H-stab lift slope: Datcom CM_q (pitch damping). The zone model already has
//!   the Datcom static stability without tail lift, so CM_alpha is not a target.
//! - H-stab lift offset: Datcom CM at the trim CL of the JSBSim aircraft.
//! - Elevator, ailerons, rudder: the Datcom control effect per unit input.
//! - Fin: Datcom Cn_beta.
//! - Fuselage drag: the Datcom drag polar (CD at matching CL). The induced
//!   drag uses the span efficiency of the lifting-line correction, so the fit
//!   leaves an error of about 0.003 at the ends of the polar.
//!
//! The test `datcom_wind_tunnel` checks the calibrated model against Datcom.

mod common;

use std::f32::consts::FRAC_PI_2;

use avian3d::prelude::*;
use avian_fdm::components::aero_coeff::AeroCoeff;
use avian_fdm::components::{AeroZone, AircraftGeometry};
use avian_fdm::prelude::*;
use avian_fdm::wind_tunnel::{self, AircraftCoefficients, FlowCondition};
use avian_fdm_j3cub_jsbsim::presets::j3cub_scene::{J3CubMassLayout, J3CubZone, J3CubZoneKind};
use avian_fdm_j3cub_jsbsim::presets::j3cub_source::jsbsim;
use bevy::prelude::*;
use common::{datcom_targets as target, j3cub_app, load_j3cub};
use uom::si::mass::kilogram;

/// Test speed of the JSBSim comparison (m/s).
const SPEED: f32 = 27.0;
/// Pitch rate of the damping measurement (rad/s).
const PITCH_RATE: f32 = 0.05;
/// Sideslip of the directional measurements (degrees).
const BETA: f32 = 2.0;
/// Angles of attack of the drag-polar fit, relative to the model trim (degrees).
const DRAG_OFFSETS: [f32; 3] = [-1.5, 0.0, 2.5];
/// Standard gravity (m/s^2).
const G: f32 = 9.80665;

fn tunnel() -> (App, Entity) {
    let mut app = j3cub_app(1.0 / 60.0, J3CubMassLayout::MatchJsbsim);
    app.insert_resource(Gravity::ZERO);
    let level = Quat::from_rotation_x(FRAC_PI_2);
    let root = load_j3cub(
        &mut app,
        Transform::from_xyz(0.0, 300.0, 0.0).with_rotation(level),
    );
    (app, root)
}

fn set_zones(app: &mut App, kinds: &[J3CubZoneKind], change: &dyn Fn(&mut AeroZone)) {
    let world = app.world_mut();
    let mut query = world.query::<(&J3CubZone, &mut AeroZone)>();
    for (marker, mut zone) in query.iter_mut(world) {
        if kinds.contains(&marker.kind) {
            change(&mut zone);
        }
    }
}

fn neutral() -> ControlInputs {
    ControlInputs::default()
}

/// Flow at the test speed. The angles are in degrees.
fn flow(alpha_deg: f32, beta_deg: f32, rates: Vec3, controls: ControlInputs) -> FlowCondition {
    FlowCondition {
        airspeed_m_s: SPEED,
        alpha_rad: alpha_deg.to_radians(),
        beta_rad: beta_deg.to_radians(),
        body_rates_rad_s: rates,
        controls,
    }
}

fn measure(app: &mut App, root: Entity, alpha: f32) -> AircraftCoefficients {
    wind_tunnel::measure(app, root, &flow(alpha, 0.0, Vec3::ZERO, neutral()))
}

fn measure_with(
    app: &mut App,
    root: Entity,
    alpha: f32,
    controls: ControlInputs,
) -> AircraftCoefficients {
    wind_tunnel::measure(app, root, &flow(alpha, 0.0, Vec3::ZERO, controls))
}

/// Lift coefficient of the JSBSim aircraft in level flight at the tunnel speed.
fn trim_cl(app: &mut App, root: Entity) -> f32 {
    let c = measure(app, root, 0.0);
    let area = app
        .world()
        .get::<AircraftGeometry>(root)
        .expect("geometry")
        .wing_area_m2;
    jsbsim::loaded().mass.get::<kilogram>() * G / (c.dynamic_pressure_pa * area)
}

/// Model angle of attack (degrees) where the model CL equals `cl`.
fn model_alpha_at_cl(app: &mut App, root: Entity, cl: f32) -> f32 {
    let a = measure(app, root, -1.0);
    let b = measure(app, root, 2.0);
    a.alpha_rad.to_degrees()
        + (cl - a.cl) * (b.alpha_rad.to_degrees() - a.alpha_rad.to_degrees()) / (b.cl - a.cl)
}

/// Model CM_q per radian of q * c_bar / (2 * V) at `alpha`.
fn cm_q(app: &mut App, root: Entity, alpha: f32) -> f32 {
    let chord = app
        .world()
        .get::<AircraftGeometry>(root)
        .expect("geometry")
        .chord_m;
    let rate = Vec3::new(0.0, PITCH_RATE, 0.0);
    let on = wind_tunnel::measure(app, root, &flow(alpha, 0.0, rate, neutral()));
    let off = measure(app, root, alpha);
    (on.cm - off.cm) / (PITCH_RATE * chord / (2.0 * SPEED))
}

/// Slope of a coefficient over the sideslip (per radian), from +-BETA.
fn per_beta(
    app: &mut App,
    root: Entity,
    alpha: f32,
    value: fn(&AircraftCoefficients) -> f32,
) -> f32 {
    let plus = wind_tunnel::measure(app, root, &flow(alpha, BETA, Vec3::ZERO, neutral()));
    let minus = wind_tunnel::measure(app, root, &flow(alpha, -BETA, Vec3::ZERO, neutral()));
    (value(&plus) - value(&minus)) / (plus.beta_rad - minus.beta_rad)
}

fn hstab_table(slope: f32, offset: f32) -> AeroCoeff {
    AeroCoeff::Table1D {
        breakpoints: vec![-0.35, 0.0, 0.35],
        values: vec![offset - 0.35 * slope, offset, offset + 0.35 * slope],
    }
}

fn fin_table(slope: f32) -> AeroCoeff {
    AeroCoeff::Table1D {
        breakpoints: vec![-FRAC_PI_2, 0.0, FRAC_PI_2],
        values: vec![-slope * FRAC_PI_2, 0.0, slope * FRAC_PI_2],
    }
}

#[test]
#[ignore = "run to calibrate the zone coefficients against Datcom"]
fn calibrate() {
    use J3CubZoneKind::*;
    let (mut app, root) = tunnel();
    let cl_trim = trim_cl(&mut app, root);
    let datcom_trim_alpha = target::alpha_at_cl(cl_trim, SPEED);

    // H-stab slope: Datcom CM_q at the trim.
    set_zones(&mut app, &[HStab], &|z| z.cl = AeroCoeff::Scalar(0.0));
    let alpha = model_alpha_at_cl(&mut app, root, cl_trim);
    let cmq_rest = cm_q(&mut app, root, alpha);
    set_zones(&mut app, &[HStab], &|z| z.cl = hstab_table(1.0, 0.0));
    let cmq_unit = cm_q(&mut app, root, alpha) - cmq_rest;
    let hstab_cl_alpha = (target::cm_q(datcom_trim_alpha, SPEED) - cmq_rest) / cmq_unit;

    // H-stab offset and model trim angle: CL = CL_trim and CM = Datcom CM at CL_trim.
    // Both are linear in the angle and in the offset near the trim.
    let (a1, a2) = (alpha - 1.0, alpha + 1.0);
    set_zones(&mut app, &[HStab], &|z| {
        z.cl = hstab_table(hstab_cl_alpha, 0.0)
    });
    let p1 = measure(&mut app, root, a1);
    let p2 = measure(&mut app, root, a2);
    set_zones(&mut app, &[HStab], &|z| {
        z.cl = hstab_table(hstab_cl_alpha, 1.0)
    });
    let p3 = measure(&mut app, root, a1);
    let (cl_a, cm_a) = (
        (p2.cl - p1.cl) / (p2.alpha_rad.to_degrees() - p1.alpha_rad.to_degrees()),
        (p2.cm - p1.cm) / (p2.alpha_rad.to_degrees() - p1.alpha_rad.to_degrees()),
    );
    let (cl_c, cm_c) = (p3.cl - p1.cl, p3.cm - p1.cm);
    let cm_trim = target::cm_at_cl(cl_trim, SPEED);
    // cl_a * delta_alpha + cl_c * c = CL_trim - CL_1 ;  cm_a * delta_alpha + cm_c * c = CM_trim - CM_1
    let (r1, r2) = (cl_trim - p1.cl, cm_trim - p1.cm);
    let det = cl_a * cm_c - cl_c * cm_a;
    let d_alpha = (r1 * cm_c - cl_c * r2) / det;
    let hstab_cl_0 = (cl_a * r2 - cm_a * r1) / det;
    let model_trim_alpha = p1.alpha_rad.to_degrees() + d_alpha;
    set_zones(&mut app, &[HStab], &|z| {
        z.cl = hstab_table(hstab_cl_alpha, hstab_cl_0)
    });

    // Controls: one unit measurement each, at the model trim.
    let unit_cl = |z: &mut AeroZone| z.cl = AeroCoeff::Scalar(1.0);
    let unit_cy = |z: &mut AeroZone| z.cy = AeroCoeff::Scalar(1.0);
    let mut control = |kinds: &[J3CubZoneKind],
                       unit: &dyn Fn(&mut AeroZone),
                       input: ControlInputs,
                       value: fn(&AircraftCoefficients) -> f32| {
        set_zones(&mut app, kinds, unit);
        let on = value(&measure_with(&mut app, root, model_trim_alpha, input));
        let off = value(&measure(&mut app, root, model_trim_alpha));
        on - off
    };
    let elevator_cl_full = target::cm_per_elevator_input()
        / control(
            &[Elevator],
            &unit_cl,
            ControlInputs {
                elevator: 1.0,
                ..neutral()
            },
            |c| c.cm,
        );
    let aileron_cl_full = target::croll_per_aileron_input()
        / control(
            &[AileronLeft, AileronRight],
            &unit_cl,
            ControlInputs {
                aileron: 1.0,
                ..neutral()
            },
            |c| c.croll,
        );
    let rudder_cy_full = target::cn_per_rudder_input()
        / control(
            &[Rudder],
            &unit_cy,
            ControlInputs {
                rudder: 1.0,
                ..neutral()
            },
            |c| c.cn,
        );
    set_zones(&mut app, &[Elevator, AileronLeft, AileronRight], &|z| {
        z.cl = AeroCoeff::Scalar(0.0)
    });
    set_zones(&mut app, &[Rudder], &|z| z.cy = AeroCoeff::Scalar(0.0));

    // Fin: Datcom Cn_beta at the trim.
    set_zones(&mut app, &[VFin], &|z| z.cy = AeroCoeff::Scalar(0.0));
    let cn_beta_rest = per_beta(&mut app, root, model_trim_alpha, |c| c.cn);
    set_zones(&mut app, &[VFin], &|z| z.cy = fin_table(1.0));
    let cn_beta_unit = per_beta(&mut app, root, model_trim_alpha, |c| c.cn) - cn_beta_rest;
    let vfin_cy_beta = (target::cn_beta(datcom_trim_alpha, SPEED) - cn_beta_rest) / cn_beta_unit;
    set_zones(&mut app, &[VFin], &|z| z.cy = fin_table(vfin_cy_beta));

    // Drag polar: CD = CD_rest + x * (fuselage CD), at matching CL. The induced
    // drag uses the span efficiency of the lifting-line correction.
    let mut drag = |fuselage_cd: f32| -> Vec<AircraftCoefficients> {
        set_zones(&mut app, &[Fuselage], &|z| {
            z.cd = AeroCoeff::Scalar(fuselage_cd)
        });
        DRAG_OFFSETS
            .iter()
            .map(|&d| measure(&mut app, root, model_trim_alpha + d))
            .collect()
    };
    let rest = drag(0.0);
    let unit = drag(1.0);
    let rows: Vec<(f32, f32)> = rest
        .iter()
        .zip(&unit)
        .map(|(r, u)| (u.cd - r.cd, target::cd_at_cl(r.cl, SPEED) - r.cd))
        .collect();
    let fuselage_cd =
        rows.iter().map(|(a, r)| a * r).sum::<f32>() / rows.iter().map(|(a, _)| a * a).sum::<f32>();
    let polar_error = rows
        .iter()
        .map(|(a, r)| (a * fuselage_cd - r).abs())
        .fold(0.0_f32, f32::max);

    println!("\n-- Trim at {SPEED} m/s --");
    println!("  CL_trim {cl_trim:.4}, model alpha {model_trim_alpha:+.2} deg, Datcom alpha {datcom_trim_alpha:+.2} deg");
    println!("\n-- Datcom calibration (paste into src/presets/j3cub.rs) --");
    println!("HSTAB_CL_ALPHA   = {hstab_cl_alpha:.4}");
    println!("HSTAB_CL_0       = {hstab_cl_0:.4}");
    println!("ELEVATOR_CL_FULL = {elevator_cl_full:.4}");
    println!("AILERON_CL_FULL  = {aileron_cl_full:.4}");
    println!("VFIN_CY_BETA     = {vfin_cy_beta:.4}");
    println!("RUDDER_CY_FULL   = {rudder_cy_full:.4}");
    println!("FUSELAGE_CD      = {fuselage_cd:.4}  (max drag-polar error {polar_error:.4})");
}

/// The calibrated zone model agrees with Datcom at 27 m/s (compared at matching CL).
#[test]
fn datcom_wind_tunnel() {
    let (mut app, root) = tunnel();
    let cl_trim = trim_cl(&mut app, root);
    let alpha = model_alpha_at_cl(&mut app, root, cl_trim);
    let datcom_alpha = target::alpha_at_cl(cl_trim, SPEED);
    let trim = measure(&mut app, root, alpha);

    println!("\n-- Wind tunnel at {SPEED} m/s: avian_fdm vs Datcom (at matching CL) --");
    println!(
        "  trim: CL {cl_trim:.4}, alpha {alpha:+.2} deg (Datcom {datcom_alpha:+.2} deg), CM {:+.4} (Datcom {:+.4})",
        trim.cm,
        target::cm_at_cl(cl_trim, SPEED)
    );
    assert!(
        (trim.cm - target::cm_at_cl(cl_trim, SPEED)).abs() < 0.003,
        "trim CM {}",
        trim.cm
    );

    println!("  {:>6} {:>8} {:>8} {:>8}", "alpha", "CL", "CD", "CD_D(CL)");
    for d in DRAG_OFFSETS {
        let c = measure(&mut app, root, alpha + d);
        let cd = target::cd_at_cl(c.cl, SPEED);
        println!(
            "  {:6.2} {:8.4} {:8.4} {:8.4}",
            c.alpha_rad.to_degrees(),
            c.cl,
            c.cd,
            cd
        );
        assert!(
            (c.cd - cd).abs() < 0.004,
            "CD at CL {}: {} vs {cd}",
            c.cl,
            c.cd
        );
    }

    let lo = measure(&mut app, root, alpha - 2.0);
    let hi = measure(&mut app, root, alpha + 2.0);
    let da = hi.alpha_rad - lo.alpha_rad;
    let datcom_da = 4.0_f32.to_radians();
    println!(
        "  CL_alpha {:.3} /rad (Datcom {:.3}), CM_alpha {:+.3} /rad (Datcom {:+.3}) (not calibrated)",
        (hi.cl - lo.cl) / da,
        (target::cl(datcom_alpha + 2.0, SPEED) - target::cl(datcom_alpha - 2.0, SPEED)) / datcom_da,
        (hi.cm - lo.cm) / da,
        (target::cm(datcom_alpha + 2.0, SPEED) - target::cm(datcom_alpha - 2.0, SPEED)) / datcom_da,
    );

    let cmq = cm_q(&mut app, root, alpha);
    let cmq_d = target::cm_q(datcom_alpha, SPEED);
    println!("  CM_q      {cmq:8.3} /rad   Datcom {cmq_d:8.3} /rad");
    assert!((cmq / cmq_d - 1.0).abs() < 0.1, "CM_q {cmq}");

    let cn_beta = per_beta(&mut app, root, alpha, |c| c.cn);
    let cn_beta_d = target::cn_beta(datcom_alpha, SPEED);
    let croll_beta = per_beta(&mut app, root, alpha, |c| c.croll);
    let croll_beta_d = target::croll_beta(datcom_alpha, SPEED);
    println!("  Cn_beta  {cn_beta:8.4} /rad   Datcom {cn_beta_d:8.4} /rad");
    println!("  Cl_beta  {croll_beta:8.4} /rad   Datcom {croll_beta_d:8.4} /rad (not calibrated)");
    assert!((cn_beta / cn_beta_d - 1.0).abs() < 0.1, "Cn_beta {cn_beta}");

    let base = measure(&mut app, root, alpha);
    for (name, input, value, datcom) in [
        (
            "CM per elevator input",
            ControlInputs {
                elevator: 1.0,
                ..neutral()
            },
            (|c: &AircraftCoefficients| c.cm) as fn(&AircraftCoefficients) -> f32,
            target::cm_per_elevator_input(),
        ),
        (
            "Croll per aileron input",
            ControlInputs {
                aileron: 1.0,
                ..neutral()
            },
            |c: &AircraftCoefficients| c.croll,
            target::croll_per_aileron_input(),
        ),
        (
            "Cn per rudder input",
            ControlInputs {
                rudder: 1.0,
                ..neutral()
            },
            |c: &AircraftCoefficients| c.cn,
            target::cn_per_rudder_input(),
        ),
    ] {
        let ours = value(&measure_with(&mut app, root, alpha, input)) - value(&base);
        println!("  {name:22} {ours:8.4}   Datcom {datcom:8.4}");
        assert!(
            (ours / datcom - 1.0).abs() < 0.03,
            "{name}: {ours} vs {datcom}"
        );
    }
}
