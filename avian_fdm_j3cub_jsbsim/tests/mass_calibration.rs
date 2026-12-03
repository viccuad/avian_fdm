//! Calibration of the J3Cub zone masses against the JSBSim mass properties.
//!
//! The test `calibrate` loads the glTF J3Cub and reads the Avian mass
//! properties of each zone shape at unit density. The total mass, the first
//! moments, and the inertia about the origin are linear in the zone masses.
//! Thus, the JSBSim loaded mass, CG x, CG z, Ixx, Iyy, and Izz give six linear
//! equations. A bounded least-squares solver finds the zone masses of each
//! `J3CubMassLayout`. The test prints the table for `src/presets/j3cub.rs`.
//! Run it after a change of the zone shapes or of the mass budget:
//!
//! ```sh
//! cargo test -p avian_fdm_j3cub_jsbsim --test mass_calibration -- --ignored --nocapture
//! ```
//!
//! Then run the Datcom calibration (`tests/datcom_calibration.rs`), because
//! the Datcom constants depend on the CG.
//!
//! - Left and right zones have one mass.
//! - The JSBSim pointmasses (pilot, fuel, wheels) are fixed in both layouts.
//! - `Realistic`: each zone stays in its range of the mass budget
//!   (`ZoneComposition::realistic_range`). The weights favour the mass and CG x.
//! - `MatchJsbsim`: each zone stays between 0.05 and 5 times its start mass.
//!   All six targets have the same weight.
//! - A small penalty keeps the masses near the start masses
//!   (`ZoneComposition::start_mass`).
//!
//! `tests/j3cub_gltf.rs` and `j3cub_inertia_comparison` check the result.

mod common;

use avian3d::prelude::*;
use avian_fdm_j3cub_jsbsim::presets::j3cub;
use avian_fdm_j3cub_jsbsim::presets::j3cub_scene::{J3CubMassLayout, J3CubZoneCollider};
use avian_fdm_j3cub_jsbsim::presets::j3cub_source::mass_budget::{self, ZoneComposition};
use avian_fdm_j3cub_jsbsim::presets::j3cub_source::{jsbsim, StructuralLocation};
use bevy::math::DMat3;
use bevy::prelude::*;
use common::{j3cub_app, load_j3cub};
use uom::si::length::meter;
use uom::si::mass::kilogram;
use uom::si::moment_of_inertia::kilogram_square_meter;

/// Penalty that keeps the masses near the start masses.
const REGULARIZATION: f64 = 1e-3;
/// Iterations of the projected-gradient solver.
const ITERATIONS: usize = 200_000;
/// Limits of the `MatchJsbsim` layout, as factors of the start mass.
const JSBSIM_BOUNDS: (f64, f64) = (0.05, 5.0);

/// A row of the linear model: mass, first moments x and z, and the inertia
/// Ixx, Iyy, Izz about the origin of the body frame.
type Row = [f64; 6];

/// Row weights: mass, CG x, CG z, Ixx, Iyy, Izz.
fn weights(layout: J3CubMassLayout) -> Row {
    match layout {
        J3CubMassLayout::Realistic => [100.0, 100.0, 10.0, 0.3, 0.3, 0.3],
        J3CubMassLayout::MatchJsbsim => [1.0; 6],
    }
}

/// The row of each zone for a unit mass, by zone name, from the Avian
/// collider mass properties (unit density), the `CenterOfMass` override of the
/// pointmass zones, and the collider transform relative to the aircraft root.
fn unit_rows() -> Vec<(String, Row)> {
    let mut app = j3cub_app(1.0 / 60.0, J3CubMassLayout::MatchJsbsim);
    app.insert_resource(Gravity::ZERO);
    load_j3cub(&mut app, Transform::default());
    let world = app.world_mut();
    let mut query = world.query_filtered::<(
        &Name,
        &ColliderMassProperties,
        &ColliderTransform,
        Option<&CenterOfMass>,
    ), J3CubZoneCollider>();
    query
        .iter(world)
        .map(|(name, props, transform, center_of_mass)| {
            let props = **props;
            // A pointmass zone has its centre of mass at the JSBSim location.
            let local_center = center_of_mass.map_or(props.center_of_mass, |c| c.0);
            let c = (transform.translation + transform.rotation * local_center).as_dvec3();
            let r = Mat3::from_quat(transform.rotation * props.local_inertial_frame).as_dmat3();
            let i = r
                * DMat3::from_diagonal(props.principal_angular_inertia.as_dvec3())
                * r.transpose()
                / f64::from(props.mass);
            let row = [
                1.0,
                c.x,
                c.z,
                i.x_axis.x + c.y * c.y + c.z * c.z,
                i.y_axis.y + c.x * c.x + c.z * c.z,
                i.z_axis.z + c.x * c.x + c.y * c.y,
            ];
            (name.to_string(), row)
        })
        .collect()
}

/// The JSBSim loaded targets as a row, and the scale of each row.
fn targets() -> (Row, Row) {
    let loaded = jsbsim::loaded();
    let m = f64::from(loaded.mass.get::<kilogram>());
    let cg = loaded
        .cg
        .body_offset_from_m(StructuralLocation::inches(0.0, 0.0, 0.0))
        .as_dvec3();
    let i = [loaded.inertia.ixx, loaded.inertia.iyy, loaded.inertia.izz]
        .map(|v| f64::from(v.get::<kilogram_square_meter>()));
    let mac = f64::from(jsbsim::chord().get::<meter>());
    let rhs = [
        m,
        m * cg.x,
        m * cg.z,
        i[0] + m * (cg.y * cg.y + cg.z * cg.z),
        i[1] + m * (cg.x * cg.x + cg.z * cg.z),
        i[2] + m * (cg.x * cg.x + cg.y * cg.y),
    ];
    let scale = [m, m * mac, m * mac, i[0], i[1], i[2]];
    (rhs, scale)
}

/// The zone that carries the mass of `zone`: the left zone of a left and
/// right pair, or the zone itself.
fn variable_of(zone: &str) -> &str {
    zone.strip_suffix("_R").map_or(zone, |base| {
        mass_budget::ZONES
            .iter()
            .find(|z| z.zone.strip_suffix("_L") == Some(base))
            .map_or(zone, |z| z.zone)
    })
}

fn kg(mass: uom::si::f32::Mass) -> f64 {
    f64::from(mass.get::<kilogram>())
}

/// Largest eigenvalue of A^T A (power iteration): the square of the largest
/// singular value of A.
fn largest_eigenvalue(ata: &[Vec<f64>]) -> f64 {
    let n = ata.len();
    let mut v = vec![1.0; n];
    let mut lambda = 0.0;
    for _ in 0..500 {
        let w: Vec<f64> = (0..n)
            .map(|i| (0..n).map(|j| ata[i][j] * v[j]).sum())
            .collect();
        let norm = w.iter().map(|x| x * x).sum::<f64>().sqrt();
        lambda = norm / v.iter().map(|x| x * x).sum::<f64>().sqrt();
        v = w.iter().map(|x| x / norm).collect();
    }
    lambda
}

/// Solves min ||A x - b||^2 with lo <= x <= hi (projected gradient).
fn solve_bounded(a: &[Vec<f64>], b: &[f64], lo: &[f64], hi: &[f64], start: &[f64]) -> Vec<f64> {
    let n = start.len();
    let ata: Vec<Vec<f64>> = (0..n)
        .map(|i| {
            (0..n)
                .map(|j| a.iter().map(|row| row[i] * row[j]).sum())
                .collect()
        })
        .collect();
    let atb: Vec<f64> = (0..n)
        .map(|i| a.iter().zip(b).map(|(row, bk)| row[i] * bk).sum())
        .collect();
    let step = 1.0 / largest_eigenvalue(&ata);
    let mut x: Vec<f64> = (0..n).map(|i| start[i].clamp(lo[i], hi[i])).collect();
    for _ in 0..ITERATIONS {
        let grad: Vec<f64> = (0..n)
            .map(|i| (0..n).map(|j| ata[i][j] * x[j]).sum::<f64>() - atb[i])
            .collect();
        for i in 0..n {
            x[i] = (x[i] - step * grad[i]).clamp(lo[i], hi[i]);
        }
    }
    x
}

/// The solved structure masses, by variable zone, and the zones at a limit.
struct Solution {
    masses: Vec<(&'static str, f64)>,
    at_limit: Vec<&'static str>,
}

fn solve(layout: J3CubMassLayout, rows: &[(String, Row)]) -> Solution {
    let row = |zone: &str| -> Row {
        rows.iter()
            .find(|(name, _)| name == zone)
            .unwrap_or_else(|| panic!("zone {zone} is not in the glTF file"))
            .1
    };
    let (rhs, scale) = targets();
    let w = weights(layout);

    let variables: Vec<&ZoneComposition> = mass_budget::ZONES
        .iter()
        .filter(|z| !z.groups.is_empty() && variable_of(z.zone) == z.zone)
        .collect();
    let mut fixed = [0.0; 6];
    for z in &mass_budget::ZONES {
        let r = row(z.zone);
        (0..6).for_each(|k| fixed[k] += kg(z.point_mass()) * r[k]);
    }
    let mut columns = Vec::new();
    let (mut start, mut lo, mut hi) = (Vec::new(), Vec::new(), Vec::new());
    for v in &variables {
        let mut column = [0.0; 6];
        for z in mass_budget::ZONES
            .iter()
            .filter(|z| variable_of(z.zone) == v.zone)
        {
            let r = row(z.zone);
            (0..6).for_each(|k| column[k] += r[k]);
        }
        columns.push(column);
        let m0 = kg(v.start_mass());
        start.push(m0);
        match layout {
            J3CubMassLayout::Realistic => {
                let (min, max) = v.realistic_range();
                lo.push(kg(min));
                hi.push(kg(max));
            }
            J3CubMassLayout::MatchJsbsim => {
                lo.push(JSBSIM_BOUNDS.0 * m0);
                hi.push(JSBSIM_BOUNDS.1 * m0);
            }
        }
    }

    let n = variables.len();
    let mut a: Vec<Vec<f64>> = (0..6)
        .map(|k| columns.iter().map(|c| c[k] * w[k] / scale[k]).collect())
        .collect();
    let mut b: Vec<f64> = (0..6)
        .map(|k| (rhs[k] - fixed[k]) * w[k] / scale[k])
        .collect();
    let reg = REGULARIZATION.sqrt();
    for i in 0..n {
        let mut r = vec![0.0; n];
        r[i] = reg / start[i];
        a.push(r);
        b.push(reg);
    }

    let x = solve_bounded(&a, &b, &lo, &hi, &start);
    Solution {
        masses: variables
            .iter()
            .map(|v| v.zone)
            .zip(x.iter().copied())
            .collect(),
        at_limit: variables
            .iter()
            .enumerate()
            .filter(|&(i, _)| (x[i] - lo[i]).abs() < 1e-6 || (x[i] - hi[i]).abs() < 1e-6)
            .map(|(_, v)| v.zone)
            .collect(),
    }
}

/// The mass of each zone in a solution, with its JSBSim pointmass.
fn zone_kg(solution: &Solution, zone: &ZoneComposition) -> f64 {
    let structure = solution
        .masses
        .iter()
        .find(|(v, _)| *v == variable_of(zone.zone))
        .map_or(0.0, |(_, m)| *m);
    structure + kg(zone.point_mass())
}

/// Mass, CG x and z, and Ixx, Iyy, Izz about the CG, from the linear model.
fn summary(masses: &[(&str, f64)], rows: &[(String, Row)]) -> [f64; 6] {
    let mut sum = [0.0; 6];
    for (zone, m) in masses {
        let r = rows
            .iter()
            .find(|(name, _)| name == zone)
            .expect("zone row")
            .1;
        (0..6).for_each(|k| sum[k] += m * r[k]);
    }
    let m = sum[0];
    let (x, z) = (sum[1] / m, sum[2] / m);
    // The model has no first moment in y. The zone set is symmetric.
    [
        m,
        x,
        z,
        sum[3] - m * z * z,
        sum[4] - m * (x * x + z * z),
        sum[5] - m * x * x,
    ]
}

#[test]
#[ignore = "run to calibrate the zone masses against JSBSim"]
fn calibrate() {
    let rows = unit_rows();
    let realistic = solve(J3CubMassLayout::Realistic, &rows);
    let jsbsim_layout = solve(J3CubMassLayout::MatchJsbsim, &rows);

    let (rhs, _) = targets();
    let target_m = rhs[0];
    let loaded = jsbsim::loaded();
    let target_cg = loaded
        .cg
        .body_offset_from_m(StructuralLocation::inches(0.0, 0.0, 0.0))
        .as_dvec3();
    let target_i = [loaded.inertia.ixx, loaded.inertia.iyy, loaded.inertia.izz]
        .map(|v| f64::from(v.get::<kilogram_square_meter>()));
    let mac = f64::from(jsbsim::chord().get::<meter>());

    for (label, solution) in [("Realistic", &realistic), ("MatchJsbsim", &jsbsim_layout)] {
        let masses: Vec<(&str, f64)> = mass_budget::ZONES
            .iter()
            .map(|z| (z.zone, zone_kg(solution, z)))
            .collect();
        let s = summary(&masses, &rows);
        println!("\n-- {label} (loaded, body frame) --");
        println!("  mass  {:8.2} kg   JSBSim {target_m:8.2} kg", s[0]);
        println!(
            "  CG x  {:+.2}% of c_bar (+ forward)   CG z {:+.3} m (+ down)",
            (s[1] - target_cg.x) / mac * 100.0,
            s[2] - target_cg.z
        );
        println!(
            "  I ratio  {:.3} {:.3} {:.3}",
            s[3] / target_i[0],
            s[4] / target_i[1],
            s[5] / target_i[2]
        );
        println!("  at a limit: {:?}", solution.at_limit);
    }

    println!("\n-- Zone masses (paste into ZONE_MASSES in src/presets/j3cub.rs) --");
    for z in &mass_budget::ZONES {
        let (r, j) = (zone_kg(&realistic, z), zone_kg(&jsbsim_layout, z));
        let old = j3cub::zone_masses(z.zone);
        println!(
            "        zone_mass({:?}, {r:.4}, {j:.4}),  // was {:?}",
            z.zone,
            old.map(|m| (m.realistic_kg, m.jsbsim_kg))
        );
    }
}
