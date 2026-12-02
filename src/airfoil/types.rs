//! [`AirfoilData`]: aerodynamic coefficient data for a 2-D airfoil section.

use crate::_bevy::*;
use crate::components::aero_coeff::AeroCoeff;
use serde::{Deserialize, Serialize};

/// Aerodynamic coefficient data for a 2-D airfoil section.
///
/// It contains the three coefficients that have a meaning for a section:
/// lift (CL), drag (CD), and pitching moment about the quarter-chord (CM).
///
/// If the tail geometry gives the pitching moment, and not the airfoil data,
/// use [`AeroCoeff::Absent`] for `cm`. This is usual for symmetric sections.
#[derive(Reflect, Serialize, Deserialize, Clone, Debug)]
#[reflect(Serialize, Deserialize)]
pub struct AirfoilData {
    /// Lift coefficient as a function of the angle of attack.
    pub cl: AeroCoeff,
    /// Drag coefficient as a function of the angle of attack.
    pub cd: AeroCoeff,
    /// Pitching-moment coefficient (about the quarter-chord) as a function of
    /// the angle of attack.
    ///
    /// Default: [`AeroCoeff::Absent`]. For cambered sections, set a `Table1D`
    /// or a `Scalar` (for example, NACA 2412 has cm0 ≈ −0.05 at zero lift).
    pub cm: AeroCoeff,
}

impl Default for AirfoilData {
    fn default() -> Self {
        Self {
            cl: AeroCoeff::Placeholder,
            cd: AeroCoeff::Placeholder,
            cm: AeroCoeff::Absent,
        }
    }
}

impl AirfoilData {
    /// Applies the Viterna-Corrigan post-stall extension to CL and CD.
    ///
    /// The Viterna model uses `aspect_ratio` (AR = span / chord, for a
    /// rectangular surface). CM does not change, because no standard Viterna
    /// model exists for pitching-moment coefficients.
    ///
    /// Call this method once per airfoil, after the CSV import and before you
    /// give the data to the zone constructors. Refer to
    /// [`AeroCoeff::with_post_stall_lift`] and
    /// [`AeroCoeff::with_post_stall_drag`] for the algorithms.
    pub fn with_post_stall(self, aspect_ratio: f32) -> Self {
        Self {
            cl: self.cl.with_post_stall_lift(aspect_ratio),
            cd: self.cd.with_post_stall_drag(aspect_ratio),
            cm: self.cm,
        }
    }

    /// Changes 2-D section data into the data of a strip of a finite wing
    /// (Prandtl lifting-line theory).
    ///
    /// Call this method before [`Self::with_post_stall`], because the
    /// post-stall extension starts at the ends of the tables.
    ///
    /// The trailing vortices of a finite wing turn the local flow down by the
    /// induced angle `alpha_i`. Thus, a strip at the geometric angle `alpha`
    /// works at the effective angle `alpha_eff` of its section:
    ///
    /// ```text
    /// alpha_i   = CL / (pi * e * AR)
    /// alpha_eff = alpha - alpha_i
    /// ```
    ///
    /// For each angle breakpoint of `cl` and each Reynolds-number column, the
    /// method solves `alpha_eff + CL_2D(alpha_eff) / (pi * e * AR) = alpha`.
    /// Then it evaluates CL, CD, and CM of the section at `alpha_eff`. The
    /// breakpoints do not change.
    ///
    /// Without this method, each wing zone lifts like a section of an infinite
    /// wing: the lift curve slope is too high, and the lift at a given angle
    /// is too high.
    ///
    /// ## Arguments
    ///
    /// - `aspect_ratio`: AR of the full wing (`b^2 / S`), not of one zone.
    /// - `span_efficiency`: e of the lift distribution (1.0 for an elliptic
    ///   wing, about 0.87 for a rectangular wing with AR 7).
    ///
    /// The induced drag is not in the result. Add
    /// [`InducedDrag`](crate::components::InducedDrag) to the aircraft root.
    ///
    /// If `cl` is not a table, the method returns the data with no change.
    /// After the stall, the solution can have more than one `alpha_eff`. The
    /// method uses the lowest one (the attached-flow branch).
    ///
    /// ## Limits
    ///
    /// Lifting-line theory
    /// (<https://en.wikipedia.org/wiki/Lifting-line_theory>) is valid for:
    ///
    /// - A straight wing, with little or no sweep.
    /// - A moderate to high aspect ratio (about 4 or more).
    /// - Attached flow. Near and after the stall, the result is an estimate.
    /// - A wing far from other lifting surfaces. The method does not model the
    ///   downwash at the tail or the effect of the fuselage.
    ///
    /// The method uses one induced angle for the whole span. It does not change
    /// the lift distribution along the span, so the tip zones and the root
    /// zones get the same correction. For a swept wing or a wing with a low
    /// aspect ratio, use wing data from another method.
    pub fn with_finite_wing(self, aspect_ratio: f32, span_efficiency: f32) -> Self {
        let k = std::f32::consts::PI * span_efficiency * aspect_ratio;
        let (rows, cols): (Vec<f32>, Vec<f32>) = match &self.cl {
            AeroCoeff::Table1D { breakpoints, .. } => (breakpoints.clone(), vec![0.0]),
            AeroCoeff::Table2D { rows, cols, .. } => (rows.clone(), cols.clone()),
            _ => return self,
        };
        if k <= 0.0 || rows.len() < 2 {
            return self;
        }

        // Effective angle for each (row, column) of the CL table.
        let mut alpha_eff = vec![0.0_f32; rows.len() * cols.len()];
        for (j, &re) in cols.iter().enumerate() {
            let mapped: Vec<f32> = rows
                .iter()
                .map(|&a| a + self.cl.evaluate(a, re) / k)
                .collect();
            for (i, &alpha) in rows.iter().enumerate() {
                alpha_eff[i * cols.len() + j] = solve_effective_angle(&rows, &mapped, alpha);
            }
        }

        let shear = |coeff: &AeroCoeff| -> AeroCoeff {
            match coeff {
                AeroCoeff::Table1D { .. } | AeroCoeff::Table2D { .. } => {
                    let data: Vec<f32> = (0..rows.len() * cols.len())
                        .map(|n| coeff.evaluate(alpha_eff[n], cols[n % cols.len()]))
                        .collect();
                    if matches!(self.cl, AeroCoeff::Table1D { .. }) {
                        AeroCoeff::Table1D {
                            breakpoints: rows.clone(),
                            values: data,
                        }
                    } else {
                        AeroCoeff::Table2D {
                            rows: rows.clone(),
                            cols: cols.clone(),
                            data,
                        }
                    }
                }
                other => other.clone(),
            }
        };
        Self {
            cl: shear(&self.cl),
            cd: shear(&self.cd),
            cm: shear(&self.cm),
        }
    }

    /// Validates the structure and the contents of the three coefficient tables.
    ///
    /// It calls [`AeroCoeff::validate`] for `cl`, `cd`, and `cm`. It returns a
    /// list of problem descriptions that a person can read. An empty list
    /// means that the structure of the airfoil data is correct.
    ///
    /// `label` is a descriptive name. Each message starts with it (for
    /// example, the airfoil name, or the zone that uses the airfoil).
    pub fn validate(&self, label: &str) -> Vec<String> {
        let mut problems = Vec::new();
        problems.extend(self.cl.validate(&format!("{label}.cl")));
        problems.extend(self.cd.validate(&format!("{label}.cd")));
        problems.extend(self.cm.validate(&format!("{label}.cm")));
        problems
    }
}

/// Lowest root of `mapped(a) = alpha` on the piecewise-linear curve through
/// (`rows[i]`, `mapped[i]`). Returns the corresponding row angle (`alpha_eff`).
/// Outside the mapped range, the function extrapolates with the end offset.
fn solve_effective_angle(rows: &[f32], mapped: &[f32], alpha: f32) -> f32 {
    for i in 0..rows.len() - 1 {
        let (lo, hi) = (mapped[i], mapped[i + 1]);
        if (lo <= alpha && alpha <= hi) || (hi <= alpha && alpha <= lo) {
            let t = if hi != lo {
                (alpha - lo) / (hi - lo)
            } else {
                0.0
            };
            return rows[i] + t * (rows[i + 1] - rows[i]);
        }
    }
    let last = rows.len() - 1;
    if alpha < mapped[0] {
        alpha - (mapped[0] - rows[0])
    } else {
        alpha - (mapped[last] - rows[last])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::f32::consts::PI;

    fn linear_section() -> AirfoilData {
        // Thin-airfoil section: CL = 2 * pi * alpha, CD = 0.01 + alpha^2, CM = -0.05.
        let rows: Vec<f32> = (-10..=10).map(|d| (d as f32).to_radians()).collect();
        AirfoilData {
            cl: AeroCoeff::Table1D {
                breakpoints: rows.clone(),
                values: rows.iter().map(|a| 2.0 * PI * a).collect(),
            },
            cd: AeroCoeff::Table1D {
                breakpoints: rows.clone(),
                values: rows.iter().map(|a| 0.01 + a * a).collect(),
            },
            cm: AeroCoeff::Scalar(-0.05),
        }
    }

    /// The lift curve slope of a finite wing is `a0 / (1 + a0 / (pi * e * AR))`.
    #[test]
    fn finite_wing_reduces_lift_curve_slope() {
        let (ar, e) = (7.0, 0.9);
        let wing = linear_section().with_finite_wing(ar, e);
        let a = 4.0_f32.to_radians();
        let slope = wing.cl.evaluate(a, 1.0e6) / a;
        let expected = 2.0 * PI / (1.0 + 2.0 * PI / (PI * e * ar));
        assert!((slope - expected).abs() < 1e-3, "{slope} vs {expected}");
    }

    /// CD comes from the section at the effective angle. A constant CM does not change.
    #[test]
    fn finite_wing_evaluates_drag_at_the_effective_angle() {
        let (ar, e) = (7.0, 0.9);
        let wing = linear_section().with_finite_wing(ar, e);
        let a = 6.0_f32.to_radians();
        let cl = wing.cl.evaluate(a, 1.0e6);
        let a_eff = cl / (2.0 * PI);
        assert!((a_eff + cl / (PI * e * ar) - a).abs() < 1e-5);
        let cd = wing.cd.evaluate(a, 1.0e6);
        assert!((cd - (0.01 + a_eff * a_eff)).abs() < 2e-4, "{cd}");
        assert_eq!(wing.cm, AeroCoeff::Scalar(-0.05));
    }

    /// A non-table CL stays as it is.
    #[test]
    fn finite_wing_keeps_scalar_data() {
        let data = AirfoilData {
            cl: AeroCoeff::Scalar(0.5),
            ..Default::default()
        };
        assert_eq!(data.with_finite_wing(7.0, 0.9).cl, AeroCoeff::Scalar(0.5));
    }
}
