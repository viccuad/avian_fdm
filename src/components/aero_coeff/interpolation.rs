//! [`AeroCoeff::sample`], [`AeroCoeff::evaluate`], bilinear interpolation, and
//! the clamp helper function.

use crate::math::lerp_1d;

use super::types::{AeroCoeff, CoeffFlags, CoeffSample};

/// Clamps `v` to `[lo, hi]`. Returns `flag` if the clamp changes the value.
fn clamp_flagged(v: f32, (lo, hi): (f32, f32), flag: CoeffFlags) -> (f32, CoeffFlags) {
    if v < lo {
        (lo, flag)
    } else if v > hi {
        (hi, flag)
    } else {
        (v, CoeffFlags::default())
    }
}

/// The first and the last breakpoint of a table axis. `None` if the axis is
/// empty.
fn axis_range(axis: &[f32]) -> Option<(f32, f32)> {
    Some((*axis.first()?, *axis.last()?))
}

/// Bilinear interpolation in a flat, row-major 2-D table.
/// The caller must clamp `angle_rad` and `re` to their ranges first.
pub(super) fn bilerp(angle_rad: f32, re: f32, rows: &[f32], cols: &[f32], data: &[f32]) -> f32 {
    let nc = cols.len();

    // saturating_sub(2) handles the degenerate case of a single row or a single column.
    let ri = rows
        .partition_point(|&r| r <= angle_rad)
        .saturating_sub(1)
        .min(rows.len().saturating_sub(2));
    let ci = cols
        .partition_point(|&c| c <= re)
        .saturating_sub(1)
        .min(cols.len().saturating_sub(2));

    // If there is only one row or one column, the "next" index is the same, and t = 0.
    let ri1 = (ri + 1).min(rows.len() - 1);
    let ci1 = (ci + 1).min(cols.len() - 1);

    let ta = if rows[ri1] != rows[ri] {
        (angle_rad - rows[ri]) / (rows[ri1] - rows[ri])
    } else {
        0.0
    };
    let tr = if cols[ci1] != cols[ci] {
        (re - cols[ci]) / (cols[ci1] - cols[ci])
    } else {
        0.0
    };

    let v00 = data[ri * nc + ci];
    let v01 = data[ri * nc + ci1];
    let v10 = data[ri1 * nc + ci];
    let v11 = data[ri1 * nc + ci1];

    let v0 = v00 + tr * (v01 - v00); // interpolate along Re at lower angle row
    let v1 = v10 + tr * (v11 - v10); // interpolate along Re at upper angle row
    v0 + ta * (v1 - v0) // interpolate along angle
}

impl AeroCoeff {
    /// Evaluates the coefficient at the given primary angle (rad) and Reynolds
    /// number. Returns the value and the problems of the evaluation.
    ///
    /// The primary angle is the first axis of the table:
    /// - For CL, CD, CM, Croll, and Cn: give the local angle of attack `alpha_local`.
    /// - For CY (side force): give the local sideslip angle `beta_local`.
    ///
    /// The result for each variant:
    /// - [`AeroCoeff::Absent`] gives `0.0` (does not apply, by design).
    /// - [`AeroCoeff::Placeholder`] gives `0.0`.
    ///   [`FdmError::PlaceholderCoefficient`](crate::error::FdmError::PlaceholderCoefficient)
    ///   reports it once for each zone.
    /// - [`AeroCoeff::Scalar`] gives the constant. It ignores both inputs.
    /// - [`AeroCoeff::Table1D`] gives a linear interpolation on `angle_rad`. It
    ///   ignores `re`. If the angle is out of range, it uses the first or last
    ///   breakpoint and sets [`CoeffFlags::ANGLE_CLAMPED`].
    /// - [`AeroCoeff::Table2D`] gives a bilinear interpolation on
    ///   `(angle_rad, re)`. It clamps each axis independently. It sets
    ///   [`CoeffFlags::ANGLE_CLAMPED`] or [`CoeffFlags::RE_CLAMPED`] for each
    ///   clamped axis.
    ///
    /// It does not log, and it never panics in release builds. For a
    /// degenerate table (no breakpoints), it returns `0.0` with no flag.
    /// [`FdmError::InvalidAeroZone`](crate::error::FdmError::InvalidAeroZone)
    /// reports such a table.
    ///
    /// The FDM logs a clamp once for each zone and coefficient.
    pub fn sample(&self, angle_rad: f32, re: f32) -> CoeffSample {
        let none = CoeffFlags::default();
        match self {
            AeroCoeff::Absent | AeroCoeff::Placeholder => CoeffSample {
                value: 0.0,
                flags: none,
            },
            AeroCoeff::Scalar(v) => CoeffSample {
                value: *v,
                flags: none,
            },
            AeroCoeff::Table1D {
                breakpoints,
                values,
            } => {
                let Some(range) = axis_range(breakpoints) else {
                    return CoeffSample {
                        value: 0.0,
                        flags: none,
                    };
                };
                let (angle_rad, flags) = clamp_flagged(angle_rad, range, CoeffFlags::ANGLE_CLAMPED);
                CoeffSample {
                    value: lerp_1d(angle_rad, breakpoints, values),
                    flags,
                }
            }
            AeroCoeff::Table2D { rows, cols, data } => {
                let (Some(row_range), Some(col_range)) = (axis_range(rows), axis_range(cols))
                else {
                    return CoeffSample {
                        value: 0.0,
                        flags: none,
                    };
                };
                let (angle_rad, angle_flags) =
                    clamp_flagged(angle_rad, row_range, CoeffFlags::ANGLE_CLAMPED);
                let (re, re_flags) = clamp_flagged(re, col_range, CoeffFlags::RE_CLAMPED);
                CoeffSample {
                    value: bilerp(angle_rad, re, rows, cols, data),
                    flags: angle_flags | re_flags,
                }
            }
        }
    }

    /// Evaluates the coefficient at the given primary angle (rad) and Reynolds
    /// number. It is the same as `self.sample(angle_rad, re).value`.
    ///
    /// Refer to [`sample`](Self::sample) for the result of each variant. To
    /// find out if the inputs were outside the table, call `sample`.
    #[inline]
    pub fn evaluate(&self, angle_rad: f32, re: f32) -> f32 {
        self.sample(angle_rad, re).value
    }

    /// The range of the primary angle (rad) of a table. `None` for a variant
    /// without a table, and for an empty table.
    pub(crate) fn angle_range(&self) -> Option<(f32, f32)> {
        match self {
            AeroCoeff::Table1D { breakpoints, .. } => axis_range(breakpoints),
            AeroCoeff::Table2D { rows, .. } => axis_range(rows),
            AeroCoeff::Absent | AeroCoeff::Placeholder | AeroCoeff::Scalar(_) => None,
        }
    }

    /// The range of the Reynolds number of a [`AeroCoeff::Table2D`]. `None`
    /// for the other variants, and for an empty table.
    pub(crate) fn re_range(&self) -> Option<(f32, f32)> {
        match self {
            AeroCoeff::Table2D { cols, .. } => axis_range(cols),
            AeroCoeff::Absent
            | AeroCoeff::Placeholder
            | AeroCoeff::Scalar(_)
            | AeroCoeff::Table1D { .. } => None,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn scalar_returns_value() {
        let c = AeroCoeff::Scalar(0.5);
        assert_eq!(c.evaluate(99.0, 99.0), 0.5);
        assert_eq!(c.evaluate(-99.0, 0.0), 0.5);
    }

    #[test]
    fn table1d_exact_breakpoint() {
        let c = AeroCoeff::Table1D {
            breakpoints: vec![0.0, 0.1, 0.2],
            values: vec![0.0, 1.0, 2.0],
        };
        assert!((c.evaluate(0.1, 0.0) - 1.0).abs() < 1e-12);
    }

    #[test]
    fn table1d_midpoint() {
        let c = AeroCoeff::Table1D {
            breakpoints: vec![0.0, 0.2],
            values: vec![0.0, 2.0],
        };
        assert!((c.evaluate(0.1, 0.0) - 1.0).abs() < 1e-12);
    }

    #[test]
    fn table1d_clamp_below() {
        let c = AeroCoeff::Table1D {
            breakpoints: vec![0.1, 0.2],
            values: vec![10.0, 20.0],
        };
        assert!((c.evaluate(-1.0, 0.0) - 10.0).abs() < 1e-12);
    }

    #[test]
    fn table1d_clamp_above() {
        let c = AeroCoeff::Table1D {
            breakpoints: vec![0.1, 0.2],
            values: vec![10.0, 20.0],
        };
        assert!((c.evaluate(99.0, 0.0) - 20.0).abs() < 1e-12);
    }

    #[test]
    fn table2d_exact_corner() {
        let c = AeroCoeff::Table2D {
            rows: vec![0.0, 1.0],
            cols: vec![0.0, 1.0],
            data: vec![1.0, 2.0, 3.0, 4.0],
        };
        assert!((c.evaluate(0.0, 0.0) - 1.0).abs() < 1e-12);
        assert!((c.evaluate(0.0, 1.0) - 2.0).abs() < 1e-12);
        assert!((c.evaluate(1.0, 0.0) - 3.0).abs() < 1e-12);
        assert!((c.evaluate(1.0, 1.0) - 4.0).abs() < 1e-12);
    }

    #[test]
    fn table2d_midpoint_alpha() {
        let c = AeroCoeff::Table2D {
            rows: vec![0.0, 1.0],
            cols: vec![1e6],
            data: vec![0.0, 1.0],
        };
        assert!((c.evaluate(0.5, 1e6) - 0.5).abs() < 1e-12);
    }

    #[test]
    fn table2d_midpoint_both() {
        let c = AeroCoeff::Table2D {
            rows: vec![0.0, 1.0],
            cols: vec![0.0, 1.0],
            data: vec![0.0, 0.0, 0.0, 4.0],
        };
        assert!((c.evaluate(0.5, 0.5) - 1.0).abs() < 1e-12);
    }

    #[test]
    fn table2d_clamp_both_axes() {
        let c = AeroCoeff::Table2D {
            rows: vec![0.0, 1.0],
            cols: vec![0.0, 1.0],
            data: vec![1.0, 2.0, 3.0, 4.0],
        };
        let v = c.evaluate(-99.0, 99.0);
        assert!((v - 2.0).abs() < 1e-12);
    }

    #[test]
    fn table2d_single_row() {
        let c = AeroCoeff::Table2D {
            rows: vec![0.0, 1.0],
            cols: vec![1e6],
            data: vec![0.5, 0.5],
        };
        assert!((c.evaluate(0.5, 1e6) - 0.5).abs() < 1e-12);
    }

    #[test]
    fn table1d_empty_returns_zero() {
        let c = AeroCoeff::Table1D {
            breakpoints: vec![],
            values: vec![],
        };
        assert_eq!(c.evaluate(0.0, 0.0), 0.0);
    }

    /// A single-breakpoint Table1D must return that value for any input.
    #[test]
    fn table1d_single_breakpoint_returns_value() {
        let c = AeroCoeff::Table1D {
            breakpoints: vec![0.3],
            values: vec![7.5],
        };
        assert!((c.evaluate(0.3, 0.0) - 7.5).abs() < 1e-12, "exact hit");
        assert!((c.evaluate(-5.0, 0.0) - 7.5).abs() < 1e-12, "clamped below");
        assert!((c.evaluate(99.0, 0.0) - 7.5).abs() < 1e-12, "clamped above");
    }

    /// Table2D with a single Re column must handle the degenerate
    /// `cols[ci1] == cols[ci]` case without dividing by zero.
    #[test]
    fn table2d_single_re_column_no_panic() {
        let c = AeroCoeff::Table2D {
            rows: vec![0.0, 1.0],
            cols: vec![1e6],
            data: vec![0.0, 2.0],
        };
        assert!((c.evaluate(0.0, 1e6) - 0.0).abs() < 1e-12);
        assert!((c.evaluate(1.0, 1e6) - 2.0).abs() < 1e-12);
        assert!(
            (c.evaluate(0.5, 1e6) - 1.0).abs() < 1e-12,
            "midpoint on alpha"
        );
        assert!(
            (c.evaluate(0.5, 999.0) - 1.0).abs() < 1e-12,
            "Re clamped to only column"
        );
    }

    #[test]
    fn placeholder_evaluates_to_zero() {
        assert_eq!(AeroCoeff::Placeholder.evaluate(0.3, 1e6), 0.0);
        assert_eq!(AeroCoeff::Placeholder.evaluate(-1.0, 2e6), 0.0);
    }

    #[test]
    fn absent_evaluates_to_zero_silently() {
        assert_eq!(AeroCoeff::Absent.evaluate(0.3, 1e6), 0.0);
        assert_eq!(AeroCoeff::Absent.evaluate(-1.0, 2e6), 0.0);
    }

    fn table1d() -> AeroCoeff {
        AeroCoeff::Table1D {
            breakpoints: vec![-0.2, 0.0, 0.2],
            values: vec![-1.0, 0.0, 1.0],
        }
    }

    fn table2d() -> AeroCoeff {
        AeroCoeff::Table2D {
            rows: vec![-0.2, 0.2],
            cols: vec![1e5, 1e6],
            data: vec![-1.0, -2.0, 1.0, 2.0],
        }
    }

    const RE_INSIDE: f32 = 5e5;

    #[test]
    fn sample_flags_an_angle_below_and_above_the_table() {
        for coeff in [table1d(), table2d()] {
            for angle_rad in [-1.0, 1.0] {
                assert_eq!(
                    coeff.sample(angle_rad, RE_INSIDE).flags,
                    CoeffFlags::ANGLE_CLAMPED,
                    "{coeff:?} at {angle_rad} rad"
                );
            }
        }
    }

    #[test]
    fn sample_flags_a_reynolds_number_outside_a_table2d() {
        let coeff = table2d();
        for re in [1e4, 1e7] {
            assert_eq!(coeff.sample(0.0, re).flags, CoeffFlags::RE_CLAMPED);
        }
        let both = coeff.sample(1.0, 1e7).flags;
        assert!(both.contains(CoeffFlags::ANGLE_CLAMPED | CoeffFlags::RE_CLAMPED));
    }

    /// A Table1D ignores the Reynolds number, so it never clamps it.
    #[test]
    fn sample_does_not_flag_the_reynolds_number_of_a_table1d() {
        assert!(table1d().sample(0.1, 1e9).flags.is_empty());
    }

    #[test]
    fn sample_gives_no_flag_inside_the_table_and_without_a_table() {
        for coeff in [
            table1d(),
            table2d(),
            AeroCoeff::Absent,
            AeroCoeff::Placeholder,
            AeroCoeff::Scalar(0.5),
        ] {
            assert!(
                coeff.sample(0.1, RE_INSIDE).flags.is_empty(),
                "{coeff:?} inside"
            );
        }
        for coeff in [
            AeroCoeff::Absent,
            AeroCoeff::Placeholder,
            AeroCoeff::Scalar(0.5),
        ] {
            assert!(
                coeff.sample(99.0, 1e9).flags.is_empty(),
                "{coeff:?} outside"
            );
        }
    }

    #[test]
    fn sample_and_evaluate_give_the_same_value() {
        let empty = AeroCoeff::Table1D {
            breakpoints: vec![],
            values: vec![],
        };
        for coeff in [
            table1d(),
            table2d(),
            empty,
            AeroCoeff::Absent,
            AeroCoeff::Placeholder,
            AeroCoeff::Scalar(0.5),
        ] {
            for (angle_rad, re) in [(-1.0, 1e4), (0.1, RE_INSIDE), (1.0, 1e7)] {
                assert_eq!(
                    coeff.sample(angle_rad, re).value,
                    coeff.evaluate(angle_rad, re),
                    "{coeff:?} at ({angle_rad}, {re})"
                );
            }
        }
    }

    #[test]
    fn table_ranges() {
        assert_eq!(table1d().angle_range(), Some((-0.2, 0.2)));
        assert_eq!(table1d().re_range(), None);
        assert_eq!(table2d().angle_range(), Some((-0.2, 0.2)));
        assert_eq!(table2d().re_range(), Some((1e5, 1e6)));
        assert_eq!(AeroCoeff::Scalar(0.5).angle_range(), None);
    }
}
