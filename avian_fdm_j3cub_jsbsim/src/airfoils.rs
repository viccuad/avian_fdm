//! Airfoil data for the J3 Cub preset.
//!
//! The USA-35B polar CSV was obtained from <https://foil.tools/foil/usa35b>.
//! It is embedded at compile time and parsed at startup; no runtime I/O occurs.

use avian_fdm::airfoil::foil_tools::parse_foil_tools_csv;
use avian_fdm::airfoil::AirfoilData;
use uom::si::ratio::ratio;

use crate::presets::j3cub_source::jsbsim;

/// USA-35B airfoil at Ncrit = 9 (clean atmospheric flight).
///
/// Parses the embedded `assets/usa35b/usa35b_polars.csv` (foil.tools XFoil
/// export) and returns the Ncrit=9 slice as raw polar tables.
///
/// Post-stall extension is **not** applied here. For the J3Cub wing, use
/// [`usa35b_wing`].
///
/// # Panics
///
/// Panics if the embedded CSV fails to parse. This is intentional: the CSV is
/// fixed at compile time and any corruption is a build-time defect, not a
/// recoverable runtime error.
pub fn usa35b() -> AirfoilData {
    const CSV: &str = include_str!("../assets/usa35b/usa35b_polars.csv");
    parse_foil_tools_csv(CSV)
        .expect("embedded USA-35B CSV must parse cleanly")
        .ncrit9
}

/// Aspect ratio of the full J3Cub wing: b^2 / S from the JSBSim reference values.
pub fn wing_aspect_ratio() -> f32 {
    let span = jsbsim::wing_span();
    (span * span / jsbsim::wing_area()).get::<ratio>()
}

/// Name under which the J3Cub wing airfoil ([`usa35b_wing`]) is registered in
/// the avian_fdm `AirfoilLibrary`. Wing zones from Blender refer to it in
/// `AeroZone::airfoil_name`.
pub const USA35B_WING_NAME: &str = "USA-35B";

/// Span efficiency of the lift distribution of the J3Cub wing, for the
/// lifting-line correction of the section data.
///
/// The Glauert factor tau of a rectangular wing with AR 7 is about 0.15. The
/// lift curve slope is then a0 / (1 + a0 * (1 + tau) / (pi * AR)), so e = 1 / (1 + tau).
pub const WING_LIFT_SPAN_EFFICIENCY: f32 = avian_fdm::sourced!(
    0.87,
    "Estimate: Glauert tau of about 0.15 for a rectangular wing of AR 7 (Anderson, Fundamentals of Aerodynamics, fig. 5.20); e = 1 / (1 + tau)"
);

/// USA-35B with the finite-wing correction and the post-stall extension for
/// the J3Cub wing.
///
/// The lifting-line correction ([`AirfoilData::with_finite_wing`]) makes each
/// wing zone lift like a strip of the finite J3Cub wing.
///
/// All wing zones use the aspect ratio of the full wing
/// ([`wing_aspect_ratio`]), not the aspect ratio of one panel. The cuts between
/// wing panels are not free edges, so the flow in deep stall sees one plate.
/// The extension changes the coefficients only outside the range of the polar
/// table (alpha < -20 deg or alpha > 25 deg).
pub fn usa35b_wing() -> AirfoilData {
    let ar = wing_aspect_ratio();
    usa35b()
        .with_finite_wing(ar, WING_LIFT_SPAN_EFFICIENCY)
        .with_post_stall(ar)
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;
    use avian_fdm::components::aero_coeff::AeroCoeff;
    use std::f32::consts::PI;

    #[test]
    fn usa35b_parses_ok() {
        let foil = usa35b();
        // Both CL and CD must be Table2D after parsing the full CSV.
        assert!(
            matches!(foil.cl, AeroCoeff::Table2D { .. }),
            "USA-35B CL should be Table2D"
        );
        assert!(
            matches!(foil.cd, AeroCoeff::Table2D { .. }),
            "USA-35B CD should be Table2D"
        );
    }

    #[test]
    fn usa35b_validate_clean() {
        let foil = usa35b();
        let issues = foil.validate("USA-35B");
        assert!(
            issues.is_empty(),
            "USA-35B should have no validation issues: {issues:?}"
        );
    }

    /// Smoke-test that post-stall extension works on the real data.
    #[test]
    fn usa35b_with_post_stall_extends_to_pi() {
        let viterna_cl_at_90_deg = avian_fdm::sourced!(
            0.0,
            "Viterna and Corrigan 1982, NASA CP-2230: CL = A1 * sin(2 * alpha) + A2 * cos(alpha)^2 / sin(alpha)"
        );
        let reynolds_number = 1_000_000.0;
        let cl_tolerance = 0.2;

        let cl_90 = usa35b_wing().cl.evaluate(PI / 2.0, reynolds_number);
        assert!(
            (cl_90 - viterna_cl_at_90_deg).abs() < cl_tolerance,
            "CL at 90 deg after post-stall extension should be near 0, got {cl_90}"
        );
    }

    /// A wing zone with the AR of one panel (about 1.1) gets a CD at 90 deg that
    /// is about 0.1 lower. The CD tolerance is much smaller, so the test finds it.
    #[test]
    fn usa35b_wing_uses_full_wing_aspect_ratio() {
        let full_wing_ar = avian_fdm::sourced!(
            6.96,
            "JSBSim:J3Cub.xml: metrics/wingspan^2 / metrics/wingarea = 35.25^2 / 178.50, rounded"
        );
        let viterna_cd_max_at_zero_ar = avian_fdm::sourced!(
            1.11,
            "Viterna and Corrigan 1982, NASA CP-2230: CD_max = 1.11 + 0.018 * AR"
        );
        let viterna_cd_max_per_ar = avian_fdm::sourced!(
            0.018,
            "Viterna and Corrigan 1982, NASA CP-2230: CD_max = 1.11 + 0.018 * AR"
        );
        let reynolds_number = 1_000_000.0;
        // `full_wing_ar` has two decimals.
        let ar_tolerance = 0.01;
        let cd_tolerance = 0.01;

        let ar = wing_aspect_ratio();
        assert!(
            (ar - full_wing_ar).abs() < ar_tolerance,
            "wing AR = {ar}, expected {full_wing_ar}"
        );
        let cd_90 = usa35b_wing().cd.evaluate(PI / 2.0, reynolds_number);
        let expected = viterna_cd_max_at_zero_ar + viterna_cd_max_per_ar * ar;
        assert!(
            (cd_90 - expected).abs() < cd_tolerance,
            "CD at 90 deg = {cd_90}, expected {expected}"
        );
    }
}
