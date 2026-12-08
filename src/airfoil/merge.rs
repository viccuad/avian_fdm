//! Pure merge of airfoil data into an [`AeroZone`].

use crate::components::aero_coeff::AeroCoeff;
use crate::components::AeroZone;

use super::types::AirfoilData;

/// Replaces each [`AeroCoeff::Placeholder`] in `cl`, `cd`, and `cm` with the
/// data of the airfoil.
///
/// An explicit (non-`Placeholder`) field stays the same. The airfoil has no
/// `cy`, `croll`, or `cn` data, so these fields always stay the same.
pub(crate) fn fill_airfoil_placeholders(zone: &mut AeroZone, data: &AirfoilData) {
    for (field, airfoil) in [
        (&mut zone.cl, &data.cl),
        (&mut zone.cd, &data.cd),
        (&mut zone.cm, &data.cm),
    ] {
        if matches!(field, AeroCoeff::Placeholder) {
            *field = airfoil.clone();
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const AIRFOIL_CL: f32 = 5.0;
    const AIRFOIL_CD: f32 = 0.02;
    const AIRFOIL_CM: f32 = -0.05;

    fn airfoil() -> AirfoilData {
        AirfoilData {
            cl: AeroCoeff::Scalar(AIRFOIL_CL),
            cd: AeroCoeff::Scalar(AIRFOIL_CD),
            cm: AeroCoeff::Scalar(AIRFOIL_CM),
        }
    }

    fn placeholder_zone() -> AeroZone {
        AeroZone {
            cl: AeroCoeff::Placeholder,
            cd: AeroCoeff::Placeholder,
            cm: AeroCoeff::Placeholder,
            ..Default::default()
        }
    }

    #[test]
    fn placeholder_fields_get_the_airfoil_data() {
        let mut zone = placeholder_zone();
        fill_airfoil_placeholders(&mut zone, &airfoil());
        assert_eq!(zone.cl, AeroCoeff::Scalar(AIRFOIL_CL));
        assert_eq!(zone.cd, AeroCoeff::Scalar(AIRFOIL_CD));
        assert_eq!(zone.cm, AeroCoeff::Scalar(AIRFOIL_CM));
    }

    #[test]
    fn explicit_fields_stay_the_same() {
        let explicit_cl = AeroCoeff::Scalar(1.2);
        let explicit_cd = AeroCoeff::Scalar(0.1);
        let mut zone = AeroZone {
            cl: explicit_cl.clone(),
            cd: explicit_cd.clone(),
            cm: AeroCoeff::Absent,
            ..Default::default()
        };
        fill_airfoil_placeholders(&mut zone, &airfoil());
        assert_eq!(zone.cl, explicit_cl);
        assert_eq!(zone.cd, explicit_cd);
        assert_eq!(zone.cm, AeroCoeff::Absent);
    }

    /// The airfoil has no side-force or lateral moment data. Thus, a
    /// `Placeholder` in these fields stays, and the runtime check reports it.
    #[test]
    fn lateral_fields_stay_the_same() {
        let mut zone = AeroZone {
            cy: AeroCoeff::Placeholder,
            croll: AeroCoeff::Placeholder,
            cn: AeroCoeff::Placeholder,
            ..placeholder_zone()
        };
        fill_airfoil_placeholders(&mut zone, &airfoil());
        assert_eq!(zone.cy, AeroCoeff::Placeholder);
        assert_eq!(zone.croll, AeroCoeff::Placeholder);
        assert_eq!(zone.cn, AeroCoeff::Placeholder);
    }
}
