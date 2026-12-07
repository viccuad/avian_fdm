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
