//! J3Cub source data in the units of each source.
//!
//! avian_fdm uses SI `f32` values in all public fields. The J3Cub sources use
//! other units. For example, JSBSim uses in, ft, ft^2, lb, and slug*ft^2. This
//! module keeps each value in its source unit with [`uom`]. Convert a value to
//! SI with `.get::<unit>()` only where the code calls avian_fdm. Do not write a
//! conversion factor by hand.
//!
//! `uom` cannot make a quantity in a `const`. Thus, each value is a function.
//!
//! ## Frames
//!
//! JSBSim gives locations in its structural frame: +X aft, +Y right, +Z up,
//! in inches. The J3Cub Blender model uses the same frame in metres. The wing
//! leading edge is at x = 0 in both. avian_fdm uses the SAE body frame:
//! +X forward, +Y right, +Z down. See [`StructuralLocation`].
//!
//! # Example
//!
//! ```
//! use avian_fdm_j3cub_jsbsim::presets::j3cub_source::jsbsim;
//! use uom::si::area::square_meter;
//!
//! let wing_area_m2: f32 = jsbsim::wing_area().get::<square_meter>();
//! assert!((wing_area_m2 - 16.5832).abs() < 1e-3);
//! ```

use bevy_math::Vec3;
use uom::si::f32::{Length, Mass, MomentOfInertia};
use uom::si::length::{inch, meter};

/// Units that `uom` 0.38 does not define.
// The coefficients are the exact uom values of `slug` and `square_foot`.
// TODO remove this code when uom ships https://github.com/iliekturtles/uom/pull/571
#[allow(clippy::excessive_precision)]
pub mod units {
    unit! {
        system: uom::si;
        quantity: uom::si::moment_of_inertia;

        // slug x ft^2, from the uom coefficients of `slug` and `square_foot`.
        @slug_square_foot: 1.459_390_E1 * 9.290_304_E-2; "slug*ft^2", "slug square foot",
            "slug square feet";
    }
}

/// A location in the JSBSim structural frame (+X aft, +Y right, +Z up).
#[derive(Clone, Copy, Debug)]
pub struct StructuralLocation {
    /// Distance aft of the origin.
    pub x: Length,
    /// Distance to the right of the origin.
    pub y: Length,
    /// Distance above the origin.
    pub z: Length,
}

impl StructuralLocation {
    /// Makes a location from JSBSim values in inches.
    pub fn inches(x: f32, y: f32, z: f32) -> Self {
        Self {
            x: Length::new::<inch>(x),
            y: Length::new::<inch>(y),
            z: Length::new::<inch>(z),
        }
    }

    /// The same location in metres, in the frame of the J3Cub Blender model.
    pub fn blender_m(self) -> Vec3 {
        Vec3::new(
            self.x.get::<meter>(),
            self.y.get::<meter>(),
            self.z.get::<meter>(),
        )
    }

    /// The offset from `origin` to this location in the avian_fdm body frame
    /// (SAE: +X forward, +Y right, +Z down), in metres.
    pub fn body_offset_from_m(self, origin: StructuralLocation) -> Vec3 {
        Vec3::new(
            -(self.x - origin.x).get::<meter>(),
            (self.y - origin.y).get::<meter>(),
            -(self.z - origin.z).get::<meter>(),
        )
    }
}

/// A point mass at a location.
#[derive(Clone, Copy, Debug)]
pub struct PointMass {
    /// The mass.
    pub mass: Mass,
    /// The location in the JSBSim structural frame.
    pub location: StructuralLocation,
}

/// Moments and the product of inertia about the CG, as JSBSim gives them.
#[derive(Clone, Copy, Debug)]
pub struct Inertia {
    /// Moment of inertia about the x axis.
    pub ixx: MomentOfInertia,
    /// Moment of inertia about the y axis.
    pub iyy: MomentOfInertia,
    /// Moment of inertia about the z axis.
    pub izz: MomentOfInertia,
    /// Product of inertia `ixz` with the JSBSim sign convention.
    pub ixz: MomentOfInertia,
}

/// Mass, CG, and inertia of one aircraft configuration.
#[derive(Clone, Copy, Debug)]
pub struct MassProperties {
    /// Total mass.
    pub mass: Mass,
    /// CG location.
    pub cg: StructuralLocation,
    /// Inertia about the CG.
    pub inertia: Inertia,
}

/// Data from the JSBSim J3Cub model (`github.com/wlbragg/J3Cub`, commit `49229e2`).
pub mod jsbsim {
    use super::units::slug_square_foot;
    use super::{Inertia, MassProperties, PointMass, StructuralLocation};
    use avian_fdm::sourced;
    use uom::si::angle::radian;
    use uom::si::angular_velocity::revolution_per_minute;
    use uom::si::area::square_foot;
    use uom::si::f32::{Angle, AngularVelocity, Area, Length, Mass, MomentOfInertia, Power};
    use uom::si::length::{foot, inch};
    use uom::si::mass::pound;
    use uom::si::power::horsepower;

    fn slug_ft2(value: f32) -> MomentOfInertia {
        MomentOfInertia::new::<slug_square_foot>(value)
    }

    /// Reference wing area.
    pub fn wing_area() -> Area {
        Area::new::<square_foot>(sourced!(178.50, "JSBSim:J3Cub.xml: metrics/wingarea"))
    }

    /// Wing span.
    pub fn wing_span() -> Length {
        Length::new::<foot>(sourced!(35.25, "JSBSim:J3Cub.xml: metrics/wingspan"))
    }

    /// Mean aerodynamic chord.
    pub fn chord() -> Length {
        Length::new::<foot>(sourced!(5.25, "JSBSim:J3Cub.xml: metrics/chord"))
    }

    /// Wing incidence. The XML value has no unit attribute, so JSBSim reads it in radians.
    pub fn wing_incidence() -> Angle {
        Angle::new::<radian>(sourced!(0.0349, "JSBSim:J3Cub.xml: metrics/wing_incidence"))
    }

    /// Horizontal tail area.
    pub fn htail_area() -> Area {
        Area::new::<square_foot>(sourced!(24.50, "JSBSim:J3Cub.xml: metrics/htailarea"))
    }

    /// Horizontal tail arm.
    pub fn htail_arm() -> Length {
        Length::new::<foot>(sourced!(13.20, "JSBSim:J3Cub.xml: metrics/htailarm"))
    }

    /// Vertical tail area.
    pub fn vtail_area() -> Area {
        Area::new::<square_foot>(sourced!(10.20, "JSBSim:J3Cub.xml: metrics/vtailarea"))
    }

    /// Vertical tail arm.
    pub fn vtail_arm() -> Length {
        Length::new::<foot>(sourced!(13.40, "JSBSim:J3Cub.xml: metrics/vtailarm"))
    }

    /// Aerodynamic reference point (`AERORP`).
    pub fn aero_reference_point() -> StructuralLocation {
        sourced!(
            StructuralLocation::inches(18.90, 0.0, 0.0),
            "JSBSim:J3Cub.xml: metrics/location AERORP"
        )
    }

    /// Empty aircraft: `emptywt`, the CG, and the inertia of `mass_balance`.
    ///
    /// The inertia is about the empty CG. JSBSim adds the pointmasses and the
    /// tanks to it with the parallel-axis theorem.
    pub fn empty() -> MassProperties {
        MassProperties {
            mass: Mass::new::<pound>(sourced!(760.00, "JSBSim:J3Cub.xml: mass_balance/emptywt")),
            cg: sourced!(
                StructuralLocation::inches(13.80, 0.00, -23.23),
                "JSBSim:J3Cub.xml: mass_balance/location CG"
            ),
            inertia: Inertia {
                ixx: slug_ft2(sourced!(538.01, "JSBSim:J3Cub.xml: mass_balance/ixx")),
                iyy: slug_ft2(sourced!(386.81, "JSBSim:J3Cub.xml: mass_balance/iyy")),
                izz: slug_ft2(sourced!(871.03, "JSBSim:J3Cub.xml: mass_balance/izz")),
                ixz: slug_ft2(0.0),
            },
        }
    }

    /// Loaded aircraft as JSBSim runs it: empty, pilot, 65 lb of fuel, and the
    /// default wheels.
    ///
    /// JSBSim 1.2.4 reports these values after the first step. See
    /// `tests/probe_jsbsim_mass.py`.
    // Keep all the digits that the probe prints, so that the source value stays unchanged.
    #[allow(clippy::excessive_precision)]
    pub fn loaded() -> MassProperties {
        MassProperties {
            mass: Mass::new::<pound>(sourced!(
                1030.000000,
                "JSBSim probe 2026-10-28: inertia/weight-lbs"
            )),
            cg: StructuralLocation::inches(
                sourced!(15.047670, "JSBSim probe 2026-10-28: inertia/cg-x-in"),
                sourced!(0.0, "JSBSim probe 2026-10-28: inertia/cg-y-in"),
                sourced!(-26.370728, "JSBSim probe 2026-10-28: inertia/cg-z-in"),
            ),
            inertia: Inertia {
                ixx: slug_ft2(sourced!(
                    556.181632,
                    "JSBSim probe 2026-10-28: inertia/ixx-slugs_ft2"
                )),
                iyy: slug_ft2(sourced!(
                    428.329073,
                    "JSBSim probe 2026-10-28: inertia/iyy-slugs_ft2"
                )),
                izz: slug_ft2(sourced!(
                    907.924471,
                    "JSBSim probe 2026-10-28: inertia/izz-slugs_ft2"
                )),
                ixz: slug_ft2(sourced!(
                    3.341658,
                    "JSBSim probe 2026-10-28: inertia/ixz-slugs_ft2"
                )),
            },
        }
    }

    /// The pilot in the back seat.
    pub fn pilot() -> PointMass {
        PointMass {
            mass: Mass::new::<pound>(sourced!(180.0, "JSBSim:J3Cub.xml: pointmass Back seat")),
            location: sourced!(
                StructuralLocation::inches(34.00, 0.00, -34.24),
                "JSBSim:J3Cub.xml: pointmass Back seat"
            ),
        }
    }

    /// The fuel in tank 0, the fuselage tank behind the firewall.
    pub fn fuel() -> PointMass {
        PointMass {
            mass: Mass::new::<pound>(sourced!(65.00, "JSBSim:J3Cub.xml: tank 0 contents")),
            location: sourced!(
                StructuralLocation::inches(-17.51, 0.00, -27.09),
                "JSBSim:J3Cub.xml: tank 0 location"
            ),
        }
    }

    /// One default main wheel (rim and tyre). `side` is -1 for left and +1 for right.
    ///
    /// JSBSim excludes the wheels from `emptywt`. `Systems/bushkit.xml` sets
    /// their pointmass weights.
    pub fn main_wheel(side: f32) -> PointMass {
        PointMass {
            mass: Mass::new::<pound>(sourced!(
                12.5,
                "JSBSim:J3Cub.xml: pointmass Default left/right wheel, set by Systems/bushkit.xml"
            )),
            location: sourced!(
                StructuralLocation::inches(1.17, side * 35.43, -63.32),
                "JSBSim:J3Cub.xml: pointmass Default left/right wheel"
            ),
        }
    }

    /// Engine location. JSBSim ignores it and applies the thrust at the
    /// thruster location. The exploratory preset places its engine zone here.
    pub fn engine_location() -> StructuralLocation {
        sourced!(
            StructuralLocation::inches(-37.52, 0.00, -25.96),
            "JSBSim:J3Cub.xml: engine Continental A-65-8, location"
        )
    }

    /// Thruster (propeller hub) location. JSBSim ignores the engine location.
    pub fn thruster_location() -> StructuralLocation {
        sourced!(
            StructuralLocation::inches(-54.53, 0.00, -19.92),
            "JSBSim:J3Cub.xml: engine Continental A-65-8, thruster location"
        )
    }

    /// Maximum power of the Continental A-65-8.
    pub fn engine_max_power() -> Power {
        Power::new::<horsepower>(sourced!(
            65.0,
            "JSBSim:Engines/Continental A-65-8.xml: maxhp"
        ))
    }

    /// Maximum rpm of the Continental A-65-8.
    pub fn engine_max_rpm() -> AngularVelocity {
        AngularVelocity::new::<revolution_per_minute>(sourced!(
            2300.0,
            "JSBSim:Engines/Continental A-65-8.xml: maxrpm"
        ))
    }

    /// Propeller diameter.
    pub fn propeller_diameter() -> Length {
        Length::new::<inch>(sourced!(
            74.0,
            "JSBSim:Engines/prop_74in_2f_NACA_15-30deg-65hp.xml: diameter"
        ))
    }
}

/// Reference wing data from <https://foil.tools/community/ref-piper-j3-cub>.
pub mod foil_tools {
    use avian_fdm::sourced;
    use uom::si::area::square_millimeter;
    use uom::si::f32::{Area, Length};
    use uom::si::length::millimeter;

    /// Wing span.
    pub fn wing_span() -> Length {
        Length::new::<millimeter>(sourced!(10730.0, "foil.tools: ref-piper-j3-cub, Span"))
    }

    /// Wing area.
    pub fn wing_area() -> Area {
        Area::new::<square_millimeter>(sourced!(16_577_850.0, "foil.tools: ref-piper-j3-cub, Area"))
    }

    /// Mean aerodynamic chord.
    pub fn mac() -> Length {
        Length::new::<millimeter>(sourced!(1545.0, "foil.tools: ref-piper-j3-cub, MAC"))
    }
}

#[cfg(test)]
mod tests {
    use super::units::slug_square_foot;
    use super::*;
    use uom::si::area::square_meter;
    use uom::si::mass::kilogram;
    use uom::si::moment_of_inertia::kilogram_square_meter;

    fn close(a: f32, b: f32, tol: f32) -> bool {
        (a - b).abs() <= tol
    }

    #[test]
    fn slug_square_foot_is_slug_times_square_foot() {
        let one = MomentOfInertia::new::<slug_square_foot>(1.0);
        assert!(close(one.get::<kilogram_square_meter>(), 1.355_818, 1e-5));
    }

    #[test]
    fn known_conversions() {
        assert!(close(jsbsim::fuel().mass.get::<kilogram>(), 29.4835, 1e-3));
        assert!(close(
            jsbsim::wing_area().get::<square_meter>(),
            16.5832,
            1e-3
        ));
        assert!(close(jsbsim::wing_span().get::<meter>(), 10.7442, 1e-4));
        assert!(close(jsbsim::chord().get::<meter>(), 1.6002, 1e-4));
        let empty = jsbsim::empty();
        assert!(close(
            empty.inertia.ixx.get::<kilogram_square_meter>(),
            729.4,
            0.1
        ));
    }

    #[test]
    fn structural_frame_to_body_frame() {
        let cg = jsbsim::empty().cg;
        // The thruster is forward of and above the CG.
        let prop = jsbsim::thruster_location().body_offset_from_m(cg);
        assert!(prop.x > 1.7 && prop.x < 1.8, "prop x = {}", prop.x);
        assert!(prop.z < 0.0, "prop z = {}", prop.z);
        let blender = cg.blender_m();
        assert!(close(blender.x, 0.351, 1e-3) && close(blender.z, -0.590, 1e-3));
    }

    /// The loaded values of the probe agree with a parallel-axis calculation
    /// from the empty values and the JSBSim pointmasses.
    #[test]
    fn loaded_agrees_with_parallel_axis_sum() {
        let parts = [
            (jsbsim::empty().mass, jsbsim::empty().cg),
            (jsbsim::pilot().mass, jsbsim::pilot().location),
            (jsbsim::fuel().mass, jsbsim::fuel().location),
            (
                jsbsim::main_wheel(-1.0).mass,
                jsbsim::main_wheel(-1.0).location,
            ),
            (
                jsbsim::main_wheel(1.0).mass,
                jsbsim::main_wheel(1.0).location,
            ),
        ];
        let total: f32 = parts.iter().map(|(m, _)| m.get::<kilogram>()).sum();
        let cg = parts
            .iter()
            .map(|(m, p)| p.blender_m() * m.get::<kilogram>())
            .sum::<Vec3>()
            / total;
        let mut iyy = jsbsim::empty().inertia.iyy.get::<kilogram_square_meter>();
        for (m, p) in parts {
            let r = p.blender_m() - cg;
            iyy += m.get::<kilogram>() * (r.x * r.x + r.z * r.z);
        }
        let loaded = jsbsim::loaded();
        assert!(close(total, loaded.mass.get::<kilogram>(), 0.01));
        assert!((cg - loaded.cg.blender_m()).length() < 1e-4);
        assert!(close(
            iyy,
            loaded.inertia.iyy.get::<kilogram_square_meter>(),
            0.1
        ));
    }

    #[test]
    fn foil_tools_agrees_with_jsbsim() {
        let span = foil_tools::wing_span() / jsbsim::wing_span();
        let area = foil_tools::wing_area() / jsbsim::wing_area();
        assert!(close(span.value, 1.0, 0.01));
        assert!(close(area.value, 1.0, 0.01));
    }
}
