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

/// Aerodynamic tables of `J3Cub_Datcom_aero.xml`, the file that `J3Cub.xml`
/// loads. JSBSim runs these values.
///
/// The tables give coefficients of the whole aircraft. The row variable is
/// the angle of attack in degrees, and the column variable is the body speed
/// `u` in ft/s. Use [`datcom::at`] to interpolate them.
pub mod datcom {
    use avian_fdm::sourced;
    use uom::si::angle::{degree, radian};
    use uom::si::f32::{Angle, Velocity};
    use uom::si::velocity::foot_per_second;

    /// A table over the angle of attack (rows, degrees) and the body speed
    /// `u` (columns, ft/s). Values are row-major.
    pub struct AlphaSpeedTable {
        /// Row breakpoints: angle of attack (degrees).
        pub alpha_deg: &'static [f32],
        /// Values, `alpha_deg.len()` rows by `U_FPS.len()` columns.
        pub values: &'static [f32],
    }

    /// Column breakpoints of all alpha-speed tables: body speed `u` (ft/s).
    pub const U_FPS: [f32; 6] = sourced!(
        [55.29, 72.75, 109.12, 145.49, 181.87, 218.24],
        "JSBSim:J3Cub_Datcom_aero.xml: velocities/u-fps breakpoints"
    );

    const ALPHA_12: [f32; 12] = sourced!(
        [-4.0, -2.0, -1.0, 0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0, 14.0, 16.0],
        "JSBSim:J3Cub_Datcom_aero.xml: aero/alpha-deg breakpoints of CL_alpha and CD"
    );

    /// Lift coefficient (`aero/coefficient/CL_alpha`).
    pub const CL: AlphaSpeedTable = AlphaSpeedTable {
        alpha_deg: &ALPHA_12,
        values: &sourced!(
            [
                0.103, 0.104, 0.106, 0.107, 0.108, 0.108, //
                0.293, 0.296, 0.299, 0.302, 0.304, 0.306, //
                0.390, 0.393, 0.398, 0.402, 0.405, 0.408, //
                0.489, 0.494, 0.500, 0.505, 0.509, 0.512, //
                0.694, 0.700, 0.709, 0.716, 0.722, 0.726, //
                0.904, 0.911, 0.922, 0.931, 0.939, 0.945, //
                1.116, 1.125, 1.138, 1.150, 1.160, 1.167, //
                1.297, 1.304, 1.320, 1.339, 1.356, 1.366, //
                1.446, 1.452, 1.470, 1.494, 1.516, 1.529, //
                1.561, 1.566, 1.587, 1.617, 1.645, 1.660, //
                1.639, 1.635, 1.657, 1.702, 1.736, 1.754, //
                1.572, 1.550, 1.569, 1.628, 1.682, 1.707,
            ],
            "JSBSim:J3Cub_Datcom_aero.xml: Lift_alpha, CL_alpha"
        ),
    };

    /// Drag coefficient (`aero/coefficient/CD`). It contains the induced drag.
    pub const CD: AlphaSpeedTable = AlphaSpeedTable {
        alpha_deg: &ALPHA_12,
        values: &sourced!(
            [
                0.0230, 0.0210, 0.0200, 0.0180, 0.0180, 0.0170, //
                0.0260, 0.0250, 0.0230, 0.0220, 0.0210, 0.0210, //
                0.0280, 0.0270, 0.0260, 0.0250, 0.0240, 0.0240, //
                0.0320, 0.0310, 0.0300, 0.0290, 0.0280, 0.0280, //
                0.0430, 0.0420, 0.0410, 0.0410, 0.0400, 0.0400, //
                0.0580, 0.0580, 0.0570, 0.0570, 0.0570, 0.0570, //
                0.0780, 0.0780, 0.0780, 0.0780, 0.0780, 0.0780, //
                0.0980, 0.0980, 0.0980, 0.0990, 0.1010, 0.1010, //
                0.1170, 0.1170, 0.1170, 0.1200, 0.1220, 0.1230, //
                0.1340, 0.1340, 0.1350, 0.1380, 0.1410, 0.1430, //
                0.1480, 0.1450, 0.1470, 0.1520, 0.1560, 0.1580, //
                0.1400, 0.1360, 0.1360, 0.1420, 0.1490, 0.1520,
            ],
            "JSBSim:J3Cub_Datcom_aero.xml: Drag_Alpha, CD"
        ),
    };

    const ALPHA_10: [f32; 10] = sourced!(
        [-4.0, -2.0, -1.0, 0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0],
        "JSBSim:J3Cub_Datcom_aero.xml: aero/alpha-deg breakpoints of CM_alpha"
    );

    /// Pitching-moment coefficient about the CG (`aero/coefficient/CM_alpha`).
    /// Despite its name, the table gives CM, not its slope.
    pub const CM: AlphaSpeedTable = AlphaSpeedTable {
        alpha_deg: &ALPHA_10,
        values: &sourced!(
            [
                0.0230, 0.0239, 0.0251, 0.0259, 0.0266, 0.0274, //
                0.0206, 0.0217, 0.0230, 0.0239, 0.0247, 0.0254, //
                0.0188, 0.0199, 0.0213, 0.0222, 0.0230, 0.0237, //
                0.0150, 0.0161, 0.0174, 0.0183, 0.0191, 0.0197, //
                0.0015, 0.0026, 0.0040, 0.0050, 0.0058, 0.0063, //
                -0.0154, -0.0143, -0.0129, -0.0118, -0.0109, -0.0104, //
                -0.0360, -0.0350, -0.0336, -0.0323, -0.0313, -0.0309, //
                -0.0641, -0.0635, -0.0621, -0.0603, -0.0587, -0.0581, //
                -0.1006, -0.1004, -0.0991, -0.0968, -0.0947, -0.0941, //
                -0.1458, -0.1461, -0.1450, -0.1423, -0.1400, -0.1395,
            ],
            "JSBSim:J3Cub_Datcom_aero.xml: Pitch_alpha, CM_alpha"
        ),
    };

    const ALPHA_11: [f32; 11] = sourced!(
        [-4.0, -2.0, -1.0, 0.0, 2.0, 4.0, 6.0, 8.0, 10.0, 12.0, 14.0],
        "JSBSim:J3Cub_Datcom_aero.xml: aero/alpha-deg breakpoints of CNb and Clb"
    );

    /// Yaw moment due to sideslip, per radian of sideslip (`aero/coefficient/CNb`).
    pub const CN_BETA: AlphaSpeedTable = AlphaSpeedTable {
        alpha_deg: &ALPHA_11,
        values: &sourced!(
            [
                0.0193, 0.0182, 0.0166, 0.0155, 0.0146, 0.0139, //
                0.0179, 0.0168, 0.0152, 0.0141, 0.0132, 0.0125, //
                0.0168, 0.0158, 0.0142, 0.0130, 0.0121, 0.0114, //
                0.0156, 0.0145, 0.0129, 0.0118, 0.0109, 0.0102, //
                0.0124, 0.0113, 0.0096, 0.0085, 0.0076, 0.0069, //
                0.0082, 0.0071, 0.0054, 0.0042, 0.0033, 0.0025, //
                0.0030, 0.0019, 0.0002, -0.0011, -0.0020, -0.0028, //
                -0.0028, -0.0039, -0.0057, -0.0070, -0.0081, -0.0089, //
                -0.0089, -0.0100, -0.0118, -0.0133, -0.0145, -0.0153, //
                -0.0151, -0.0162, -0.0181, -0.0197, -0.0210, -0.0219, //
                -0.0209, -0.0219, -0.0238, -0.0258, -0.0273, -0.0283,
            ],
            "JSBSim:J3Cub_Datcom_aero.xml: Yaw_beta, CNb"
        ),
    };

    /// Roll moment due to sideslip, per radian of sideslip (`aero/coefficient/Clb`).
    pub const CL_BETA: AlphaSpeedTable = AlphaSpeedTable {
        alpha_deg: &ALPHA_11,
        values: &sourced!(
            [
                -0.0521, -0.0523, -0.0526, -0.0529, -0.0531, -0.0532, //
                -0.0651, -0.0654, -0.0658, -0.0661, -0.0664, -0.0666, //
                -0.0717, -0.0721, -0.0726, -0.0729, -0.0732, -0.0735, //
                -0.0785, -0.0789, -0.0794, -0.0799, -0.0802, -0.0805, //
                -0.0923, -0.0927, -0.0934, -0.0939, -0.0944, -0.0948, //
                -0.1062, -0.1068, -0.1075, -0.1082, -0.1088, -0.1092, //
                -0.1185, -0.1192, -0.1203, -0.1212, -0.1220, -0.1226, //
                -0.1316, -0.1319, -0.1330, -0.1342, -0.1355, -0.1362, //
                -0.1374, -0.1379, -0.1392, -0.1410, -0.1428, -0.1438, //
                -0.1458, -0.1459, -0.1471, -0.1491, -0.1510, -0.1521, //
                -0.1482, -0.1477, -0.1490, -0.1520, -0.1543, -0.1555,
            ],
            "JSBSim:J3Cub_Datcom_aero.xml: Roll_beta, Clb"
        ),
    };

    /// Pitching moment due to elevator deflection: (deflection deg, CM).
    /// Positive deflection is trailing edge down.
    pub const CM_ELEVATOR: [(f32, f32); 9] = sourced!(
        [
            (-32.0, 0.3049),
            (-20.0, 0.2512),
            (-10.0, 0.1685),
            (-5.0, 0.0843),
            (0.0, -0.0002),
            (5.0, -0.0843),
            (10.0, -0.1685),
            (20.0, -0.2512),
            (27.0, -0.2767),
        ],
        "JSBSim:J3Cub_Datcom_aero.xml: Pitch_elevator, CMDe"
    );

    /// Roll moment due to ailerons: (differential deflection deg, Croll).
    /// The differential deflection is right minus left.
    pub const CL_AILERON: [(f32, f32); 8] = sourced!(
        [
            (-56.0, 0.09823),
            (-42.0, 0.08842),
            (-28.0, 0.06971),
            (-14.0, 0.03551),
            (14.0, -0.03551),
            (28.0, -0.06971),
            (42.0, -0.08842),
            (56.0, -0.09823),
        ],
        "JSBSim:J3Cub_Datcom_aero.xml: Roll_aileron, ClAileron"
    );

    /// Pitch damping, per radian of the non-dimensional pitch rate q * c_bar / (2 * V):
    /// (body speed `u` in ft/s, CM_q). The zone model makes its pitch damping
    /// from the local angles of the zones. It has no CMadot (downwash lag).
    pub const CM_Q: [(f32, f32); 6] = sourced!(
        [
            (55.29, -6.0460),
            (72.75, -6.0950),
            (109.12, -6.1590),
            (145.49, -6.2020),
            (181.87, -6.2450),
            (218.24, -6.2920),
        ],
        "JSBSim:J3Cub_Datcom_aero.xml: Pitch_pitchrate, CMq"
    );

    /// CM_q at the body speed `u` (linear, clamped at the ends).
    pub fn cm_q_at(u: Velocity) -> f32 {
        let s = u
            .get::<foot_per_second>()
            .clamp(CM_Q[0].0, CM_Q[CM_Q.len() - 1].0);
        let xs: Vec<f32> = CM_Q.iter().map(|p| p.0).collect();
        interp(&xs, |i| CM_Q[i].1, s)
    }

    /// Yaw moment due to rudder deflection, per radian. JSBSim notes it as an estimate.
    pub const CN_RUDDER_PER_RAD: f32 =
        sourced!(-0.06, "JSBSim:J3Cub_Datcom_aero.xml: Yaw_rudder (estimate)");

    /// Drag coefficient of the standard landing gear, referenced to the wing area.
    pub const CD_GEAR: f32 = sourced!(0.0040, "JSBSim:J3Cub_Datcom_aero.xml: Drag_gear");

    /// Elevator travel: (trailing edge up, trailing edge down).
    pub fn elevator_travel() -> (Angle, Angle) {
        (
            Angle::new::<radian>(sourced!(
                -0.51,
                "JSBSim:Systems/Conventional Controls.xml: Elevator Control J3Cub, range min"
            )),
            Angle::new::<radian>(sourced!(
                0.34,
                "JSBSim:Systems/Conventional Controls.xml: Elevator Control J3Cub, range max"
            )),
        )
    }

    /// Travel of each aileron (symmetric).
    pub fn aileron_travel() -> Angle {
        Angle::new::<radian>(sourced!(
            0.31,
            "JSBSim:Systems/Conventional Controls.xml: Left/Right Aileron Control, range"
        ))
    }

    /// Rudder travel (symmetric).
    pub fn rudder_travel() -> Angle {
        Angle::new::<radian>(sourced!(
            0.52,
            "JSBSim:Systems/Conventional Controls.xml: Rudder Control, range"
        ))
    }

    fn interp(xs: &[f32], ys: impl Fn(usize) -> f32, x: f32) -> f32 {
        let i = xs.partition_point(|&b| b < x).clamp(1, xs.len() - 1);
        let t = (x - xs[i - 1]) / (xs[i] - xs[i - 1]);
        ys(i - 1) + t * (ys(i) - ys(i - 1))
    }

    /// Value of `table` at the angle of attack `alpha` and the body speed `u`
    /// (bilinear, linear extrapolation outside the breakpoints).
    pub fn at(table: &AlphaSpeedTable, alpha: Angle, u: Velocity) -> f32 {
        let a = alpha.get::<degree>();
        let s = u.get::<foot_per_second>();
        let cols = U_FPS.len();
        let row = |r: usize| interp(&U_FPS, |c| table.values[r * cols + c], s);
        interp(table.alpha_deg, row, a)
    }

    /// Value of a 1D deflection table at `deflection` (linear, clamped at the ends).
    pub fn deflection_at(table: &[(f32, f32)], deflection: Angle) -> f32 {
        let d = deflection
            .get::<degree>()
            .clamp(table[0].0, table[table.len() - 1].0);
        let xs: Vec<f32> = table.iter().map(|p| p.0).collect();
        interp(&xs, |i| table[i].1, d)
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

/// Typical masses of the J3Cub component groups.
///
/// The ranges come from the draft mass table of `plan-j3cub-blender.md`. They
/// are estimates for a restored J-3, not measured values.
pub mod mass_budget {
    use super::jsbsim;
    use avian_fdm::sourced;
    use uom::si::f32::Mass;
    use uom::si::mass::pound;
    use uom::si::ratio::ratio;

    /// One component group with its typical mass range.
    #[derive(Clone, Copy, Debug)]
    pub struct MassBudgetItem {
        /// Name of the component group.
        pub name: &'static str,
        /// Lower end of the typical range.
        pub min: Mass,
        /// Upper end of the typical range.
        pub max: Mass,
    }

    impl MassBudgetItem {
        fn pounds(name: &'static str, min: f32, max: f32) -> Self {
            Self {
                name,
                min: Mass::new::<pound>(min),
                max: Mass::new::<pound>(max),
            }
        }

        /// Middle of the typical range.
        pub fn mid(&self) -> Mass {
            (self.min + self.max) / 2.0
        }
    }

    /// Name of the engine group.
    pub const ENGINE: &str = "Engine, mount, propeller, cowling";
    /// Name of the fuselage structure group.
    pub const FUSELAGE: &str = "Fuselage structure and covering";
    /// Name of the wing group (with the ailerons and the struts).
    pub const WING: &str = "Wing group";
    /// Name of the empennage group.
    pub const EMPENNAGE: &str = "Empennage";
    /// Name of the landing gear group. Its range includes the wheels.
    pub const LANDING_GEAR: &str = "Landing gear and wheels";
    /// Name of the fuel system group (without the fuel).
    pub const FUEL_SYSTEM: &str = "Fuel system, tank, lines";
    /// Name of the electrical, instruments, and controls group.
    pub const ELECTRICAL: &str = "Electrical, instruments, controls";
    /// Name of the seats group.
    pub const SEATS: &str = "Seats, upholstery, safety harnesses";

    /// The component groups of the empty aircraft.
    pub fn items() -> [MassBudgetItem; 8] {
        sourced!(
            [
                MassBudgetItem::pounds(ENGINE, 190.0, 220.0),
                MassBudgetItem::pounds(FUSELAGE, 150.0, 190.0),
                MassBudgetItem::pounds(WING, 130.0, 160.0),
                MassBudgetItem::pounds(EMPENNAGE, 25.0, 40.0),
                MassBudgetItem::pounds(LANDING_GEAR, 40.0, 55.0),
                MassBudgetItem::pounds(FUEL_SYSTEM, 15.0, 25.0),
                MassBudgetItem::pounds(ELECTRICAL, 20.0, 40.0),
                MassBudgetItem::pounds(SEATS, 20.0, 35.0),
            ],
            "Estimate: draft mass table, plan-j3cub-blender.md"
        )
    }

    /// The groups as structure: JSBSim excludes the two default wheels from
    /// the empty weight. Thus, the landing gear group is the legs and the tail
    /// wheel only (its range less the JSBSim wheels).
    fn structure_items() -> [MassBudgetItem; 8] {
        let wheels = jsbsim::main_wheel(-1.0).mass + jsbsim::main_wheel(1.0).mass;
        items().map(|item| {
            if item.name == LANDING_GEAR {
                MassBudgetItem {
                    min: item.min - wheels,
                    max: item.max - wheels,
                    ..item
                }
            } else {
                item
            }
        })
    }

    /// Start mass of each group in the empty aircraft.
    ///
    /// Each group starts from the middle of its structure range (see
    /// [`LANDING_GEAR`]). Then, one factor scales all groups so that their sum
    /// is the JSBSim empty mass.
    pub fn empty_start_masses() -> [(&'static str, Mass); 8] {
        let mids = structure_items().map(|item| (item.name, item.mid()));
        let sum = mids
            .iter()
            .fold(Mass::new::<pound>(0.0), |acc, (_, m)| acc + *m);
        let factor = (jsbsim::empty().mass / sum).get::<ratio>();
        mids.map(|(name, m)| (name, m * factor))
    }

    /// Widening of the typical ranges for the `Realistic` layout, on both sides.
    ///
    /// The JSBSim empty weight (760 lb) is 20 lb above the sum of the typical
    /// maximums (740 lb). Thus, the exact typical ranges cannot give the JSBSim
    /// mass and CG.
    pub const REALISTIC_MARGIN: f32 = sourced!(
        0.10,
        "Estimate: smallest round margin that contains the JSBSim empty weight"
    );

    /// A JSBSim pointmass that a zone carries.
    #[derive(Clone, Copy, Debug, PartialEq, Eq)]
    pub enum ZonePointMass {
        /// The pilot in the back seat.
        Pilot,
        /// The fuel of tank 0.
        Fuel,
        /// The default left wheel.
        LeftWheel,
        /// The default right wheel.
        RightWheel,
    }

    impl ZonePointMass {
        /// The JSBSim pointmass.
        pub fn point_mass(self) -> super::PointMass {
            match self {
                Self::Pilot => jsbsim::pilot(),
                Self::Fuel => jsbsim::fuel(),
                Self::LeftWheel => jsbsim::main_wheel(-1.0),
                Self::RightWheel => jsbsim::main_wheel(1.0),
            }
        }
    }

    /// One zone of the J3Cub zone set and the mass that it carries.
    #[derive(Clone, Copy, Debug)]
    pub struct ZoneComposition {
        /// Name of the zone object in `J3Cub_fdm.blend`, and of its glTF node.
        pub zone: &'static str,
        /// (group, weight) pairs. The zone carries the part weight / (sum of
        /// the weights of the group in all zones) of each group.
        pub groups: &'static [(&'static str, f32)],
        /// The JSBSim pointmass in the zone. It has the JSBSim mass in all layouts.
        pub point_mass: Option<ZonePointMass>,
    }

    const fn zone(
        zone: &'static str,
        groups: &'static [(&'static str, f32)],
        point_mass: Option<ZonePointMass>,
    ) -> ZoneComposition {
        ZoneComposition {
            zone,
            groups,
            point_mass,
        }
    }

    /// The zones of the J3Cub zone set and the budget groups that they carry.
    ///
    /// The wing and empennage weights split each group over its zones.
    pub const ZONES: [ZoneComposition; 22] = sourced!(
        [
            zone("FDM_Engine", &[(ENGINE, 1.0)], None),
            zone(
                "FDM_Fuselage_Fwd",
                &[
                    (
                        FUSELAGE,
                        sourced!(
                            0.6,
                            "Estimate (LLM-assisted): the cabin section carries more structure per length than the aft truss; plan-j3cub-blender.md (mass budget, 2026-10-28)"
                        )
                    ),
                    (FUEL_SYSTEM, 1.0),
                    (ELECTRICAL, 1.0),
                    (SEATS, 1.0)
                ],
                None,
            ),
            zone(
                "FDM_Fuselage_Aft",
                &[(
                    FUSELAGE,
                    sourced!(0.4, "Estimate (LLM-assisted): 1 minus the FDM_Fuselage_Fwd part")
                )],
                None,
            ),
            zone("FDM_Wing1_L", &[(WING, 12.5)], None),
            zone("FDM_Wing1_R", &[(WING, 12.5)], None),
            zone("FDM_Wing2_L", &[(WING, 9.2)], None),
            zone("FDM_Wing2_R", &[(WING, 9.2)], None),
            zone("FDM_Wing3_L", &[(WING, 9.3)], None),
            zone("FDM_Wing3_R", &[(WING, 9.3)], None),
            zone("FDM_Wing4_L", &[(WING, 3.8)], None),
            zone("FDM_Wing4_R", &[(WING, 3.8)], None),
            zone("FDM_Aileron_L", &[(WING, 3.5)], None),
            zone("FDM_Aileron_R", &[(WING, 3.5)], None),
            zone("FDM_HStab", &[(EMPENNAGE, 6.5)], None),
            zone("FDM_Elevator", &[(EMPENNAGE, 4.5)], None),
            zone("FDM_VFin", &[(EMPENNAGE, 2.5)], None),
            zone("FDM_Rudder", &[(EMPENNAGE, 3.7)], None),
            zone(
                "FDM_Gear_L",
                &[(LANDING_GEAR, 5.0)],
                Some(ZonePointMass::LeftWheel),
            ),
            zone(
                "FDM_Gear_R",
                &[(LANDING_GEAR, 5.0)],
                Some(ZonePointMass::RightWheel),
            ),
            zone("FDM_TailWheel", &[(LANDING_GEAR, 1.9)], None),
            zone("FDM_Pilot", &[], Some(ZonePointMass::Pilot)),
            zone("FDM_Fuel", &[], Some(ZonePointMass::Fuel)),
        ],
        "Estimate: zone split of the mass budget, plan-j3cub-blender.md (zone set, 2026-10-28)"
    );

    /// The composition of the zone `name`.
    pub fn zone_composition(name: &str) -> Option<&'static ZoneComposition> {
        ZONES.iter().find(|z| z.zone == name)
    }

    fn group_weight(group: &str) -> f32 {
        ZONES
            .iter()
            .flat_map(|z| z.groups)
            .filter(|(g, _)| *g == group)
            .map(|(_, w)| w)
            .sum()
    }

    impl ZoneComposition {
        /// Sum of `value(group) * share` over the groups of this zone.
        fn sum_of_shares(&self, value: impl Fn(&str) -> Mass) -> Mass {
            self.groups
                .iter()
                .fold(Mass::new::<pound>(0.0), |acc, (group, weight)| {
                    acc + value(group) * (*weight / group_weight(group))
                })
        }

        /// Start mass of the structure in this zone, without the JSBSim pointmass.
        pub fn start_mass(&self) -> Mass {
            let starts = empty_start_masses();
            self.sum_of_shares(|group| {
                starts
                    .iter()
                    .find(|(name, _)| *name == group)
                    .unwrap_or_else(|| panic!("unknown mass budget group {group}"))
                    .1
            })
        }

        /// Typical range of the structure in this zone (min, max), without the
        /// JSBSim pointmass.
        pub fn typical_range(&self) -> (Mass, Mass) {
            let items = structure_items();
            let item = |group: &str| {
                *items
                    .iter()
                    .find(|item| item.name == group)
                    .unwrap_or_else(|| panic!("unknown mass budget group {group}"))
            };
            (
                self.sum_of_shares(|group| item(group).min),
                self.sum_of_shares(|group| item(group).max),
            )
        }

        /// Range of the structure in this zone for the `Realistic` layout: the
        /// typical range, widened by [`REALISTIC_MARGIN`] on both sides.
        pub fn realistic_range(&self) -> (Mass, Mass) {
            let (min, max) = self.typical_range();
            (
                min * (1.0 - REALISTIC_MARGIN),
                max * (1.0 + REALISTIC_MARGIN),
            )
        }

        /// Mass of the JSBSim pointmass in this zone (zero without a pointmass).
        pub fn point_mass(&self) -> Mass {
            self.point_mass
                .map(|p| p.point_mass().mass)
                .unwrap_or(Mass::new::<pound>(0.0))
        }
    }
}

#[cfg(test)]
mod tests {
    use super::units::slug_square_foot;
    use super::*;
    use uom::si::area::square_meter;
    use uom::si::mass::{kilogram, pound};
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

    #[test]
    fn empty_start_masses_sum_to_jsbsim_empty() {
        let masses = mass_budget::empty_start_masses();
        let sum: f32 = masses.iter().map(|(_, m)| m.get::<pound>()).sum();
        assert!(close(sum, 760.0, 0.01));
        let engine = masses[0].1.get::<pound>();
        assert!(close(engine, 238.8, 0.1), "engine = {engine}");
    }

    /// Each budget group is in at least one zone. The zone start masses sum to
    /// the JSBSim empty mass, and with the pointmasses to the loaded mass.
    #[test]
    fn zone_start_masses_sum_to_jsbsim() {
        for item in mass_budget::items() {
            assert!(
                mass_budget::ZONES
                    .iter()
                    .any(|z| z.groups.iter().any(|(g, _)| *g == item.name)),
                "group {} is in no zone",
                item.name
            );
        }
        let empty: f32 = mass_budget::ZONES
            .iter()
            .map(|z| z.start_mass().get::<pound>())
            .sum();
        let points: f32 = mass_budget::ZONES
            .iter()
            .map(|z| z.point_mass().get::<pound>())
            .sum();
        assert!(close(empty, 760.0, 0.01), "empty = {empty}");
        assert!(
            close(empty + points, 1030.0, 0.01),
            "loaded = {}",
            empty + points
        );
    }

    /// The start mass of each zone is inside its range of the `Realistic` layout.
    #[test]
    fn zone_start_masses_are_in_the_realistic_range() {
        for z in mass_budget::ZONES.iter().filter(|z| !z.groups.is_empty()) {
            let (min, max) = z.realistic_range();
            let start = z.start_mass();
            assert!(min <= start && start <= max, "{}", z.zone);
        }
    }
}
