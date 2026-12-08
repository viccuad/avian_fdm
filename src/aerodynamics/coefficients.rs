//! Step 1: coefficient evaluation. Table evaluation, control-surface scaling, and damage.

use crate::components::aero_coeff::{AeroCoeff, CoeffFlags};
use crate::components::{AeroZone, CoeffField, ControlInputs, ControlSurfaceRole};

/// Six non-dimensional aerodynamic coefficients of one zone, with all scaling
/// applied. To get the forces, multiply them by the dynamic pressure and the
/// zone reference values ([`zone_force_world`](super::world_forces::zone_force_world)).
/// CL and CY are in the stability frame of the zone, and CD is along the zone
/// velocity. The moments are about the zone origin, in the zone frame.
///
/// For the coefficients of the whole aircraft, see
/// [`AircraftCoefficients`](crate::wind_tunnel::AircraftCoefficients).
pub(crate) struct ZoneCoefficients {
    /// Lift coefficient, positive up.
    pub cl: f32,
    /// Drag coefficient, positive against the motion.
    pub cd: f32,
    /// Side-force coefficient, positive to the right.
    pub cy: f32,
    /// Rolling-moment coefficient, positive right wing down.
    pub croll: f32,
    /// Pitching-moment coefficient, positive nose up.
    pub cm: f32,
    /// Yawing-moment coefficient, positive nose right.
    pub cn: f32,
    /// The problems of the six table evaluations, indexed by [`CoeffField`].
    pub flags: [CoeffFlags; 6],
}

/// The inputs of the coefficient tables of one zone.
#[derive(Clone, Copy, Debug)]
pub(crate) struct TableInputs {
    /// Local angle of attack (rad), the primary angle of all fields except `cy`.
    pub alpha_local: f32,
    /// Local sideslip angle (rad), the primary angle of `cy`.
    pub beta_local: f32,
    /// Reynolds number of the zone.
    pub re: f32,
}

/// Evaluates the coefficient tables of an [`AeroZone`]. Then applies the
/// control-surface scaling and the performance loss from damage.
///
/// # How it works
///
/// 1. **Table evaluation**. The function evaluates CL, CD, CM, Croll, and Cn
///    at `alpha_local`. This is the local angle of attack of the zone, with
///    the body-rate corrections from
///    [`zone_rate_corrected_angles`](super::zone_rate_corrected_angles). It
///    evaluates CY (side force) at `beta_local`. A table can be a constant
///    (`f32`), a 1-D function of the primary angle (`Table1D`), or a 2-D
///    function of (angle, Re) (`Table2D`).
///
/// 2. **Control-surface scaling**. If the zone has a [`ControlSurfaceRole`],
///    the function multiplies its lift, side-force, and moment coefficients
///    by the matching pilot input in [−1, 1]. The table coefficients give the
///    authority at *full deflection*. The scale by the input gives the
///    contribution at partial deflection.
///
///    Drag always *increases* with deflection, because the flow separates
///    from the deflected surface. Thus, the function scales CD by `|input|`,
///    not by the signed input. `AileronRight` inverts the aileron sign. Thus,
///    a left stick input moves the trailing edge of the left aileron down
///    (more lift) and the trailing edge of the right aileron up (less lift).
///
/// 3. **Performance loss from damage**. The function multiplies all
///    coefficients by `remaining`, in (0, 1]. A wing with 0.5 remaining makes
///    half the lift. Structural deformation also adds parasitic drag. This
///    drag is largest at intermediate damage:
///
///    ```text
///    CD_effective = (CD_base * |input| + damage_drag * (1 − remaining) / qbar) * remaining
///    ```
///
///    At `remaining = 0`, the zone is fully detached and makes no force. The
///    caller handles this case, not this function.
pub(crate) fn evaluate_zone_coefficients(
    zone: &AeroZone,
    ctrl: &ControlInputs,
    alpha_local: f32,
    beta_local: f32,
    re: f32,
    qbar: f32,
    remaining: f32,
) -> ZoneCoefficients {
    let cl_base = zone.cl.sample(alpha_local, re);
    let cd_base = zone.cd.sample(alpha_local, re);
    let cy_base = zone.cy.sample(beta_local, re);
    let cm_base = zone.cm.sample(alpha_local, re);
    let croll_base = zone.croll.sample(alpha_local, re);
    let cn_base = zone.cn.sample(alpha_local, re);

    let (scale, cd_scale) = match &zone.control_role {
        Some(ControlSurfaceRole::Elevator) => (ctrl.elevator, ctrl.elevator.abs()),
        Some(ControlSurfaceRole::AileronLeft) => (ctrl.aileron, ctrl.aileron.abs()),
        Some(ControlSurfaceRole::AileronRight) => (-ctrl.aileron, ctrl.aileron.abs()),
        Some(ControlSurfaceRole::Rudder) => (ctrl.rudder, ctrl.rudder.abs()),
        None => (1.0, 1.0),
    };

    let extra_cd = zone
        .damage_drag_coeff
        .map(|coeff| coeff * (1.0 - remaining) / qbar.max(1e-4))
        .unwrap_or(0.0);

    ZoneCoefficients {
        cl: cl_base.value * scale * remaining,
        cd: (cd_base.value * cd_scale + extra_cd) * remaining,
        cy: cy_base.value * scale * remaining,
        cm: cm_base.value * scale * remaining,
        croll: croll_base.value * scale * remaining,
        cn: cn_base.value * scale * remaining,
        flags: [
            cl_base.flags,
            cd_base.flags,
            cy_base.flags,
            cm_base.flags,
            croll_base.flags,
            cn_base.flags,
        ],
    }
}

/// The log message for a clamp of the table of `field`, without the zone.
///
/// `coeff` is the coefficient of the zone, `flags` are its problems, and
/// `inputs` are the table inputs of the zone. The message names the clamped
/// inputs and the table ranges.
pub(crate) fn clamp_message(
    field: CoeffField,
    coeff: &AeroCoeff,
    flags: CoeffFlags,
    inputs: TableInputs,
) -> String {
    let (angle_name, angle_rad) = match field {
        CoeffField::Cy => ("beta", inputs.beta_local),
        _ => ("alpha", inputs.alpha_local),
    };
    let mut clamped = Vec::new();
    if let (true, Some((lo, hi))) = (
        flags.contains(CoeffFlags::ANGLE_CLAMPED),
        coeff.angle_range(),
    ) {
        clamped.push(format!(
            "{angle_name} = {:.2} deg is outside [{:.2}, {:.2}] deg",
            angle_rad.to_degrees(),
            lo.to_degrees(),
            hi.to_degrees()
        ));
    }
    if let (true, Some((lo, hi))) = (flags.contains(CoeffFlags::RE_CLAMPED), coeff.re_range()) {
        clamped.push(format!(
            "Re = {:.3e} is outside [{lo:.3e}, {hi:.3e}]",
            inputs.re
        ));
    }
    format!(
        "the {} table is clamped: {}. The FDM uses the table edge, so the result is less \
         accurate. This message appears once for each zone and coefficient.",
        field.name(),
        clamped.join(", and ")
    )
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::components::aero_coeff::AeroCoeff;
    use crate::components::{AeroZone, ControlInputs, ControlSurfaceRole};

    fn neutral() -> ControlInputs {
        ControlInputs {
            elevator: 0.0,
            aileron: 0.0,
            rudder: 0.0,
            throttle: 0.0,
        }
    }

    fn simple_zone(cl: f32, cd: f32) -> AeroZone {
        AeroZone {
            cl: AeroCoeff::Scalar(cl),
            cd: AeroCoeff::Scalar(cd),
            ..Default::default()
        }
    }

    #[test]
    fn zero_remaining_produces_zero_coefficients() {
        let zone = simple_zone(0.5, 0.03);
        let c = evaluate_zone_coefficients(&zone, &neutral(), 0.1, 0.0, 1e6, 1000.0, 0.0);
        assert_eq!(c.cl, 0.0);
        assert_eq!(c.cd, 0.0);
    }

    #[test]
    fn half_remaining_halves_lift() {
        let zone = simple_zone(1.0, 0.0);
        let full = evaluate_zone_coefficients(&zone, &neutral(), 0.1, 0.0, 1e6, 1000.0, 1.0);
        let half = evaluate_zone_coefficients(&zone, &neutral(), 0.1, 0.0, 1e6, 1000.0, 0.5);
        assert!((half.cl - full.cl * 0.5).abs() < 1e-12);
    }

    #[test]
    fn damage_drag_peaks_at_intermediate_remaining() {
        let mut zone = simple_zone(0.0, 0.03);
        zone.damage_drag_coeff = Some(500.0);
        let full = evaluate_zone_coefficients(&zone, &neutral(), 0.0, 0.0, 1e6, 1000.0, 1.0);
        let half = evaluate_zone_coefficients(&zone, &neutral(), 0.0, 0.0, 1e6, 1000.0, 0.5);
        assert!(
            half.cd > full.cd * 0.5,
            "damage drag should add extra at intermediate remaining"
        );
    }

    #[test]
    fn elevator_scales_lift_by_input() {
        let mut zone = simple_zone(1.0, 0.0);
        zone.control_role = Some(ControlSurfaceRole::Elevator);
        let half = evaluate_zone_coefficients(
            &zone,
            &ControlInputs {
                elevator: 0.5,
                ..neutral()
            },
            0.1,
            0.0,
            1e6,
            1000.0,
            1.0,
        );
        let full = evaluate_zone_coefficients(
            &zone,
            &ControlInputs {
                elevator: 1.0,
                ..neutral()
            },
            0.1,
            0.0,
            1e6,
            1000.0,
            1.0,
        );
        assert!((half.cl - full.cl * 0.5).abs() < 1e-12);
    }

    #[test]
    fn aileron_right_mirrors_left() {
        let mut zone_l = simple_zone(0.8, 0.0);
        zone_l.control_role = Some(ControlSurfaceRole::AileronLeft);
        let mut zone_r = simple_zone(0.8, 0.0);
        zone_r.control_role = Some(ControlSurfaceRole::AileronRight);
        let ctrl = ControlInputs {
            aileron: 0.6,
            ..neutral()
        };
        let cl_l = evaluate_zone_coefficients(&zone_l, &ctrl, 0.1, 0.0, 1e6, 1000.0, 1.0).cl;
        let cl_r = evaluate_zone_coefficients(&zone_r, &ctrl, 0.1, 0.0, 1e6, 1000.0, 1.0).cl;
        assert!(
            (cl_l + cl_r).abs() < 1e-12,
            "ailerons should produce opposite CL"
        );
    }

    #[test]
    fn control_deflection_always_increases_drag() {
        let mut zone = simple_zone(0.0, 0.05);
        zone.control_role = Some(ControlSurfaceRole::Elevator);
        let n = evaluate_zone_coefficients(&zone, &neutral(), 0.0, 0.0, 1e6, 1000.0, 1.0);
        let d = evaluate_zone_coefficients(
            &zone,
            &ControlInputs {
                elevator: 0.8,
                ..neutral()
            },
            0.0,
            0.0,
            1e6,
            1000.0,
            1.0,
        );
        assert!(
            d.cd >= n.cd * 0.8 - 1e-12,
            "deflection should not reduce drag"
        );
    }

    #[test]
    fn rudder_scales_side_force() {
        let mut zone = AeroZone {
            cy: AeroCoeff::Scalar(1.0),
            ..Default::default()
        };
        zone.control_role = Some(ControlSurfaceRole::Rudder);
        let full = evaluate_zone_coefficients(
            &zone,
            &ControlInputs {
                rudder: 1.0,
                ..neutral()
            },
            0.0,
            0.0,
            1e6,
            1000.0,
            1.0,
        );
        let half = evaluate_zone_coefficients(
            &zone,
            &ControlInputs {
                rudder: 0.5,
                ..neutral()
            },
            0.0,
            0.0,
            1e6,
            1000.0,
            1.0,
        );
        assert!((full.cy - 1.0).abs() < 1e-12, "full rudder -> CY=1");
        assert!((half.cy - 0.5).abs() < 1e-12, "half rudder -> CY=0.5");
        assert_eq!(full.cl, 0.0, "rudder must not affect CL");
    }

    #[test]
    fn combined_damage_and_control_deflection() {
        let mut zone = simple_zone(1.0, 0.1);
        zone.control_role = Some(ControlSurfaceRole::Elevator);
        let ctrl = ControlInputs {
            elevator: 0.5,
            ..neutral()
        };
        let intact = evaluate_zone_coefficients(&zone, &ctrl, 0.0, 0.0, 1e6, 1000.0, 1.0);
        let damaged = evaluate_zone_coefficients(&zone, &ctrl, 0.0, 0.0, 1e6, 1000.0, 0.5);
        assert!((intact.cl - 0.5).abs() < 1e-12, "intact CL");
        assert!(
            (damaged.cl - 0.25).abs() < 1e-12,
            "half-remaining halves CL further"
        );
        assert!(damaged.cl < intact.cl);
    }

    #[test]
    fn absent_secondary_fields_produce_no_moment() {
        let zone = AeroZone {
            cl: AeroCoeff::Scalar(1.0),
            cd: AeroCoeff::Scalar(0.1),
            ..Default::default() // cy/cm/croll/cn = Absent
        };
        let c = evaluate_zone_coefficients(&zone, &neutral(), 0.2, 0.0, 1e6, 1000.0, 1.0);
        assert_eq!(c.cy, 0.0, "Absent cy -> 0");
        assert_eq!(c.cm, 0.0, "Absent cm -> 0");
        assert_eq!(c.croll, 0.0, "Absent croll -> 0");
        assert_eq!(c.cn, 0.0, "Absent cn -> 0");
    }

    fn clamping_table() -> AeroCoeff {
        AeroCoeff::Table1D {
            breakpoints: vec![0.2, 0.4],
            values: vec![1.0, 1.0],
        }
    }

    /// Each field puts its flags at its own `CoeffField` index. CY uses
    /// beta, so only the CY table clamps at a large beta.
    #[test]
    fn flags_are_indexed_by_coeff_field() {
        let zone = AeroZone {
            cl: AeroCoeff::Scalar(0.5),
            cd: AeroCoeff::Scalar(0.05),
            cy: clamping_table(),
            ..Default::default()
        };
        let alpha_inside = 0.3;
        let beta_outside = 1.0;
        let c = evaluate_zone_coefficients(
            &zone,
            &neutral(),
            alpha_inside,
            beta_outside,
            1e6,
            1000.0,
            1.0,
        );
        for field in CoeffField::ALL {
            let expected = if field == CoeffField::Cy {
                CoeffFlags::ANGLE_CLAMPED
            } else {
                CoeffFlags::default()
            };
            assert_eq!(c.flags[field as usize], expected, "{}", field.name());
        }
    }

    #[test]
    fn clamp_message_names_the_field_the_input_and_the_range() {
        let inputs = TableInputs {
            alpha_local: 0.0,
            beta_local: 1.0,
            re: 1e6,
        };
        let cl = clamp_message(
            CoeffField::Cl,
            &clamping_table(),
            CoeffFlags::ANGLE_CLAMPED,
            inputs,
        );
        assert!(cl.contains("the cl table"), "{cl}");
        assert!(
            cl.contains("alpha = 0.00 deg is outside [11.46, 22.92] deg"),
            "{cl}"
        );

        let cy = clamp_message(
            CoeffField::Cy,
            &clamping_table(),
            CoeffFlags::ANGLE_CLAMPED,
            inputs,
        );
        assert!(cy.contains("beta = 57.30 deg"), "{cy}");
    }

    #[test]
    fn clamp_message_names_the_reynolds_number() {
        let table = AeroCoeff::Table2D {
            rows: vec![-0.2, 0.2],
            cols: vec![1e5, 1e6],
            data: vec![0.0; 4],
        };
        let inputs = TableInputs {
            alpha_local: 1.0,
            beta_local: 0.0,
            re: 2e6,
        };
        let msg = clamp_message(
            CoeffField::Cd,
            &table,
            CoeffFlags::ANGLE_CLAMPED | CoeffFlags::RE_CLAMPED,
            inputs,
        );
        assert!(msg.contains("the cd table"), "{msg}");
        assert!(msg.contains("alpha = 57.30 deg"), "{msg}");
        assert!(
            msg.contains("Re = 2.000e6 is outside [1.000e5, 1.000e6]"),
            "{msg}"
        );
    }
}
