//! Step 3: the force and torque of one engine zone about the CG.
//!
//! In each physics step, `compute_engine_zone_forces` (in `propulsion/`)
//! calculates the engine thrust. It writes the thrust into a
//! [`crate::components::ZoneForce`] on each engine child entity. The
//! aerodynamic system reads these values and adds the wrench of each engine
//! to the totals of the root entity.

use bevy_math::Vec3;

use super::Wrench;

/// Force and torque of one engine zone.
///
/// `arm_world` goes from the CG of the aircraft to the engine, in world
/// orientation. The torque is about the CG, in world orientation. If an
/// engine is not on the centerline and the thrust is asymmetric, the engine
/// makes a yawing moment. An engine with zero thrust gives a zero wrench.
#[inline]
pub(super) fn engine_wrench(thrust_world: Vec3, arm_world: Vec3) -> Wrench {
    if thrust_world == Vec3::ZERO {
        return Wrench::default();
    }
    Wrench {
        force: thrust_world,
        torque: arm_world.cross(thrust_world),
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const EPS: f32 = 1e-5;
    const THRUST: Vec3 = Vec3::new(500.0, 0.0, 0.0);

    /// An engine at the CG makes thrust and no torque.
    #[test]
    fn engine_at_cg_no_moment() {
        let w = engine_wrench(THRUST, Vec3::ZERO);
        assert!((w.force - THRUST).length() < EPS);
        assert!(
            w.torque.length() < EPS,
            "on-axis engine must not produce torque"
        );
    }

    /// An engine to the right of the CG makes a nose-left yaw torque.
    #[test]
    fn engine_offset_right_produces_yaw_torque() {
        let arm_world = Vec3::new(0.0, 2.0, 0.0);
        let w = engine_wrench(THRUST, arm_world);
        // arm = (0, 2, 0), thrust = (500, 0, 0), torque = (0, 0, -1000)
        let expected_torque = Vec3::new(0.0, 0.0, -1000.0);
        assert!(
            (w.torque - expected_torque).length() < EPS,
            "starboard engine gives nose-left yaw, got {:?}",
            w.torque
        );
    }

    /// An engine with no thrust adds nothing, also with a non-finite arm.
    #[test]
    fn engine_zero_force_gives_zero_wrench() {
        let arm_world = Vec3::new(0.0, f32::NAN, 0.0);
        assert_eq!(engine_wrench(Vec3::ZERO, arm_world), Wrench::default());
    }
}
