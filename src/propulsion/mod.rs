//! Piston engine thrust model.
//!
//! # Overview
//!
//! **Thrust = maximum thrust * health fraction * throttle fraction * (air
//! density ratio)^0.7 * speed factor.** At altitude, the air is thinner, and
//! the thrust decreases. `rho_0` is the ISA sea-level density.
//!
//! ```text
//! T = T_max * remaining * throttle_fraction * (rho / rho_0)^0.7 * speed_factor
//! ```
//!
//! ## The density exponent is an estimate
//!
//! The exponent 0.7 has no published source, and the thrust at altitude is
//! not validated. It is not the Gagg-Farrar formula. Gagg and Farrar (SAE
//! paper 340096, 1934) give the shaft power of a naturally aspirated piston
//! engine, not the thrust:
//!
//! ```text
//! P / P_SL = sigma - (1 - sigma) / 7.55      sigma = rho / rho_0
//! ```
//!
//! The two give different results. In the ISA at 2500 m, sigma = 0.781. The
//! Gagg-Farrar power ratio is then 0.752, and sigma^0.7 is 0.841. A power ratio
//! is also not a thrust ratio: the thrust of a propeller depends on the
//! airspeed and on the propeller too.
//!
//! The speed factor models the loss of efficiency of a fixed-pitch propeller as
//! the airspeed increases. It is max(0, 1 - (V / V_zero)^2), and 1 if
//! `zero_thrust_speed_ms` is `None`. The thrust is zero at the windmilling
//! speed.

pub(crate) mod engine_zone;
pub(crate) mod throttle;
pub(crate) mod thrust;

pub use engine_zone::EngineZone;
pub(crate) use thrust::compute_engine_zone_forces;
