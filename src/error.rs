//! Problems that the FDM finds, and how it reports them.
//!
//! The FDM reports each problem as an [`FdmError`] through the Bevy error
//! handler. The severity of a problem comes from [`FdmError::severity`].

use std::fmt;

use crate::_bevy::*;

/// The kind of a zone component.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ZoneKind {
    /// An [`AeroZone`](crate::components::AeroZone).
    AeroZone,
    /// An [`EngineZone`](crate::components::EngineZone).
    EngineZone,
}

impl fmt::Display for ZoneKind {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        match self {
            Self::AeroZone => f.write_str("AeroZone"),
            Self::EngineZone => f.write_str("EngineZone"),
        }
    }
}

/// A problem that the FDM found. The FDM reports it through the Bevy error
/// handler.
#[derive(thiserror::Error, Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum FdmError {
    /// A zone has no `Transform`. The FDM skips it.
    #[error(
        "{kind} {entity} has no Transform. Insert a Transform with the zone position in the \
         body frame of the root. The FDM skips this zone."
    )]
    ZoneWithoutTransform {
        /// The zone entity.
        entity: Entity,
        /// The component that the zone has.
        kind: ZoneKind,
    },
    /// An aircraft root does not have `RigidBody::Dynamic`. Avian ignores the
    /// FDM forces on it.
    #[error(
        "Aircraft root {entity} has no RigidBody::Dynamic. Avian ignores the FDM forces on it. \
         Set RigidBody::Dynamic on the aircraft root."
    )]
    RootNotDynamic {
        /// The aircraft root entity.
        entity: Entity,
    },
    /// The coefficient tables or the dimensions of an `AeroZone` are not
    /// valid. The forces of the zone are wrong.
    #[error(
        "AeroZone {entity} is not valid: {}. Fix the data of the zone.",
        problems.join("; ")
    )]
    InvalidAeroZone {
        /// The zone entity.
        entity: Entity,
        /// One description for each problem.
        problems: Vec<String>,
    },
    /// An `AeroZone` names an airfoil that the `AirfoilLibrary` does not
    /// contain. The zone keeps its `Placeholder` coefficients.
    #[error(
        "AeroZone {entity} names the unknown airfoil \"{airfoil}\". Register the airfoil with \
         App::register_airfoil before you spawn the zone."
    )]
    UnknownAirfoil {
        /// The zone entity.
        entity: Entity,
        /// The airfoil name of the zone.
        airfoil: String,
    },
    /// A `PlanetResource` exists, but the Avian `Gravity` is not zero. Bodies
    /// with `PlanetGravity` get both.
    #[error(
        "A PlanetResource exists, but the Avian Gravity is {gravity}, not zero. Bodies with \
         PlanetGravity get both. Insert Gravity::ZERO."
    )]
    PlanetWithGravity {
        /// The Avian `Gravity` (m/s^2).
        gravity: Vec3,
    },
    /// Coefficients of an `AeroZone` are still `Placeholder`. They give zero.
    #[error(
        "AeroZone {entity} has Placeholder coefficients: {}. They give zero. Set the \
         coefficients, or name a registered airfoil.",
        fields.join(", ")
    )]
    PlaceholderCoefficient {
        /// The zone entity.
        entity: Entity,
        /// The names of the `Placeholder` fields.
        fields: Vec<String>,
    },
    /// The aerodynamic force or torque of a zone is not finite. The FDM uses
    /// zero for this zone.
    #[error(
        "The aerodynamic force or torque of zone {entity} is not finite. The FDM uses zero. \
         Look for NaN or Inf values in the coefficients and the state of the zone."
    )]
    NonFiniteAeroForce {
        /// The zone entity.
        entity: Entity,
    },
    /// The thrust of an engine zone is not finite. The FDM uses zero for this
    /// zone.
    #[error(
        "The thrust of EngineZone {entity} is not finite. The FDM uses zero. Look for NaN or \
         Inf values in the engine data and the controls."
    )]
    NonFiniteThrust {
        /// The engine zone entity.
        entity: Entity,
    },
    /// In an f32 build, an aircraft is so far from the world origin that the
    /// physics is wrong.
    #[error(
        "Aircraft {entity} is {:.0} km from the world origin. In an f32 build, positions there \
         have steps of {:.3} m, and the physics is wrong. Use the parry-f64 feature, or a \
         floating origin that keeps the aircraft near the origin.",
        distance_m / 1000.0,
        f32::from_bits(distance_m.to_bits() + 1) - distance_m
    )]
    FarFromOrigin {
        /// The aircraft root entity.
        entity: Entity,
        /// The distance from the world origin (m).
        distance_m: f32,
    },
}

impl FdmError {
    /// The severity of this problem. This is the only place of the severity
    /// table.
    pub fn severity(&self) -> Severity {
        match self {
            Self::ZoneWithoutTransform { .. }
            | Self::RootNotDynamic { .. }
            | Self::InvalidAeroZone { .. }
            | Self::UnknownAirfoil { .. }
            | Self::PlanetWithGravity { .. } => Severity::Panic,
            Self::NonFiniteAeroForce { .. } | Self::NonFiniteThrust { .. } => Severity::Error,
            Self::PlaceholderCoefficient { .. } | Self::FarFromOrigin { .. } => Severity::Warning,
        }
    }

    /// The entity that has the problem, if there is one.
    pub fn entity(&self) -> Option<Entity> {
        match self {
            Self::ZoneWithoutTransform { entity, .. }
            | Self::RootNotDynamic { entity }
            | Self::InvalidAeroZone { entity, .. }
            | Self::UnknownAirfoil { entity, .. }
            | Self::PlaceholderCoefficient { entity, .. }
            | Self::NonFiniteAeroForce { entity }
            | Self::NonFiniteThrust { entity }
            | Self::FarFromOrigin { entity, .. } => Some(*entity),
            Self::PlanetWithGravity { .. } => None,
        }
    }
}

/// Sends one [`FdmError`] to the Bevy error handler. A system queues it with
/// `commands.queue(ReportFdmError(error))`.
pub(crate) struct ReportFdmError(pub(crate) FdmError);

impl Command for ReportFdmError {
    type Out = Result;

    fn apply(self, world: &mut World) -> Result {
        let name = self
            .0
            .entity()
            .and_then(|entity| world.get::<Name>(entity))
            .map(|name| format!("Name \"{name}\""));
        let reported: Result = Err(BevyError::new(self.0.severity(), self.0));
        match name {
            Some(name) => reported.with_context(|| name),
            None => reported,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn zone_without_transform_message_and_severity() {
        let entity = Entity::from_raw_u32(7).unwrap();
        let error = FdmError::ZoneWithoutTransform {
            entity,
            kind: ZoneKind::EngineZone,
        };
        assert_eq!(error.severity(), Severity::Panic);
        assert_eq!(error.entity(), Some(entity));
        let message = error.to_string();
        assert!(message.starts_with("EngineZone "), "{message}");
        assert!(message.contains("has no Transform"), "{message}");
    }

    #[test]
    fn report_adds_the_name_and_keeps_the_severity() {
        let mut world = World::new();
        let entity = world.spawn(Name::new("left_wing")).id();
        let error = FdmError::ZoneWithoutTransform {
            entity,
            kind: ZoneKind::AeroZone,
        };
        let reported = ReportFdmError(error.clone()).apply(&mut world).unwrap_err();
        assert_eq!(reported.severity(), Severity::Panic);
        assert!(reported.to_string().contains("Name \"left_wing\""));
        assert_eq!(reported.downcast_ref::<FdmError>(), Some(&error));
    }

    #[test]
    fn severity_and_entity_of_each_variant() {
        let entity = Entity::from_raw_u32(7).unwrap();
        let cases = [
            (
                FdmError::RootNotDynamic { entity },
                Severity::Panic,
                "RigidBody::Dynamic",
            ),
            (
                FdmError::InvalidAeroZone {
                    entity,
                    problems: vec!["cl: NaN".into(), "span_m < 0".into()],
                },
                Severity::Panic,
                "cl: NaN; span_m < 0",
            ),
            (
                FdmError::UnknownAirfoil {
                    entity,
                    airfoil: "naca0012".into(),
                },
                Severity::Panic,
                "\"naca0012\"",
            ),
            (
                FdmError::PlaceholderCoefficient {
                    entity,
                    fields: vec!["cl".into(), "cd".into()],
                },
                Severity::Warning,
                "cl, cd",
            ),
            (
                FdmError::NonFiniteAeroForce { entity },
                Severity::Error,
                "not finite",
            ),
            (
                FdmError::NonFiniteThrust { entity },
                Severity::Error,
                "not finite",
            ),
            (
                FdmError::FarFromOrigin {
                    entity,
                    distance_m: 12_000.0,
                },
                Severity::Warning,
                "12 km",
            ),
        ];
        for (error, severity, text) in cases {
            assert_eq!(error.severity(), severity, "{error}");
            assert_eq!(error.entity(), Some(entity), "{error}");
            let message = error.to_string();
            assert!(message.contains(&entity.to_string()), "{message}");
            assert!(message.contains(text), "{message}");
        }
    }

    #[test]
    fn planet_with_gravity_has_no_entity() {
        let error = FdmError::PlanetWithGravity {
            gravity: Vec3::new(0.0, -9.81, 0.0),
        };
        assert_eq!(error.severity(), Severity::Panic);
        assert_eq!(error.entity(), None);
        let mut world = World::new();
        let reported = ReportFdmError(error.clone()).apply(&mut world).unwrap_err();
        assert_eq!(reported.downcast_ref::<FdmError>(), Some(&error));
    }
}
