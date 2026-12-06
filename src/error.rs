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
}

impl FdmError {
    /// The severity of this problem. This is the only place of the severity
    /// table.
    pub fn severity(&self) -> Severity {
        match self {
            Self::ZoneWithoutTransform { .. } => Severity::Panic,
        }
    }

    /// The entity that has the problem, if there is one.
    pub fn entity(&self) -> Option<Entity> {
        match self {
            Self::ZoneWithoutTransform { entity, .. } => Some(*entity),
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
}
