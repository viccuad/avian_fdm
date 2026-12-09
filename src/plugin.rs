//! Plugin registration and the schedule of the FDM systems.
//!
//! ## Execution order in `PhysicsStepSystems::BroadPhase`
//!
//! ```text
//! Gravity -> Atmosphere -> FlightState -> Forces
//! ```
//!
//! The FDM chain runs in `BroadPhase`, not in `First`. This prevents a static
//! Bevy ambiguity with the Avian system `update_child_collider_position`. That
//! system writes `Position` and `Rotation` for child colliders in `First`. At
//! runtime, the two systems use different entities, but the static checker
//! cannot prove this. `BroadPhase` runs after `First`, so the order is always
//! correct.
//!
//! The Avian set `ForceSystems::ApplyConstantForces` runs in `Solver`, after
//! `BroadPhase`. Thus, the FDM always writes the forces and the planet gravity
//! before Avian reads them, in the same physics step.
//!
//! ## Add a custom system (for example, an autopilot)
//!
//! Use the named sets in [`AircraftFdmSystems`] to put your system in the
//! correct position:
//!
//! ```rust,no_run
//! # use bevy::prelude::*;
//! # use avian3d::prelude::*;
//! # use avian_fdm::plugin::AircraftFdmSystems;
//! // app.add_systems(PhysicsSchedule,
//! //     my_autopilot.after(AircraftFdmSystems::FlightState)
//! //                 .before(AircraftFdmSystems::Forces));
//! ```

use crate::_bevy::*;
use avian3d::diagnostics::AppDiagnosticsExt;
use avian3d::prelude::{PhysicsSchedule, PhysicsStepSystems};

use crate::aerodynamics::compute_aero_forces;
use crate::atmosphere::update_atmosphere;
use crate::diagnostics::FdmDiagnostics;
use crate::error::{FdmError, ReportFdmError, ZoneKind};
use crate::kinematics::update_flight_state;
use crate::planet::{report_planet_with_gravity, update_planet_gravity};
use crate::propulsion::compute_engine_zone_forces;
use crate::wind_tunnel::hold_flow;

/// Named system sets for the FDM pipeline. Use them to add custom systems.
///
/// Execution order: `Gravity` -> `Atmosphere` -> `FlightState` -> `Forces`
///
/// All sets run in `PhysicsStepSystems::BroadPhase`.
///
/// Example: an autopilot that reads `FlightState` and writes `ControlInputs`:
///
/// ```rust,no_run
/// # use bevy::prelude::*;
/// # use avian3d::prelude::*;
/// # use avian_fdm::plugin::AircraftFdmSystems;
/// // app.add_systems(PhysicsSchedule,
/// //     my_autopilot.after(AircraftFdmSystems::FlightState)
/// //                 .before(AircraftFdmSystems::Forces));
/// ```
#[derive(Debug, Hash, PartialEq, Eq, Clone, SystemSet)]
pub enum AircraftFdmSystems {
    /// Writes the planet gravity into `ConstantLinearAcceleration`, if a
    /// `PlanetResource` exists.
    Gravity,
    /// Updates the ISA atmosphere: density, pressure, temperature, and speed of sound.
    Atmosphere,
    /// Calculates `FlightState` (alpha, beta, airspeed, altitude) from the physics state.
    FlightState,
    /// Calculates all zone forces (engine and aerodynamic) and adds them on the root entity.
    Forces,
}

/// Adds all FDM subsystems that the active feature flags enable.
///
/// Add `PhysicsPlugins` before this plugin.
///
/// # Example
/// ```rust,no_run
/// use avian_fdm::plugin::AircraftFdmPlugin;
/// use bevy::prelude::*;
///
/// App::new()
///     .add_plugins(AircraftFdmPlugin::default())
///     .run();
/// ```
///
/// # Setup checks
///
/// In all builds, systems in `Last` report each problem of the setup as an
/// [`FdmError`]:
///
/// - [`FdmError::ZoneWithoutTransform`] for each new `AeroZone` or
///   `EngineZone` without a `Transform`. The FDM skips such a zone.
/// - [`FdmError::RootNotDynamic`] for each new aircraft root without
///   `RigidBody::Dynamic`.
/// - [`FdmError::InvalidAeroZone`] for an `AeroZone` with a table structure
///   error (unsorted breakpoints, dimension mismatches, NaN or Inf values) or a
///   negative size.
/// - [`FdmError::PlaceholderCoefficient`] for an `AeroZone` with a `Placeholder`
///   coefficient.
///
/// The checks of an `AeroZone` run again when game code changes the zone, for
/// example a flap coefficient. A system in `PreUpdate` reports
/// [`FdmError::UnknownAirfoil`].
///
/// A check runs in the frame of the spawn. Insert the `Transform` and the
/// `RigidBody` in the same frame as the zone and the root.
#[derive(Default)]
#[non_exhaustive]
pub struct AircraftFdmPlugin {}

impl Plugin for AircraftFdmPlugin {
    fn build(&self, app: &mut App) {
        if app
            .get_schedule(avian3d::prelude::PhysicsSchedule)
            .is_none()
        {
            panic!(
                "Failed to build `AircraftFdmPlugin`: \
                Avian's `PhysicsSchedule` was not found. \
                Add `PhysicsPlugins` before `AircraftFdmPlugin`."
            );
        }

        use crate::components::{
            AeroZone, AircraftGeometry, AtmosphereState, ControlInputs, EngineZone, Failure,
            FlightState, GizmoContours, GizmoShape, InducedDrag, LodDamping, PlanetGravity,
            ZoneForce,
        };
        app.register_type::<AircraftGeometry>()
            .register_type::<ControlInputs>()
            .register_type::<FlightState>()
            .register_type::<AtmosphereState>()
            .register_type::<AeroZone>()
            .register_type::<ZoneForce>()
            .register_type::<GizmoShape>()
            .register_type::<GizmoContours>()
            .register_type::<Failure>()
            .register_type::<InducedDrag>()
            .register_type::<LodDamping>()
            .register_type::<EngineZone>()
            .register_type::<PlanetGravity>();

        use crate::airfoil::{resolve_airfoil_names, AirfoilLibrary};
        app.init_resource::<AirfoilLibrary>()
            .add_systems(PreUpdate, resolve_airfoil_names);

        register_fdm_systems(app);
        app.add_systems(
            Last,
            (
                report_zones_without_transform,
                report_invalid_roots,
                report_invalid_aero_zones,
                report_planet_with_gravity,
            ),
        );
    }

    fn finish(&self, app: &mut App) {
        app.register_type::<FdmDiagnostics>()
            .register_physics_diagnostics::<FdmDiagnostics>();
    }
}

/// Reports [`FdmError::ZoneWithoutTransform`] for each new `AeroZone` or
/// `EngineZone` entity without a `Transform`.
///
/// The FDM systems query the `Transform` of each zone, so they skip a zone
/// without one. The zone components do not require `Transform`, because a
/// default (the root origin) gives wrong forces with no sign of the error.
///
/// It runs in `Last`, in all builds. Thus, it also checks the zones of a glTF
/// scene. A `Transform` that a command inserted in the same frame is already
/// there. Insert the `Transform` in the same frame as the zone.
#[allow(clippy::type_complexity)]
fn report_zones_without_transform(
    mut commands: Commands,
    zones: Query<
        (Entity, Has<crate::components::EngineZone>),
        (
            Or<(
                Added<crate::components::AeroZone>,
                Added<crate::components::EngineZone>,
            )>,
            Without<Transform>,
        ),
    >,
) {
    for (entity, is_engine) in &zones {
        let kind = if is_engine {
            ZoneKind::EngineZone
        } else {
            ZoneKind::AeroZone
        };
        commands.queue(ReportFdmError(FdmError::ZoneWithoutTransform {
            entity,
            kind,
        }));
    }
}

/// Adds the FDM system sets and systems to the `PhysicsSchedule`.
fn register_fdm_systems(app: &mut App) {
    app.configure_sets(
        PhysicsSchedule,
        (
            AircraftFdmSystems::Gravity,
            AircraftFdmSystems::Atmosphere,
            AircraftFdmSystems::FlightState,
            AircraftFdmSystems::Forces,
        )
            .chain()
            .in_set(PhysicsStepSystems::BroadPhase),
    );

    app.add_systems(
        PhysicsSchedule,
        update_planet_gravity.in_set(AircraftFdmSystems::Gravity),
    );
    app.add_systems(
        PhysicsSchedule,
        update_atmosphere.in_set(AircraftFdmSystems::Atmosphere),
    );
    app.add_systems(
        PhysicsSchedule,
        update_flight_state.in_set(AircraftFdmSystems::FlightState),
    );
    app.add_systems(
        PhysicsSchedule,
        (compute_engine_zone_forces, compute_aero_forces)
            .chain()
            .in_set(AircraftFdmSystems::Forces),
    );
    app.add_systems(
        PhysicsSchedule,
        hold_flow
            .in_set(PhysicsStepSystems::BroadPhase)
            .before(AircraftFdmSystems::Gravity),
    );
}

/// Reports [`FdmError::RootNotDynamic`] for each new aircraft root without
/// `RigidBody::Dynamic`.
///
/// A `RigidBody::Static` or `RigidBody::Kinematic` root ignores all forces, so
/// the aerodynamic forces cannot move the aircraft. It runs in `Last`, after
/// all commands of the frame.
fn report_invalid_roots(
    mut commands: Commands,
    roots: Query<
        (Entity, &avian3d::prelude::RigidBody),
        Added<crate::components::AircraftGeometry>,
    >,
) {
    for (entity, body) in &roots {
        if !body.is_dynamic() {
            commands.queue(ReportFdmError(FdmError::RootNotDynamic { entity }));
        }
    }
}

/// Reports [`FdmError::InvalidAeroZone`] and
/// [`FdmError::PlaceholderCoefficient`] for each new or changed `AeroZone`.
///
/// `Changed` includes `Added`. The system runs after `resolve_airfoil_names`
/// (`PreUpdate`), so a zone with a registered airfoil has no `Placeholder`
/// field. It runs again when game code changes a coefficient. It reports all
/// structure problems of one zone as one error, and all `Placeholder` fields
/// of one zone as one error.
fn report_invalid_aero_zones(
    mut commands: Commands,
    zones: Query<(Entity, &crate::components::AeroZone), Changed<crate::components::AeroZone>>,
) {
    for (entity, zone) in &zones {
        let problems = zone.validate("zone");
        if !problems.is_empty() {
            commands.queue(ReportFdmError(FdmError::InvalidAeroZone {
                entity,
                problems,
            }));
        }
        let fields = zone.placeholder_fields();
        if !fields.is_empty() {
            commands.queue(ReportFdmError(FdmError::PlaceholderCoefficient {
                entity,
                fields,
            }));
        }
    }
}
