//! Components that mark a J3Cub authored in Blender with Skein.
//!
//! The Blender objects only say *what* each part is. Rust then adds the
//! avian_fdm components with the J3Cub data. Thus, the coefficients and the
//! masses exist only in Rust, and the `.blend` file has no copies that can
//! become out of date. The Skein documentation calls this pattern "components
//! as APIs".
//!
//! The Skein Blender add-on cannot edit `Vec` fields. These components use
//! only scalar fields and enums.
//!
//! ## What each Blender object carries
//!
//! | Object | Components |
//! |---|---|
//! | Root empty | [`J3CubAircraft`] |
//! | Aerodynamic zone or engine | [`J3CubZone`] on the object. [`J3CubHullCollider`] on its mesh. |
//! | Mass-only zone | [`J3CubHullCollider`] on its mesh. |
//!
//! The origin of each zone object is the point where its force acts (for a
//! wing section, the quarter-chord point).

use bevy_app::prelude::*;
use bevy_ecs::prelude::*;
use bevy_reflect::prelude::*;

/// Makes the collider of this mesh entity from the convex hull of its mesh.
///
/// Avian has `ColliderConstructor::ConvexHullFromMesh` for this. It needs the
/// avian3d `collider-from-mesh` feature. That feature adds Avian systems that
/// need the `Mesh` asset events in every app. With Cargo feature unification,
/// the feature would also reach the `avian_fdm` tests and the headless apps
/// that have no meshes. Thus, this crate builds the hull itself.
#[derive(Component, Reflect, Default, Clone, Copy, Debug)]
#[reflect(Component, Default)]
pub struct J3CubHullCollider;

/// Marks the root of a J3Cub. Rust adds the root components (rigid body,
/// reference geometry, induced drag, and the FDM state).
#[derive(Component, Reflect, Default, Clone, Copy, Debug)]
#[reflect(Component, Default)]
pub struct J3CubAircraft;
/// The part of the J3Cub that a zone represents.
#[derive(Reflect, Default, Clone, Copy, Debug, PartialEq, Eq)]
#[reflect(Default)]
pub enum J3CubZoneKind {
    /// Wing section with the USA-35B airfoil.
    #[default]
    Wing,
    /// Left aileron.
    AileronLeft,
    /// Right aileron.
    AileronRight,
    /// Horizontal stabilizer.
    HStab,
    /// Elevator.
    Elevator,
    /// Vertical fin.
    VFin,
    /// Rudder.
    Rudder,
    /// One main landing gear (leg and wheel). It carries half of the JSBSim gear drag.
    MainGear,
    /// Forward fuselage, with drag only. `area_m2` is its frontal area.
    Fuselage,
    /// Engine and propeller.
    Engine,
}

/// Marks an aerodynamic zone or the engine of a J3Cub. Rust adds the matching
/// `AeroZone` or `EngineZone`.
///
/// The zone must be a direct child of the [`J3CubAircraft`] root. Its local
/// `Transform` is in the avian_fdm body frame, with the origin at the origin of
/// the JSBSim structural frame (the wing leading edge).
#[derive(Component, Reflect, Default, Clone, Copy, Debug)]
#[reflect(Component, Default)]
pub struct J3CubZone {
    /// The part that this zone represents.
    pub kind: J3CubZoneKind,
    /// Aerodynamic area of the zone (m^2). The engine ignores it.
    pub area_m2: f32,
    /// Reference chord of the zone (m). The engine and the main gear ignore it.
    pub chord_m: f32,
}

/// Registers the J3Cub marker components, so that the Skein add-on can fetch
/// them from the type registry.
pub struct J3CubPlugin;

impl Plugin for J3CubPlugin {
    fn build(&self, app: &mut App) {
        app.register_type::<J3CubAircraft>()
            .register_type::<J3CubZone>()
            .register_type::<J3CubZoneKind>()
            .register_type::<J3CubHullCollider>();
    }
}
