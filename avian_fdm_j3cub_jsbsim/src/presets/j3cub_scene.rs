//! Components that mark a J3Cub authored in Blender with Skein.
//!
//! The Blender objects only say *what* each part is. [`J3CubPlugin`] then adds
//! the avian_fdm components with the J3Cub data from Rust. Thus, the
//! coefficients exist only in Rust, and the `.blend` file has no copies that
//! can become out of date. The Skein documentation calls this pattern
//! "components as APIs".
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
//! | Mass-only zone | [`J3CubHullCollider`] or [`J3CubCapsuleCollider`] on its mesh. |
//!
//! The Blender objects carry no mass. [`J3CubPlugin`] finds the mass of each
//! zone by its name in [`j3cub::ZONE_MASSES`].
//!
//! The zone colliders give only the mass, the CG, and the inertia. They have
//! `ColliderDisabled`, so they do not collide. The collision shape of the
//! aircraft is one convex hull of all zone meshes ([`J3CubCollisionHull`]).
//! Thus, the broad phase has one collider for each aircraft, not one for each
//! zone.
//!
//! The origin of each zone object is the point where its force acts (for a
//! wing section, the quarter-chord point).

use std::collections::HashSet;
use std::path::{Path, PathBuf};

use avian3d::math::ToRealPrecision;
use avian3d::prelude::{CenterOfMass, Collider, ColliderDisabled, Mass};
use bevy_app::prelude::*;
use bevy_asset::io::embedded::EmbeddedAssetRegistry;
use bevy_asset::{AssetPlugin, Assets};
use bevy_ecs::prelude::*;
use bevy_ecs::system::SystemParam;
use bevy_gltf::GltfPlugin;
use bevy_image::ImagePlugin;
use bevy_math::Vec3;
use bevy_mesh::{Mesh, Mesh3d, MeshPlugin, VertexAttributeValues};
use bevy_reflect::prelude::*;
use bevy_skein::SkeinPlugin;
use bevy_transform::prelude::*;
use bevy_world_serialization::{WorldAssetRoot, WorldSerializationPlugin};

use avian_fdm::airfoil::{resolve_airfoil_names, AirfoilLibrary, RegisterAirfoil};
use avian_fdm::components::{AeroZone, ControlSurfaceRole, EngineZone};

use super::j3cub;
use super::j3cub_source::{mass_budget, StructuralLocation};
use crate::airfoils::{usa35b_wing, USA35B_WING_NAME};

/// Asset path of the J3Cub zone set that Blender exports. [`J3CubPlugin`]
/// embeds the file in the binary, so the app reads no file at run time.
pub const SCENE_PATH: &str = "embedded://avian_fdm_j3cub_jsbsim/j3cub_fdm.glb";
const EMBEDDED_PATH: &str = "avian_fdm_j3cub_jsbsim/j3cub_fdm.glb";

/// Triggered on a J3Cub aircraft when all its zones are ready: each zone hull
/// has its collider, and each wing zone has its airfoil tables. At this time,
/// the aircraft also has its [`J3CubCollisionHull`].
///
/// At this time, the aircraft entity is a top-level entity, and its
/// `Transform` is its world transform. Set the start velocity and the controls
/// in an observer:
///
/// ```rust,no_run
/// # use avian3d::prelude::LinearVelocity;
/// # use avian_fdm_j3cub_jsbsim::presets::j3cub_scene::J3CubReady;
/// # use bevy::prelude::*;
/// # fn setup(app: &mut App) {
/// app.add_observer(|ready: On<J3CubReady>, mut commands: Commands| {
///     commands.entity(ready.entity).insert(LinearVelocity(Vec3::new(27.0, 0.0, 0.0)));
/// });
/// # }
/// ```
#[derive(EntityEvent, Clone, Copy, Debug)]
pub struct J3CubReady {
    /// The aircraft entity (with [`J3CubAircraft`]).
    pub entity: Entity,
}

/// A problem that [`J3CubPlugin`] found in the J3Cub scene. The plugin reports
/// it through the Bevy error handler, with the same pattern as `FdmError`.
/// The `Name` of the entity is in the error context.
///
/// All problems are mistakes in the Blender file or in the zone tables. Thus,
/// all have the severity `Severity::Panic`. An application can handle them
/// with `error.downcast_ref::<J3CubSceneError>()` in its error handler.
#[derive(thiserror::Error, Debug, Clone, PartialEq)]
#[non_exhaustive]
pub enum J3CubSceneError {
    /// A zone collider has no entry in [`j3cub::ZONE_MASSES`].
    #[error(
        "Zone collider {entity} has no entry in j3cub::ZONE_MASSES. Give the glTF node the name \
         of an entry. Avian uses the density mass of the shape."
    )]
    MissingZoneMass {
        /// The collider entity.
        entity: Entity,
    },
    /// A zone collider with a point mass is not below a [`J3CubAircraft`].
    #[error(
        "Zone collider {entity} has a point mass, but it is not below a J3CubAircraft. Make the \
         zone a descendant of the J3CubAircraft root."
    )]
    ZoneNotBelowAircraft {
        /// The collider entity.
        entity: Entity,
    },
    /// The mesh of a zone collider has no `Float32x3` positions.
    #[error(
        "The mesh of zone collider {entity} has no Float32x3 positions. Export the mesh from \
         Blender with vertex positions."
    )]
    MeshWithoutPositions {
        /// The collider entity.
        entity: Entity,
    },
    /// The convex hull of a [`J3CubHullCollider`] mesh failed.
    #[error(
        "The convex hull of J3CubHullCollider {entity} failed (flat mesh or too few points). \
         Give the mesh volume in Blender."
    )]
    HullFailed {
        /// The collider entity.
        entity: Entity,
    },
    /// The mesh of a [`J3CubCapsuleCollider`] is not centred on its origin.
    #[error(
        "The mesh of J3CubCapsuleCollider {entity} is not centred on its origin. Centre the mesh \
         on its origin in Blender."
    )]
    CapsuleNotCentred {
        /// The collider entity.
        entity: Entity,
    },
    /// The convex hull of all zone meshes of an aircraft failed.
    #[error(
        "The collision hull of J3CubAircraft {entity} failed (no zone mesh with positions, or \
         all points in one plane). Give the zone meshes volume in Blender."
    )]
    CollisionHullFailed {
        /// The aircraft entity.
        entity: Entity,
    },
    /// A [`J3CubZone`] that is not an engine has no area.
    #[error(
        "J3CubZone {entity} ({kind:?}) has no area, so it makes no aerodynamic force. Set \
         area_m2 to a value above zero."
    )]
    ZoneWithoutArea {
        /// The zone entity.
        entity: Entity,
        /// The part that the zone represents.
        kind: J3CubZoneKind,
    },
}

impl J3CubSceneError {
    /// The severity of this problem. All problems are `Severity::Panic`.
    pub fn severity(&self) -> Severity {
        Severity::Panic
    }

    /// The entity that has the problem.
    pub fn entity(&self) -> Entity {
        match self {
            Self::MissingZoneMass { entity }
            | Self::ZoneNotBelowAircraft { entity }
            | Self::MeshWithoutPositions { entity }
            | Self::HullFailed { entity }
            | Self::CapsuleNotCentred { entity }
            | Self::CollisionHullFailed { entity }
            | Self::ZoneWithoutArea { entity, .. } => *entity,
        }
    }
}

/// Sends one [`J3CubSceneError`] to the Bevy error handler. It adds the `Name`
/// of the entity to the error, as `ReportFdmError` does.
struct ReportJ3CubSceneError(J3CubSceneError);

impl Command for ReportJ3CubSceneError {
    type Out = Result;

    fn apply(self, world: &mut World) -> Result {
        let name = world
            .get::<Name>(self.0.entity())
            .map(|name| format!("Name \"{name}\""));
        let reported: Result = Err(BevyError::new(self.0.severity(), self.0));
        match name {
            Some(name) => reported.with_context(|| name),
            None => reported,
        }
    }
}

/// A J3Cub aircraft whose zones are not ready yet.
#[derive(Component)]
struct J3CubLoading;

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

/// Makes the collider of this mesh entity a capsule ([`Collider::capsule`],
/// the shape of the Bevy `Capsule3d`).
///
/// The capsule axis is the local Y axis of the mesh, and the capsule centre is
/// the mesh origin. The radius and the length come from the bounds of the mesh
/// vertices. Thus, Blender keeps the shape, and the marker has no fields.
#[derive(Component, Reflect, Default, Clone, Copy, Debug)]
#[reflect(Component, Default)]
pub struct J3CubCapsuleCollider;

/// Query filter for the zone colliders of a J3Cub: the mesh entities with
/// [`J3CubHullCollider`] or [`J3CubCapsuleCollider`]. Their colliders have
/// `ColliderDisabled`.
pub type J3CubZoneCollider = Or<(With<J3CubHullCollider>, With<J3CubCapsuleCollider>)>;

/// Marks the collision shape of a J3Cub: a child entity of the
/// [`J3CubAircraft`] root with the convex hull of all zone meshes, in the body
/// frame.
///
/// [`J3CubPlugin`] spawns it before [`J3CubReady`]. It has `Mass(0.0)`, so the
/// zone colliders alone give the mass properties. The hull also fills the
/// space below the wing and between the wing and the tail.
#[derive(Component, Default, Clone, Copy, Debug)]
pub struct J3CubCollisionHull;

/// The collision hull of the first J3Cub. All J3Cubs have the same zone set,
/// so the other aircraft get a copy. A copy of a `Collider` shares its shape.
#[derive(Resource, Default)]
struct SharedCollisionHull(Option<Collider>);

/// Marks the root of a J3Cub. [`J3CubPlugin`] adds the root components
/// (rigid body, reference geometry, induced drag, and the FDM state).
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

/// Marks an aerodynamic zone or the engine of a J3Cub. [`J3CubPlugin`] adds the
/// matching `AeroZone` or `EngineZone`.
///
/// The zone must be a direct child of the [`J3CubAircraft`] root. Its local
/// `Transform` is in the avian_fdm body frame, with the origin at the origin of
/// the JSBSim structural frame (the wing leading edge). The zone coefficients
/// are calibrated for the zone set of `assets/j3cub_fdm.glb` (see
/// [`super::j3cub`]).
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

/// The set of zone masses that the J3Cub uses ([`j3cub::ZONE_MASSES`]). Change
/// this resource to swap the layout at run time. Avian then calculates the
/// mass properties again.
#[derive(Resource, Reflect, Default, Clone, Copy, Debug, PartialEq, Eq)]
#[reflect(Resource, Default)]
pub enum J3CubMassLayout {
    /// Zone masses in the typical ranges of a restored J-3. The total mass
    /// and the CG agree with JSBSim. The inertia is larger than the JSBSim
    /// estimate.
    #[default]
    Realistic,
    /// Zone masses that agree with the JSBSim mass, CG, and inertia. The
    /// JSBSim inertia is an estimate. To agree with it, the tail and the aft
    /// fuselage are lighter than on a real J-3. Use it to compare with JSBSim.
    MatchJsbsim,
}

/// Adds the avian_fdm components to entities with [`J3CubAircraft`] and
/// [`J3CubZone`], registers the USA-35B wing airfoil, and embeds the J3Cub
/// zone set ([`SCENE_PATH`]).
///
/// It also adds the plugins that load the glTF scene, if the app does not have
/// them yet: `AssetPlugin`, `ImagePlugin`, `MeshPlugin`,
/// `WorldSerializationPlugin`, `GltfPlugin`, and `SkeinPlugin`. Thus, add it
/// after `DefaultPlugins` (or after these plugins) and after `AircraftFdmPlugin`.
pub struct J3CubPlugin;

impl Plugin for J3CubPlugin {
    fn build(&self, app: &mut App) {
        if !app.is_plugin_added::<AssetPlugin>() {
            app.add_plugins(AssetPlugin::default());
        }
        if !app.is_plugin_added::<ImagePlugin>() {
            app.add_plugins(ImagePlugin::default());
        }
        if !app.is_plugin_added::<MeshPlugin>() {
            app.add_plugins(MeshPlugin);
        }
        if !app.is_plugin_added::<WorldSerializationPlugin>() {
            app.add_plugins(WorldSerializationPlugin);
        }
        if !app.is_plugin_added::<GltfPlugin>() {
            app.add_plugins(GltfPlugin::default());
        }
        if !app.is_plugin_added::<SkeinPlugin>() {
            app.add_plugins(SkeinPlugin { handle_brp: false });
        }
        app.world_mut()
            .resource_mut::<EmbeddedAssetRegistry>()
            .insert_asset(
                PathBuf::new(),
                Path::new(EMBEDDED_PATH),
                include_bytes!("../../assets/j3cub_fdm.glb").as_slice(),
            );

        app.register_type::<J3CubAircraft>()
            .register_type::<J3CubZone>()
            .register_type::<J3CubZoneKind>()
            .register_type::<J3CubHullCollider>()
            .register_type::<J3CubCapsuleCollider>()
            .register_type::<J3CubMassLayout>()
            .init_resource::<J3CubMassLayout>()
            .init_resource::<SharedCollisionHull>()
            .init_resource::<AirfoilLibrary>()
            .register_airfoil(USA35B_WING_NAME, usa35b_wing())
            .add_systems(
                PreUpdate,
                (
                    insert_aircraft_components,
                    insert_zone_components,
                    insert_hull_colliders,
                    insert_capsule_colliders,
                    apply_mass_layout,
                )
                    .before(resolve_airfoil_names),
            )
            .add_systems(PreUpdate, finish_loading.after(resolve_airfoil_names));
    }
}

/// Inserts the Avian `Mass` of the selected layout on new zone colliders, and
/// on all zone colliders when the layout changes. The mass comes from
/// [`j3cub::ZONE_MASSES`], by the name of the collider entity (the glTF mesh
/// entity has the name of its node).
///
/// A zone that carries a JSBSim pointmass (pilot, fuel, or wheel) also gets a
/// `CenterOfMass` at the JSBSim location. Then the shape of the zone does not
/// set its centre of mass, and the mass model is the JSBSim mass model.
#[allow(clippy::type_complexity)]
fn apply_mass_layout(
    mut commands: Commands,
    layout: Res<J3CubMassLayout>,
    colliders: Query<(Entity, Option<&Name>), J3CubZoneCollider>,
    added: Query<(), Or<(Added<J3CubHullCollider>, Added<J3CubCapsuleCollider>)>>,
    transforms: Query<&Transform>,
    parents: Query<&ChildOf>,
    roots: Query<(), With<J3CubAircraft>>,
) {
    for (entity, name) in &colliders {
        let is_new = added.contains(entity);
        if !(layout.is_changed() || is_new) {
            continue;
        }
        let name = name.map(Name::as_str);
        match name.and_then(j3cub::zone_masses) {
            Some(mass) => {
                commands.entity(entity).insert(Mass(mass.kg(*layout)));
            }
            None => commands.queue(ReportJ3CubSceneError(J3CubSceneError::MissingZoneMass {
                entity,
            })),
        }
        let point_mass = name
            .filter(|_| is_new)
            .and_then(mass_budget::zone_composition)
            .and_then(|zone| zone.point_mass);
        if let Some(point_mass) = point_mass {
            let body_point = point_mass
                .point_mass()
                .location
                .body_offset_from_m(StructuralLocation::inches(0.0, 0.0, 0.0));
            match pose_in_aircraft(entity, &transforms, &parents, &roots) {
                Some(pose) => {
                    let local = pose.compute_affine().inverse().transform_point3(body_point);
                    commands.entity(entity).insert(CenterOfMass(local));
                }
                None => commands.queue(ReportJ3CubSceneError(
                    J3CubSceneError::ZoneNotBelowAircraft { entity },
                )),
            }
        }
    }
}

/// The pose of `entity` relative to its [`J3CubAircraft`] root (the body
/// frame), or `None` if no ancestor is a J3Cub root.
fn pose_in_aircraft(
    entity: Entity,
    transforms: &Query<&Transform>,
    parents: &Query<&ChildOf>,
    roots: &Query<(), With<J3CubAircraft>>,
) -> Option<Transform> {
    let mut pose = transforms.get(entity).copied().unwrap_or_default();
    let mut current = entity;
    loop {
        let parent = parents.get(current).ok()?.parent();
        if roots.contains(parent) {
            return Some(pose);
        }
        pose = transforms.get(parent).copied().unwrap_or_default() * pose;
        current = parent;
    }
}

/// The vertex positions of a zone mesh, or
/// [`J3CubSceneError::MeshWithoutPositions`] if the mesh has no `Float32x3`
/// positions.
fn zone_mesh_positions(mesh: &Mesh, entity: Entity) -> Result<&[[f32; 3]], J3CubSceneError> {
    match mesh.attribute(Mesh::ATTRIBUTE_POSITION) {
        Some(VertexAttributeValues::Float32x3(positions)) => Ok(positions),
        _ => Err(J3CubSceneError::MeshWithoutPositions { entity }),
    }
}

/// Inserts the hull collider, with `ColliderDisabled`, when the mesh asset is
/// loaded. Apps without
/// meshes (for example headless tests) have no `Assets<Mesh>`. Then the
/// system does nothing.
///
/// A failed hull leaves the entity without a `Collider`. The system reports
/// each entity once, not in each frame.
#[allow(clippy::type_complexity)]
fn insert_hull_colliders(
    mut commands: Commands,
    mut reported: Local<HashSet<Entity>>,
    meshes: Option<Res<Assets<Mesh>>>,
    hulls: Query<(Entity, &Mesh3d), (With<J3CubHullCollider>, Without<Collider>)>,
) {
    let Some(meshes) = meshes else {
        return;
    };
    for (entity, mesh3d) in &hulls {
        let Some(mesh) = meshes.get(&mesh3d.0) else {
            continue;
        };
        let positions = match zone_mesh_positions(mesh, entity) {
            Ok(positions) => positions,
            Err(error) => {
                if reported.insert(entity) {
                    commands.queue(ReportJ3CubSceneError(error));
                }
                continue;
            }
        };
        let points: Vec<_> = positions
            .iter()
            .map(|p| Vec3::from_array(*p).real())
            .collect();
        match Collider::convex_hull(&points) {
            Some(collider) => {
                commands.entity(entity).insert((collider, ColliderDisabled));
            }
            None => {
                if reported.insert(entity) {
                    commands.queue(ReportJ3CubSceneError(J3CubSceneError::HullFailed {
                        entity,
                    }));
                }
            }
        }
    }
}

/// Inserts the capsule collider, with `ColliderDisabled`, when the mesh asset
/// is loaded. Apps without meshes have no `Assets<Mesh>`. Then the system does
/// nothing.
///
/// A mesh without positions leaves the entity without a `Collider`. The system
/// reports each entity once, not in each frame.
#[allow(clippy::type_complexity)]
fn insert_capsule_colliders(
    mut commands: Commands,
    mut reported: Local<HashSet<Entity>>,
    meshes: Option<Res<Assets<Mesh>>>,
    capsules: Query<(Entity, &Mesh3d), (With<J3CubCapsuleCollider>, Without<Collider>)>,
) {
    // The glTF export stores the positions in f32. A larger offset means that
    // the mesh in Blender is not centred on its origin.
    let centre_tolerance_m = 1.0e-3;

    let Some(meshes) = meshes else {
        return;
    };
    for (entity, mesh3d) in &capsules {
        let Some(mesh) = meshes.get(&mesh3d.0) else {
            continue;
        };
        let positions = match zone_mesh_positions(mesh, entity) {
            Ok(positions) => positions,
            Err(error) => {
                if reported.insert(entity) {
                    commands.queue(ReportJ3CubSceneError(error));
                }
                continue;
            }
        };
        let (min, max) = positions
            .iter()
            .map(|p| Vec3::from_array(*p))
            .fold((Vec3::MAX, Vec3::MIN), |(min, max), p| {
                (min.min(p), max.max(p))
            });
        let half_extents = (max - min) * 0.5;
        if ((max + min) * 0.5).length() > centre_tolerance_m {
            commands.queue(ReportJ3CubSceneError(J3CubSceneError::CapsuleNotCentred {
                entity,
            }));
        }
        let radius = half_extents.x.max(half_extents.z);
        let length = (2.0 * (half_extents.y - radius)).max(0.0);
        commands
            .entity(entity)
            .insert((Collider::capsule(radius, length), ColliderDisabled));
    }
}

fn insert_aircraft_components(
    mut commands: Commands,
    roots: Query<(Entity, Option<&Transform>), Added<J3CubAircraft>>,
) {
    for (entity, transform) in &roots {
        let transform = transform.copied().unwrap_or_default();
        commands.entity(entity).insert((
            j3cub::j3cub_core_bundle(transform),
            j3cub::induced_drag(),
            J3CubLoading,
        ));
    }
}

/// When all zones of a loading aircraft are ready, spawns its
/// [`J3CubCollisionHull`], moves the aircraft to the top level with its world
/// transform, despawns the empty scene root, and triggers [`J3CubReady`].
///
/// An Avian rigid body must not move with a parent entity. After this system,
/// the aircraft `Transform` is its world transform, as for a hand-built root.
///
/// If the collision hull fails, the system reports
/// [`J3CubSceneError::CollisionHullFailed`], and the aircraft has no collision
/// shape.
#[allow(clippy::type_complexity, clippy::too_many_arguments)]
fn finish_loading(
    mut commands: Commands,
    roots: Query<(Entity, &GlobalTransform, Ref<J3CubLoading>)>,
    children: Query<&Children>,
    parents: Query<&ChildOf>,
    scene_roots: Query<(), With<WorldAssetRoot>>,
    colliders: Query<Has<Collider>, J3CubZoneCollider>,
    zones: Query<(Option<&AeroZone>, Has<EngineZone>), With<J3CubZone>>,
    mut hulls: CollisionHulls,
) {
    for (root, global, loading) in &roots {
        // `j3cub_core_bundle` resets the GlobalTransform. Wait one frame for
        // the transform propagation.
        if loading.is_added() {
            continue;
        }
        let mut collider_count = 0;
        let mut ready = true;
        for entity in children.iter_descendants(root) {
            if let Ok(has_collider) = colliders.get(entity) {
                collider_count += 1;
                ready &= has_collider;
            }
            if let Ok((aero, engine)) = zones.get(entity) {
                // A zone with an airfoil name waits for its tables.
                ready &= engine
                    || aero.is_some_and(|zone| {
                        zone.airfoil_name.is_empty() || !zone.cl.is_placeholder()
                    });
            }
        }
        if !ready || collider_count == 0 {
            continue;
        }
        match hulls.hull(root, &children, &parents) {
            Some(hull) => {
                commands.spawn((
                    J3CubCollisionHull,
                    Name::new("J3CubCollisionHull"),
                    hull,
                    Mass(0.0),
                    Transform::default(),
                    ChildOf(root),
                ));
            }
            None => commands.queue(ReportJ3CubSceneError(
                J3CubSceneError::CollisionHullFailed { entity: root },
            )),
        }
        let scene_root = parents
            .iter_ancestors(root)
            .find(|&entity| scene_roots.contains(entity));
        commands
            .entity(root)
            .remove::<(J3CubLoading, ChildOf)>()
            .insert(global.compute_transform());
        if let Some(scene_root) = scene_root {
            commands.entity(scene_root).despawn();
        }
        commands.trigger(J3CubReady { entity: root });
    }
}

/// The sources of the collision hull of an aircraft.
#[derive(SystemParam)]
struct CollisionHulls<'w, 's> {
    shared: ResMut<'w, SharedCollisionHull>,
    meshes: Option<Res<'w, Assets<Mesh>>>,
    zone_meshes: Query<'w, 's, &'static Mesh3d, J3CubZoneCollider>,
    transforms: Query<'w, 's, &'static Transform>,
    aircraft: Query<'w, 's, (), With<J3CubAircraft>>,
}

impl CollisionHulls<'_, '_> {
    /// The collision hull of `root`: the shared hull, or else the convex hull
    /// of the vertices of all its zone meshes, in the body frame. `None` if
    /// the hull fails.
    fn hull(
        &mut self,
        root: Entity,
        children: &Query<&Children>,
        parents: &Query<&ChildOf>,
    ) -> Option<Collider> {
        if let Some(hull) = &self.shared.0 {
            return Some(hull.clone());
        }
        let meshes = self.meshes.as_deref()?;
        let mut points = Vec::new();
        for entity in children.iter_descendants(root) {
            let Ok(mesh3d) = self.zone_meshes.get(entity) else {
                continue;
            };
            let Some(positions) = meshes
                .get(&mesh3d.0)
                .and_then(|mesh| zone_mesh_positions(mesh, entity).ok())
            else {
                continue;
            };
            let Some(pose) = pose_in_aircraft(entity, &self.transforms, parents, &self.aircraft)
            else {
                continue;
            };
            points.extend(
                positions
                    .iter()
                    .map(|p| pose.transform_point(Vec3::from_array(*p)).real()),
            );
        }
        let hull = Collider::convex_hull(&points)?;
        self.shared.0 = Some(hull.clone());
        Some(hull)
    }
}

fn insert_zone_components(
    mut commands: Commands,
    zones: Query<(Entity, &J3CubZone), Added<J3CubZone>>,
) {
    for (entity, zone) in &zones {
        let (area, chord) = (zone.area_m2, zone.chord_m);
        if zone.kind != J3CubZoneKind::Engine && area <= 0.0 {
            commands.queue(ReportJ3CubSceneError(J3CubSceneError::ZoneWithoutArea {
                entity,
                kind: zone.kind,
            }));
        }
        let aero = match zone.kind {
            J3CubZoneKind::Engine => {
                commands.entity(entity).insert(j3cub::engine());
                continue;
            }
            J3CubZoneKind::Wing => j3cub::wing_aero(area, chord),
            J3CubZoneKind::AileronLeft => {
                j3cub::aileron_aero(ControlSurfaceRole::AileronLeft, area, chord)
            }
            J3CubZoneKind::AileronRight => {
                j3cub::aileron_aero(ControlSurfaceRole::AileronRight, area, chord)
            }
            J3CubZoneKind::HStab => j3cub::hstab_aero(area, chord),
            J3CubZoneKind::Elevator => j3cub::elevator_aero(area, chord),
            J3CubZoneKind::VFin => j3cub::vfin_aero(area, chord),
            J3CubZoneKind::Rudder => j3cub::rudder_aero(area, chord),
            J3CubZoneKind::MainGear => j3cub::gear_aero(area, 0.5),
            J3CubZoneKind::Fuselage => j3cub::fuselage_aero(area),
        };
        commands.entity(entity).insert(aero);
    }
}
