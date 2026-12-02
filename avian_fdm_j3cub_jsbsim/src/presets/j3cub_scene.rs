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
//! | Mass-only zone | [`J3CubHullCollider`] on its mesh. |
//!
//! The Blender objects carry no mass. [`J3CubPlugin`] finds the mass of each
//! zone by its name in [`j3cub::ZONE_MASSES`].
//!
//! The origin of each zone object is the point where its force acts (for a
//! wing section, the quarter-chord point).

use std::path::{Path, PathBuf};

use avian3d::math::ToRealPrecision;
use avian3d::prelude::{Collider, Mass};
use bevy_app::prelude::*;
use bevy_asset::io::embedded::EmbeddedAssetRegistry;
use bevy_asset::{AssetPlugin, Assets};
use bevy_ecs::prelude::*;
use bevy_gltf::GltfPlugin;
use bevy_image::ImagePlugin;
use bevy_log::warn_once;
use bevy_math::Vec3;
use bevy_mesh::{Mesh, Mesh3d, MeshPlugin, VertexAttributeValues};
use bevy_reflect::prelude::*;
use bevy_skein::SkeinPlugin;
use bevy_transform::prelude::*;
use bevy_world_serialization::{WorldAssetRoot, WorldSerializationPlugin};

use avian_fdm::airfoil::{resolve_airfoil_names, AirfoilLibrary, RegisterAirfoil};
use avian_fdm::components::{AeroZone, ControlSurfaceRole, EngineZone};

use super::j3cub;
use crate::airfoils::{usa35b_wing, USA35B_WING_NAME};

/// Asset path of the J3Cub zone set that Blender exports. [`J3CubPlugin`]
/// embeds the file in the binary, so the app reads no file at run time.
pub const SCENE_PATH: &str = "embedded://avian_fdm_j3cub_jsbsim/j3cub_fdm.glb";
const EMBEDDED_PATH: &str = "avian_fdm_j3cub_jsbsim/j3cub_fdm.glb";

/// Triggered on a J3Cub aircraft when all its zones are ready: each zone hull
/// has its collider, and each wing zone has its airfoil tables.
///
/// At this time, the aircraft entity is a top-level entity, and its
/// `Transform` is its world transform. Set the start velocity and the controls
/// in an observer:
///
/// ```rust,ignore
/// app.add_observer(|ready: On<J3CubReady>, mut commands: Commands| {
///     commands.entity(ready.entity).insert(LinearVelocity(Vec3::new(27.0, 0.0, 0.0)));
/// });
/// ```
#[derive(EntityEvent, Clone, Copy, Debug)]
pub struct J3CubReady {
    /// The aircraft entity (with [`J3CubAircraft`]).
    pub entity: Entity,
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
            .register_type::<J3CubMassLayout>()
            .init_resource::<J3CubMassLayout>()
            .init_resource::<AirfoilLibrary>()
            .register_airfoil(USA35B_WING_NAME, usa35b_wing())
            .add_systems(
                PreUpdate,
                (
                    insert_aircraft_components,
                    insert_zone_components,
                    insert_hull_colliders,
                    apply_mass_layout,
                )
                    .before(resolve_airfoil_names),
            )
            .add_systems(PreUpdate, finish_loading.after(resolve_airfoil_names));
    }
}

/// Inserts the Avian `Mass` of the selected layout on new zone hulls, and on
/// all zone hulls when the layout changes. The mass comes from
/// [`j3cub::ZONE_MASSES`], by the name of the hull entity (the glTF mesh entity
/// has the name of its node).
fn apply_mass_layout(
    mut commands: Commands,
    layout: Res<J3CubMassLayout>,
    hulls: Query<(Entity, Option<&Name>, Ref<J3CubHullCollider>)>,
) {
    for (entity, name, hull) in &hulls {
        if !(layout.is_changed() || hull.is_added()) {
            continue;
        }
        match name.and_then(|name| j3cub::zone_masses(name.as_str())) {
            Some(mass) => {
                commands.entity(entity).insert(Mass(mass.kg(*layout)));
            }
            None => warn_once!(
                "J3CubHullCollider {:?} has no entry in j3cub::ZONE_MASSES. Avian uses its density mass.",
                name.map(Name::as_str)
            ),
        }
    }
}

/// Inserts the hull collider when the mesh asset is loaded. Apps without
/// meshes (for example headless tests) have no `Assets<Mesh>`. Then the
/// system does nothing.
#[allow(clippy::type_complexity)]
fn insert_hull_colliders(
    mut commands: Commands,
    meshes: Option<Res<Assets<Mesh>>>,
    hulls: Query<(Entity, &Mesh3d, Option<&Name>), (With<J3CubHullCollider>, Without<Collider>)>,
) {
    let Some(meshes) = meshes else {
        return;
    };
    for (entity, mesh3d, name) in &hulls {
        let Some(mesh) = meshes.get(&mesh3d.0) else {
            continue;
        };
        let Some(VertexAttributeValues::Float32x3(positions)) =
            mesh.attribute(Mesh::ATTRIBUTE_POSITION)
        else {
            warn_once!(
                "J3CubHullCollider {:?}: the mesh has no Float32x3 positions.",
                name.map(Name::as_str)
            );
            continue;
        };
        let points: Vec<_> = positions
            .iter()
            .map(|p| Vec3::from_array(*p).real())
            .collect();
        match Collider::convex_hull(&points) {
            Some(collider) => {
                commands.entity(entity).insert(collider);
            }
            None => warn_once!(
                "J3CubHullCollider {:?}: the convex hull failed (flat or too few points).",
                name.map(Name::as_str)
            ),
        }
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

/// When all zones of a loading aircraft are ready, moves the aircraft to the
/// top level with its world transform, despawns the empty scene root, and
/// triggers [`J3CubReady`].
///
/// An Avian rigid body must not move with a parent entity. After this system,
/// the aircraft `Transform` is its world transform, as for a hand-built root.
#[allow(clippy::type_complexity)]
fn finish_loading(
    mut commands: Commands,
    roots: Query<(Entity, &GlobalTransform, Ref<J3CubLoading>)>,
    children: Query<&Children>,
    parents: Query<&ChildOf>,
    scene_roots: Query<(), With<WorldAssetRoot>>,
    hulls: Query<Has<Collider>, With<J3CubHullCollider>>,
    zones: Query<(Option<&AeroZone>, Has<EngineZone>), With<J3CubZone>>,
) {
    for (root, global, loading) in &roots {
        // `j3cub_core_bundle` resets the GlobalTransform. Wait one frame for
        // the transform propagation.
        if loading.is_added() {
            continue;
        }
        let mut hull_count = 0;
        let mut ready = true;
        for entity in children.iter_descendants(root) {
            if let Ok(has_collider) = hulls.get(entity) {
                hull_count += 1;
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
        if !ready || hull_count == 0 {
            continue;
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

fn insert_zone_components(
    mut commands: Commands,
    zones: Query<(Entity, &J3CubZone, Option<&Name>), Added<J3CubZone>>,
) {
    for (entity, zone, name) in &zones {
        let (area, chord) = (zone.area_m2, zone.chord_m);
        if zone.kind != J3CubZoneKind::Engine && area <= 0.0 {
            warn_once!(
                "J3CubZone {:?} ({:?}) has no area. It makes no aerodynamic force.",
                name.map(Name::as_str),
                zone.kind
            );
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
