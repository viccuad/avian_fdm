//! Tests that `J3CubPlugin` turns the Blender marker components into avian_fdm
//! components.

use std::sync::Arc;
use std::time::Duration;

use avian3d::math::RVector;
use avian3d::prelude::*;
use avian_fdm::components::aero_coeff::AeroCoeff;
use avian_fdm::components::{AeroZone, AircraftGeometry, ControlSurfaceRole, InducedDrag};
use avian_fdm::prelude::*;
use avian_fdm_j3cub_jsbsim::presets::j3cub;
use avian_fdm_j3cub_jsbsim::presets::j3cub_scene::{
    J3CubAircraft, J3CubCapsuleCollider, J3CubCollisionHull, J3CubHullCollider, J3CubPlugin,
    J3CubReady, J3CubSceneError, J3CubZone, J3CubZoneCollider, J3CubZoneKind,
};
use bevy::asset::RenderAssetUsages;
use bevy::ecs::error::Severity;
use bevy::mesh::{Mesh, PrimitiveTopology};
use bevy::prelude::*;
use bevy::time::TimeUpdateStrategy;

mod common;

fn app() -> App {
    let mut app = App::new();
    app.set_error_handler(common::record);
    app.add_plugins(MinimalPlugins)
        .add_plugins(bevy::transform::TransformPlugin)
        .add_plugins(PhysicsPlugins::default())
        .add_plugins(AircraftFdmPlugin::default())
        .add_plugins(J3CubPlugin)
        .insert_resource(Gravity::ZERO)
        .insert_resource(TimeUpdateStrategy::ManualDuration(Duration::from_secs_f64(
            1.0 / 60.0,
        )));
    app
}

fn zone(kind: J3CubZoneKind, area_m2: f32, chord_m: f32, x: f32, y: f32) -> impl Bundle {
    (
        J3CubZone {
            kind,
            area_m2,
            chord_m,
        },
        Transform::from_xyz(x, y, 0.0),
        Collider::cuboid(0.2, 0.2, 0.02),
        Mass(1.0),
    )
}

#[test]
fn markers_become_fdm_components() {
    let mut app = app();
    let root = app
        .world_mut()
        .spawn((J3CubAircraft, Transform::from_xyz(0.0, 300.0, 0.0)))
        .id();
    let wing = app
        .world_mut()
        .spawn((
            zone(J3CubZoneKind::Wing, 2.9, 1.6, -0.4, -1.2),
            ChildOf(root),
        ))
        .id();
    let aileron = app
        .world_mut()
        .spawn((
            zone(J3CubZoneKind::AileronRight, 4.27, 1.6, -1.35, 3.44),
            ChildOf(root),
        ))
        .id();
    let hstab = app
        .world_mut()
        .spawn((
            zone(J3CubZoneKind::HStab, 2.0, 0.7, -4.4, 0.0),
            ChildOf(root),
        ))
        .id();
    let engine = app
        .world_mut()
        .spawn((
            zone(J3CubZoneKind::Engine, 0.0, 0.0, 1.0, 0.0),
            ChildOf(root),
        ))
        .id();

    app.finish();
    for _ in 0..3 {
        app.update();
    }

    let world = app.world();
    assert!(world.get::<AircraftGeometry>(root).is_some());
    assert!(world.get::<InducedDrag>(root).is_some());
    assert_eq!(world.get::<RigidBody>(root), Some(&RigidBody::Dynamic));
    assert_eq!(
        world.get::<Transform>(root).map(|t| t.translation),
        Some(Vec3::new(0.0, 300.0, 0.0)),
        "the root keeps its Transform"
    );

    let wing_zone = world.get::<AeroZone>(wing).expect("wing AeroZone");
    assert!(
        matches!(wing_zone.cl, AeroCoeff::Table2D { .. }),
        "the wing gets the USA-35B tables by name"
    );
    assert_eq!(wing_zone.area_m2, 2.9);

    let aileron_zone = world.get::<AeroZone>(aileron).expect("aileron AeroZone");
    assert_eq!(
        aileron_zone.control_role,
        Some(ControlSurfaceRole::AileronRight)
    );
    let AeroCoeff::Scalar(cl_ail) = aileron_zone.cl else {
        panic!("aileron CL must be a scalar");
    };
    assert_eq!(cl_ail, j3cub::AILERON_CL_FULL);

    let hstab_zone = world.get::<AeroZone>(hstab).expect("h-stab AeroZone");
    assert!(hstab_zone.cl.evaluate(0.1, 1.0e6) > hstab_zone.cl.evaluate(0.0, 1.0e6));

    assert!(world.get::<EngineZone>(engine).is_some());
    assert!(world.get::<AeroZone>(engine).is_none());
}

/// The hull collider of a mesh child adds the table mass of its zone name in
/// the selected layout to the aircraft. A layout change updates the aircraft mass.
#[test]
fn hull_collider_from_mesh_adds_mass() {
    use avian_fdm_j3cub_jsbsim::presets::j3cub_scene::{J3CubHullCollider, J3CubMassLayout};
    let table = j3cub::zone_masses("FDM_HStab").expect("FDM_HStab mass");
    // J3CubPlugin adds the asset and mesh plugins.
    let mut app = app();
    let mesh = app
        .world_mut()
        .resource_mut::<Assets<Mesh>>()
        .add(Cuboid::new(1.0, 0.5, 0.2));

    let root = app
        .world_mut()
        .spawn((J3CubAircraft, Transform::default()))
        .id();
    let zone = app
        .world_mut()
        .spawn((
            J3CubZone {
                kind: J3CubZoneKind::HStab,
                area_m2: 2.0,
                chord_m: 0.7,
            },
            Transform::from_xyz(-4.4, 0.0, 0.0),
            ChildOf(root),
        ))
        .id();
    let hull = app
        .world_mut()
        .spawn((
            Mesh3d(mesh),
            J3CubHullCollider,
            Name::new("FDM_HStab"),
            Transform::default(),
            ChildOf(zone),
        ))
        .id();

    app.finish();
    for _ in 0..5 {
        app.update();
    }

    let root_mass = |app: &App| {
        app.world()
            .get::<ComputedMass>(root)
            .expect("root mass")
            .value()
    };
    assert!(app.world().get::<Collider>(hull).is_some(), "hull collider");
    let mass = root_mass(&app);
    assert!(
        (mass - table.realistic_kg).abs() < 1e-4,
        "realistic root mass = {mass}"
    );

    *app.world_mut().resource_mut::<J3CubMassLayout>() = J3CubMassLayout::MatchJsbsim;
    for _ in 0..3 {
        app.update();
    }
    let mass = root_mass(&app);
    assert!(
        (mass - table.jsbsim_kg).abs() < 1e-4,
        "MatchJsbsim root mass = {mass}"
    );
}

fn mesh_with_positions(positions: Vec<[f32; 3]>) -> Mesh {
    Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    )
    .with_inserted_attribute(Mesh::ATTRIBUTE_POSITION, positions)
}

/// Spawns a mesh entity with a zone collider marker, runs the app, and
/// returns the entity.
fn spawn_collider(app: &mut App, mesh: Mesh, name: &str, marker: impl Bundle) -> Entity {
    let mesh = app.world_mut().resource_mut::<Assets<Mesh>>().add(mesh);
    let entity = app
        .world_mut()
        .spawn((Mesh3d(mesh), marker, Name::new(name.to_string())))
        .id();
    app.finish();
    for _ in 0..5 {
        app.update();
    }
    entity
}

fn expect_one(entity_error: J3CubSceneError) {
    let errors = common::take_errors();
    assert_eq!(
        errors,
        vec![(entity_error, Severity::Panic)],
        "exactly one Panic error, also after several frames"
    );
}

#[test]
fn zone_without_area_is_reported() {
    let _guard = common::serial();
    let mut app = app();
    let root = app.world_mut().spawn(J3CubAircraft).id();
    let wing = app
        .world_mut()
        .spawn((
            zone(J3CubZoneKind::Wing, 0.0, 1.6, -0.4, -1.2),
            ChildOf(root),
        ))
        .id();
    app.finish();
    for _ in 0..3 {
        app.update();
    }
    expect_one(J3CubSceneError::ZoneWithoutArea {
        entity: wing,
        kind: J3CubZoneKind::Wing,
    });
}

#[test]
fn collider_without_a_mass_entry_is_reported() {
    let _guard = common::serial();
    let mut app = app();
    let entity = spawn_collider(
        &mut app,
        Cuboid::new(1.0, 0.5, 0.2).into(),
        "NotInTheTable",
        J3CubHullCollider,
    );
    expect_one(J3CubSceneError::MissingZoneMass { entity });
}

#[test]
fn point_mass_collider_outside_an_aircraft_is_reported() {
    let _guard = common::serial();
    let mut app = app();
    let entity = spawn_collider(
        &mut app,
        Cuboid::new(1.0, 0.5, 0.2).into(),
        "FDM_Pilot",
        J3CubHullCollider,
    );
    expect_one(J3CubSceneError::ZoneNotBelowAircraft { entity });
}

#[test]
fn hull_mesh_without_positions_is_reported_once() {
    let _guard = common::serial();
    let mut app = app();
    let mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    );
    let entity = spawn_collider(&mut app, mesh, "FDM_HStab", J3CubHullCollider);
    expect_one(J3CubSceneError::MeshWithoutPositions { entity });
}

#[test]
fn capsule_mesh_without_positions_is_reported_once() {
    let _guard = common::serial();
    let mut app = app();
    let mesh = Mesh::new(
        PrimitiveTopology::TriangleList,
        RenderAssetUsages::default(),
    );
    let entity = spawn_collider(&mut app, mesh, "FDM_Pilot", J3CubCapsuleCollider);
    let errors = common::take_errors();
    let expected = [
        J3CubSceneError::MeshWithoutPositions { entity },
        J3CubSceneError::ZoneNotBelowAircraft { entity },
    ];
    assert_eq!(errors.len(), expected.len(), "{errors:?}");
    for error in expected {
        assert!(errors.contains(&(error, Severity::Panic)), "{errors:?}");
    }
}

#[test]
fn hull_of_too_few_points_is_reported_once() {
    let _guard = common::serial();
    let mut app = app();
    let mesh = mesh_with_positions(vec![[0.0, 0.0, 0.0], [1.0, 0.0, 0.0]]);
    let entity = spawn_collider(&mut app, mesh, "FDM_HStab", J3CubHullCollider);
    expect_one(J3CubSceneError::HullFailed { entity });
}

#[test]
fn capsule_mesh_off_its_origin_is_reported() {
    let _guard = common::serial();
    let mut app = app();
    let mesh = mesh_with_positions(vec![[0.4, -1.0, -0.1], [0.6, 1.0, 0.1]]);
    let entity = spawn_collider(&mut app, mesh, "FDM_HStab", J3CubCapsuleCollider);
    expect_one(J3CubSceneError::CapsuleNotCentred { entity });
}

/// Body x of the h-stab zone of the two-zone aircraft (aft).
const HSTAB_X_M: f32 = -4.4;
/// Body x of the engine zone of the two-zone aircraft (forward).
const ENGINE_X_M: f32 = 1.0;

/// The J3Cub aircraft of all `J3CubReady` events, in order.
#[derive(Resource, Default)]
struct ReadyAircraft(Vec<Entity>);

/// Spawns a J3Cub with two zone hulls: the h-stab (aft) and the engine
/// (forward). Each hull is the mesh `mesh` on a child of its zone. Returns
/// the root.
fn spawn_two_zone_aircraft(app: &mut App, mesh: &Handle<Mesh>) -> Entity {
    let world = app.world_mut();
    let root = world.spawn((J3CubAircraft, Transform::default())).id();
    for (kind, name, x_m) in [
        (J3CubZoneKind::HStab, "FDM_HStab", HSTAB_X_M),
        (J3CubZoneKind::Engine, "FDM_Engine", ENGINE_X_M),
    ] {
        let zone = world
            .spawn((
                J3CubZone {
                    kind,
                    area_m2: 2.0,
                    chord_m: 0.7,
                },
                Transform::from_xyz(x_m, 0.0, 0.0),
                ChildOf(root),
            ))
            .id();
        world.spawn((
            Mesh3d(mesh.clone()),
            J3CubHullCollider,
            Name::new(name),
            Transform::default(),
            ChildOf(zone),
        ));
    }
    root
}

/// App with `aircraft_count` two-zone J3Cubs. Runs frames until all are ready.
/// Returns the app, the mesh size, and the roots.
fn ready_aircraft(aircraft_count: usize) -> (App, Vec3, Vec<Entity>) {
    let mesh_size_m = Vec3::new(1.0, 0.5, 0.2);
    let max_updates = 20;

    let mut app = app();
    app.init_resource::<ReadyAircraft>().add_observer(
        |ready: On<J3CubReady>, mut aircraft: ResMut<ReadyAircraft>| {
            aircraft.0.push(ready.entity);
        },
    );
    let mesh = app
        .world_mut()
        .resource_mut::<Assets<Mesh>>()
        .add(Cuboid::from_size(mesh_size_m));
    let roots: Vec<Entity> = (0..aircraft_count)
        .map(|_| spawn_two_zone_aircraft(&mut app, &mesh))
        .collect();
    app.finish();
    for _ in 0..max_updates {
        app.update();
        if app.world().resource::<ReadyAircraft>().0.len() == aircraft_count {
            break;
        }
    }
    assert_eq!(
        app.world().resource::<ReadyAircraft>().0,
        roots,
        "all aircraft are ready"
    );
    // Let Avian calculate the mass properties.
    for _ in 0..3 {
        app.update();
    }
    (app, mesh_size_m, roots)
}

/// The enabled colliders of the rigid body `root`.
fn enabled_colliders(app: &mut App, root: Entity) -> Vec<Entity> {
    app.world_mut()
        .query_filtered::<(Entity, &ColliderOf), (With<Collider>, Without<ColliderDisabled>)>()
        .iter(app.world())
        .filter(|(_, collider_of)| collider_of.body == root)
        .map(|(entity, _)| entity)
        .collect()
}

#[test]
fn only_the_collision_hull_collides() {
    let _guard = common::serial();
    let (mut app, mesh_size_m, roots) = ready_aircraft(1);
    let root = roots[0];

    let zone_colliders: Vec<(Entity, bool)> = app
        .world_mut()
        .query_filtered::<(Entity, Has<ColliderDisabled>), J3CubZoneCollider>()
        .iter(app.world())
        .collect();
    assert_eq!(zone_colliders.len(), 2, "{zone_colliders:?}");
    for (entity, disabled) in zone_colliders {
        assert!(disabled, "zone collider {entity} has no ColliderDisabled");
    }

    let enabled = enabled_colliders(&mut app, root);
    assert_eq!(enabled.len(), 1, "one enabled collider: {enabled:?}");
    let hull = app.world().entity(enabled[0]);
    assert!(hull.contains::<J3CubCollisionHull>());
    assert_eq!(hull.get::<ChildOf>().map(ChildOf::parent), Some(root));
    assert_eq!(hull.get::<Mass>(), Some(&Mass(0.0)));

    // The hull covers both zone meshes, in the body frame.
    let hstab_aft_end_x_m = HSTAB_X_M - 0.5 * mesh_size_m.x;
    let engine_fwd_end_x_m = ENGINE_X_M + 0.5 * mesh_size_m.x;
    let tolerance_m = 1.0e-4;
    let aabb =
        hull.get::<Collider>()
            .expect("hull collider")
            .aabb(RVector::ZERO, Quat::IDENTITY, 0.0);
    assert!(
        (aabb.min.x - hstab_aft_end_x_m).abs() < tolerance_m
            && (aabb.max.x - engine_fwd_end_x_m).abs() < tolerance_m,
        "hull x from {} to {}",
        aabb.min.x,
        aabb.max.x
    );
    assert_eq!(common::take_errors(), vec![]);
}

/// The collision hull and `ColliderDisabled` do not change the mass, the CG,
/// and the inertia. The reference is the setup before the collision hull:
/// no hull, and enabled zone colliders.
#[test]
fn collision_hull_keeps_the_mass_properties() {
    let _guard = common::serial();
    let (mut app, _, roots) = ready_aircraft(1);
    let root = roots[0];
    let with_hull = common::mass_properties(&app, root);

    let hull = enabled_colliders(&mut app, root)[0];
    app.world_mut().entity_mut(hull).despawn();
    let zone_colliders: Vec<Entity> = app
        .world_mut()
        .query_filtered::<Entity, J3CubZoneCollider>()
        .iter(app.world())
        .collect();
    for entity in zone_colliders {
        app.world_mut()
            .entity_mut(entity)
            .remove::<ColliderDisabled>();
    }
    for _ in 0..3 {
        app.update();
    }
    let before = common::mass_properties(&app, root);

    let tolerance = 1.0e-6;
    assert!(
        (with_hull.mass_kg - before.mass_kg).abs() < tolerance,
        "mass {} vs {}",
        with_hull.mass_kg,
        before.mass_kg
    );
    assert!(
        with_hull.cg_body_m.abs_diff_eq(before.cg_body_m, tolerance),
        "CG {} vs {}",
        with_hull.cg_body_m,
        before.cg_body_m
    );
    assert!(
        with_hull
            .inertia_kg_m2
            .abs_diff_eq(before.inertia_kg_m2, tolerance),
        "inertia {} vs {}",
        with_hull.inertia_kg_m2,
        before.inertia_kg_m2
    );
    assert_eq!(common::take_errors(), vec![]);
}

#[test]
fn aircraft_share_the_collision_hull() {
    let _guard = common::serial();
    let (mut app, _, roots) = ready_aircraft(2);
    let hulls: Vec<Collider> = roots
        .iter()
        .map(|&root| {
            let hull = enabled_colliders(&mut app, root);
            assert_eq!(hull.len(), 1, "one enabled collider: {hull:?}");
            app.world()
                .get::<Collider>(hull[0])
                .expect("hull collider")
                .clone()
        })
        .collect();
    assert!(
        Arc::ptr_eq(&hulls[0].shape().0, &hulls[1].shape().0),
        "the second aircraft has a copy of the first hull"
    );
    assert_eq!(common::take_errors(), vec![]);
}

/// A zone collider without a mesh gives no points for the collision hull.
#[test]
fn collision_hull_without_zone_meshes_is_reported() {
    let _guard = common::serial();
    let mut app = app();
    let root = app
        .world_mut()
        .spawn((J3CubAircraft, Transform::default()))
        .id();
    app.world_mut().spawn((
        J3CubHullCollider,
        Name::new("FDM_HStab"),
        Collider::cuboid(1.0, 0.5, 0.2),
        Transform::default(),
        ChildOf(root),
    ));
    app.finish();
    for _ in 0..5 {
        app.update();
    }
    expect_one(J3CubSceneError::CollisionHullFailed { entity: root });
    let hulls = app
        .world_mut()
        .query_filtered::<(), With<J3CubCollisionHull>>()
        .iter(app.world())
        .count();
    assert_eq!(hulls, 0, "no collision hull");
}
