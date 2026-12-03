"""Build the avian_fdm zone set of the J3Cub in J3Cub_fdm.blend.

Run this script in Blender, with the Skein add-on and the J3Cub type
registry loaded (run the `skein_registry` example, then fetch the registry):

    import sys; sys.path.insert(0, "<path>/assets/blender")
    import build_fdm_zones; build_fdm_zones.build()

The script deletes and rebuilds the collections FDM_J3Cub, FDM_J3Cub_Payload,
and FDM_Reference. The zones carry only their shape and the Skein components
J3CubAircraft, J3CubZone, J3CubHullCollider, and J3CubCapsuleCollider. The zone
masses are in Rust (`j3cub::ZONE_MASSES`). After a shape change, run this
script, export the glTF file (`export_glb`), and run the mass and Datcom
calibrations.

To make J3Cub_fdm.blend again from nothing, use `link_visual` in a new, saved
file before `build`. The procedure is in docs/blender_workflow.md, section
"Regenerate J3Cub_fdm.blend".

Frames:
- Blender world = JSBSim structural frame in metres: +X aft, +Y right, +Z up.
  The wing leading edge is at x = 0.
- The root empty J3Cub_FDM has a 180 deg rotation about Y. Thus, the local frame
  of each zone is the avian_fdm body frame (SAE): +X forward, +Y right, +Z down.

The script builds the left side and the centre. Then it mirrors the left
side: it negates y in the location and in the mesh, and it mirrors the
rotation. It does not use a negative scale.
"""

import importlib
import inspect
import json
import math

import bmesh
import bpy
from mathutils import Matrix, Quaternion, Vector

# JSBSim gives locations in inches. 1 in = 0.0254 m (exact).
INCH_M = 0.0254

# Same source values as `presets/j3cub_source.rs`.
CHORD_M = 5.25 * 0.3048  # JSBSim metrics/chord, 5.25 ft
WING_AREA_M2 = 178.50 * 0.3048**2  # JSBSim metrics/wingarea, 178.50 ft^2
WING_INCIDENCE_RAD = 0.0349  # JSBSim metrics/wing_incidence

# Measured in J3Cub.blend (see docs/blender_workflow.md, Phase 3).
WING_DIHEDRAL_DEG = 0.70
WING_LE_Z_AT_ROOT_M = 0.037
WING_THICKNESS_M = 0.12
FALSE_SPAR_X_M = 1.20  # the wing chord in front of the aileron
# The forward fuselage zone covers the cabin below the window sill: floor, seats,
# lower longerons, and instruments. The roof tubes and the windows are light.
FWD_FUSELAGE_TOP_Z_M = -0.30
# The pilot capsule goes from the shoulders to the lap of a seated adult on the
# rear seat. Estimates from the rear seat in J3Cub.blend (cushion top z -0.873,
# back up to z -0.54) and the rear rudder pedals (x 0.25, z -1.05). The capsule
# centre is near the centre of mass of a seated person, and the capsule stays
# above the cabin floor (z -1.14).
PILOT_SHOULDER_M = (1.07, 0.0, -0.29)
PILOT_LAP_M = (0.63, 0.0, -0.93)
PILOT_RADIUS_M = 0.17

ROOT_NAME = "J3Cub_FDM"
SKEIN = "bl_ext.bevyskein_dev.bevy_skein"
TP_AIRCRAFT = "avian_fdm_j3cub_jsbsim::presets::j3cub_scene::J3CubAircraft"
TP_ZONE = "avian_fdm_j3cub_jsbsim::presets::j3cub_scene::J3CubZone"
TP_HULL = "avian_fdm_j3cub_jsbsim::presets::j3cub_scene::J3CubHullCollider"
TP_CAPSULE = "avian_fdm_j3cub_jsbsim::presets::j3cub_scene::J3CubCapsuleCollider"

# -- Frames --------------------------------------------------------------------


def to_body(p):
    """Blender world point -> root-local (SAE body) point."""
    return Vector((-p[0], p[1], -p[2]))


def jsbsim_in(x, y, z):
    """JSBSim structural location in inches -> Blender world point."""
    return Vector((x * INCH_M, y * INCH_M, z * INCH_M))


def wing_rotation(side):
    """Body-frame rotation of a wing panel. `side` is -1 (left) or +1 (right)."""
    dihedral = math.radians(WING_DIHEDRAL_DEG)
    rx = Quaternion((1, 0, 0), -side * dihedral)
    ry = Quaternion((0, 1, 0), WING_INCIDENCE_RAD)
    return rx @ ry


def mirror_quaternion(q):
    """Reflection about the body XZ plane: M R M with M = diag(1, -1, 1)."""
    return Quaternion((q.w, -q.x, q.y, -q.z))


def wing_point(x_from_le, y):
    """Blender world point on the wing chord line."""
    i = WING_INCIDENCE_RAD
    z_le = WING_LE_Z_AT_ROOT_M + abs(y) * math.tan(math.radians(WING_DIHEDRAL_DEG))
    return Vector((x_from_le * math.cos(i), y, z_le - x_from_le * math.sin(i)))


# -- Skein ---------------------------------------------------------------------


def skein_modules():
    return (
        importlib.import_module(SKEIN + ".object_to_form").object_to_form,
        importlib.import_module(SKEIN + ".property_groups"),
        importlib.import_module(SKEIN + ".op_insert_component"),
    )


def skein_set(target, type_path, value):
    """Insert or replace one Skein component on an object or a mesh."""
    object_to_form, pg, insert = skein_modules()
    registry = json.loads(bpy.context.window_manager.skein.registry)
    groups = bpy.context.window_manager.skein_property_groups
    key = pg.hash_over_64(type_path)
    comp = next((c for c in target.skein_two if c.selected_type_path == type_path), None)
    if comp is None:
        comp = target.skein_two.add()
        comp.name = registry[type_path]["shortPath"]
        comp.selected_type_path = type_path
        insert.touch_all_fields(comp, key)
    if inspect.isclass(groups[type_path]):
        object_to_form(comp, key, value)
    else:
        # Single-field tuple structs (for example Mass) are a plain property.
        setattr(comp, key, value)


# -- Geometry ------------------------------------------------------------------


def box(cx, cy, cz, sx, sy, sz):
    return [
        Vector((cx + dx * sx / 2, cy + dy * sy / 2, cz + dz * sz / 2))
        for dx in (-1, 1)
        for dy in (-1, 1)
        for dz in (-1, 1)
    ]


def cylinder(center, axis, radius, length, segments=16):
    """Points of a cylinder. `axis` is "x" or "y"."""
    pts = []
    for k in range(segments):
        a = 2 * math.pi * k / segments
        u, v = radius * math.cos(a), radius * math.sin(a)
        for h in (-length / 2, length / 2):
            if axis == "x":
                pts.append(Vector((center[0] + h, center[1] + u, center[2] + v)))
            else:
                pts.append(Vector((center[0] + u, center[1] + h, center[2] + v)))
    return pts


def world_verts(name, keep=lambda p: True):
    """World vertices of a visual mesh, made symmetric about the plane y = 0.

    The visual meshes are not exactly symmetric (for example the door on the
    right side). A symmetric hull keeps the CG on the centre line.
    """
    o = bpy.data.objects[name]
    pts = [o.matrix_world @ v.co for v in o.data.vertices if keep(o.matrix_world @ v.co)]
    return pts + [Vector((p.x, -p.y, p.z)) for p in pts]


def hull_mesh(name, local_points):
    """Mesh of the convex hull of the points (zone-local coordinates)."""
    bm = bmesh.new()
    for p in local_points:
        bm.verts.new(p)
    bmesh.ops.convex_hull(bm, input=bm.verts[:])
    loose = [v for v in bm.verts if not v.link_faces]
    bmesh.ops.delete(bm, geom=loose, context="VERTS")
    mesh = bpy.data.meshes.new(name)
    bm.to_mesh(mesh)
    bm.free()
    return mesh


def planform_area(points_xy):
    """Area of the 2D convex hull of (a, b) points."""
    pts = sorted(set((round(a, 6), round(b, 6)) for a, b in points_xy))

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    lower, upper = [], []
    for p in pts:
        while len(lower) >= 2 and cross(lower[-2], lower[-1], p) <= 0:
            lower.pop()
        lower.append(p)
    for p in reversed(pts):
        while len(upper) >= 2 and cross(upper[-2], upper[-1], p) <= 0:
            upper.pop()
        upper.append(p)
    hull = lower[:-1] + upper[:-1]
    n = len(hull)
    return abs(sum(hull[i][0] * hull[(i + 1) % n][1] - hull[(i + 1) % n][0] * hull[i][1] for i in range(n))) / 2


# -- Zones ---------------------------------------------------------------------


class Zone:
    """One zone, defined in Blender world coordinates."""

    def __init__(self, name, origin, points, rotation=None, kind=None,
                 area_m2=0.0, chord_m=0.0, collection="FDM_J3Cub", mirror=False,
                 collider="hull"):
        self.name = name
        self.origin = Vector(origin)
        self.points = [Vector(p) for p in points]
        self.rotation = rotation or Quaternion()
        self.kind = kind
        self.area_m2 = area_m2
        self.chord_m = chord_m
        self.collection = collection
        self.mirror = mirror
        self.collider = collider

    def mirrored(self):
        flip = lambda p: Vector((p.x, -p.y, p.z))
        kind = {"AileronLeft": "AileronRight"}.get(self.kind, self.kind)
        return Zone(self.name[:-2] + "_R", flip(self.origin),
                    [flip(p) for p in self.points],
                    mirror_quaternion(self.rotation), kind, self.area_m2,
                    self.chord_m, self.collection, collider=self.collider)

    def build(self, root):
        origin_b = to_body(self.origin)
        inverse = self.rotation.inverted()
        local = [inverse @ (to_body(p) - origin_b) for p in self.points]
        obj = bpy.data.objects.new(self.name, hull_mesh(self.name, local))
        bpy.data.collections[self.collection].objects.link(obj)
        obj.parent = root
        obj.matrix_parent_inverse = Matrix.Identity(4)
        obj.location = origin_b
        obj.rotation_mode = "QUATERNION"
        obj.rotation_quaternion = self.rotation
        obj.display_type = "WIRE"
        if self.kind:
            skein_set(obj, TP_ZONE, {
                "kind": self.kind,
                "area_m2": self.area_m2,
                "chord_m": self.chord_m,
            })
        skein_set(obj.data, TP_CAPSULE if self.collider == "capsule" else TP_HULL, {})
        return obj


def capsule_zone(name, a, b, radius, collection, segments=16, rings=4):
    """A zone with a capsule from the tip `a` to the tip `b` (Blender world points).

    The zone origin is the capsule centre, and the local Y axis of the zone is
    the capsule axis, as for `Collider::capsule`. Rust fits the capsule to the
    bounds of the mesh (J3CubCapsuleCollider). The mesh has vertices at the
    full radius on the local X and Z axes, so the bounds give the exact radius.
    """
    a, b = Vector(a), Vector(b)
    axis_body = to_body(b) - to_body(a)
    half_length = axis_body.length / 2 - radius
    rotation = Vector((0.0, 1.0, 0.0)).rotation_difference(axis_body.normalized())
    local = []
    for sign in (-1, 1):
        for i in range(rings):
            phi = (math.pi / 2) * i / rings
            ring = radius * math.cos(phi)
            y = sign * (half_length + radius * math.sin(phi))
            for k in range(segments):
                t = 2 * math.pi * k / segments
                local.append(Vector((ring * math.cos(t), y, ring * math.sin(t))))
        local.append(Vector((0.0, sign * (half_length + radius), 0.0)))
    origin = (a + b) / 2
    origin_b = to_body(origin)
    points = [to_body(origin_b + rotation @ p) for p in local]
    return Zone(name, origin, points, rotation, collection=collection, collider="capsule")


def wing_zones():
    """Left wing: four sections, plus the left aileron."""
    side = -1
    rot = wing_rotation(side)
    t = WING_THICKNESS_M
    quarter = 0.25 * CHORD_M

    def panel(y_in, y_out, chord_in, chord_out, le_in=0.0, le_out=0.0):
        pts = []
        for y, le, c in ((y_in, le_in, chord_in), (y_out, le_out, chord_out)):
            for x in (le, le + c):
                base = wing_point(x, side * y)
                pts += [base, base + Vector((0, 0, t))]
        return pts

    # Spanwise stations |y| (m): wing root, aileron root, strut, aileron tip, wing tip.
    # The aerodynamic area of section 1 starts at y = 0: the fuselage top between
    # the wing roots carries lift, and the JSBSim reference area includes it.
    sections = [
        ("FDM_Wing1_L", 0.28, 2.10, 0.0, CHORD_M, CHORD_M, 0.0, 0.0),
        ("FDM_Wing2_L", 2.10, 3.43, 2.10, FALSE_SPAR_X_M, FALSE_SPAR_X_M, 0.0, 0.0),
        ("FDM_Wing3_L", 3.43, 4.77, 3.43, FALSE_SPAR_X_M, FALSE_SPAR_X_M, 0.0, 0.0),
        # Rounded tip, from the measured outline at |y| 4.77, 5.05, and 5.30.
        ("FDM_Wing4_L", 4.77, 5.30, 4.77, 1.444, 0.493, 0.0, 0.351),
    ]
    tip_outline = [(0.0, 4.77), (1.444, 4.77), (0.094, 5.05), (1.202, 5.05), (0.351, 5.30), (0.844, 5.30)]
    tip_area = planform_area(tip_outline)

    raw = []
    for name, y_in, y_out, y_aero_in, c_in, c_out, le_in, le_out in sections:
        area = tip_area if name == "FDM_Wing4_L" else (y_out - y_aero_in) * CHORD_M
        raw.append(area)
    scale = (WING_AREA_M2 / 2) / sum(raw)

    zones = []
    for (name, y_in, y_out, y_aero_in, c_in, c_out, le_in, le_out), area in zip(sections, raw):
        y_mid = (y_in + y_out) / 2
        area = area * scale
        chord = area / (y_out - y_in) if name == "FDM_Wing4_L" else CHORD_M
        if name == "FDM_Wing4_L":
            pts = []
            for x, y in tip_outline:
                base = wing_point(x, side * y)
                pts += [base, base + Vector((0, 0, t))]
        else:
            pts = panel(y_in, y_out, c_in, c_out, le_in, le_out)
        zones.append(Zone(name, wing_point(quarter, side * y_mid), pts, rot,
                          "Wing", area, chord, mirror=True))

    # Aileron: Blender x 1.142 to 1.565, |y| 2.106 to 4.771. Its area is the wing
    # area that the aileron influences (span * wing chord). The calibrated
    # `AILERON_CL_FULL` in `j3cub.rs` is referenced to this area.
    y_in, y_out, x_hinge, x_te = 2.106, 4.771, 1.142, 1.565
    pts = []
    for y in (y_in, y_out):
        for x in (x_hinge, x_te):
            base = wing_point(x, side * y)
            pts += [base + Vector((0, 0, -0.02)), base + Vector((0, 0, 0.02))]
    origin = wing_point((x_hinge + x_te) / 2, side * (y_in + y_out) / 2)
    zones.append(Zone("FDM_Aileron_L", origin, pts, rot, "AileronLeft",
                      (y_out - y_in) * CHORD_M, CHORD_M, mirror=True))
    return zones


def tail_zones():
    zones = []
    tail = world_verts("tailplane")
    area = planform_area([(p.x, p.y) for p in tail])
    span = max(p.y for p in tail) - min(p.y for p in tail)
    x_le, x_te = min(p.x for p in tail), max(p.x for p in tail)
    zones.append(Zone("FDM_HStab", (x_le + 0.25 * (x_te - x_le), 0.0, -0.2), tail,
                      kind="HStab", area_m2=area, chord_m=area / span))

    elev = world_verts("elevator")
    area = planform_area([(p.x, p.y) for p in elev])
    span = max(p.y for p in elev) - min(p.y for p in elev)
    x_le, x_te = min(p.x for p in elev), max(p.x for p in elev)
    zones.append(Zone("FDM_Elevator", (x_le + 0.25 * (x_te - x_le), 0.0, -0.2), elev,
                      kind="Elevator", area_m2=area, chord_m=area / span))

    # The fin is part of the fuselage mesh: the vertices above the fuselage top at the tail.
    fin = world_verts("fuselage", lambda p: p.x > 4.0 and p.z > 0.0)
    fin_pts = []
    for p in fin + [Vector((4.12, 0, 0)), Vector((4.87, 0, 0))]:
        fin_pts += [Vector((p.x, -0.03, p.z)), Vector((p.x, 0.03, p.z))]
    area = planform_area([(p.x, p.z) for p in fin_pts])
    height = max(p.z for p in fin_pts)
    root_chord, tip_chord = 4.87 - 4.12, 4.87 - 4.47
    z_mac = height / 3 * (root_chord + 2 * tip_chord) / (root_chord + tip_chord)
    mac = root_chord - (root_chord - tip_chord) * z_mac / height
    x_le_mac = 4.12 + (4.47 - 4.12) * z_mac / height
    zones.append(Zone("FDM_VFin", (x_le_mac + 0.25 * mac, 0.0, z_mac), fin_pts,
                      kind="VFin", area_m2=area, chord_m=mac))

    rud = world_verts("rudder")
    area = planform_area([(p.x, p.z) for p in rud])
    height = max(p.z for p in rud) - min(p.z for p in rud)
    chord = area / height
    hinge_x = min(p.x for p in rud if p.z > 0.0)
    zones.append(Zone("FDM_Rudder", (max(hinge_x, 4.87) + 0.25 * chord, 0.0, 0.19), rud,
                      kind="Rudder", area_m2=area, chord_m=chord))
    return zones


def body_zones():
    zones = []
    # The thrust acts at the JSBSim thruster location. The engine hull is centred
    # on the JSBSim engine location.
    thruster = jsbsim_in(-54.53, 0.00, -19.92)
    engine = cylinder(jsbsim_in(-37.52, 0.00, -25.96), "x", 0.30, 0.79)
    zones.append(Zone("FDM_Engine", thruster, engine, kind="Engine"))

    in_fwd = lambda p: -0.65 <= p.x <= 1.42 and p.z <= FWD_FUSELAGE_TOP_Z_M
    fwd = world_verts("fuselage", in_fwd) + world_verts("fuselage_interior", in_fwd)
    # Close the hull at the sill height.
    fwd += [Vector((p.x, p.y, FWD_FUSELAGE_TOP_Z_M)) for p in list(fwd)]
    # Drag of the fuselage: frontal area of the full cabin section (y-z plane).
    section = world_verts("fuselage", lambda p: -0.65 <= p.x <= 1.42)
    frontal_area = planform_area([(p.y, p.z) for p in section])
    zones.append(Zone("FDM_Fuselage_Fwd", sum(fwd, Vector()) / len(fwd), fwd,
                      kind="Fuselage", area_m2=frontal_area))

    aft = world_verts("fuselage", lambda p: 1.42 <= p.x and not (p.x > 4.0 and p.z > 0.0))
    zones.append(Zone("FDM_Fuselage_Aft", sum(aft, Vector()) / len(aft), aft))

    # Main gear: legs and the JSBSim default wheel.
    # Frontal area: wheel 0.50 * 0.22 m plus leg 0.6 * 0.04 m.
    wheel = jsbsim_in(1.17, -35.43, -63.32)
    zones.append(Zone("FDM_Gear_L", wheel, cylinder(wheel, "y", 0.25, 0.22),
                      kind="MainGear", area_m2=0.50 * 0.22 + 0.6 * 0.04, mirror=True))

    tail_wheel = Vector((5.23, 0.0, -0.73))
    zones.append(Zone("FDM_TailWheel", tail_wheel, cylinder(tail_wheel, "y", 0.09, 0.06)))

    zones.append(capsule_zone("FDM_Pilot", PILOT_SHOULDER_M, PILOT_LAP_M, PILOT_RADIUS_M,
                              collection="FDM_J3Cub_Payload"))
    fuel = jsbsim_in(-17.51, 0.00, -27.09)
    zones.append(Zone("FDM_Fuel", fuel, box(*fuel, 0.35, 0.54, 0.15),
                      collection="FDM_J3Cub_Payload"))
    return zones


def reference_empties():
    points = {
        "REF_CG_Empty": jsbsim_in(13.80, 0.00, -23.23),
        "REF_CG_Loaded": jsbsim_in(15.047670, 0.0, -26.370728),
        "REF_AERORP": jsbsim_in(18.90, 0.00, 0.00),
        "REF_Pilot": jsbsim_in(34.00, 0.00, -34.24),
        "REF_Fuel": jsbsim_in(-17.51, 0.00, -27.09),
        "REF_Wheel_L": jsbsim_in(1.17, -35.43, -63.32),
        "REF_Wheel_R": jsbsim_in(1.17, 35.43, -63.32),
        "REF_Thruster": jsbsim_in(-54.53, 0.00, -19.92),
    }
    for name, p in points.items():
        e = bpy.data.objects.new(name, None)
        e.empty_display_type = "SPHERE"
        e.empty_display_size = 0.05
        e.location = p
        bpy.data.collections["FDM_Reference"].objects.link(e)


# -- Build ---------------------------------------------------------------------


def reset_collections():
    for name in ("FDM_J3Cub", "FDM_J3Cub_Payload", "FDM_Reference"):
        coll = bpy.data.collections.get(name)
        if coll:
            for obj in list(coll.objects):
                data = obj.data
                bpy.data.objects.remove(obj, do_unlink=True)
                if data is not None and data.users == 0:
                    bpy.data.meshes.remove(data)
            bpy.data.collections.remove(coll)
    fdm = bpy.data.collections.new("FDM_J3Cub")
    bpy.context.scene.collection.children.link(fdm)
    fdm.children.link(bpy.data.collections.new("FDM_J3Cub_Payload"))
    bpy.context.scene.collection.children.link(bpy.data.collections.new("FDM_Reference"))


def build():
    if not bpy.context.window_manager.skein.registry:
        raise RuntimeError("Fetch the Skein type registry first (skein_registry example).")
    if not bpy.data.objects.get("fuselage"):
        raise RuntimeError("Link the visual J3Cub first (link_visual).")
    reset_collections()

    root = bpy.data.objects.new(ROOT_NAME, None)
    root.empty_display_type = "ARROWS"
    root.rotation_mode = "XYZ"
    root.rotation_euler = (0.0, math.pi, 0.0)
    bpy.data.collections["FDM_J3Cub"].objects.link(root)
    skein_set(root, TP_AIRCRAFT, {})

    zones = wing_zones() + tail_zones() + body_zones()
    zones += [z.mirrored() for z in zones if z.mirror]
    for zone in zones:
        zone.build(root)
    reference_empties()
    bpy.ops.wm.save_mainfile()
    return {
        "zones": len(zones),
        "aero_zones": sum(1 for z in zones if z.kind and z.kind != "Engine"),
        "wing_area_m2": round(sum(z.area_m2 for z in zones if z.kind == "Wing"), 4),
    }


# -- Regeneration --------------------------------------------------------------

VISUAL_COLLECTION = "J3Cub_Visual"


def link_visual(j3cub_blend):
    """Link the objects of the upstream J3Cub model into the collection J3Cub_Visual.

    `j3cub_blend` is `dev/J3Cub.blend` of github.com/wlbragg/J3Cub (commit 49229e2).
    The old file has no real collection (Blender makes `Collection 1` from its
    scene layers), so the function links the objects one by one. It does not
    link the cameras. The link is relative to the current file, so save the
    file first. The function does not change the upstream file.
    """
    if not bpy.data.filepath:
        raise RuntimeError("Save the .blend file first: the link path is relative to it.")
    with bpy.data.libraries.load(j3cub_blend, link=True, relative=True) as (src, dst):
        dst.objects = list(src.objects)
    coll = bpy.data.collections.get(VISUAL_COLLECTION)
    if coll is None:
        coll = bpy.data.collections.new(VISUAL_COLLECTION)
        bpy.context.scene.collection.children.link(coll)
    linked = 0
    for obj in dst.objects:
        if obj is not None and obj.type != "CAMERA" and obj.name not in coll.objects:
            coll.objects.link(obj)
            linked += 1
    bpy.ops.wm.save_mainfile()
    return linked


def export_glb(path):
    """Export FDM_J3Cub (with FDM_J3Cub_Payload) to `path`.

    With export_yup=False, the zone transforms stay in the avian_fdm body frame.
    The Skein add-on writes its components into the glTF extras.
    """
    for obj in bpy.context.view_layer.objects:
        obj.select_set(False)
    for obj in bpy.data.collections["FDM_J3Cub"].all_objects:
        obj.select_set(True)
    return bpy.ops.export_scene.gltf(
        filepath=path, export_format="GLB", use_selection=True, export_yup=False,
        export_materials="NONE", export_extras=False, export_apply=False,
        export_animations=False, export_cameras=False, export_lights=False)
