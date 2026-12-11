# J3Cub Blender workflow for avian_fdm

This tutorial makes the avian_fdm zone set of the J3Cub. It starts from the public J3Cub model and
ends with a zone set that has calibrated masses and coefficients.

- After a shape change, follow "After a shape change".
- To make `J3Cub_fdm.blend` from nothing, follow "Regenerate J3Cub_fdm.blend".

When this document gives a derived value, it also gives the source value and the source unit.

## Tools

| Tool | Version |
|---|---|
| Blender | 5.3 (Flatpak `org.blender.Blender`) |
| Skein add-on | `bl_ext.bevyskein_dev.bevy_skein` |
| JSBSim | 1.2.4 (Python package in `avian_fdm/.venv`), data from the JSBSim repository at `98c03332` |
| J3Cub aircraft | `github.com/wlbragg/J3Cub` at `49229e2` |

## Design rule: Blender is not a database

Skein explains that a component that Blender carries is an API
(<https://bevyskein.dev/docs/components-as-apis>): the component is the schema, the `.blend` file
is the database, and each glTF export is a query. Thus, each change to the fields of such a
component is a migration of the `.blend` file. The core avian_fdm components change often, many
of their fields are tables (`Vec`) that Skein cannot edit, and the masses and coefficients are
calibrated in Rust. Thus:

1. Blender carries only the zone shape (the collider mesh) and the small `J3Cub*` marker
   components: `J3CubAircraft`, `J3CubZone { kind, area_m2, chord_m }`, `J3CubHullCollider`, and
   `J3CubCapsuleCollider`.
2. `J3CubPlugin` inserts the core avian_fdm components, the masses (`j3cub::ZONE_MASSES`), and the
   coefficients from Rust.
3. The core components do not reflect `Default`. Skein needs `ReflectDefault` to insert a
   component in Blender (<https://bevyskein.dev/docs/defaults-and-presets>), so the core
   components are not practical to author in Blender. That is the intent.
4. The `J3Cub*` marker components reflect `Default`. They are the only schema in the `.blend`
   file. Keep their fields few and stable. If you change a field, migrate the `.blend` file as
   the Skein page describes.

## Phase 0: Link the visual model

1. Clone the J3Cub repository next to `avian_fdm/` (for example `openskies/J3Cub/`).
2. In Blender, make a new empty file with metric units.
3. Save it as `avian_fdm_j3cub_jsbsim/assets/blender/J3Cub_fdm.blend`.
4. Run `build_fdm_zones.link_visual("<J3Cub>/dev/J3Cub.blend")`.

The script links all objects of `J3Cub.blend` into the local collection `J3Cub_Visual`, with a
relative path.

- Link, do not append. A linked object cannot change by accident, and the repository does not
  get a copy of the model.
- `J3Cub.blend` is an old file. Blender makes `Collection 1` from the old scene layers at load
  time, so the library has no collection to link. The script links the objects one by one.
- Blender marks the old file as changed when it opens it. Do not save it.

## Phase 1: Read the JSBSim mass targets

1. Install the `jsbsim` Python package in `avian_fdm/.venv`.
2. From `avian_fdm/`, run the probe:

   ```sh
   JSBSIM_DATA_PATH=<jsbsim> J3CUB_AIRCRAFT_PATH=<parent directory of J3Cub/> \
   .venv/bin/python avian_fdm_j3cub_jsbsim/tests/probe_jsbsim_mass.py
   ```

3. Copy the values into `presets/j3cub_source.rs`, in the JSBSim units.

The probe prints the loaded mass, CG, and inertia, and the pointmasses and tanks. For example:
`inertia/weight-lbs` 1030, `inertia/iyy-slugs_ft2` 428.33, pointmass 0 (pilot) 180 lb.

- The `ixx`, `iyy`, and `izz` values in `J3Cub.xml` are for the empty aircraft only. Use the
  loaded values of the probe as targets.
- The JSBSim structural frame (inches) and the Blender frame (metres) are the same frame.
  Multiply the JSBSim inches by 0.0254 to get the Blender position.
- Standalone JSBSim does not run the J3Cub without help. The probe corrects the number `-32.5.0`
  in a copy of `J3Cub.xml`, creates the FlightGear properties that the systems read, and runs
  each attempt in a child process. The float hydrodynamics give NaN from the second step, so the
  probe reads the values after exactly one step.

## Phase 2: Prepare the Rust side

1. Write each source value in `presets/j3cub_source.rs`, in its source unit, with `uom` and
   `sourced!`. Convert to SI only where the code calls avian_fdm.
2. Make the wing airfoil with `airfoils::usa35b_wing()`. It adds the lifting-line correction
   (`AirfoilData::with_finite_wing`) and the post-stall extension to the USA-35B polars. Use the
   full wing AR (b^2 / S) for both, not the AR of one panel.
3. Run the `skein_registry` example. It serves the type registry with the `J3Cub*` components.
4. In Blender, run the Skein operator `wm.fetch_type_registry`. It stores the registry in the
   `.blend` file.

- The Skein add-on exports every `Vec` field as `[]`. Do not put a table in a component that
  Blender carries.
- Do not enable the avian3d feature `collider-from-mesh`. Cargo feature unification enables it
  for all workspace crates, and its systems need `AssetEvent<Mesh>`. The J3Cub crate builds the
  mesh hulls itself (`J3CubHullCollider`).

## Phase 3: Build the zones in Blender

1. Measure the visual model, and write the values at the top of `build_fdm_zones.py`. For example,
   a line fit of the wing leading edge gives the dihedral (0.70 deg). A 2-D convex hull of the
   mesh vertices gives each tail planform.
2. Use the JSBSim values where JSBSim has them, for example the wing incidence
   (`metrics/wing_incidence`, 0.0349 rad).
3. Run `build_fdm_zones.build()`.

The script builds the left side and the centre, then mirrors the left side. It writes the Skein
components with the add-on functions `object_to_form` and `touch_all_fields`. It writes no mass,
so you can run it again at any time.

- Put each zone origin at its force point, and build the mesh in the zone frame. Then the zone
  `Transform` gives both the moment arm and the local flow angles.
- To mirror a rotation, reflect the quaternion: (w, x, y, z) -> (w, -x, y, -z).
- Do not use `str.replace("_R", "_L")` for mirror names: it also changes "FDM_Rudder".
- The visual meshes are not exactly symmetric. The hulls add the mirrored points, so that the CG
  stays on the centre line.
- Most zones are convex hulls (`J3CubHullCollider`). The pilot is a capsule from the shoulders to
  the lap (`J3CubCapsuleCollider`). Rust fits `Collider::capsule` to the bounds of its mesh, so
  build the capsule mesh along the local Y axis, centred on the zone origin.

## Phase 4: Export and load

1. Run the `skein_registry` example, and fetch the registry in Blender again.
2. Run `build_fdm_zones.export_glb("<avian_fdm>/avian_fdm_j3cub_jsbsim/assets/j3cub_fdm.glb")`.
3. Run `cargo test -p avian_fdm_j3cub_jsbsim --test j3cub_gltf`.

The export contains only `FDM_J3Cub`. It uses `export_yup=False`, so the zone transforms are in the
avian_fdm body frame. Skein writes its components into the glTF `extras`. `J3CubPlugin` embeds the
file with `include_bytes!`.

To fly the aircraft, call `j3cub::spawn(commands, asset_server, transform)`. When all zones are
ready, the plugin moves the aircraft to the top level and triggers `J3CubReady`. Set the start
velocity in an observer of `J3CubReady`.

- A headless glTF load needs no render plugin: `AssetPlugin`, `ImagePlugin`, `MeshPlugin`,
  `WorldSerializationPlugin`, `GltfPlugin`, and `SkeinPlugin` are enough.
- The glTF mesh entity has the same `Name` as its node. Search the direct children of the root
  only.
- A rigid body below a scene entity follows the scene transform. Thus, the plugin moves the
  aircraft to the top level before `J3CubReady`.
- The zone colliders give only the mass, the CG, and the inertia. They have `ColliderDisabled`.
  Before `J3CubReady`, the plugin adds one collision shape for the aircraft: a child entity with
  `J3CubCollisionHull`, the convex hull of all zone meshes, and `Mass(0.0)`. The zone meshes in
  Blender thus also set the collision shape.

## Phase 5: Calibrate the masses

1. Give each component group a typical mass in `j3cub_source::mass_budget`, in lb.
2. Split the groups over the zones in `mass_budget::ZONES`. Add the JSBSim pointmasses (pilot,
   fuel, wheels) to their zones. `J3CubPlugin` puts the centre of mass of these zones on the JSBSim
   location, so their shape does not set the centre of mass.
3. Run the calibration:

   ```sh
   cargo test -p avian_fdm_j3cub_jsbsim --test mass_calibration -- --ignored --nocapture
   ```

4. Paste the printed table into `j3cub::ZONE_MASSES`.

The calibration loads the glTF J3Cub and reads the Avian mass properties of each zone shape. The
mass, the first moments, and the inertia are linear in the zone masses. Thus, a bounded
least-squares solver finds the masses for the JSBSim mass, CG, and inertia. It makes two layouts,
and the resource `J3CubMassLayout` selects one at run time:

- `Realistic` keeps each zone in its typical range, widened by 10%.
- `MatchJsbsim` has free bounds. It gets nearer to the JSBSim inertia, with unrealistic masses
  (for example a light aft fuselage).

Lessons:

- The JSBSim inertias of the J3Cub are estimates. A realistic layout does not reach them.
- A uniform-density hull of the visual skin puts the mass too high. Keep the fuselage zones low.
- Do not tune by hand. Write the targets as linear equations and solve them.
- Store a calibrated value next to its calibration test, not in the asset. Then a value change
  needs no export, and the review shows the old and the new value.

## Phase 6: Calibrate the coefficients against Datcom

1. Copy the tables of `J3Cub_Datcom_aero.xml` (the file that `J3Cub.xml` loads) into
   `j3cub_source::datcom`, in the source units (degrees, ft/s).
2. Run the calibration:

   ```sh
   cargo test -p avian_fdm_j3cub_jsbsim --test datcom_calibration -- --ignored --nocapture
   ```

3. Paste the printed constants into `src/presets/j3cub.rs`.
4. Run `cargo test -p avian_fdm_j3cub_jsbsim --test datcom_calibration`. The test
   `datcom_wind_tunnel` checks the constants.

The calibration uses `avian_fdm::wind_tunnel::measure`. It holds the aircraft at a speed, alpha,
beta, body rates, and control inputs, and gives the coefficients of the whole aircraft. The forces
of a zone are linear in its coefficient, so one measurement with a unit coefficient gives the
exact value. The calibration sets the trim CM, CM_q, Cn_beta, the three control effects, and the
fuselage drag. It does not set CL_alpha, CM_alpha, or Cl_beta.

Lessons:

- Calibrate the whole model, not one surface with a textbook formula. A formula for the tail
  counts the wing and the fuselage contributions a second time.
- A 2-D section polar lifts like a strip of an infinite wing. Without the lifting-line correction,
  the wing lifts too much, and the fit gives a negative h-stab slope.
- One tail slope cannot match CM_alpha and CM_q at the same time. Match CM_q (the pitch damping)
  and the trim CM.
- Compare two models at the same CL, not at the same alpha. The performance depends on CL.
- If a fit gives a non-physical value, look for a missing effect in the rest of the model. For
  example, a free span efficiency gave e = 1.40.
- avian_fdm multiplies a control coefficient by the input (-1 to 1). Thus, calibrate the value at
  full input. JSBSim maps the full input to the travel in `Systems/Conventional Controls.xml`.

## Phase 7: Validate against JSBSim

1. Run `make jsbsim`.
2. Compare the maximum errors (altitude, TAS, and AoA) with the values before your change.

The test flies the glTF J3Cub with the `MatchJsbsim` layout. It compares a powered and a glide run
of 60 s with the JSBSim reference. The sample times start at `J3CubReady`. Both tests fail if
their AoA error is more than 1 deg. `make jsbsim` ignores the result of the powered test, because
the engine thrust and the propwash are not calibrated. The glide test runs last, so its result
ends the log.

## After a shape change

1. In Blender, run `build_fdm_zones.build()` (Phase 3).
2. Export the `.glb` (Phase 4).
3. Calibrate the masses (Phase 5).
4. Calibrate the coefficients (Phase 6). The constants depend on the CG, so do this after Phase 5.
5. Run `make test` and `make jsbsim` (Phase 7).

## Regenerate J3Cub_fdm.blend

`J3Cub_fdm.blend` holds no hand-made data. Thus, one script makes it again from the J3Cub model.
It does Phases 0, 3, and 4.

Requirements:

- A checkout of <https://github.com/wlbragg/J3Cub> at commit `49229e2`. Do not change it.
- The J3Cub checkout and the `avian_fdm` checkout are in the same directory. In a worktree below
  `avian_fdm/`, the relative link path does not resolve.
- Blender with the Skein add-on enabled. Background mode loads only the saved preferences, so
  save the preferences after you install the add-on.
- The `skein_registry` example runs (`cargo run -p avian_fdm_j3cub_jsbsim --example skein_registry`).

Run this in the Blender Python console, or as a script with `--background --python`:

```python
import sys
import bpy
sys.path.insert(0, "<avian_fdm>/avian_fdm_j3cub_jsbsim/assets/blender")
import build_fdm_zones as b

bpy.ops.wm.read_homefile(use_empty=True)  # new empty file, metric units
bpy.ops.wm.save_as_mainfile(filepath="<avian_fdm>/avian_fdm_j3cub_jsbsim/assets/blender/J3Cub_fdm.blend")
b.link_visual("<J3Cub>/dev/J3Cub.blend")
bpy.ops.wm.fetch_type_registry()
b.build()
b.export_glb("<avian_fdm>/avian_fdm_j3cub_jsbsim/assets/j3cub_fdm.glb")
```

- The Flatpak Blender does not start in your working directory. Give absolute paths.
- Blender writes a backup file (`.blend1`) on each save. `.gitignore` excludes `*.blend1`.
