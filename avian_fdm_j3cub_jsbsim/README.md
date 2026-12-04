# avian_fdm_j3cub_jsbsim

A [Piper J-3 Cub](https://en.wikipedia.org/wiki/Piper_J-3_Cub) aircraft preset for
[avian_fdm](https://crates.io/crates/avian_fdm), used as a reference aircraft
and validation fixture against JSBSim.

## Where the values come from

All aerodynamic coefficients are transcribed from the `J3Cub.xml` JSBSim model
from [github.com/wlbragg/J3Cub](https://github.com/wlbragg/J3Cub)
(USA-35B airfoil, Du Y stability derivatives).

`src/presets/j3cub_source.rs` keeps every source value in its source unit (for example
lb, in, ft^2, slug*ft^2), with [`uom`](https://crates.io/crates/uom). The code converts a
value to SI only where it calls `avian_fdm`.

Coefficients not directly available in the XML (aileron roll authority, tail-derived
pitch/yaw stability) were back-calculated from JSBSim's stability derivatives using
standard formulas — the derivations are documented in `src/presets/j3cub.rs`.

Extraction of the preset and creation of the zone set was aided by LLM.

## Validation

Pre-recorded JSBSim reference trajectories (60 s powered flight, 60 s glide) are committed
as CSV fixtures. The test suite runs `avian_fdm` under the same initial conditions and compares
altitude, airspeed, and angle-of-attack with the reference data. Both tests fail if the
angle-of-attack error is more than 1 deg. The powered test fails today, because the engine thrust
and the propwash are not calibrated. Thus, `make jsbsim` ignores its result.

To regenerate the fixtures you need JSBSim and the
[wlbragg/J3Cub](https://github.com/wlbragg/J3Cub) aircraft repo:

```sh
# Install JSBSim (one-time)
python3 -m venv .venv && .venv/bin/pip install jsbsim

# Powered flight
JSBSIM_DATA_PATH=../jsbsim .venv/bin/python3 tests/run_jsbsim.py \
    2>/dev/null | grep -E '^[0-9t]' > tests/fixtures/jsbsim_j3cub_60s.csv

# Glide (engine off)
JSBSIM_DATA_PATH=../jsbsim .venv/bin/python3 tests/run_jsbsim_glide.py \
    2>/dev/null | grep -E '^[0-9t]' > tests/fixtures/jsbsim_j3cub_glide_60s.csv
```

## Usage

```toml
[dependencies]
avian_fdm              = "0.2"
avian_fdm_j3cub_jsbsim = "0.2"
avian3d                = "0.8"
bevy                   = "0.20"
```

```rust,ignore
use avian_fdm::prelude::*;
use avian_fdm_j3cub_jsbsim::presets::j3cub;
use avian_fdm_j3cub_jsbsim::presets::j3cub_scene::{J3CubPlugin, J3CubReady};

// Add J3CubPlugin after DefaultPlugins and AircraftFdmPlugin.
fn spawn(mut commands: Commands, asset_server: Res<AssetServer>) {
    j3cub::spawn(
        &mut commands,
        &asset_server,
        Transform::from_xyz(0.0, 300.0, 0.0),
    );
}

// The zone set loads asynchronously from the embedded glTF file.
fn start(ready: On<J3CubReady>, mut commands: Commands) {
    commands.entity(ready.entity).insert(LinearVelocity(Vec3::new(27.0, 0.0, 0.0)));
}
```

The zone shapes come from `assets/blender/J3Cub_fdm.blend`. The zone masses are in Rust
(`j3cub::ZONE_MASSES`). Two mass layouts are available through the resource
`J3CubMassLayout`: `Realistic` (the default) and `MatchJsbsim` (agrees with the JSBSim inertia).
The workflow is in `docs/blender_workflow.md`.

See the `examples/` directory for runnable demos.

## License

GPL-3.0-only — inherited from the JSBSim J3Cub aerodynamic data in
[github.com/wlbragg/J3Cub](github.com/wlbragg/J3Cub).
