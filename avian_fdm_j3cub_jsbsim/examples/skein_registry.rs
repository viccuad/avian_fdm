//! Serves the type registry to the Skein Blender add-on.
//!
//! Run this example. Then, in Blender, use the Skein command "Fetch a remote
//! type registry". Skein reads the registry through the Bevy Remote Protocol
//! (BRP) at `http://127.0.0.1:15702`.
//!
//! ```sh
//! cargo run -p avian_fdm_j3cub_jsbsim --example skein_registry
//! ```
//!
//! The app is headless. Stop it with Ctrl+C.
//!
//! The Blender objects carry `J3CubAircraft`, `J3CubZone`, `J3CubHullCollider`,
//! and `J3CubCapsuleCollider`. They carry no mass. `J3CubPlugin` adds the avian_fdm
//! components and the zone masses from Rust. The scripts in `assets/blender/`
//! write these components.

use avian3d::prelude::*;
use avian_fdm::prelude::*;
use avian_fdm_j3cub_jsbsim::presets::j3cub_scene::J3CubPlugin;
use bevy::gltf::GltfPlugin;
use bevy::prelude::*;
use bevy_skein::SkeinPlugin;

fn main() {
    App::new()
        .add_plugins((
            MinimalPlugins,
            AssetPlugin::default(),
            GltfPlugin::default(),
            // Before J3CubPlugin, which adds a SkeinPlugin without BRP otherwise.
            SkeinPlugin { handle_brp: true },
            bevy::transform::TransformPlugin,
            PhysicsPlugins::default(),
            AircraftFdmPlugin::default(),
            J3CubPlugin,
        ))
        .run();
}
