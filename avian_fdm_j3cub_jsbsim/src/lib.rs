//! JSBSim-derived J3Cub aircraft preset for avian_fdm.
//!
//! Data sourced from github.com/wlbragg/J3Cub (GPL-3.0-only).
//! This crate is licensed GPL-3.0-only.

// `uom::unit!` calls helper macros without a crate path, so they must be in scope.
#[macro_use]
extern crate uom;

pub mod airfoils;

pub mod presets {
    pub mod j3cub;
    pub mod j3cub_scene;
    pub mod j3cub_source;
}
