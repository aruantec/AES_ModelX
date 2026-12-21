//! Sega Model 3 board emulation for AruanModelX.
//!
//! Clean room: written from public hardware documentation (the PowerPC
//! architecture and 603e user's manuals for the CPU), original synthetic
//! tests and black-box runs. No other emulator's source, tables or
//! databases, no disassembly of games or firmware.
//!
//! Status: the PowerPC 603e/603ev CPU ([`ppc`]) and the black-box reset
//! board ([`board`]). The memory map, PCI bridge, SCSI, Real3D graphics and
//! sound follow.

#[cfg(feature = "audio")]
mod audio;
pub mod board;
mod cabinet;
pub mod display_list;
pub mod geometry;
mod raster;
mod link;
mod tilegen;
pub mod eeprom;
pub mod jtag;
pub mod pci;
pub mod ppc;
pub mod real3d;
pub mod security;
mod security_tables;
pub mod texture;

pub use board::{Inputs, Model3, RomSet};
