//! Independent, headless Sega Model hardware core.
pub mod media;
pub mod video;
pub use media::{Board, identify};
pub mod i960;
mod microwire;
#[cfg(feature = "model1")]
pub mod model1;
pub mod model2;
#[cfg(feature = "model3")]
pub mod model3;
mod serial;
mod state;
