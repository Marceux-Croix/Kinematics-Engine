//! Finds the solid shape of each part of a machine from pictures.
//!
//! The machine stands before one or more cameras that do not move, in many positions. Each
//! picture shows where the machine is not. A place in space that a camera sees through
//! cannot belong to a part. What is left of a block around the part, after all pictures, is
//! its shape. It can be too large where no camera looked, but it must not be too small.
//!
//! The steps are: [`Album`] keeps small pictures of one camera, [`outlines`] splits each
//! picture into machine, free and unknown, [`bodies`] carves the shapes, and [`attach`] puts
//! them into the model.

mod album;
mod attach;
mod background;
mod behind;
mod bodies;
mod carve;
mod cover;
mod distance;
mod enclose;
mod grid;
mod look;
mod mask;
mod net;
mod outline;
mod parallel;
mod region;
mod simplify;
mod size;
mod solid;
mod standing;
mod surface;
mod trust;
mod views;
mod window;

pub use album::Album;
pub use attach::attach;
pub use bodies::{Body, bodies};
pub use cover::Capsule;
pub use mask::{Mark, Mask};
pub use outline::{Sight, outlines};
pub use size::machine_size;
pub use surface::Surface;
