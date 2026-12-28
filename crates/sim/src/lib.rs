//! A simulated arm on a table, seen by simulated webcams. The motors and the
//! cameras are backends of the `device` interfaces.

mod arm;
mod bus;
mod camera;
mod clock;
mod motor;
mod random;
mod render;
mod world;

pub use arm::{ArmDesign, desktop_arm};
pub use bus::SimMotorBus;
pub use camera::{SimCamera, webcam};
pub use clock::Clock;
pub use random::random_arm;
pub use world::{SimWorld, Truth};
