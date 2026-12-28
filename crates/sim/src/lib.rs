//! A simulated arm on a table, seen by simulated webcams. The motors and the
//! cameras are backends of the `device` interfaces.

mod arm;
mod bus;
mod by_name;
mod camera;
mod clock;
mod faults;
mod motor;
mod random;
mod render;
mod tracks;
mod world;

pub use arm::{ArmDesign, Surface, arm_with_gripper, desktop_arm};
pub use bus::SimMotorBus;
pub use by_name::{UnknownArm, design_by_name};
pub use camera::{Bump, SimCamera, webcam};
pub use clock::Clock;
pub use faults::WebcamFaults;
pub use random::{random_arm, random_geared_arm};
pub use tracks::{SurfacePoint, see_points, surface_points};
pub use world::{SimWorld, Truth};
