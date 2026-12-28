//! The two interfaces through which the program reaches the outside world:
//! motors and cameras. Simulated and real devices are backends of the same
//! interfaces, and the rest of the program cannot tell them apart.

mod camera;
pub mod conformance;
mod error;
mod motor;

pub use camera::{Camera, CameraInfo, Frame};
pub use error::DeviceError;
pub use motor::{MotorBus, MotorId, MotorInfo, MotorState};
