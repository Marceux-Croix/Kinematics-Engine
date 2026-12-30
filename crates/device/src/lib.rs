//! The interfaces through which the program reaches the outside world: motors, cameras, other
//! outputs (things that it sets, such as a pump) and other inputs (sensors). Simulated and real
//! devices are backends (implementations) of the same traits, and the rest of the program cannot
//! tell them apart.
//!
//! A new backend must pass the checks in `conformance`. The traits are `Send`, so a backend can be
//! moved to another thread. Its methods are called one at a time.

mod camera;
pub mod conformance;
mod error;
mod input;
mod motor;
mod output;
mod picture_width;

pub use camera::{Camera, CameraInfo, Frame};
pub use error::DeviceError;
pub use input::{InputBus, InputInfo, Reading};
pub use motor::{MotorBus, MotorId, MotorInfo, MotorState};
pub use output::{OutputBus, OutputInfo};
pub use picture_width::times_usual_width;
