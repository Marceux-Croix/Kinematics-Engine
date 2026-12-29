//! The interfaces through which the program reaches the outside world: motors,
//! cameras, other outputs and other inputs. Simulated and real devices are backends
//! of the same interfaces, and the rest of the program cannot tell them apart.

mod camera;
pub mod conformance;
mod error;
mod input;
mod motor;
mod output;

pub use camera::{Camera, CameraInfo, Frame};
pub use error::DeviceError;
pub use input::{InputBus, InputInfo, Reading};
pub use motor::{MotorBus, MotorId, MotorInfo, MotorState};
pub use output::{OutputBus, OutputInfo};
