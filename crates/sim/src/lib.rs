//! The simulator: robot arms and other machines on a table, seen by simulated webcams.
//! The motors, the cameras, a heater and a thermometer are backends (versions) of the
//! `device` interfaces.

mod arm;
mod bus;
mod by_name;
mod camera;
mod cell_noise;
mod channels;
mod clock;
mod clutter;
mod count_servo;
mod cr10;
mod exam_scenes;
mod faults;
mod fifth_exam_scenes;
mod film;
mod fourbar;
mod fourth_exam_scenes;
mod gripper;
mod hard_table;
mod leap_hand;
mod linkage;
mod mesh;
mod motor;
mod outline_points;
mod paint;
mod pressing;
mod rail;
mod random;
mod raster;
mod real_arm;
mod render;
mod scene;
mod second_exam_scenes;
mod sensors;
mod sliding_machine;
mod so101;
mod solids;
mod stepping;
mod stickers;
mod third_exam_scenes;
mod tm12;
mod tracks;
mod world;

pub use arm::{ArmDesign, Coupling, Surface, arm_with_gripper, desktop_arm};
pub use bus::SimMotorBus;
pub use by_name::{UnknownArm, design_by_name};
pub use camera::{Bump, SimCamera, webcam, webcam_around};
pub use channels::{ChannelDesign, HEATER, SensorDesign, SimChannels, THERMOMETER};
pub use clock::Clock;
pub use clutter::{Bar, desk_clutter};
pub use count_servo::{
    COUNTS_PER_TURN, CountFeedback, CountMotor, CountServoBus, ZERO_COUNT, centirpm, counts,
    radians, speed_radians,
};
pub use cr10::cr10;
pub use faults::WebcamFaults;
pub use fourbar::{four_bar, four_bar_lengths, open_four_bar};
pub use hard_table::HardTable;
pub use leap_hand::leap_hand;
pub use linkage::{Follow, FourBar, Linkage};
pub use mesh::{Facet, Mesh};
pub use pressing::{Gears, Pressed};
pub use random::{random_arm, random_geared_arm};
pub use raster::Hit;
pub use scene::Scene;
pub use sensors::{PowerMeter, Readings};
pub use sliding_machine::{screw_machine, sliding_machine};
pub use so101::so101;
pub use stepping::{Slip, Stepping, SteppingBus};
pub use stickers::Sticker;
pub use tm12::tm12;
pub use tracks::{SurfacePoint, see_points, surface_points};
pub use world::{SimWorld, Truth};

/// Names the environment variable with the address where simulated cameras listen for
/// the pose of an arm that another process simulates.
pub const VIEW_VARIABLE: &str = "KINEMATICS_SIM_VIEW";
