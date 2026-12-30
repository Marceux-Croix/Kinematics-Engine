//! What the program knows about the arm and the space around it.

use mechanism::{JointId, Mechanism, MotorAddress};
use motion::{Block, ContactChecker, Surroundings};
use nalgebra::Point3;

/// The model and the limits of the space, as far as they are known.
#[derive(Default)]
pub struct Knowledge {
    pub model: Option<Mechanism>,
    /// Whether the program learned the model by itself.
    pub learned: bool,
    /// Boxes that the user marked.
    pub boxes: Vec<[[f64; 3]; 2]>,
    /// The arm has never been below this height, so everything below it counts as blocked.
    /// Space at the side that no part has visited does not (decision 0004).
    pub floor: Option<f64>,
    /// Motor positions at which the cameras took their first pictures.
    pub reference: Vec<f64>,
}

/// Free space that every plan keeps around the arm, as a share of its size.
const CLEARANCE: f64 = 0.01;

impl Knowledge {
    /// The marked boxes and the floor, as obstacles for planning.
    pub fn surroundings(&self) -> Surroundings {
        let corner = |a: &[f64; 3], b: &[f64; 3], pick: fn(f64, f64) -> f64| {
            Point3::new(pick(a[0], b[0]), pick(a[1], b[1]), pick(a[2], b[2]))
        };
        let blocks = self.boxes.iter().map(|[a, b]| Block {
            low: corner(a, b, f64::min),
            high: corner(a, b, f64::max),
        });
        Surroundings {
            blocks: blocks.collect(),
            table: self.floor,
        }
    }

    /// Number of joints of the model, 0 without one.
    pub fn joint_count(&self) -> usize {
        self.model.as_ref().map_or(0, |model| model.joints.len())
    }
}

/// Free space for this arm, in the units of its model.
pub fn clearance(model: &Mechanism) -> f64 {
    let lengths = model.joints.iter().map(|joint| joint.origin.value);
    CLEARANCE * lengths.map(|o| o.translation.vector.norm()).sum::<f64>()
}

/// Joint positions from the positions of the motors.
pub fn joints_at(
    model: &Mechanism,
    motor: impl Fn(&MotorAddress) -> Option<f64>,
) -> Vec<Option<f64>> {
    (0..model.joints.len())
        .map(|joint| model.actuation.joint_position(JointId(joint), &motor))
        .collect()
}

/// The lowest place that the moving links reach in any of the poses.
pub fn lowest(model: &Mechanism, poses: impl Iterator<Item = Vec<f64>>) -> Option<f64> {
    let nothing = Surroundings::default();
    let checker = ContactChecker::new(model, &nothing, 0.0);
    poses
        .filter_map(|pose| checker.lowest(&pose))
        .min_by(f64::total_cmp)
}
