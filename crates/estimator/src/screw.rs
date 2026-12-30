//! The screw of a joint: a line to turn about, or a direction to slide along.
//!
//! One type for both kinds of joint lets the calculation treat them alike: how a joint moves a
//! point, and how the picture of the point changes when the axis is corrected.

use mechanism::JointKind;
use nalgebra::{Isometry3, Point3, Rotation3, Translation3, Unit, UnitQuaternion, Vector3};

/// The axis of a joint and its kind of motion, at the reference pose.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Screw {
    pub kind: JointKind,
    /// The direction of the axis. A positive movement turns about it by the right-hand rule, or
    /// slides along it.
    pub direction: Unit<Vector3<f64>>,
    /// Any place on the axis. For a sliding joint it has no meaning, because only the direction
    /// counts.
    pub through: Point3<f64>,
}

impl Screw {
    /// Returns the motion of the part that the joint carries. `amount` is an angle in radians
    /// for a turning joint and a length for a sliding one.
    pub fn motion(&self, amount: f64) -> Isometry3<f64> {
        match self.kind {
            JointKind::Rotating => {
                let rotation = UnitQuaternion::from_axis_angle(&self.direction, amount);
                let fixed = self.through.coords;
                Isometry3::from_parts(Translation3::from(fixed - rotation * fixed), rotation)
            }
            JointKind::Sliding => Translation3::from(self.direction.into_inner() * amount).into(),
            JointKind::Fixed => Isometry3::identity(),
        }
    }

    /// Returns how a point moves for each unit of joint movement (one radian or one unit of
    /// length).
    pub fn velocity(&self, point: &Point3<f64>) -> Vector3<f64> {
        match self.kind {
            JointKind::Rotating => self.direction.cross(&(point - self.through)),
            JointKind::Sliding => self.direction.into_inner(),
            JointKind::Fixed => Vector3::zeros(),
        }
    }

    /// Returns how a carried point moves when the axis is corrected, once for each of the four
    /// numbers of `adjusted`. `far` is the point after the joint has moved by `amount`. The
    /// solver needs these derivatives.
    pub fn by_axis(&self, amount: f64, far: &Point3<f64>) -> [Vector3<f64>; 4] {
        let motion = self.motion(amount);
        let near = motion.inverse() * far;
        let [a, b] = self.sideways();
        let tilt = |side: Vector3<f64>| {
            side.cross(&(far - self.through)) - motion.rotation * side.cross(&(near - self.through))
        };
        let shift = |side: Vector3<f64>| side - motion.rotation * side;
        [tilt(a), tilt(b), shift(a), shift(b)]
    }

    /// Returns whether this is a sliding joint.
    pub fn slides(&self) -> bool {
        self.kind == JointKind::Sliding
    }

    /// Returns two unit vectors that are at right angles to the axis and to each other. With
    /// the direction they form a right-handed frame.
    pub fn sideways(&self) -> [Vector3<f64>; 2] {
        let start = if self.direction.x.abs() < 0.7 {
            Vector3::x()
        } else {
            Vector3::y()
        };
        let first = self.direction.cross(&start).normalize();
        [first, self.direction.cross(&first)]
    }

    /// Returns the axis after a small correction. The first two numbers turn it about its point
    /// (radians), the last two shift it. Each pair belongs to the two directions of `sideways`.
    /// Four numbers are enough: a shift along a line or a spin about it does not change the
    /// line.
    pub fn adjusted(&self, change: [f64; 4]) -> Self {
        let [a, b] = self.sideways();
        let turn = Rotation3::from_scaled_axis(a * change[0] + b * change[1]);
        Self {
            direction: Unit::new_normalize(turn * self.direction.into_inner()),
            through: self.through + a * change[2] + b * change[3],
            ..*self
        }
    }

    /// Returns the same line with its reference point moved along it to the place nearest
    /// `target`.
    pub fn nearest_to(&self, target: &Point3<f64>) -> Self {
        let along = (target - self.through).dot(&self.direction);
        Self {
            through: self.through + self.direction.into_inner() * along,
            ..*self
        }
    }
}
