//! A joint axis: a line to turn about, or a direction to slide along.

use mechanism::JointKind;
use nalgebra::{Isometry3, Point3, Rotation3, Translation3, Unit, UnitQuaternion, Vector3};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Screw {
    pub kind: JointKind,
    pub direction: Unit<Vector3<f64>>,
    /// A place on the axis. It means nothing for a sliding joint.
    pub through: Point3<f64>,
}

impl Screw {
    /// Motion of the carried part, by an angle or by a length.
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

    /// How a point moves for each unit of joint movement.
    pub fn velocity(&self, point: &Point3<f64>) -> Vector3<f64> {
        match self.kind {
            JointKind::Rotating => self.direction.cross(&(point - self.through)),
            JointKind::Sliding => self.direction.into_inner(),
            JointKind::Fixed => Vector3::zeros(),
        }
    }

    /// How a carried point moves with each of the numbers of `adjusted`. `far` is the point
    /// after the joint has moved by `amount`.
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

    pub fn slides(&self) -> bool {
        self.kind == JointKind::Sliding
    }

    /// Two unit vectors that complete a frame with the direction.
    pub fn sideways(&self) -> [Vector3<f64>; 2] {
        let start = if self.direction.x.abs() < 0.7 {
            Vector3::x()
        } else {
            Vector3::y()
        };
        let first = self.direction.cross(&start).normalize();
        [first, self.direction.cross(&first)]
    }

    /// Turns the line about its point by the first two numbers and shifts it by
    /// the last two, each along the sideways directions.
    pub fn adjusted(&self, change: [f64; 4]) -> Self {
        let [a, b] = self.sideways();
        let turn = Rotation3::from_scaled_axis(a * change[0] + b * change[1]);
        Self {
            direction: Unit::new_normalize(turn * self.direction.into_inner()),
            through: self.through + a * change[2] + b * change[3],
            ..*self
        }
    }

    /// Slides the reference point along the line to the place nearest `target`.
    pub fn nearest_to(&self, target: &Point3<f64>) -> Self {
        let along = (target - self.through).dot(&self.direction);
        Self {
            through: self.through + self.direction.into_inner() * along,
            ..*self
        }
    }
}
