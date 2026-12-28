//! A joint axis as a line in space.

use nalgebra::{Isometry3, Point3, Rotation3, Translation3, Unit, UnitQuaternion, Vector3};

#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Screw {
    pub direction: Unit<Vector3<f64>>,
    pub through: Point3<f64>,
}

impl Screw {
    pub fn motion(&self, angle: f64) -> Isometry3<f64> {
        let rotation = UnitQuaternion::from_axis_angle(&self.direction, angle);
        let fixed = self.through.coords;
        Isometry3::from_parts(Translation3::from(fixed - rotation * fixed), rotation)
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
