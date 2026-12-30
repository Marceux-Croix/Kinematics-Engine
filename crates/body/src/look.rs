//! Asks one picture whether a place in space is free.

use crate::{
    behind::TILE,
    distance::{STEPS, distances},
    mask::Mark,
    outline::Sight,
};
use mechanism::{CameraModel, Lens};
use nalgebra::{Isometry3, Matrix3, Point3, Vector3};

/// One unpacked outline with what is known about its camera.
pub(crate) struct Look<'a> {
    camera: &'a CameraModel,
    shrink: f64,
    size: [usize; 2],
    /// Distance of each pixel from the nearest pixel that is not free, in thirds of a pixel.
    clear: Vec<u8>,
    /// How deep a free pixel proves free space, for each tile.
    deepest: &'a [f32],
}

impl<'a> Look<'a> {
    pub fn new(sight: &Sight, camera: &'a CameraModel, deepest: &'a [f32]) -> Self {
        let taken: Vec<bool> = sight
            .mask
            .marks()
            .iter()
            .map(|&m| m != Mark::Free)
            .collect();
        Self {
            camera,
            shrink: sight.shrink as f64,
            size: [sight.mask.width, sight.mask.height],
            clear: distances(sight.mask.width, &taken),
            deepest,
        }
    }

    /// The same look for places in the frame of a part with this pose.
    pub fn at_part(&self, pose: &Isometry3<f64>) -> PartLook<'_> {
        let to_camera = self.camera.pose.value.inverse() * pose;
        PartLook {
            look: self,
            lens: self.camera.lens.value,
            turn: to_camera.rotation.to_rotation_matrix().into_inner(),
            shift: to_camera.translation.vector,
        }
    }
}

/// A look from the frame of a part.
pub(crate) struct PartLook<'a> {
    look: &'a Look<'a>,
    lens: Lens,
    turn: Matrix3<f64>,
    shift: Vector3<f64>,
}

impl PartLook<'_> {
    /// How many pixels a place lies inside the free area, less the pixels that a ball of
    /// `radius` around it covers. Zero or less when something may be there. `None` when the
    /// picture tells nothing about the place: it is outside the picture, or perhaps hidden
    /// behind a thing that never moves.
    pub fn clearance(&self, place: &Point3<f64>, radius: f64) -> Option<f64> {
        let seen = Point3::from(self.turn * place.coords + self.shift);
        let pixel = self.lens.project(&seen)?;
        let [x, y] = [pixel.x / self.look.shrink, pixel.y / self.look.shrink];
        let [width, height] = self.look.size;
        if x < 0.0 || y < 0.0 || x >= width as f64 || y >= height as f64 {
            return None;
        }
        let (x, y) = (x as usize, y as usize);
        let tile = y / TILE * width.div_ceil(TILE) + x / TILE;
        if seen.z > f64::from(self.look.deepest[tile]) {
            return None;
        }
        let clear = f64::from(self.look.clear[y * width + x]) / STEPS;
        Some(clear - radius * self.lens.focal / self.look.shrink / seen.z)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mask::Mask;
    use sim::webcam;

    #[test]
    fn a_place_is_free_only_in_the_free_area_and_before_the_background() {
        let eye = Point3::new(2.0, 0.0, 0.0);
        let camera = webcam("test", eye, Point3::origin(), 60.0, [320, 180]);
        // The left half of the picture is free. It shows places with a negative y.
        let mark = |at: usize| {
            if at % 320 < 160 {
                Mark::Free
            } else {
                Mark::Machine
            }
        };
        let sight = Sight {
            camera: 0,
            positions: vec![],
            mask: Mask::new(320, &(0..320 * 180).map(mark).collect::<Vec<_>>()),
            shrink: 1,
        };
        let deepest = vec![2.1; 40 * 23];
        let look = Look::new(&sight, &camera, &deepest);
        let part = look.at_part(&Isometry3::identity());
        let at = |x: f64, y: f64| part.clearance(&Point3::new(x, y, 0.0), 0.0);
        assert!(
            (at(0.0, -0.3).unwrap() - 41.0).abs() < 2.0,
            "{:?}",
            at(0.0, -0.3)
        );
        assert_eq!(at(0.0, 0.3), Some(0.0));
        assert_eq!(at(-0.5, -0.3), None, "behind the background");
        assert_eq!(at(0.0, -3.0), None, "outside the picture");
        assert!(part.clearance(&Point3::new(0.0, -0.3, 0.0), 0.1).unwrap() < 30.0);
    }
}
