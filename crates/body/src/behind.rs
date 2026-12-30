//! How far behind the machine a free pixel looks.
//!
//! The background of a camera is everything that never moves. That includes the base of the
//! machine and things that stand in front of it. A pixel that shows the background can
//! therefore hide a part behind such a thing. But where the machine once covered a pixel, the
//! still thing there is farther away than the machine was. So a free pixel proves free space
//! only as deep as the machine was ever seen there.

use crate::{
    mask::{Mark, Mask},
    size::machine_size,
};
use mechanism::{CameraModel, Mechanism, link_poses};
use nalgebra::{Isometry3, Point3};

/// Side of a square of pixels that is handled as one.
pub(crate) const TILE: usize = 8;

/// The place of the learned machine in one picture, for each tile.
pub(crate) struct Reach<'a> {
    pub mechanism: &'a Mechanism,
    pub camera: &'a CameraModel,
    /// Pixels of the camera for each pixel of the picture, along one side.
    pub shrink: usize,
    /// Width and height of the picture in pixels.
    pub size: [usize; 2],
}

impl Reach<'_> {
    /// Columns and rows of tiles.
    pub fn tiles(&self) -> [usize; 2] {
        self.size.map(|side| side.div_ceil(TILE))
    }

    /// The distance from the camera to the nearest learned capsule at each tile, measured along
    /// the view direction to the middle line. Each capsule is `wider` times as thick, and
    /// `more` machine sizes on top. Infinite where no capsule is.
    pub fn depths(&self, positions: &[f64], wider: f64, more: f64) -> Vec<f32> {
        let [columns, rows] = self.tiles();
        let mut depths = vec![f32::INFINITY; columns * rows];
        let Ok(poses) = link_poses(self.mechanism, positions) else {
            return depths;
        };
        let more = more * machine_size(self.mechanism);
        for (link, pose) in self.mechanism.links.iter().zip(&poses) {
            for (start, end, radius) in &link.shape {
                let ends = [start, end].map(|end| self.look(pose, end));
                let [Some(from), Some(to)] = ends else {
                    continue;
                };
                self.draw(&mut depths, from, to, radius * wider + more);
            }
        }
        depths
    }

    /// The place in the picture and the depth of a point of a link.
    fn look(&self, pose: &Isometry3<f64>, point: &Point3<f64>) -> Option<[f64; 3]> {
        let seen = self
            .camera
            .pose
            .value
            .inverse_transform_point(&(pose * point));
        let pixel = self.camera.lens.value.project(&seen)?;
        let shrink = self.shrink as f64;
        Some([pixel.x / shrink, pixel.y / shrink, seen.z])
    }

    /// Draws one capsule. A capsule that comes close to the camera is drawn too thin by a few
    /// percent, because its radius follows the middle line.
    fn draw(&self, depths: &mut [f32], from: [f64; 3], to: [f64; 3], radius: f64) {
        let [columns, rows] = self.tiles();
        let focal = self.camera.lens.value.focal / self.shrink as f64;
        let widest = radius * focal / from[2].min(to[2]);
        let range = |axis: usize, count: usize| {
            let low = (from[axis].min(to[axis]) - widest) / TILE as f64;
            let high = (from[axis].max(to[axis]) + widest) / TILE as f64;
            low.clamp(0.0, count as f64) as usize..(high + 1.0).clamp(0.0, count as f64) as usize
        };
        let along = [to[0] - from[0], to[1] - from[1]];
        let squared = (along[0] * along[0] + along[1] * along[1]).max(1e-9);
        for row in range(1, rows) {
            for column in range(0, columns) {
                let [x, y] = [column, row].map(|at| (at as f64 + 0.5) * TILE as f64);
                let share = (x - from[0]) * along[0] + (y - from[1]) * along[1];
                let share = (share / squared).clamp(0.0, 1.0);
                let depth = from[2] + share * (to[2] - from[2]);
                let away = (x - from[0] - share * along[0]).hypot(y - from[1] - share * along[1]);
                if away <= radius * focal / depth {
                    let tile = &mut depths[row * columns + column];
                    *tile = tile.min(depth as f32);
                }
            }
        }
    }

    /// Remembers how deep the machine was seen: raises `deepest` for each tile that the mask
    /// gives to the machine. A tile that never shows the machine stays at zero.
    pub fn deepen(&self, deepest: &mut [f32], mask: &Mask, positions: &[f64]) {
        let depths = self.depths(positions, WIDER, MORE);
        let thick = (THICK * machine_size(self.mechanism)) as f32;
        for (tile, covered) in covered_tiles(mask).into_iter().enumerate() {
            if covered && depths[tile].is_finite() {
                deepest[tile] = deepest[tile].max(depths[tile] + thick);
            }
        }
    }
}

/// The learned capsules are thinner than the parts, so they are drawn this much thicker.
const WIDER: f64 = 1.3;
const MORE: f64 = 0.02;
/// Usual distance from the middle of a part to its back, as a share of the machine's size. The
/// still thing is behind the back.
const THICK: f64 = 0.03;

/// For each tile, whether it shows the machine: no pixel is free, and at least half of them
/// show the machine for certain.
fn covered_tiles(mask: &Mask) -> Vec<bool> {
    let columns = mask.width.div_ceil(TILE);
    let mut machine = vec![0; columns * mask.height.div_ceil(TILE)];
    let mut free = vec![false; machine.len()];
    for (index, mark) in mask.marks().into_iter().enumerate() {
        let tile = index / mask.width / TILE * columns + index % mask.width / TILE;
        machine[tile] += usize::from(mark == Mark::Machine);
        free[tile] |= mark == Mark::Free;
    }
    let sure = machine.iter().map(|&count| 2 * count >= TILE * TILE);
    sure.zip(free).map(|(sure, free)| sure && !free).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use mechanism::Link;
    use sim::webcam;

    /// One bar of radius 0.1 across the view, two lengths before the camera.
    fn bar() -> (Mechanism, CameraModel) {
        let link = Link {
            name: "bar".into(),
            points: vec![],
            shape: vec![(Point3::new(0.0, -0.5, 0.0), Point3::new(0.0, 0.5, 0.0), 0.1)],
            body: None,
            weight: None,
        };
        let mechanism = Mechanism {
            links: vec![link],
            ..Default::default()
        };
        let eye = Point3::new(2.0, 0.0, 0.0);
        (
            mechanism,
            webcam("test", eye, Point3::origin(), 60.0, [640, 360]),
        )
    }

    #[test]
    fn free_space_is_proved_only_as_deep_as_the_machine_was_seen() {
        let (mechanism, camera) = bar();
        let reach = Reach {
            mechanism: &mechanism,
            camera: &camera,
            shrink: 2,
            size: [320, 180],
        };
        let mut deepest = vec![0.0; 40 * 23];
        // The machine covers only the right half of the picture.
        let mark = |index: usize| match index % 320 < 160 {
            true => Mark::Free,
            false => Mark::Machine,
        };
        let marks: Vec<Mark> = (0..320 * 180).map(mark).collect();
        reach.deepen(&mut deepest, &Mask::new(320, &marks), &[]);
        let middle = 11 * 40;
        assert!((deepest[middle + 22] - 2.0).abs() < 0.01);
        assert_eq!(deepest[middle + 17], 0.0);
        assert_eq!(deepest[2 * 40 + 22], 0.0);
    }
}
