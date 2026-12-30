//! Draws an arm made of triangles, with its shadow on a plain table. Each picture
//! point keeps the nearest triangle.

use crate::{
    Facet, Mesh, Sticker,
    scene::{Seen, Surroundings},
};
use mechanism::CameraModel;
use nalgebra::{Isometry3, Point3, Vector3};
use std::thread;

/// Samples per pixel along each side.
const FINE: usize = 2;
const LIGHT: Vector3<f32> = Vector3::new(0.30, -0.25, 0.92);
/// Share of the light that reaches the table in the shadow of the arm.
const SHADOW: f32 = 0.80;
/// Half width of the soft edge of the shadow, in pixels.
const SOFT: usize = 5;

/// What the camera sees at one place of the picture.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Hit {
    pub link: usize,
    /// Distance along the camera's view direction.
    pub depth: f32,
}

/// Draws the triangle shape of an arm for one camera.
pub(crate) struct Raster {
    camera: CameraModel,
    size: [usize; 2],
    around: Surroundings,
    stickers: Vec<Sticker>,
    rays: Vec<Vector3<f64>>,
    /// Color and depth of each pixel without the arm.
    empty: Vec<([f32; 3], f32)>,
}

/// A triangle in the picture: places in fine samples, and depths.
struct Flat {
    corners: [[f32; 2]; 3],
    depths: [f32; 3],
}

impl Raster {
    /// `rays` gives the direction of each pixel in the root frame.
    pub fn new(
        camera: &CameraModel,
        size: [usize; 2],
        rays: Vec<Vector3<f64>>,
        around: Surroundings,
        stickers: Vec<Sticker>,
    ) -> Self {
        let mut raster = Self {
            camera: camera.clone(),
            size,
            around,
            stickers,
            rays,
            empty: vec![],
        };
        raster.empty = raster.without_arm(0.0);
        raster
    }

    /// Draws everything except the arm: color and depth of each pixel at a time in seconds.
    fn without_arm(&self, time: f64) -> Vec<([f32; 3], f32)> {
        let pose = self.camera.pose.value;
        let eye = Point3::from(pose.translation.vector);
        let forward = pose * Vector3::z();
        let look = |ray: &Vector3<f64>| {
            let (color, distance): Seen = self.around.look(&eye, ray, time);
            (color, (distance * ray.dot(&forward)) as f32)
        };
        self.rays.iter().map(look).collect()
    }

    /// Returns the picture as bytes of red, green and blue, row by row.
    pub fn draw(&self, mesh: &Mesh, poses: &[Isometry3<f64>], time: f64) -> Vec<u8> {
        let [width, height] = self.size;
        let now = self.around.moves().then(|| self.without_arm(time));
        let empty = now.as_ref().unwrap_or(&self.empty);
        let (shade, (depths, colors)) = thread::scope(|scope| {
            let shade = scope.spawn(|| self.shadow(mesh, poses));
            let arm = self.arm(mesh, poses);
            (shade.join().expect("plain arithmetic"), arm)
        });
        let mut picture = Vec::with_capacity(3 * width * height);
        for y in 0..height {
            for x in 0..width {
                let (behind, farthest) = empty[y * width + x];
                let behind = behind.map(|c| c * shade[y * width + x]);
                let mut sum = [0.0_f32; 3];
                for (down, right) in (0..FINE * FINE).map(|i| (i / FINE, i % FINE)) {
                    let at = (y * FINE + down) * width * FINE + x * FINE + right;
                    let color = if depths[at] < farthest {
                        colors[at]
                    } else {
                        behind
                    };
                    sum = [0, 1, 2].map(|c| sum[c] + color[c]);
                }
                let value = |c: f32| (255.0 * c / (FINE * FINE) as f32).clamp(0.0, 255.0) as u8;
                picture.extend(sum.map(value));
            }
        }
        picture
    }

    /// The link and the depth at each pixel, for tests and displays only.
    pub fn hits(&self, mesh: &Mesh, poses: &[Isometry3<f64>]) -> Vec<Option<Hit>> {
        let [width, height] = self.size;
        let mut nearest: Vec<Option<Hit>> = vec![None; width * height];
        for (link, facets) in mesh.0.iter().enumerate() {
            let to_camera = self.camera.pose.value.inverse() * poses[link];
            for facet in facets {
                let corners = facet.corners.map(|corner| to_camera * corner.cast::<f64>());
                let Some(flat) = self.flatten(corners, 1.0) else {
                    continue;
                };
                fill(&flat, self.size, |at, depth, _| {
                    if nearest[at].is_none_or(|hit| depth < hit.depth) {
                        nearest[at] = Some(Hit { link, depth });
                    }
                });
            }
        }
        // A thing on the desk can hide the arm.
        for (hit, (_, farthest)) in nearest.iter_mut().zip(&self.empty) {
            *hit = hit.filter(|hit| hit.depth < *farthest);
        }
        nearest
    }

    /// Draws the arm alone at `FINE` samples per pixel side: the depth and color of each
    /// sample. The depth is infinite where there is no arm.
    fn arm(&self, mesh: &Mesh, poses: &[Isometry3<f64>]) -> (Vec<f32>, Vec<[f32; 3]>) {
        let size = self.size.map(|side| side * FINE);
        let mut depths = vec![f32::INFINITY; size[0] * size[1]];
        let mut colors = vec![[0.0; 3]; size[0] * size[1]];
        let light = LIGHT.normalize();
        let eye = self.camera.pose.value.translation.vector.cast::<f32>();
        for (link, (facets, pose)) in mesh.0.iter().zip(poses).enumerate() {
            let stickers: Vec<_> = self.stickers.iter().filter(|s| s.link == link).collect();
            let to_camera = self.camera.pose.value.inverse() * pose;
            let turn = pose.rotation.cast::<f32>();
            for facet in facets {
                let corners = facet.corners.map(|corner| to_camera * corner.cast::<f64>());
                let Some(flat) = self.flatten(corners, FINE as f32) else {
                    continue;
                };
                let a = (pose * facet.corners[0].cast::<f64>()).cast::<f32>();
                let normals = facet.normals.map(|normal| turn * normal);
                let toward_eye = (eye - a.coords).normalize();
                let half = (light + toward_eye).normalize();
                fill(&flat, size, |at, depth, shares| {
                    if depth >= depths[at] {
                        return;
                    }
                    let normal: Vector3<f32> = normals.iter().zip(shares).map(|(n, s)| n * s).sum();
                    let normal = normal.normalize();
                    // Both sides of a thin wall are lit from the side that is seen.
                    let side = if normal.dot(&toward_eye) < 0.0 {
                        -1.0
                    } else {
                        1.0
                    };
                    let gloss = (side * half.dot(&normal)).max(0.0).powi(24);
                    let lit = 0.55 + 0.75 * (side * normal.dot(&light)).max(0.0);
                    depths[at] = depth;
                    // The shares are those of the picture, so they need the depths again.
                    let place = printed_place(facet, &flat, shares);
                    let own = turn.inverse() * normal * side;
                    let printed = stickers.iter().find_map(|s| s.color(&place, &own));
                    colors[at] = printed
                        .unwrap_or(facet.color)
                        .map(|channel| channel * lit + 0.10 * gloss);
                });
            }
        }
        (depths, colors)
    }

    /// Share of the light at each pixel of the table.
    fn shadow(&self, mesh: &Mesh, poses: &[Isometry3<f64>]) -> Vec<f32> {
        let [width, height] = self.size;
        let mut dark = vec![0.0_f32; width * height];
        let to_camera = self.camera.pose.value.inverse();
        for (facets, pose) in mesh.0.iter().zip(poses) {
            for facet in facets {
                let corners = facet.corners.map(|corner| {
                    let place = (pose * corner.cast::<f64>()).cast::<f32>();
                    let on_table = place - LIGHT * (place.z.max(0.0) / LIGHT.z);
                    to_camera * Point3::new(on_table.x, on_table.y, 0.0).cast::<f64>()
                });
                if let Some(flat) = self.flatten(corners, 1.0) {
                    fill(&flat, self.size, |at, _, _| dark[at] = 1.0);
                }
            }
        }
        for step in [1, width] {
            dark = soften(&dark, step);
        }
        dark.iter()
            .map(|dark| 1.0 - (1.0 - SHADOW) * dark)
            .collect()
    }

    /// Projects the corners of a triangle (in the camera frame) into the picture. `fine`
    /// scales pixels to samples. `None` when a corner is behind the camera.
    fn flatten(&self, corners: [Point3<f64>; 3], fine: f32) -> Option<Flat> {
        let lens = &self.camera.lens.value;
        let mut places = [[0.0; 2]; 3];
        for (place, corner) in places.iter_mut().zip(&corners) {
            let pixel = lens.project(corner)?;
            *place = [pixel.x as f32 * fine, pixel.y as f32 * fine];
        }
        Some(Flat {
            corners: places,
            depths: corners.map(|corner| corner.z as f32),
        })
    }
}

/// The place on the triangle, in the frame of its link.
fn printed_place(facet: &Facet, flat: &Flat, shares: [f32; 3]) -> Point3<f32> {
    let weights = [0, 1, 2].map(|i| shares[i] / flat.depths[i]);
    let corners = facet.corners.iter().zip(weights);
    let sum: Vector3<f32> = corners.map(|(corner, weight)| corner.coords * weight).sum();
    Point3::from(sum / weights.iter().sum::<f32>())
}

/// Calls `set` for each sample inside the triangle, with its index, its depth and the
/// shares of the three corners.
fn fill(flat: &Flat, [width, height]: [usize; 2], mut set: impl FnMut(usize, f32, [f32; 3])) {
    let [a, b, c] = flat.corners;
    let area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0]);
    if area.abs() < 1e-6 {
        return;
    }
    let range = |axis: usize, side: usize| {
        let low = a[axis].min(b[axis]).min(c[axis]) - 0.5;
        let high = a[axis].max(b[axis]).max(c[axis]) + 0.5;
        (low.max(0.0) as usize)..((high.max(0.0) as usize + 1).min(side))
    };
    let inverse = flat.depths.map(|depth| 1.0 / depth);
    for y in range(1, height) {
        for x in range(0, width) {
            let (px, py) = (x as f32 + 0.5, y as f32 + 0.5);
            let share_b = ((px - a[0]) * (c[1] - a[1]) - (py - a[1]) * (c[0] - a[0])) / area;
            let share_c = ((b[0] - a[0]) * (py - a[1]) - (b[1] - a[1]) * (px - a[0])) / area;
            let share_a = 1.0 - share_b - share_c;
            if share_a >= 0.0 && share_b >= 0.0 && share_c >= 0.0 {
                let shares = share_a * inverse[0] + share_b * inverse[1] + share_c * inverse[2];
                set(y * width + x, 1.0 / shares, [share_a, share_b, share_c]);
            }
        }
    }
}

/// The average of each value and its neighbors `step` apart.
fn soften(values: &[f32], step: usize) -> Vec<f32> {
    let count = (2 * SOFT + 1) as f32;
    let near = |at: usize, offset: usize| {
        let place = (at + offset * step).wrapping_sub(SOFT * step);
        values.get(place).copied().unwrap_or(0.0)
    };
    (0..values.len())
        .map(|at| (0..=2 * SOFT).map(|offset| near(at, offset)).sum::<f32>() / count)
        .collect()
}
