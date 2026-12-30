//! Draws the arm and its table by casting one ray per pixel.

use crate::{ArmDesign, Bar, Surface};
use mechanism::{CameraModel, Lens};
use nalgebra::{Isometry3, Point3, UnitQuaternion, Vector3};

/// Rays per pixel along each side. More than one gives smooth edges.
const FINE: usize = 2;

/// Draws an arm as rounded bars for one camera.
pub struct Renderer {
    camera: CameraModel,
    size: [usize; 2],
    eye: Point3<f64>,
    /// One unit direction per ray, in the root frame, `FINE` rays per pixel side.
    rays: Vec<Vector3<f64>>,
    /// Still things around the arm.
    clutter: Vec<Capsule>,
    /// Picture without the arm, which never changes.
    empty: Vec<u8>,
}

/// A capsule placed in the root frame, with its place in the arm for coloring.
struct Capsule {
    start: Point3<f64>,
    along: Vector3<f64>,
    length: f64,
    radius: f64,
    to_link: Isometry3<f64>,
    link: usize,
    surface: Surface,
}

impl Capsule {
    /// Returns the distance along the ray to the capsule, or `None` for a miss.
    fn hit(&self, eye: &Point3<f64>, ray: &Vector3<f64>) -> Option<f64> {
        hit_capsule(
            eye,
            ray,
            &self.start,
            &(self.along * self.length),
            self.radius,
        )
    }
}

const LIGHT: Vector3<f64> = Vector3::new(0.35, -0.45, 0.82);

impl Renderer {
    /// Prepares the rays of the camera and the picture without the arm.
    pub fn new(camera: &CameraModel, size: [u32; 2], clutter: &[Bar]) -> Self {
        let pose = camera.pose.value;
        let size = size.map(|side| side as usize);
        let fine = |index: usize| (index as f64 + 0.5) / FINE as f64;
        let rays = (0..size[1] * FINE)
            .flat_map(|row| (0..size[0] * FINE).map(move |column| [fine(column), fine(row)]))
            .map(|pixel| (pose * ray_of_pixel(&camera.lens.value, pixel)).normalize())
            .collect();
        let mut renderer = Self {
            camera: camera.clone(),
            size,
            eye: pose.translation.vector.into(),
            rays,
            clutter: clutter.iter().enumerate().map(still_thing).collect(),
            empty: vec![],
        };
        let everywhere = (0..size[1]).flat_map(|row| (0..size[0]).map(move |column| [column, row]));
        renderer.empty = everywhere
            .flat_map(|pixel| renderer.color(pixel, &[]))
            .collect();
        renderer
    }

    /// Returns the picture of the arm at these link poses, as bytes of red, green and blue.
    pub fn draw(&self, design: &ArmDesign, poses: &[Isometry3<f64>]) -> Vec<u8> {
        let capsules: Vec<Capsule> = design
            .mechanism
            .links
            .iter()
            .enumerate()
            .flat_map(|(link, body)| {
                let pose = poses[link];
                body.shape.iter().map(move |(start, end, radius)| Capsule {
                    start: pose * start,
                    along: pose * (end - start).normalize(),
                    length: (end - start).norm(),
                    radius: *radius,
                    to_link: pose.inverse(),
                    link,
                    surface: design.surface,
                })
            })
            .collect();
        let areas: Vec<_> = capsules.iter().map(|capsule| self.area(capsule)).collect();
        let mut picture = self.empty.clone();
        for row in 0..self.size[1] {
            let in_row = |area: &[[usize; 2]; 2]| (area[1][0]..area[1][1]).contains(&row);
            let columns = areas.iter().filter(|area| in_row(area)).map(|area| area[0]);
            let Some([from, to]) = columns.reduce(|a, b| [a[0].min(b[0]), a[1].max(b[1])]) else {
                continue;
            };
            for column in from..to {
                let start = 3 * (row * self.size[0] + column);
                picture[start..start + 3].copy_from_slice(&self.color([column, row], &capsules));
            }
        }
        picture
    }

    /// Columns and rows that a capsule can cover, as ranges.
    fn area(&self, capsule: &Capsule) -> [[usize; 2]; 2] {
        let mut low = [f64::INFINITY; 2];
        let mut high = [f64::NEG_INFINITY; 2];
        for end in [0.0, capsule.length] {
            let middle = capsule.start + capsule.along * end;
            for corner in 0..8 {
                let side = |bit: usize| if corner >> bit & 1 == 1 { 1.0 } else { -1.0 };
                let offset = Vector3::new(side(0), side(1), side(2)) * capsule.radius;
                let Some(pixel) = self.camera.project(&(middle + offset)) else {
                    return self.size.map(|side| [0, side]);
                };
                for axis in 0..2 {
                    low[axis] = low[axis].min(pixel[axis]);
                    high[axis] = high[axis].max(pixel[axis]);
                }
            }
        }
        [0, 1].map(|axis| {
            let limit = self.size[axis] as f64;
            [
                (low[axis] - 2.0).clamp(0.0, limit) as usize,
                (high[axis] + 2.0).clamp(0.0, limit) as usize,
            ]
        })
    }

    /// Returns the color of one pixel: the average of its rays.
    fn color(&self, [column, row]: [usize; 2], capsules: &[Capsule]) -> [u8; 3] {
        let mut sum = [0.0; 3];
        for (down, right) in (0..FINE * FINE).map(|index| (index / FINE, index % FINE)) {
            let line = (row * FINE + down) * self.size[0] * FINE;
            let shade = self.shade(&self.rays[line + column * FINE + right], capsules);
            sum = [0, 1, 2].map(|channel| sum[channel] + shade[channel]);
        }
        sum.map(|total| (total / (FINE * FINE) as f64 * 255.0).clamp(0.0, 255.0) as u8)
    }

    /// Returns the color (0 to 1) that one ray sees.
    fn shade(&self, ray: &Vector3<f64>, capsules: &[Capsule]) -> [f64; 3] {
        let nearest = capsules
            .iter()
            .chain(&self.clutter)
            .filter_map(|capsule| Some((capsule.hit(&self.eye, ray)?, capsule)))
            .min_by(|a, b| a.0.total_cmp(&b.0));
        let (color, normal) = match nearest {
            Some((distance, capsule)) => {
                let point = self.eye + ray * distance;
                let along = (point - capsule.start).dot(&capsule.along);
                let middle = capsule.start + capsule.along * along.clamp(0.0, capsule.length);
                let local = capsule.to_link * point;
                (link_color(capsule, &local), (point - middle).normalize())
            }
            None if ray.z < -1e-6 => {
                let point = self.eye + ray * (-self.eye.z / ray.z);
                (table_color(&point), Vector3::z())
            }
            None => return [0.77, 0.78, 0.80],
        };
        let light = 0.35 + 0.65 * normal.dot(&LIGHT.normalize()).max(0.0);
        color.map(|channel| channel * light)
    }
}

/// Turns one clutter bar into a capsule. Its number in the list is used as the link
/// number, so that each thing gets a color of its own.
fn still_thing((index, (start, end, radius)): (usize, &Bar)) -> Capsule {
    let along = (end - start).normalize();
    let turn = UnitQuaternion::rotation_between(&Vector3::z(), &along);
    let pose = Isometry3::from_parts(start.coords.into(), turn.unwrap_or_default());
    Capsule {
        start: *start,
        along,
        length: (end - start).norm(),
        radius: *radius,
        to_link: pose.inverse(),
        link: index,
        surface: Surface::Detailed,
    }
}

/// The direction through the middle of each pixel, in the root frame.
pub(crate) fn pixel_rays(camera: &CameraModel, [width, height]: [usize; 2]) -> Vec<Vector3<f64>> {
    let pixels =
        (0..height).flat_map(|y| (0..width).map(move |x| [x as f64 + 0.5, y as f64 + 0.5]));
    let turn = camera.pose.value;
    pixels
        .map(|pixel| (turn * ray_of_pixel(&camera.lens.value, pixel)).normalize())
        .collect()
}

/// Undoes the radial distortion of a pixel by repeated correction.
fn ray_of_pixel(lens: &Lens, pixel: [f64; 2]) -> Vector3<f64> {
    let seen = [0, 1].map(|i| (pixel[i] - lens.center[i]) / lens.focal);
    let mut ideal = seen;
    for _ in 0..12 {
        let squared = ideal[0] * ideal[0] + ideal[1] * ideal[1];
        let stretch = 1.0 + squared * (lens.radial[0] + squared * lens.radial[1]);
        ideal = seen.map(|value| value / stretch);
    }
    Vector3::new(ideal[0], ideal[1], 1.0)
}

/// Distance along a unit ray to the first hit on a rounded bar, or `None` for a miss.
pub(crate) fn hit_capsule(
    eye: &Point3<f64>,
    ray: &Vector3<f64>,
    start: &Point3<f64>,
    bar: &Vector3<f64>,
    radius: f64,
) -> Option<f64> {
    let (length, direction) = (bar.norm(), bar.normalize());
    let from_start = eye - start;
    let ray_along = ray.dot(&direction);
    let eye_along = from_start.dot(&direction);
    let across = ray - direction * ray_along;
    let offset = from_start - direction * eye_along;
    let (a, b) = (across.norm_squared(), across.dot(&offset));
    let c = offset.norm_squared() - radius * radius;
    let side = nearest_root(a, b, c)
        .filter(|distance| (0.0..=length).contains(&(eye_along + distance * ray_along)));
    let ends = [0.0, length].into_iter().filter_map(|along| {
        let offset = from_start - direction * along;
        let c = offset.norm_squared() - radius * radius;
        nearest_root(1.0, ray.dot(&offset), c)
    });
    ends.chain(side).min_by(f64::total_cmp)
}

/// Smaller positive root of `a t^2 + 2 b t + c = 0`.
fn nearest_root(a: f64, b: f64, c: f64) -> Option<f64> {
    let inside = b * b - a * c;
    if a < 1e-12 || inside < 0.0 {
        return None;
    }
    Some((-b - inside.sqrt()) / a).filter(|distance| *distance > 0.0)
}

/// Returns the color of a place on a link, given in the link frame, with the marks of
/// its surface kind.
fn link_color(capsule: &Capsule, point: &Point3<f64>) -> [f64; 3] {
    const PLASTIC: [[f64; 3]; 4] = [
        [0.30, 0.33, 0.38],
        [0.93, 0.90, 0.84],
        [0.95, 0.62, 0.25],
        [0.86, 0.88, 0.90],
    ];
    let link = capsule.link;
    let cell = point.coords.map(|value| (value / 0.006).floor() as i64);
    let mark = hash([cell.x, cell.y, cell.z, link as i64]);
    let on_sticker = (point.z - capsule.length / 2.0).abs() < 0.018;
    let shade = match capsule.surface {
        Surface::Detailed if mark < 0.14 => 0.35,
        Surface::Detailed => 0.92 + 0.08 * mark,
        Surface::Stickered if on_sticker => return [if mark < 0.5 { 0.05 } else { 0.95 }; 3],
        Surface::Bare | Surface::Stickered => 1.0,
    };
    PLASTIC[link % PLASTIC.len()].map(|channel| channel * shade)
}

/// Returns the color of the table at a place, with its grain and grid lines.
fn table_color(point: &Point3<f64>) -> [f64; 3] {
    let cell = point.coords.map(|value| (value / 0.02).floor() as i64);
    let grain = 0.9 + 0.1 * hash([cell.x, cell.y, 0, 99]);
    let line = (point.x / 0.1).rem_euclid(1.0) < 0.02 || (point.y / 0.1).rem_euclid(1.0) < 0.02;
    [0.55, 0.50, 0.45].map(|channel| channel * if line { 0.75 } else { grain })
}

/// A repeatable value from 0 to 1 for each cell.
fn hash(cell: [i64; 4]) -> f64 {
    let mixed = cell.iter().fold(0x9E37_79B9_7F4A_7C15_u64, |state, value| {
        let state = (state ^ *value as u64).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        state ^ (state >> 29)
    });
    (mixed >> 11) as f64 / (1_u64 << 53) as f64
}
