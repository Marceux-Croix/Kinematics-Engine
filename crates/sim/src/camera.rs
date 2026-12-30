//! A simulated webcam behind the camera interface.

use crate::{
    Hit, SimWorld, WebcamFaults,
    raster::Raster,
    render::{Renderer, pixel_rays},
    scene::Surroundings,
};
use device::{Camera, CameraInfo, DeviceError, Frame};
use mechanism::{CameraModel, Learned, Lens};
use nalgebra::{Isometry3, Point3, Rotation3, Vector3};
use std::sync::{Arc, Mutex};

/// Rounded bars or the true shape, as the arm has it.
enum Drawing {
    Bars(Renderer),
    Shape(Raster),
}

impl Drawing {
    /// Chooses how to draw the world for one camera: its true shape when the design has a
    /// mesh (triangles), else rounded bars.
    fn new(world: &SimWorld, model: &CameraModel, size: [u32; 2]) -> Self {
        match &world.design().mesh {
            Some(mesh) => {
                let size = size.map(|side| side as usize);
                let reach = world.design().reach();
                let around = Surroundings::new(world.design().scene, reach, mesh.color());
                let stickers = world.design().stickers.clone();
                let rays = pixel_rays(model, size);
                Self::Shape(Raster::new(model, size, rays, around, stickers))
            }
            None => Self::Bars(Renderer::new(model, size, &world.design().clutter)),
        }
    }
}

/// A simulated webcam that takes pictures of a simulated world.
pub struct SimCamera {
    world: SimWorld,
    model: CameraModel,
    renderer: Drawing,
    size: [u32; 2],
    faults: Option<WebcamFaults>,
    bump: Bump,
}

/// Knocks a simulated camera out of its place.
#[derive(Clone, Default)]
pub struct Bump(Arc<Mutex<Option<Isometry3<f64>>>>);

impl Bump {
    /// Moves the camera, as seen from the camera itself, before its next picture.
    pub fn by(&self, change: Isometry3<f64>) {
        *self.0.lock().expect("no panic while locked") = Some(change);
    }
}

/// A webcam at `eye` that looks at `target`, with a horizontal view angle.
pub fn webcam(
    name: &str,
    eye: Point3<f64>,
    target: Point3<f64>,
    view_degrees: f64,
    size: [u32; 2],
) -> CameraModel {
    let forward = (target - eye).normalize();
    let right = forward.cross(&Vector3::z()).normalize();
    let down = forward.cross(&right);
    let rotation = Rotation3::from_basis_unchecked(&[right, down, forward]);
    let [width, height] = size.map(f64::from);
    let lens = Lens {
        focal: width / 2.0 / (view_degrees.to_radians() / 2.0).tan(),
        center: [width / 2.0, height / 2.0],
        radial: [-0.08, 0.02],
    };
    CameraModel {
        name: name.into(),
        lens: Learned::verified(lens, 0.0),
        pose: Learned::verified(Isometry3::from_parts(eye.into(), rotation.into()), 0.0),
    }
}

/// A webcam that looks at the middle of the arm from a place around it: direction and
/// height in degrees, and distance in lengths of the arm.
pub fn webcam_around(
    world: &SimWorld,
    [direction, height, distance]: [f64; 3],
    view_degrees: f64,
    size: [u32; 2],
) -> CameraModel {
    let poses = world.truth().link_poses;
    let sum: Vector3<f64> = poses.iter().map(|pose| pose.translation.vector).sum();
    let middle = match world.design().whole_bounds() {
        Some([low, high]) => nalgebra::center(&low, &high),
        None => Point3::from(sum / poses.len() as f64),
    };
    let (direction, height) = (direction.to_radians(), height.to_radians());
    let level = Vector3::new(direction.cos(), direction.sin(), 0.0);
    let away = level * height.cos() + Vector3::z() * height.sin();
    let eye = middle + away * (distance * world.design().reach());
    webcam("webcam", eye, middle, view_degrees, size)
}

impl SimCamera {
    /// Makes a camera with a clean picture. `size` is width and height in pixels.
    pub fn new(world: SimWorld, model: CameraModel, size: [u32; 2]) -> Self {
        let renderer = Drawing::new(&world, &model, size);
        Self {
            world,
            model,
            renderer,
            size,
            faults: None,
            bump: Bump::default(),
        }
    }

    /// Makes the pictures as bad as those of a cheap webcam.
    pub fn with_faults(self, faults: WebcamFaults) -> Self {
        Self {
            faults: Some(faults),
            ..self
        }
    }

    /// A handle that can knock this camera later.
    pub fn bump(&self) -> Bump {
        self.bump.clone()
    }

    /// What is really at each pixel, for tests and displays only. `None` when the arm
    /// is drawn as bars.
    pub fn true_hits(&self) -> Option<Vec<Option<Hit>>> {
        let poses = self.world.truth().link_poses;
        match (&self.renderer, &self.world.design().mesh) {
            (Drawing::Shape(raster), Some(mesh)) => Some(raster.hits(mesh, &poses)),
            _ => None,
        }
    }

    /// The true lens and pose, for tests and displays only.
    pub fn true_model(&self) -> &CameraModel {
        &self.model
    }
}

impl Camera for SimCamera {
    fn info(&self) -> CameraInfo {
        CameraInfo {
            name: self.model.name.clone(),
            width: self.size[0],
            height: self.size[1],
        }
    }

    fn capture(&mut self) -> Result<Frame, DeviceError> {
        let bump = self.bump.0.lock().expect("no panic while locked").take();
        if let Some(change) = bump {
            self.model.pose.value *= change;
            self.renderer = Drawing::new(&self.world, &self.model, self.size);
        }
        let poses = self.world.truth().link_poses;
        let mut frame = Frame {
            width: self.size[0],
            height: self.size[1],
            time: self.world.clock().now(),
            rgb: match (&self.renderer, &self.world.design().mesh) {
                (Drawing::Shape(raster), Some(mesh)) => {
                    raster.draw(mesh, &poses, self.world.clock().now().as_secs_f64())
                }
                (Drawing::Bars(renderer), _) => renderer.draw(self.world.design(), &poses),
                (Drawing::Shape(_), None) => unreachable!("only an arm with a mesh has a raster"),
            },
        };
        if let Some(faults) = &mut self.faults {
            faults.spoil(&mut frame);
        }
        Ok(frame)
    }
}
