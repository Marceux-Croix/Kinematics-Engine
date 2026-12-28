//! A simulated webcam behind the camera interface.

use crate::{SimWorld, WebcamFaults, render::Renderer};
use device::{Camera, CameraInfo, DeviceError, Frame};
use mechanism::{CameraModel, Learned, Lens};
use nalgebra::{Isometry3, Point3, Rotation3, Vector3};
use std::sync::{Arc, Mutex};

pub struct SimCamera {
    world: SimWorld,
    model: CameraModel,
    renderer: Renderer,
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

impl SimCamera {
    pub fn new(world: SimWorld, model: CameraModel, size: [u32; 2]) -> Self {
        let renderer = Renderer::new(&model, size);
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
            self.renderer = Renderer::new(&self.model, self.size);
        }
        let poses = self.world.truth().link_poses;
        let mut frame = Frame {
            width: self.size[0],
            height: self.size[1],
            time: self.world.clock().now(),
            rgb: self.renderer.draw(self.world.design(), &poses),
        };
        if let Some(faults) = &mut self.faults {
            faults.spoil(&mut frame);
        }
        Ok(frame)
    }
}
