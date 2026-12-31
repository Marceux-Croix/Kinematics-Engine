//! Keeps the pictures of a learning run and finds the solid shape of each part from them.

use crate::limits::joints;
use body::{Album, attach, bodies, outlines};
use learner::Rest;
use mechanism::Mechanism;
use std::{collections::BTreeMap, sync::Arc};

/// The pictures of each view, with the motor positions they show. Copies share the pictures.
#[derive(Clone, Default)]
pub struct Albums(BTreeMap<usize, Arc<Album>>);

impl Albums {
    /// Takes the news of a learning run.
    pub fn hear(&mut self, news: Rest) {
        match news {
            Rest::Seen {
                view,
                motors,
                picture,
            } => self.album(view).add(picture, motors),
            Rest::Moved { view, pictures } | Rest::Dropped { view, pictures } => {
                self.album(view).drop_newest(pictures);
            }
            Rest::Counted { shift } => {
                for album in self.0.values_mut() {
                    let shifted = |motors: &[f64]| {
                        let pairs = motors.iter().zip(shift);
                        pairs.map(|(at, by)| at + by).collect()
                    };
                    *album = Arc::new(album.with_positions(shifted));
                }
            }
        }
    }

    fn album(&mut self, view: usize) -> &mut Album {
        let new = || Arc::new(Album::new(view));
        Arc::make_mut(self.0.entry(view).or_insert_with(new))
    }

    /// Whether the pictures of the first run are here. After a restart they are not, and the few
    /// pictures of a second look are not enough for a shape.
    pub fn are_whole(&self) -> bool {
        self.0.contains_key(&0)
    }

    /// Finds the shape of each part and puts it into the model. `model` has one camera for each
    /// view. A view whose place is not known does not count. Without pictures nothing changes.
    /// This takes some seconds for each hundred pictures.
    pub fn give_shapes(&self, model: &mut Mechanism) {
        let is_placed = |view: usize| {
            let camera = model.cameras.get(view);
            camera.is_some_and(|camera| camera.pose.is_known() && camera.lens.is_known())
        };
        let sights: Vec<_> = self
            .0
            .iter()
            .filter(|(view, _)| is_placed(**view))
            .flat_map(|(_, album)| {
                let album = album.with_positions(|motors| joints(model, motors));
                outlines(model, &album)
            })
            .collect();
        if sights.is_empty() {
            return;
        }
        // A model that is not a valid graph never gets here, and it could have no shapes.
        if let Ok(found) = bodies(model, &sights) {
            attach(model, found);
        }
    }
}

impl std::fmt::Debug for Albums {
    fn fmt(&self, out: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        let counts = self.0.iter().map(|(view, album)| (view, album.len()));
        out.debug_map().entries(counts).finish()
    }
}

/// Recordings are compared by what was measured. The pictures are only a help to draw the parts.
impl PartialEq for Albums {
    fn eq(&self, _: &Self) -> bool {
        true
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use device::{Camera, MotorBus, MotorId};
    use mechanism::Learned;
    use sim::{Clock, SimCamera, SimMotorBus, SimWorld};
    use vision::{Gray, average};

    /// An arm with the true shape of a real one, and pictures of it in many positions.
    fn filmed() -> (Mechanism, Albums) {
        let design = sim::so101();
        let mut model = design.mechanism.clone();
        // As after learning, each part has some points that were followed on it.
        for link in &mut model.links {
            let (start, end, _) = link.shape[0];
            let along = |at: i32| start + (end - start) * (0.1 * f64::from(at));
            link.points = (0..10)
                .map(|at| Learned::verified(along(at), 0.0))
                .collect();
        }
        let world = SimWorld::new(design, Clock::manual());
        let size = [640, 360];
        let eye = [0.7, -0.6, 0.5].into();
        let camera = sim::webcam("front", eye, [0.0, 0.0, 0.15].into(), 50.0, size);
        model.cameras = vec![camera.clone()];
        let mut film = SimCamera::new(world.clone(), camera, size);
        let mut bus = SimMotorBus::new(world.clone());
        let motors: Vec<MotorId> = bus.scan().unwrap().into_iter().map(|m| m.id).collect();
        let mut albums = Albums::default();
        for look in 0..40 {
            for (index, motor) in motors.iter().enumerate() {
                let turn = 0.8 * ((look * (index + 2)) as f64 * 0.7).sin();
                bus.set_goal(motor, turn).unwrap();
            }
            world.clock().wait(std::time::Duration::from_secs(3));
            let read = |id: &MotorId| bus.read(id).unwrap().position.unwrap();
            let motors: Vec<f64> = motors.iter().map(read).collect();
            let picture = average(&[film.capture().unwrap()]);
            albums.hear(Rest::Seen {
                view: 0,
                motors: &motors,
                picture: &picture,
            });
        }
        (model, albums)
    }

    #[test]
    fn parts_get_shapes_from_the_pictures() {
        let (mut model, albums) = filmed();
        albums.give_shapes(&mut model);
        let with = model.links.iter().filter(|link| link.body.is_some());
        assert!(with.count() >= 4);
        assert!(model.links[0].body.is_none());
        model.validate().unwrap();
    }

    #[test]
    fn a_camera_without_a_place_gives_no_shape() {
        let (mut model, albums) = filmed();
        model.cameras[0].pose.status = mechanism::Status::Unknown;
        albums.give_shapes(&mut model);
        assert!(model.links.iter().all(|link| link.body.is_none()));
    }

    #[test]
    fn pictures_from_a_moved_camera_go() {
        let picture = Gray {
            width: 2,
            height: 2,
            values: vec![1.0; 4],
        };
        let mut albums = Albums::default();
        for at in 0..5 {
            albums.hear(Rest::Seen {
                view: 1,
                motors: &[f64::from(at)],
                picture: &picture,
            });
        }
        let before = albums.clone();
        albums.hear(Rest::Moved {
            view: 1,
            pictures: 2,
        });
        assert_eq!(format!("{albums:?} {before:?}"), "{1: 3} {1: 5}");
    }
}
