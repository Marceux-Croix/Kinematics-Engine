//! Removes every cube that enough pictures see through.

use crate::{
    behind::Reach,
    grid::Grid,
    look::Look,
    outline::Sight,
    parallel, region,
    solid::{Cube, Solid},
    standing,
    trust::Trust,
    views::different,
};
use mechanism::{GraphError, Mechanism, link_poses};
use nalgebra::{Isometry3, Point3};
use std::sync::Mutex;

/// Pictures that are unpacked at the same time. This limits the memory.
const AT_ONCE: usize = 16;
/// Cubes that one thread counts at a time.
const BLOCK: usize = 8192;

/// All looks at the machine, ready to carve its parts.
pub(crate) struct Looks<'a> {
    mechanism: &'a Mechanism,
    sights: &'a [Sight],
    /// The pose of each part in each picture.
    poses: Vec<Vec<Isometry3<f64>>>,
    /// How deep the free pixels of each camera look, for each tile.
    deepest: Vec<Vec<f32>>,
}

/// A part to carve.
struct Part {
    link: usize,
    grid: Grid,
    inside: Vec<bool>,
    points: Vec<Point3<f64>>,
    /// Whether each picture counts for this part.
    counts: Vec<bool>,
}

/// Some cubes of a part, with how many pictures see through each and how many tell anything.
struct Block {
    part: usize,
    cubes: Vec<usize>,
    votes: Vec<[u16; 2]>,
}

impl<'a> Looks<'a> {
    pub fn new(mechanism: &'a Mechanism, sights: &'a [Sight]) -> Result<Self, GraphError> {
        let poses = sights
            .iter()
            .map(|sight| link_poses(mechanism, &sight.positions));
        let poses = poses.collect::<Result<_, _>>()?;
        let mut deepest = vec![vec![]; mechanism.cameras.len()];
        for sight in sights {
            let reach = Reach {
                mechanism,
                camera: &mechanism.cameras[sight.camera],
                shrink: sight.shrink,
                size: [sight.mask.width, sight.mask.height],
            };
            let deepest = &mut deepest[sight.camera];
            deepest.resize(reach.tiles().iter().product(), 0.0);
            reach.deepen(deepest, &sight.mask, &sight.positions);
        }
        Ok(Self {
            mechanism,
            sights,
            poses,
            deepest,
        })
    }

    /// The solid of each part in `links`. `None` for a part with too few points.
    pub fn carve(&self, links: &[usize], size: f64) -> Vec<Option<Solid>> {
        let own = |&link: &usize| region::kept_points(self.mechanism, link);
        let all: Vec<usize> = (0..self.mechanism.links.len()).collect();
        let mut points: Vec<_> = all.iter().map(own).collect();
        standing::confirmed(self.mechanism, self.sights, &self.poses, &mut points);
        let made = parallel::each(links, |&link| self.part(link, &points[link], size));
        let has_solid: Vec<bool> = made.iter().map(Option::is_some).collect();
        let parts: Vec<Part> = made.into_iter().flatten().collect();
        let trusts = self.trusts(&parts);
        let blocks: Vec<Mutex<Block>> = parts.iter().enumerate().flat_map(blocks).collect();
        self.each_look(&|index, look| (index, look), &mut |looks| {
            parallel::each(&blocks, |block| {
                let block = &mut *block.lock().expect("no panic while locked");
                let part = &parts[block.part];
                let margin = trusts[block.part].margin;
                for (index, look) in looks.iter().filter(|(index, _)| part.counts[*index]) {
                    let look = look.at_part(&self.poses[*index][part.link]);
                    for (&cube, votes) in block.cubes.iter().zip(&mut block.votes) {
                        let middle = part.grid.middle(cube);
                        if let Some(clear) = look.clearance(&middle, 0.5 * part.grid.step) {
                            votes[0] += u16::from(clear > margin);
                            votes[1] += 1;
                        }
                    }
                }
            });
        });
        let mut solids: Vec<Solid> = parts
            .into_iter()
            .map(|part| Solid {
                cubes: vec![Cube::Outside; part.grid.len()],
                grid: part.grid,
            })
            .collect();
        for block in blocks {
            let block = block.into_inner().expect("no panic while locked");
            for (cube, [free, all]) in block.cubes.into_iter().zip(block.votes) {
                let carved = trusts[block.part].carves(free, all);
                solids[block.part].cubes[cube] = if carved { Cube::Carved } else { Cube::Kept };
            }
        }
        let mut solids = solids.into_iter().map(Solid::cleaned);
        has_solid
            .iter()
            .map(|has| has.then(|| solids.next()).flatten())
            .collect()
    }

    fn part(&self, link: usize, points: &[Point3<f64>], size: f64) -> Option<Part> {
        let (grid, inside) = region::region(self.mechanism, link, points, size)?;
        let mut counts = vec![false; self.sights.len()];
        for (number, camera) in self.mechanism.cameras.iter().enumerate() {
            let own = |index: &usize| self.sights[*index].camera == number;
            let own: Vec<usize> = (0..self.sights.len()).filter(own).collect();
            let to_camera = camera.pose.value.inverse();
            let poses: Vec<_> = own
                .iter()
                .map(|&at| to_camera * self.poses[at][link])
                .collect();
            for chosen in different(&poses, size) {
                counts[own[chosen]] = true;
            }
        }
        Some(Part {
            link,
            grid,
            inside,
            points: points.to_vec(),
            counts,
        })
    }

    /// Learns from the points of each part how far the pictures can be trusted.
    fn trusts(&self, parts: &[Part]) -> Vec<Trust> {
        let points = parts.iter().map(|part| vec![vec![]; part.points.len()]);
        let mut clearances: Vec<Vec<Vec<f64>>> = points.collect();
        let read = |index: usize, look: Look| -> Vec<Vec<Option<f64>>> {
            let own = |part: &Part| {
                let look = look.at_part(&self.poses[index][part.link]);
                let points = part.points.iter().filter(|_| part.counts[index]);
                points.map(|point| look.clearance(point, 0.0)).collect()
            };
            parts.iter().map(own).collect()
        };
        self.each_look(&read, &mut |looks| {
            for look in looks {
                for (part, points) in clearances.iter_mut().zip(look) {
                    for (all, clear) in part.iter_mut().zip(points) {
                        all.extend(clear);
                    }
                }
            }
        });
        clearances.iter().map(|part| Trust::learn(part)).collect()
    }

    /// Unpacks a few pictures at a time, runs `read` on each and gives the results to `take`.
    fn each_look<'b, R: Send>(
        &'b self,
        read: &(impl Fn(usize, Look<'b>) -> R + Sync),
        take: &mut dyn FnMut(Vec<R>),
    ) {
        let all: Vec<usize> = (0..self.sights.len()).collect();
        for some in all.chunks(AT_ONCE) {
            take(parallel::each(some, |&index| {
                let sight = &self.sights[index];
                let camera = &self.mechanism.cameras[sight.camera];
                read(index, Look::new(sight, camera, &self.deepest[sight.camera]))
            }));
        }
    }
}

/// Splits the cubes of a part among the threads.
fn blocks((part, own): (usize, &Part)) -> Vec<Mutex<Block>> {
    let cubes: Vec<usize> = (0..own.inside.len()).filter(|&at| own.inside[at]).collect();
    let block = |cubes: &[usize]| {
        Mutex::new(Block {
            part,
            cubes: cubes.to_vec(),
            votes: vec![[0; 2]; cubes.len()],
        })
    };
    cubes.chunks(BLOCK).map(block).collect()
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mask::{Mark, Mask};
    use mechanism::{Learned, Link};
    use nalgebra::Vector3;
    use sim::{desktop_arm, webcam};

    const SIZE: [usize; 2] = [640, 360];

    /// Places all over a bar of length 1 and width 0.2 along the x axis.
    fn bar() -> Vec<Point3<f64>> {
        let place = |at: usize| {
            let [x, y, z] = [at % 101, at / 101 % 11, at / 1111].map(|side| side as f64);
            Point3::new(0.01 * x, 0.02 * y - 0.1, 0.02 * z - 0.1)
        };
        (0..101 * 11 * 11).map(place).collect()
    }

    /// A machine whose only moving part is the bar, which turns about the z axis.
    fn machine() -> Mechanism {
        let mut joint = desktop_arm().mechanism.joints[0].clone();
        joint.origin.value = Isometry3::identity();
        joint.axis.value = Vector3::z();
        let corners = bar()
            .into_iter()
            .filter(|p| p.y.abs() > 0.099 && p.z.abs() > 0.099);
        let part = |name: &str| Link {
            name: name.into(),
            points: vec![],
            shape: vec![],
            body: None,
            weight: None,
        };
        let bar = Link {
            points: corners.map(|p| Learned::estimated(p, 0.0)).collect(),
            shape: vec![(Point3::origin(), Point3::new(1.0, 0.0, 0.0), 0.1)],
            ..part("bar")
        };
        let eye = Point3::new(3.0, 0.0, 1.5);
        let size = SIZE.map(|side| side as u32);
        Mechanism {
            links: vec![part("base"), bar],
            joints: vec![joint],
            cameras: vec![webcam("test", eye, Point3::origin(), 60.0, size)],
            ..Default::default()
        }
    }

    /// One look for each angle. Pixels away from the bar get the mark `elsewhere`.
    fn sights(machine: &Mechanism, elsewhere: Mark) -> Vec<Sight> {
        let sight = |turn: usize| {
            let positions = vec![turn as f64 * 0.1];
            let pose = link_poses(machine, &positions).unwrap()[1];
            let mut marks = vec![elsewhere; SIZE[0] * SIZE[1]];
            for place in bar() {
                let pixel = machine.cameras[0].project(&(pose * place)).unwrap();
                let [x, y] = [pixel.x as usize, pixel.y as usize];
                for row in y - 2..=y + 2 {
                    marks[row * SIZE[0] + x - 2..=row * SIZE[0] + x + 2].fill(Mark::Machine);
                }
            }
            Sight {
                camera: 0,
                positions,
                mask: Mask::new(SIZE[0], &marks),
                shrink: 1,
            }
        };
        (0..63).map(sight).collect()
    }

    fn carved(elsewhere: Mark) -> Solid {
        let machine = machine();
        let sights = sights(&machine, elsewhere);
        let looks = Looks::new(&machine, &sights).unwrap();
        looks.carve(&[1], 1.0).remove(0).unwrap()
    }

    #[test]
    fn the_bar_stays_and_the_space_past_its_edges_goes() {
        let solid = carved(Mark::Free);
        let at = |place: Point3<f64>| {
            let cell = (place - solid.grid.first) / solid.grid.step;
            let [x, y, z] = [0, 1, 2].map(|axis| cell[axis].round() as usize);
            solid.cubes[(z * solid.grid.size[1] + y) * solid.grid.size[0] + x]
        };
        assert!(bar().into_iter().all(|place| at(place) == Cube::Kept));
        // The camera looks down, so it sees past the upper edges from many sides.
        for side in [-0.135, 0.135] {
            assert_eq!(at(Point3::new(0.6, side, 0.135)), Cube::Carved);
        }
    }

    #[test]
    fn a_point_that_the_pictures_contradict_does_not_start_the_part() {
        let mut machine = machine();
        // The pictures come from the true bar. One followed point is beside it, in free space.
        let sights = sights(&machine, Mark::Free);
        let beside = Point3::new(0.5, 0.45, 0.0);
        machine.links[1]
            .points
            .push(Learned::estimated(beside, 0.0));
        let looks = Looks::new(&machine, &sights).unwrap();
        let solid = looks.carve(&[1], 1.0).remove(0).unwrap();
        let top = solid.grid.first.y + solid.grid.step * solid.grid.size[1] as f64;
        assert!(top < 0.3, "{top}");
    }

    #[test]
    fn a_part_with_many_contradicted_points_gets_no_shape() {
        let mut machine = machine();
        let sights = sights(&machine, Mark::Free);
        let count = machine.links[1].points.len();
        for at in 0..count / 5 {
            let beside = Point3::new(0.5 + 1e-4 * at as f64, 0.45, 0.0);
            machine.links[1]
                .points
                .push(Learned::estimated(beside, 0.0));
        }
        let looks = Looks::new(&machine, &sights).unwrap();
        assert!(looks.carve(&[1], 1.0).remove(0).is_none());
    }

    #[test]
    fn unknown_pixels_carve_nothing() {
        let solid = carved(Mark::Unknown);
        assert!(solid.cubes.iter().all(|&cube| cube != Cube::Carved));
    }
}
