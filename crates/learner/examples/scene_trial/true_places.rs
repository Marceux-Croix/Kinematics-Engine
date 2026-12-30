//! Finds which true part each learned part is, and how large and where it is in the learned model.

use super::{
    common::placed,
    truth::{judge::align, saved::Saved},
};
use estimator::{Fit, Observations};
use mechanism::{CameraModel, JointId, Lens, Mechanism, link_poses};
use nalgebra::{Isometry3, Point2, Point3};
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::{SimCamera, SimWorld};

/// Moments at which the followed points are compared with the true surface.
const LOOKS: usize = 12;
/// A place that the true surface confirms this often, within this distance, counts.
const AGREE: usize = 3;
const SAME_PLACE: f64 = 0.01;
/// A point farther than this from its true place slipped.
const SLIPPED: f64 = 0.03;
/// With fewer points than this, the place of a part in the first picture says where it is.
const FEWEST: usize = 8;
/// Random groups of three points that are tried for the place of a part.
const TRIES: usize = 300;

/// A learned part that was found on the true machine.
pub struct Match {
    /// The true link.
    pub link: usize,
    /// Learned places in the frame of the learned link, in the unit of the model, and the true
    /// ones in the frame of the true link, in meters. Without points that slipped.
    pub learned: Vec<Point3<f64>>,
    pub truth: Vec<Point3<f64>>,
    /// How far the first picture puts the part from where its points put it, as a share of the
    /// reach. `None` when it has too few points, so that only the first picture says where it is.
    /// `learned` and `truth` are then the corners of a small box.
    pub apart: Option<f64>,
}

/// The matches of all learned links, and the length of one unit of the model in meters.
pub struct TruePlaces {
    pub links: Vec<Option<Match>>,
    pub unit: f64,
}

/// What was seen in a run, and with what.
pub struct Run<'a> {
    pub world: &'a SimWorld,
    pub cameras: &'a [CameraModel],
    pub size: [u32; 2],
    pub seen: &'a Observations,
    pub fit: &'a Fit,
}

impl TruePlaces {
    /// Lengths of the limits above are shares of the reach of the machine.
    pub fn find(run: &Run, saved: &Saved) -> Self {
        let reach = run.world.design().reach();
        let truth = on_the_surface(run, saved, reach);
        let model = &saved.model;
        let zero = vec![0.0; model.joints.len()];
        let poses = link_poses(model, &zero).expect("a learned model is valid");
        let judge = placed(model);
        let to_root = model.cameras[judge].pose.value * run.fit.to_camera[judge];
        let from_camera = model.cameras[judge].pose.value;
        let pairs = |link: usize| -> Vec<(usize, Point3<f64>, Point3<f64>)> {
            let tracks = 0..run.seen.tracks.len();
            let own = tracks.filter(|&t| run.fit.structure.link_of_track[t] == link.checked_sub(1));
            own.filter(|_| link > 0)
                .filter_map(|track| {
                    let (link_of_truth, place) = truth[track]?;
                    let point = to_root * run.fit.points[track]?;
                    let learned = poses[link].inverse_transform_point(&point);
                    Some((link_of_truth, learned, place))
                })
                .collect()
        };
        let true_link = |link: usize| {
            let shares = run.fit.structure.drives.get(link.checked_sub(1)?)?;
            let joint = &run.world.design().mechanism.joints[shares.first()?.0];
            Some(joint.child.0)
        };
        let matches: Vec<_> = (0..model.links.len())
            .map(|link| Some(on_part(true_link(link)?, &pairs(link))))
            .collect();
        let unit = unit(&matches);
        let start = link_poses(&run.world.design().mechanism, &saved.start);
        let start = start.expect("a valid design");
        let links = matches.into_iter().zip(poses).map(|(found, pose)| {
            let found = found?.without_slipped(unit, SLIPPED * reach);
            let to_camera = run.cameras[judge].pose.value.inv_mul(&start[found.link]);
            let to_learned = |place: &Point3<f64>| {
                let seen = to_camera * place;
                pose.inverse_transform_point(&(from_camera * (seen / unit)))
            };
            if found.learned.len() >= FEWEST {
                let away = found.truth.iter().zip(&found.learned);
                let away = away.map(|(truth, learned)| (to_learned(truth) - learned).norm());
                let mean = away.sum::<f64>() * unit / found.learned.len() as f64;
                return Some(Match {
                    apart: Some(mean / reach),
                    ..found
                });
            }
            let corners = [[0.0; 3], [0.1, 0.0, 0.0], [0.0, 0.1, 0.0], [0.0, 0.0, 0.1]];
            let truth = corners.map(Point3::from).to_vec();
            Some(Match {
                link: found.link,
                learned: truth.iter().map(to_learned).collect(),
                truth,
                apart: None,
            })
        });
        Self {
            links: links.collect(),
            unit,
        }
    }
}

/// Keeps the pairs on the true link.
fn on_part(link: usize, pairs: &[(usize, Point3<f64>, Point3<f64>)]) -> Match {
    let own = pairs.iter().filter(|pair| pair.0 == link);
    let (learned, truth) = own.map(|&(_, learned, truth)| (learned, truth)).unzip();
    Match {
        link,
        learned,
        truth,
        apart: None,
    }
}

/// The middle ratio of true to learned distances between two points of the same part. Only the
/// farther half of the pairs counts, because an error matters less there.
fn unit(matches: &[Option<Match>]) -> f64 {
    let mut ratios = vec![];
    for found in matches.iter().flatten() {
        let count = found.learned.len();
        let pairs = (0..count).flat_map(|a| (a + 1..count).map(move |b| [a, b]));
        let away = |places: &[Point3<f64>], [a, b]: [usize; 2]| (places[a] - places[b]).norm();
        let mut pairs: Vec<_> = pairs
            .map(|pair| (away(&found.learned, pair), away(&found.truth, pair)))
            .filter(|(learned, _)| *learned > 0.0)
            .collect();
        pairs.sort_by(|a, b| b.0.total_cmp(&a.0));
        pairs.truncate(pairs.len().div_ceil(2));
        ratios.extend(pairs.iter().map(|(learned, truth)| truth / learned));
    }
    ratios.sort_by(f64::total_cmp);
    ratios.get(ratios.len() / 2).copied().unwrap_or(1.0)
}

impl Match {
    /// Finds the place of the part on which most points agree (M. Fischler and R. Bolles, 1981),
    /// and drops the other points.
    fn without_slipped(self, unit: f64, farthest: f64) -> Self {
        let count = self.learned.len();
        let learned: Vec<_> = self.learned.iter().map(|p| p * unit).collect();
        let near = |place: &Isometry3<f64>| -> Vec<usize> {
            let away = |&at: &usize| (place * self.truth[at] - learned[at]).norm();
            (0..count).filter(|at| away(at) < farthest).collect()
        };
        let through = |chosen: &[usize]| {
            let pick = |places: &[Point3<f64>]| -> Vec<_> {
                chosen.iter().map(|&at| places[at]).collect()
            };
            align(&pick(&self.truth), &pick(&learned))
        };
        let mut rng = StdRng::seed_from_u64(1);
        let mut best = vec![];
        for _ in 0..if count < 3 { 0 } else { TRIES } {
            let chosen = [0; 3].map(|_| rng.random_range(0..count));
            let mut kept = near(&through(&chosen));
            if kept.len() >= 3 {
                kept = near(&through(&kept));
            }
            if kept.len() > best.len() {
                best = kept;
            }
        }
        Self {
            link: self.link,
            learned: best.iter().map(|&at| self.learned[at]).collect(),
            truth: best.iter().map(|&at| self.truth[at]).collect(),
            apart: None,
        }
    }
}

/// For each track, the true link and the place on its surface that most looks agree on.
fn on_the_surface(run: &Run, saved: &Saved, reach: f64) -> Vec<Option<(usize, Point3<f64>)>> {
    let design = &run.world.design().mechanism;
    let mut found = vec![vec![]; run.seen.tracks.len()];
    run.world.let_go();
    let count = run.seen.motors.len();
    for pose in (0..LOOKS.min(count)).map(|look| look * count / LOOKS.min(count)) {
        let joints = saved.to_true(design, &run.seen.motors[pose]);
        for (joint, position) in joints.iter().enumerate() {
            run.world.push_joint(JointId(joint), *position);
        }
        let poses = run.world.truth().link_poses;
        for (number, model) in run.cameras.iter().enumerate() {
            let camera = SimCamera::new(run.world.clone(), model.clone(), run.size);
            let hits = camera.true_hits().expect("an arm with a mesh");
            let tracks = run.seen.tracks.iter().enumerate();
            for (track, seen) in tracks.filter(|(_, track)| track.camera == number) {
                let Some(pixel) = seen.pixels[pose].map(Point2::from) else {
                    continue;
                };
                let [column, row] = [pixel.x, pixel.y].map(|at| at.max(0.0) as usize);
                let [width, height] = run.size.map(|side| side as usize);
                if column >= width || row >= height {
                    continue;
                }
                if let Some(hit) = hits[row * width + column] {
                    let point = behind(&model.lens.value, pixel) * f64::from(hit.depth);
                    let place = poses[hit.link].inv_mul(&model.pose.value) * point;
                    found[track].push((hit.link, place));
                }
            }
        }
    }
    let agreed = |places: &Vec<(usize, Point3<f64>)>| {
        let near = |a: &(usize, Point3<f64>)| {
            let same =
                |b: &&(usize, Point3<f64>)| a.0 == b.0 && (a.1 - b.1).norm() < SAME_PLACE * reach;
            places.iter().filter(same).count()
        };
        let best = places.iter().max_by_key(|place| near(place))?;
        (near(best) >= AGREE.min(count)).then_some(*best)
    };
    found.iter().map(agreed).collect()
}

/// The place at depth 1 that a lens shows at a pixel.
fn behind(lens: &Lens, pixel: Point2<f64>) -> Point3<f64> {
    let bent = [0, 1].map(|axis| (pixel[axis] - lens.center[axis]) / lens.focal);
    let mut place = bent;
    for _ in 0..20 {
        let squared = place[0] * place[0] + place[1] * place[1];
        let stretch = 1.0 + squared * (lens.radial[0] + squared * lens.radial[1]);
        place = bent.map(|at| at / stretch);
    }
    Point3::new(place[0], place[1], 1.0)
}

/// The learned model in meters, with only the points that did not slip.
pub fn in_meters(model: &Mechanism, places: &TruePlaces) -> Mechanism {
    let mut model = model.clone();
    let unit = places.unit;
    for (link, found) in model.links.iter_mut().zip(&places.links) {
        let kept = found.iter().flat_map(|found| &found.learned);
        link.points = kept
            .map(|point| mechanism::Learned::estimated(point * unit, 0.0))
            .collect();
        for (start, end, radius) in &mut link.shape {
            (*start, *end, *radius) = (*start * unit, *end * unit, *radius * unit);
        }
    }
    model
}

#[cfg(test)]
mod tests {
    use super::*;
    use nalgebra::Vector3;

    fn places() -> Vec<Point3<f64>> {
        let at = |n: usize| [n % 3, (n / 3) % 3, n / 9].map(|step| 0.1 * step as f64);
        (0..27).map(|n| at(n).into()).collect()
    }

    #[test]
    fn a_part_is_found_in_another_unit_with_slipped_points() {
        let truth = places();
        let place = Isometry3::new(Vector3::new(0.3, -0.2, 1.0), Vector3::new(0.4, 1.0, -0.7));
        let mut learned: Vec<_> = truth.iter().map(|p| place * p * 4.0).collect();
        for at in [2, 9, 20] {
            learned[at] += Vector3::new(1.0, 0.3 * at as f64, -0.5);
        }
        let found = Match {
            link: 3,
            learned,
            truth,
            apart: None,
        };
        let matches = [None, Some(found)];
        let unit = unit(&matches);
        assert!((unit - 0.25).abs() < 1e-6, "{unit}");
        let [_, found] = matches;
        let kept = found.unwrap().without_slipped(unit, 0.01);
        assert_eq!([kept.learned.len(), kept.truth.len()], [24, 24]);
    }

    #[test]
    fn a_pixel_leads_back_to_its_place() {
        let lens = Lens {
            focal: 900.0,
            center: [640.0, 360.0],
            radial: [-0.1, 0.02],
        };
        let place = Point3::new(0.3, -0.2, 1.0);
        let back = behind(&lens, lens.project(&place).unwrap());
        assert!((back - place).norm() < 1e-9);
    }
}
