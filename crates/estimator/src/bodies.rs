//! Groups the points that one motor moves into rigid parts.
//!
//! Small samples of points are solved, and each solution collects the points that it
//! explains (random sample consensus, Fischler and Bolles, 1981). First come the points that
//! turn just as the motor does. They show the axis and the camera. Every other part may then
//! move in any way in the plane square to that axis.

use crate::{
    Fit, Observations,
    axis_start::{best_axis, place_on_rays},
    init::{on_ray, options},
    parallel::side_by_side,
    part_motion::{Look, Part, PartMotion},
    pins::PlaneMotion,
    residuals::Motions,
    solver::{Free, solve},
};
use nalgebra::{Point2, Point3, Vector2, Vector3};

/// A part needs this many points.
pub(crate) const FEWEST: usize = 6;
const IN_SAMPLE: usize = 3;
const SAMPLES: usize = 96;
/// Most samples of points near each other, and how many neighbors they come from.
const MOST_LOCAL: usize = 160;
const NEIGHBORS: usize = 12;
/// Samples are solved in this many poses, and judged in all.
const FEW_POSES: usize = 9;
/// A point belongs to a part when it usually misses by less than this many times the noise.
/// Tracks of real pictures drift, so each wider limit is for data that shows no parts with
/// the one before.
pub(crate) const NEAR: [f64; 3] = [2.2, 3.0, 4.0];
/// Looks are near when the motor went less than this share of its way.
const NEAR_LOOKS: f64 = 0.5;
const THREADS: usize = 8;

/// Points that move as one part.
#[derive(Clone)]
pub(crate) struct Group {
    pub tracks: Vec<usize>,
    pub motion: PartMotion,
}

/// What the search looks at: the pictures in which only one motor moves.
#[derive(Clone)]
pub(crate) struct Scene<'a> {
    pub seen: &'a Observations,
    pub joint: usize,
    /// The reference pose and those of the motor alone.
    pub poses: Vec<usize>,
    pub noise: f64,
    /// One of `NEAR`.
    pub near: f64,
}

impl<'a> Scene<'a> {
    pub fn new(single: &'a Observations, joint: usize, noise: f64, near: f64) -> Self {
        let alone = single.poses_of_motor_alone(joint);
        Self {
            seen: single,
            joint,
            poses: std::iter::once(0).chain(alone).collect(),
            noise,
            near,
        }
    }

    pub fn amounts(&self, ratio: f64) -> Vec<f64> {
        let amount = |&pose: &usize| ratio * self.seen.moved(pose, self.joint);
        self.poses.iter().map(amount).collect()
    }

    /// Indices of a few poses, spread evenly over the movement, with the reference first.
    fn few(&self) -> Vec<usize> {
        let amounts = self.amounts(1.0);
        let mut order: Vec<usize> = (1..self.poses.len()).collect();
        order.sort_by(|a, b| amounts[*a].total_cmp(&amounts[*b]));
        let count = FEW_POSES.min(order.len());
        let spread = (0..count).map(|n| order[n * (order.len() - 1) / (count - 1).max(1)]);
        let mut few: Vec<usize> = std::iter::once(0).chain(spread).collect();
        few.dedup();
        few
    }

    /// The sightings of the tracks, with poses numbered as in `among`.
    pub fn looks(&self, tracks: &[usize], among: &[usize]) -> Vec<Look> {
        let of_track = |(point, &track): (usize, &usize)| {
            let track = &self.seen.tracks[track];
            let look = |(pose, &at): (usize, &usize)| {
                Some(Look {
                    pose,
                    point,
                    pixel: track.pixels[self.poses[at]]?,
                    blur: track.blur_at(self.poses[at]),
                })
            };
            among
                .iter()
                .enumerate()
                .filter_map(look)
                .collect::<Vec<_>>()
        };
        tracks.iter().enumerate().flat_map(of_track).collect()
    }

    /// The tracks that a motion explains, with their places.
    pub fn followers(&self, fit: &Fit, motion: PartMotion, tracks: &[usize]) -> Group {
        let all: Vec<usize> = (0..self.poses.len()).collect();
        let amounts = self.amounts(1.0);
        let mut group = Group {
            tracks: vec![],
            motion: PartMotion {
                points: vec![],
                ..motion.clone()
            },
        };
        for &track in tracks {
            let looks = self.looks(&[track], &all);
            let part = self.part(fit, &amounts, &looks);
            let Some(pixel) = self.seen.tracks[track].pixels[0] else {
                continue;
            };
            let start = on_plane(fit, self.joint, pixel);
            if let Some((place, error)) = part.place_point(&motion, start)
                && error < self.near * self.noise
            {
                group.tracks.push(track);
                group.motion.points.push(place);
            }
        }
        group
    }

    pub fn part<'b>(&self, fit: &'b Fit, amounts: &'b [f64], looks: &'b [Look]) -> Part<'b> {
        Part {
            lens: &fit.lenses[0],
            axis: &fit.screws[self.joint],
            amounts,
            looks,
            noise: self.noise,
        }
    }
}

/// The motion of the part that a joint turns by itself.
pub(crate) fn motion_of_joint(fit: &Fit, joint: usize, turns: Vec<f64>) -> PartMotion {
    let axis = &fit.screws[joint];
    let [a, b] = axis.sideways();
    let place = axis.through.coords;
    let plane = PlaneMotion::about(&Point2::new(place.dot(&a), place.dot(&b)), turns);
    PartMotion {
        turns: plane.turns,
        shifts: plane.shifts,
        points: vec![],
        error: 0.0,
    }
}

/// A link of an answer as a part that moves in the plane square to the axis of `joint`. `data`
/// has a column for each joint of the answer.
pub(crate) fn group_of_link(
    fit: &Fit,
    data: &Observations,
    poses: &[usize],
    joint: usize,
    link: usize,
) -> Group {
    let motions = Motions::new(fit, data);
    let axis = fit.screws[joint];
    let [a, b] = axis.sideways();
    let turn = |pose: usize| -> f64 {
        let position = |j: usize| match motions.loops.get(pose) {
            Some(closed) => closed.positions[j],
            None => fit.ratios[j] * data.moved(pose, j),
        };
        let chain = fit.structure.chain(link);
        let along = |j: usize| position(j) * fit.screws[j].direction.dot(&axis.direction).signum();
        chain.into_iter().map(along).sum()
    };
    let shift = |pose: usize| {
        let origin = motions.link(pose, link) * Point3::origin();
        Vector2::new(origin.coords.dot(&a), origin.coords.dot(&b))
    };
    let tracks: Vec<usize> = (0..fit.points.len())
        .filter(|&t| fit.structure.link_of_track[t] == Some(link) && fit.points[t].is_some())
        .collect();
    Group {
        motion: PartMotion {
            turns: poses.iter().map(|&pose| turn(pose)).collect(),
            shifts: poses.iter().map(|&pose| shift(pose)).collect(),
            points: tracks.iter().filter_map(|&t| fit.points[t]).collect(),
            error: 0.0,
        },
        tracks,
    }
}

/// The largest group of points that turn just as the motor does, with an answer for them.
/// `blank` holds a usual lens and an unknown joint.
pub(crate) fn turning_part(blank: &Fit, scene: &Scene, tracks: &[usize]) -> Option<(Group, Fit)> {
    if tracks.len() < FEWEST {
        return None;
    }
    let few: Vec<usize> = scene.few().iter().map(|&at| scene.poses[at]).collect();
    let short = scene.seen.only_poses(few[1..].iter().copied());
    let joint = scene.joint;
    let free = options(scene.noise, 12, 1.5, Free::EverythingButLenses);
    // A part that turned far in a few looks only is found from the other looks first. No small
    // step leads from a wrong axis to the far ones.
    let farthest = few.iter().map(|&pose| scene.seen.moved(pose, joint).abs());
    let farthest = farthest.fold(0.0, f64::max);
    let is_near = |pose: &usize| scene.seen.moved(*pose, joint).abs() < NEAR_LOOKS * farthest;
    let near: Vec<usize> = few[1..].iter().copied().filter(is_near).collect();
    let near = (2 * near.len() > few.len()).then(|| scene.seen.only_poses(near));
    let collect = |sample: &[usize], data: &Observations| -> (Group, Fit) {
        let mut start = blank.clone();
        start.structure.link_of_track.fill(None);
        for &track in sample {
            start.structure.link_of_track[track] = Some(joint);
        }
        place_on_rays(&mut start, data, sample, 0);
        let fit = match &near {
            Some(near) => solve(best_axis(start, near, joint, sample, &free), data, &free),
            None => best_axis(start, data, joint, sample, &free),
        };
        let motion = motion_of_joint(&fit, joint, scene.amounts(fit.ratios[joint]));
        (scene.followers(&fit, motion, tracks), fit)
    };
    let samples = samples(scene.seen, tracks);
    let found = in_threads(&samples, |sample| {
        let (group, fit) = collect(sample, &short);
        (group.tracks.len(), (group, fit))
    })?;
    let (mut group, mut fit) = found;
    let all = scene.seen.only_poses(scene.poses[1..].iter().copied());
    for _ in 0..3 {
        if group.tracks.len() < FEWEST {
            return None;
        }
        // All the points of the group now correct the axis, and with it the group.
        for (link, point) in fit.structure.link_of_track.iter_mut().zip(&mut fit.points) {
            (*link, *point) = (None, None);
        }
        let points = group.motion.points.clone();
        fit.carry(joint, &group.tracks, &points, 1.0);
        fit = solve(
            fit,
            &all,
            &options(scene.noise, 25, 1.0, Free::EverythingButLenses),
        );
        let motion = motion_of_joint(&fit, joint, scene.amounts(fit.ratios[joint]));
        group = scene.followers(&fit, motion, tracks);
    }
    (group.tracks.len() >= FEWEST).then_some((group, fit))
}

/// The other parts, largest first. `crank` shows the camera and the axis.
pub(crate) fn moving_parts(crank: &Fit, scene: &Scene, tracks: &[usize]) -> Vec<Group> {
    let few = scene.few();
    let every: Vec<usize> = (0..scene.poses.len()).collect();
    let amounts = scene.amounts(1.0);
    let short: Vec<f64> = few.iter().map(|&at| amounts[at]).collect();
    let starts = |tracks: &[usize]| -> Vec<Point3<f64>> {
        let pixels = tracks
            .iter()
            .filter_map(|&t| scene.seen.tracks[t].pixels[0]);
        pixels
            .map(|pixel| on_plane(crank, scene.joint, pixel))
            .collect()
    };
    let mut left = tracks.to_vec();
    let mut parts = vec![];
    while left.len() >= FEWEST {
        let samples = samples(scene.seen, &left);
        let found = in_threads(&samples, |sample| {
            let looks = scene.looks(sample, &few);
            let rough = scene.part(crank, &short, &looks).solve(starts(sample));
            // The sample knows a few poses. Its points then show all the others.
            let looks = scene.looks(sample, &every);
            let motion = rough.and_then(|rough| {
                scene
                    .part(crank, &amounts, &looks)
                    .follow(&rough.points, &few, &rough)
            });
            let none = || Group {
                tracks: vec![],
                motion: motion_of_joint(crank, scene.joint, vec![0.0; amounts.len()]),
            };
            let group = motion.map_or_else(none, |motion| scene.followers(crank, motion, &left));
            (group.tracks.len(), group)
        });
        let Some(mut group) = found else { break };
        for _ in 0..3 {
            if group.tracks.len() < FEWEST {
                break;
            }
            let looks = scene.looks(&group.tracks, &every);
            let part = scene.part(crank, &amounts, &looks);
            let Some(motion) = part.refine_all(group.motion.clone()) else {
                break;
            };
            group = scene.followers(crank, motion, &left);
        }
        if group.tracks.len() < FEWEST {
            break;
        }
        left.retain(|track| !group.tracks.contains(track));
        parts.push(group);
    }
    parts
}

/// The place on a line of sight in the plane in which the crank turns, or as far away as
/// the crank when the plane is seen from its edge.
pub(crate) fn on_plane(crank: &Fit, joint: usize, pixel: [f64; 2]) -> Point3<f64> {
    const EDGE: f64 = 0.2;
    let own = crank.points.iter().zip(&crank.structure.link_of_track);
    let own = own.filter(|(_, link)| **link == Some(joint));
    let own: Vec<Vector3<f64>> = own
        .filter_map(|(point, _)| Some((*point)?.coords))
        .collect();
    let middle = own.iter().sum::<Vector3<f64>>() / own.len().max(1) as f64;
    let sight = on_ray(&crank.lenses[0], pixel, 1.0);
    let normal = crank.screws[joint].direction;
    let slope = sight.coords.dot(&normal);
    let depth = middle.dot(&normal) / slope;
    let is_usual = depth > 0.5 * middle.z && depth < 2.0 * middle.z;
    if slope.abs() > EDGE && is_usual {
        sight * depth
    } else {
        sight * middle.z
    }
}

/// The best result over all samples: the one with the largest count.
fn in_threads<T: Send>(
    samples: &[Vec<usize>],
    work: impl Fn(&[usize]) -> (usize, T) + Sync,
) -> Option<T> {
    let shares: Vec<&[Vec<usize>]> = samples
        .chunks(samples.len().div_ceil(THREADS).max(1))
        .collect();
    let best = |share: &&[Vec<usize>]| share.iter().map(|sample| work(sample)).max_by_key(|r| r.0);
    let all = side_by_side(&shares, best).into_iter().flatten();
    all.max_by_key(|result| result.0).map(|(_, result)| result)
}

/// Samples of the tracks, the same in each run. Some come from the whole picture, and they
/// show a large part well. The others hold points near each other, because a part with few
/// points hardly ever fills a sample of the first kind.
fn samples(seen: &Observations, tracks: &[usize]) -> Vec<Vec<usize>> {
    let mut random = Random(tracks.len() as u64);
    let mut sample = |first: usize, among: &[usize]| {
        let mut sample = vec![first];
        while sample.len() < IN_SAMPLE.min(among.len()) {
            let next = among[random.below(among.len())];
            if !sample.contains(&next) {
                sample.push(next);
            }
        }
        sample
    };
    let mut all: Vec<Vec<usize>> = (0..SAMPLES)
        .map(|index| sample(tracks[index % tracks.len()], tracks))
        .collect();
    let place = |track: usize| seen.tracks[track].pixels[0].map(Point2::from);
    for index in 0..tracks.len().min(MOST_LOCAL) {
        let first = tracks[index * tracks.len() / tracks.len().min(MOST_LOCAL)];
        let Some(here) = place(first) else { continue };
        let away = |track: usize| place(track).map_or(f64::INFINITY, |at| (at - here).norm());
        let mut near = tracks.to_vec();
        near.sort_by(|a, b| away(*a).total_cmp(&away(*b)));
        near.truncate(NEIGHBORS);
        all.push(sample(first, &near));
    }
    all
}

/// Numbers that look random and are the same in each run, so that a solution repeats.
struct Random(u64);

impl Random {
    fn below(&mut self, count: usize) -> usize {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut mixed = self.0;
        mixed = (mixed ^ (mixed >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        mixed = (mixed ^ (mixed >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((mixed ^ (mixed >> 31)) % count as u64) as usize
    }
}
