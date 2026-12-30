//! Divides the points that one motor moves into rigid parts.
//!
//! What goes in: the followed points that the motor of one joint moves. What comes out: groups
//! of points, each with its motion. Small samples of points are solved, and each solution
//! collects the points that it explains; the largest collection wins (random sample consensus,
//! Fischler and Bolles, 1981). First come the points that turn just as the motor does (the
//! crank). They show the axis and the place of the camera. Every other part may then move in
//! any way in the plane at right angles to that axis. The step is needed when one motor moves
//! several parts, as in a linkage, because a single joint then cannot explain the points.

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

/// A part needs at least this many points.
pub(crate) const FEWEST: usize = 6;
/// Points in one sample.
const IN_SAMPLE: usize = 3;
/// Samples from the whole picture.
const SAMPLES: usize = 96;
/// Most samples of points near each other.
const MOST_LOCAL: usize = 160;
/// The points of such a sample come from this many nearest points, the first one included.
const NEIGHBORS: usize = 12;
/// Samples are solved in this many poses to save time. All poses then judge the result.
const FEW_POSES: usize = 9;
/// A point belongs to a part when its usual error is less than this many times the noise.
/// Tracks of real pictures drift, so each wider limit is for data that shows no parts with the
/// one before.
pub(crate) const NEAR: [f64; 3] = [2.2, 3.0, 4.0];
/// A pose is near the reference when the motor went less than this share of its farthest way.
const NEAR_LOOKS: f64 = 0.5;
/// The samples are divided among this many threads.
const THREADS: usize = 8;

/// Points that move as one rigid part.
#[derive(Clone)]
pub(crate) struct Group {
    /// The tracks of the points.
    pub tracks: Vec<usize>,
    /// How the part moves, with the places of the same points in the same order.
    pub motion: PartMotion,
}

/// What the search looks at: the poses in which only the motor of one joint moves.
#[derive(Clone)]
pub(crate) struct Scene<'a> {
    /// All data. Its first camera is the one that looks.
    pub seen: &'a Observations,
    /// The joint whose motor moves.
    pub joint: usize,
    /// The reference pose and those of the motor alone.
    pub poses: Vec<usize>,
    /// The usual tracking error in pixels.
    pub noise: f64,
    /// The limit for a point that belongs to a part, one of `NEAR`.
    pub near: f64,
}

impl<'a> Scene<'a> {
    /// Collects the poses in which only the motor of `joint` has moved.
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

    /// Returns the movement of the motor in each pose of the scene, times `ratio`.
    pub fn amounts(&self, ratio: f64) -> Vec<f64> {
        let amount = |&pose: &usize| ratio * self.seen.moved(pose, self.joint);
        self.poses.iter().map(amount).collect()
    }

    /// Returns places in `poses`: a few of them, spread evenly over the movement, with the
    /// reference first.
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

    /// Returns all sightings of the tracks in the poses `among`, which are places in `poses`.
    /// In the result, poses and points have the numbers of their places in `among` and
    /// `tracks`.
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

    /// Returns the tracks that a motion explains within the limit, with their places. The
    /// motion must cover all poses of the scene.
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

    /// Prepares the calculation of the motion of one part, with the lens and the axis of `fit`.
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

/// Returns the motion of a part that turns about the axis of `joint`. `turns` holds the turn in
/// each pose in radians. The result has no points.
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

/// Returns a link of an answer as a part that moves in the plane at right angles to the axis of
/// `joint`. `data` has a column for each joint of the answer, and `poses` are the poses to
/// describe.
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

/// Returns the largest group of points that turn just as the motor does, with an answer in
/// which the joint carries them. `blank` holds a usual lens and a joint whose axis is not
/// known. `None` when no group is large enough.
pub(crate) fn turning_part(blank: &Fit, scene: &Scene, tracks: &[usize]) -> Option<(Group, Fit)> {
    if tracks.len() < FEWEST {
        return None;
    }
    let few: Vec<usize> = scene.few().iter().map(|&at| scene.poses[at]).collect();
    let short = scene.seen.only_poses(few[1..].iter().copied());
    let joint = scene.joint;
    let free = options(scene.noise, 12, 1.5, Free::EverythingButLenses);
    // When the motor turned far in only a few poses, the axis is first found from the other
    // poses. From a wrong axis, no small step leads to the far poses.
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
        // All points of the group now correct the axis. The better axis then collects the group
        // again.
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

/// Returns the parts among `tracks` in the order in which they are found, usually the largest
/// first. `crank` is an answer that shows the lens and the direction of the axis. Each part
/// that is found takes its points out of the search.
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
            // The sample was solved in a few poses only. The places of its points now give the
            // motion in all others.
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

/// Returns a start for the place of a point: where its line of sight meets the plane in which
/// the crank turns. When the camera sees that plane nearly from its edge, the point goes to the
/// depth of the crank.
pub(crate) fn on_plane(crank: &Fit, joint: usize, pixel: [f64; 2]) -> Point3<f64> {
    /// Cosine of the angle between the line of sight and the axis below which the plane is seen
    /// from its edge.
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

/// Runs `work` on each sample and returns the result with the largest count. `None` without
/// samples.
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

/// Returns samples of the tracks, the same ones in each run. Some come from the whole picture
/// and show a large part well. The others hold points near each other, because the points of a
/// small part hardly ever fill a sample of the first kind.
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

/// Makes numbers that look random but are the same in each run, so that a result can be
/// repeated (the SplitMix64 method).
struct Random(u64);

impl Random {
    /// Returns the next number, from 0 to `count - 1`.
    fn below(&mut self, count: usize) -> usize {
        self.0 = self.0.wrapping_add(0x9E37_79B9_7F4A_7C15);
        let mut mixed = self.0;
        mixed = (mixed ^ (mixed >> 30)).wrapping_mul(0xBF58_476D_1CE4_E5B9);
        mixed = (mixed ^ (mixed >> 27)).wrapping_mul(0x94D0_49BB_1331_11EB);
        ((mixed ^ (mixed >> 31)) % count as u64) as usize
    }
}
