//! The rigid parts that one motor moves: a crank that turns just as the motor does, and its
//! followers.
//!
//! In a small turn another part can also seem to turn with the motor. So there may be several
//! answers, and the error of the whole machine tells which one is right.

use crate::{
    Fit, Observations, Structure,
    bodies::{FEWEST, Group, NEAR, Scene, motion_of_joint, moving_parts, turning_part},
    init::options,
    mirror::mirrored,
    same_part::join_same_parts,
    solver::{Free, solve},
};

/// Two axes that differ by less than this (radians) are one.
const SAME_AXIS: f64 = 0.05;
const FEWEST_POSES: usize = 6;
const FEWEST_FOLLOWERS: usize = 2;
const MOST_FOLLOWERS: usize = 3;
/// Most parts that are tried as the crank.
const MOST_CRANKS: usize = 3;
/// A few tracks that drift alike look like a part of their own. A third follower has at least
/// this share of the points that the motor moves.
const THIRD_SHARE: f64 = 0.15;
/// When this share of the points still moves as one part that no joint explains, the machine
/// is not known.
const UNKNOWN_SHARE: f64 = 0.1;
/// A machine that leaves out more than this share of the points is not known either.
pub(crate) const MOST_LEFT_OUT: f64 = 1.0 / 3.0;

#[derive(Clone)]
pub(crate) struct Parts<'a> {
    pub scene: Scene<'a>,
    /// An answer in which the joint carries only the crank.
    pub crank: Fit,
    pub followers: Vec<Group>,
}

/// One answer for each part that could be the crank. `own` are the points that the motor of
/// `joint` moves.
pub(crate) fn find_parts<'a>(
    single: &'a Observations,
    joint: usize,
    own: &[usize],
    structure: &Structure,
    blank: &Fit,
    noise: f64,
) -> Vec<Parts<'a>> {
    let mut found = vec![];
    let mut cranks = 0;
    let mut left = own.to_vec();
    for near in NEAR {
        let scene = Scene::new(single, joint, noise, near);
        if scene.poses.len() < FEWEST_POSES {
            return vec![];
        }
        while cranks < MOST_CRANKS
            && let Some((part, crank)) = turning_part(blank, &scene, &left)
        {
            cranks += 1;
            left.retain(|track| !part.tracks.contains(track));
            // A small crank looks almost the same when near and far are swapped. The other
            // parts then turn about the wrong axis, so each has parts of its own.
            let twin = twin(&scene, &crank, own);
            for (part, crank) in [Some((part, crank)), twin].into_iter().flatten() {
                found.extend(with_followers(scene.clone(), part, crank, own, structure));
            }
        }
    }
    found
}

/// The crank with near and far swapped, when that explains about as many points.
fn twin(scene: &Scene, crank: &Fit, own: &[usize]) -> Option<(Group, Fit)> {
    let data = scene.seen.only_poses(scene.poses[1..].iter().copied());
    let start = mirrored(crank, scene.joint)?;
    let twin = solve(
        start,
        &data,
        &options(scene.noise, 25, 1.0, Free::EverythingButLenses),
    );
    let apart = |a: &Fit| a.screws[scene.joint].direction;
    if apart(crank).angle(&apart(&twin)) < SAME_AXIS {
        return None;
    }
    let motion = motion_of_joint(&twin, scene.joint, scene.amounts(twin.ratios[scene.joint]));
    let part = scene.followers(&twin, motion, own);
    (part.tracks.len() >= FEWEST).then_some((part, twin))
}

fn with_followers<'a>(
    scene: Scene<'a>,
    part: Group,
    mut crank: Fit,
    own: &[usize],
    structure: &Structure,
) -> Option<Parts<'a>> {
    let others: Vec<usize> = own
        .iter()
        .copied()
        .filter(|track| !part.tracks.contains(track))
        .collect();
    let followers = moving_parts(&crank, &scene, &others);
    let mut followers = join_same_parts(&crank, &scene, followers);
    let is_large = |index: usize| is_share(&followers[index], THIRD_SHARE, own);
    let count = (FEWEST_FOLLOWERS..MOST_FOLLOWERS.min(followers.len()))
        .find(|&index| !is_large(index))
        .unwrap_or(MOST_FOLLOWERS);
    followers.truncate(count);
    if followers.len() < FEWEST_FOLLOWERS {
        return None;
    }
    let links = &structure.link_of_track;
    crank.structure.link_of_track.clone_from(links);
    for (track, link) in links.iter().enumerate() {
        if *link == Some(scene.joint) {
            crank.structure.link_of_track[track] = None;
            crank.points[track] = None;
        }
    }
    crank.carry(scene.joint, &part.tracks, &part.motion.points, 1.0);
    Some(Parts {
        scene,
        crank,
        followers,
    })
}

impl<'a> Parts<'a> {
    /// The joints of `fit` that belong to the linkage, the one with the motor first.
    pub fn links(&self, fit: &Fit) -> Vec<usize> {
        let first = fit.screws.len() - self.followers.len();
        let added = first..fit.screws.len();
        std::iter::once(self.scene.joint).chain(added).collect()
    }

    /// All parts with their motions, the crank first.
    pub fn with_crank(&self) -> Vec<Group> {
        let (crank, joint) = (&self.crank, self.scene.joint);
        let turns = self.scene.amounts(crank.ratios[joint]);
        let is_own = |t: &usize| crank.structure.link_of_track[*t] == Some(joint);
        let tracks: Vec<usize> = (0..crank.points.len())
            .filter(|t| is_own(t) && crank.points[*t].is_some())
            .collect();
        let mut motion = motion_of_joint(crank, joint, turns);
        motion.points = tracks.iter().filter_map(|&t| crank.points[t]).collect();
        let crank = Group { tracks, motion };
        std::iter::once(crank)
            .chain(self.followers.clone())
            .collect()
    }

    /// The same parts, found again with the lens and the axis of `answer`. The first search
    /// had to take a usual lens, and one small part had to show the axis.
    pub fn again(&self, answer: &Fit, own: &[usize], structure: &Structure) -> Option<Self> {
        let (scene, joint) = (&self.scene, self.scene.joint);
        let crank = self.crank_of(answer);
        let motion = motion_of_joint(&crank, joint, scene.amounts(crank.ratios[joint]));
        let part = scene.followers(&crank, motion, own);
        with_followers(scene.clone(), part, crank, own, structure)
    }

    /// An answer in which the joint carries only the crank of `answer`.
    pub fn crank_of(&self, answer: &Fit) -> Fit {
        let joint = self.scene.joint;
        let mut crank = self.crank.clone();
        crank.lenses.clone_from(&answer.lenses);
        crank.screws[joint] = answer.screws[joint];
        crank.ratios[joint] = answer.ratios[joint];
        for track in 0..crank.points.len() {
            if crank.structure.link_of_track[track] == Some(joint) {
                crank.structure.link_of_track[track] = None;
                crank.points[track] = None;
            }
            if answer.structure.link_of_track[track] == Some(joint) && answer.uses(track) {
                crank.structure.link_of_track[track] = Some(joint);
                crank.points[track] = answer.points[track];
            }
        }
        crank
    }

    /// Whether `fit` leaves out too many points, or some that still move together.
    pub fn has_more(&self, fit: &Fit, own: &[usize]) -> bool {
        let left_out: Vec<usize> = own.iter().copied().filter(|&t| !fit.uses(t)).collect();
        // With a wrong crank the axis is wrong too, and the leftovers show no parts.
        if left_out.len() as f64 > MOST_LEFT_OUT * own.len() as f64 {
            return true;
        }
        moving_parts(&self.crank, &self.scene, &left_out)
            .iter()
            .any(|part| is_share(part, UNKNOWN_SHARE, own))
    }
}

fn is_share(part: &Group, share: f64, own: &[usize]) -> bool {
    part.tracks.len() as f64 >= share * own.len() as f64
}
