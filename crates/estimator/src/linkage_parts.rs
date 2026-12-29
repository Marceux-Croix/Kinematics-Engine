//! The rigid parts that one motor moves: a crank that turns just as the motor does, and its
//! followers.
//!
//! In a small turn another part can also seem to turn with the motor. So there may be several
//! answers, and the error of the whole machine tells which one is right.

use crate::{
    Fit, Observations, Structure,
    bodies::{Group, NEAR, Scene, moving_parts, turning_part},
    same_part::join_same_parts,
};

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
const MOST_LEFT_OUT: f64 = 1.0 / 3.0;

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
    let mut left = own.to_vec();
    for near in NEAR {
        let scene = Scene::new(single, joint, noise, near);
        if scene.poses.len() < FEWEST_POSES {
            return vec![];
        }
        while found.len() < MOST_CRANKS
            && let Some((part, crank)) = turning_part(blank, &scene, &left)
        {
            left.retain(|track| !part.tracks.contains(track));
            found.extend(with_followers(scene.clone(), part, crank, own, structure));
        }
    }
    found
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

impl Parts<'_> {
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
