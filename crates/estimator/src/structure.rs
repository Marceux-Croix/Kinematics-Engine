//! Finds which motor carries which other motor, and which link each point is on.
//!
//! Each point responds to a set of motors. The set of a point far along the arm
//! contains the set of a point nearer the base, so sorting by containment gives
//! the order of the links. Grouping points by common motion follows Sturm,
//! Plagemann and Burgard (2008) and the published AutoURDF method.

use crate::{
    Observations, Track,
    drives::{Drives, Share, as_joints, find_drives},
    path::moves_along,
    separate::with_single_moves,
};
use mechanism::JointKind;
use nalgebra::Vector2;

#[derive(Clone, Debug, PartialEq)]
pub struct Structure {
    /// The joint that carries each joint. `None` for a joint on the base.
    pub parent: Vec<Option<usize>>,
    /// The joint whose link each track is on. `None` when the point never moved.
    pub link_of_track: Vec<Option<usize>>,
    /// How each joint is taken to move at the start of the search.
    pub kinds: Vec<JointKind>,
    /// The motors that drive each joint. Two joints can have the same motor.
    pub drives: Vec<Vec<Share>>,
    /// For each motor, what is not known about it, in words for the user.
    pub notes: Vec<Option<&'static str>>,
}

impl Structure {
    /// Joints between the base and `joint`, base first, `joint` included.
    pub fn chain(&self, joint: usize) -> Vec<usize> {
        let mut chain = vec![joint];
        while let Some(parent) = self.parent[chain[chain.len() - 1]] {
            chain.push(parent);
        }
        chain.reverse();
        chain
    }

    /// The first joint that the motor drives. `None` when no camera sees it move anything.
    pub fn joint_of(&self, motor: usize) -> Option<usize> {
        let drives = |shares: &Vec<Share>| shares.iter().any(|(m, _)| *m == motor);
        self.drives.iter().position(drives)
    }

    /// For each motor, the motor of the joint that carries its joint.
    pub fn carriers_of_motors(&self) -> Vec<Option<usize>> {
        let carrier = |motor| {
            let above = self.parent[self.joint_of(motor)?]?;
            Some(self.drives[above].first()?.0).filter(|other| *other != motor)
        };
        (0..self.notes.len()).map(carrier).collect()
    }

    /// The same pictures, with one movement for each joint in place of the motors.
    pub(crate) fn as_joints(&self, seen: &Observations) -> Observations {
        as_joints(seen, &self.drives)
    }
}

/// `noise` is the usual tracking error in pixels.
pub fn find_structure(seen: &Observations, noise: f64) -> Structure {
    let Drives { joints, notes } = find_drives(seen, noise);
    let seen = &with_single_moves(&as_joints(seen, &joints), noise);
    let motors = joints.len();
    let responses: Vec<Vec<Option<bool>>> = (0..motors)
        .map(|motor| responses_to(seen, motor, noise))
        .collect();
    let moved_by = |motor: usize, track: usize| -> Option<bool> { responses[motor][track] };
    let tracks = 0..seen.tracks.len();

    // `a` carries `b` when nearly every point that `b` moves is also moved by
    // `a`, and `a` moves more points. The strict order by count makes it
    // impossible for two motors to carry each other.
    let count = |a: usize, b: usize, a_moves: bool| {
        let both = tracks.clone().filter(|&track| {
            moved_by(b, track) == Some(true) && moved_by(a, track) == Some(a_moves)
        });
        both.count()
    };
    let size = |motor: usize| {
        let moved = tracks.clone().filter(|&t| moved_by(motor, t) == Some(true));
        (moved.count(), std::cmp::Reverse(motor))
    };
    let carries =
        |a: usize, b: usize| size(a) > size(b) && count(a, b, true) > 4 * count(a, b, false);
    let carriers: Vec<Vec<usize>> = (0..motors)
        .map(|motor| (0..motors).filter(|&other| carries(other, motor)).collect())
        .collect();
    let parent = carriers
        .iter()
        .map(|above| {
            above
                .iter()
                .copied()
                .max_by_key(|&motor| carriers[motor].len())
        })
        .collect();
    let mut structure = Structure {
        parent,
        link_of_track: vec![],
        kinds: vec![JointKind::Rotating; motors],
        drives: joints,
        notes,
    };

    // A point near a joint's axis hardly moves with that joint, so each point
    // goes to the link whose whole chain agrees best with what was seen.
    structure.link_of_track = tracks
        .map(|track| {
            if (0..motors).all(|motor| moved_by(motor, track) != Some(true)) {
                return None;
            }
            (0..motors).min_by_key(|&link| {
                let chain = structure.chain(link);
                let wrong = |motor: usize| match moved_by(motor, track) {
                    Some(true) => 3 * usize::from(!chain.contains(&motor)),
                    Some(false) => usize::from(chain.contains(&motor)),
                    None => 0,
                };
                ((0..motors).map(wrong).sum::<usize>(), chain.len())
            })
        })
        .collect();
    structure
}

/// Whether each track moved when `motor` moved alone. `None` when that is not clear.
pub(crate) fn responses_to(seen: &Observations, motor: usize, noise: f64) -> Vec<Option<bool>> {
    let poses = seen.poses_of_motor_alone(motor);
    let turns: Vec<f64> = poses.iter().map(|&pose| seen.moved(pose, motor)).collect();
    let respond = |track: &Track| {
        let from = track.pixels[0]?;
        let path = poses.iter().zip(&turns).filter_map(|(&pose, &turn)| {
            let to = track.pixels[pose]?;
            Some((turn, Vector2::new(to[0] - from[0], to[1] - from[1])))
        });
        moves_along(&path.collect::<Vec<_>>(), noise)
    };
    seen.tracks.iter().map(respond).collect()
}
