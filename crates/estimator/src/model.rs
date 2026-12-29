//! The unknowns of the fit. Everything is expressed in the frame of the first
//! camera, at the reference pose, in units that the camera cannot tell apart
//! from any other scale.

use crate::{
    Pin, Screw, Structure,
    drives::Share,
    loops::PIN_SIZE,
    solver::focal_excess,
    wild_points::{used_points, usual_place},
};
use mechanism::Lens;
use nalgebra::{DMatrix, Isometry3, Point3, Translation3, UnitQuaternion, Vector3};

/// Numbers per camera: focal length (as a logarithm), two for distortion.
pub(crate) const LENS_SIZE: usize = 3;
const PLACE_SIZE: usize = 6;
pub(crate) const CAMERA_SIZE: usize = LENS_SIZE + PLACE_SIZE;
/// Numbers per joint: two for the axis direction, two for its place and one for
/// the gear ratio (as a logarithm).
pub(crate) const SCREW_SIZE: usize = 5;

#[derive(Clone, Debug)]
pub struct Fit {
    pub structure: Structure,
    pub lenses: Vec<Lens>,
    /// Takes a point from the first camera's frame to each camera's frame.
    pub to_camera: Vec<Isometry3<f64>>,
    pub screws: Vec<Screw>,
    /// Pins that close loops of links.
    pub pins: Vec<Pin>,
    /// Pairs of joints whose axes are held parallel.
    pub parallel: Vec<[usize; 2]>,
    /// Joint movement for each unit of motor movement. Always positive; the axis
    /// direction carries the sense. A sliding joint moves by a length, so its ratio
    /// has the unit of length of the fit.
    pub ratios: Vec<f64>,
    /// Whether the ratio of each rotating joint is free. Otherwise the motor drives its
    /// joint directly.
    pub geared: Vec<bool>,
    /// Whether each joint was seen well enough to solve. The screw of an unsolved
    /// joint means nothing.
    pub solved: Vec<bool>,
    /// Joints that may turn or slide: the pictures do not tell.
    pub unclear_kind: Vec<bool>,
    /// For a joint with a second possible answer, the angle between the two axes.
    pub rivals: Vec<Option<f64>>,
    /// Place of each track's point at the reference pose.
    pub points: Vec<Option<Point3<f64>>>,
    /// How far apart (radians) parts of the data put each joint's axis.
    pub disagreement: Vec<f64>,
    /// Whether a joint had to take on a gear and still misses its points. It then usually
    /// stands for several joints, and pulls the camera with it.
    pub is_strained: bool,
    /// Whether some points move together in a way that no joint explains.
    pub has_unknown_part: bool,
    /// Whether a motor that moves a whole linkage turned too little to show how its parts are
    /// connected.
    pub has_short_turn: bool,
    /// Other machines that explain the pictures nearly as well: a loop in place of gears or
    /// the other way around, or a mirrored answer.
    pub others: Vec<Fit>,
    /// Usual distance between seen and predicted pixels.
    pub pixel_error: f64,
    /// Usual error of the point tracker, in pixels.
    pub noise: f64,
    /// Covariance of the camera and screw numbers, in the order of `apply`.
    pub covariance: Option<DMatrix<f64>>,
}

/// Parts of the data that put an axis this far apart (radians, 3 degrees) do not agree. In 89
/// runs with real arm shapes, 507 joints were below this limit and none was wrong by more than
/// 4 degrees. The first one that was wrong by more than 5 had its parts 4.2 apart.
const DISAGREE: f64 = 0.0524;

/// An answer that misses the pictures by more than this many times the tracking error
/// does not explain them. Right answers for arms with real shapes missed by up to 1.9
/// times that error, and bare arms made of plain bars by at least 2 times.
const UNEXPLAINED: f64 = 2.0;

/// Why the kind of a joint is not known.
const TURNS_OR_SLIDES: &str =
    "the motion is too small to tell whether this part turns or slides; let it move farther";

/// Why it is not known what moves a joint.
pub(crate) const LOOP_OR_GEARS: &str =
    "a closed loop and gears explain this part equally well; let the motor move farther";

/// Why a linkage is not known after a small turn. A small arc looks the same when a part
/// turns slower and is tilted more.
const SHORT_TURN: &str =
    "the motor turned too little to show how its parts are connected; let it move farther";

/// Why no direction is known when every part slides.
pub(crate) const ONLY_SLIDES: &str =
    "every part only slides, so the pictures do not show the true directions";

impl Fit {
    /// Why a joint must not be trusted, in words for the user, or `None` when it
    /// can be. A joint is never surer than the joints that carry it.
    pub fn doubt(&self, motor: usize) -> Option<&'static str> {
        let chain = self.structure.chain(motor);
        if chain.iter().any(|&m| !self.solved[m]) {
            Some("the camera cannot see this part well enough")
        } else if chain.iter().any(|&m| self.unclear_kind[m]) {
            Some(TURNS_OR_SLIDES)
        } else if self.has_short_turn {
            Some(SHORT_TURN)
        } else if chain.iter().any(|&m| self.may_be_driven_otherwise(m)) {
            Some(LOOP_OR_GEARS)
        } else if self.only_slides() {
            Some(ONLY_SLIDES)
        } else if self.is_strained || self.has_unknown_part {
            Some("one part moves in a way that the program does not understand yet")
        } else if self.has_unclear_lens() {
            Some(
                "the pictures do not show the lens well enough; let more joints move, or move farther",
            )
        } else if self.has_odd_lens() {
            Some("the camera is too far away to tell near from far; move it closer")
        } else if self.pixel_error > UNEXPLAINED * self.noise
            || self.mostly_disagrees()
            || self.has_unclear_base()
            || chain.iter().any(|&m| self.disagrees(m))
        {
            Some("the surface is too plain to follow; add a sticker or a few pen marks")
        } else if self.rivals[motor].is_some() {
            Some("two answers fit equally well; move the camera to the side")
        } else {
            None
        }
    }

    /// Whether another answer has most points of a link on the same link.
    fn shares_link(&self, other: &Self, joint: usize) -> bool {
        let link = |fit: &Self, track: usize| {
            fit.structure.link_of_track[track].filter(|_| fit.uses(track))
        };
        let own = (0..self.points.len()).filter(|&track| link(self, track) == Some(joint));
        let both: Vec<bool> = own
            .filter_map(|track| Some(link(other, track)? == joint))
            .collect();
        2 * both.iter().filter(|same| **same).count() >= both.len()
    }

    /// Whether a joint is in doubt or near to it. A wider turn shows its axis better, and it
    /// settles what a small turn leaves open.
    pub fn asks_for_wider_moves(&self) -> bool {
        (0..self.solved.len()).any(|joint| self.needs_another_look(joint))
    }

    /// The motors whose joints need another look, the least certain first. A loop counts for
    /// every motor.
    pub fn motors_in_doubt(&self) -> Vec<usize> {
        let doubted: Vec<usize> = (0..self.solved.len())
            .filter(|&joint| self.needs_another_look(joint))
            .collect();
        let has_doubted_loop = doubted.iter().any(|&joint| self.is_passive(joint));
        let unsure = |motor: usize| -> Option<f64> {
            let drives = |joint: usize| {
                let mut own = self.structure.drives[joint].iter();
                own.any(|(other, _)| *other == motor)
            };
            let own = doubted.iter().filter(|&&joint| drives(joint));
            let worst = own.map(|&joint| self.disagreement[joint]);
            let worst = worst.max_by(f64::total_cmp);
            worst.or(has_doubted_loop.then_some(0.0))
        };
        let mut motors: Vec<(usize, f64)> = (0..self.structure.notes.len())
            .filter_map(|motor| Some((motor, unsure(motor)?)))
            .collect();
        motors.sort_by(|a, b| b.1.total_cmp(&a.1));
        motors.into_iter().map(|(motor, _)| motor).collect()
    }

    fn may_be_driven_otherwise(&self, joint: usize) -> bool {
        let mut others = self.others.iter();
        others.any(|other| {
            other.is_passive(joint) != self.is_passive(joint) || !self.shares_link(other, joint)
        })
    }

    /// Whether the motor turns its joint through a gear.
    pub(crate) fn has_gear(&self, motor: usize) -> bool {
        self.geared[motor] && !self.screws[motor].slides() && !self.is_passive(motor)
    }

    /// A machine that only slides looks the same through many lenses, each with other
    /// angles between the axes. A joint that turns by a known angle sets the lens.
    fn only_slides(&self) -> bool {
        let mut solved = (0..self.solved.len())
            .filter(|&m| self.solved[m])
            .peekable();
        solved.peek().is_some() && solved.all(|m| self.screws[m].slides())
    }

    /// Whether a joint is in doubt or so near to it that more data should settle it.
    pub fn needs_another_look(&self, motor: usize) -> bool {
        const NEAR: f64 = 0.7;
        self.doubt(motor).is_some() || self.disagreement[motor] > NEAR * DISAGREE
    }

    fn disagrees(&self, motor: usize) -> bool {
        self.disagreement[motor] > DISAGREE
    }

    /// All joints share the camera and its lens. When most of them disagree, that
    /// shared part is wrong, and with it every joint.
    fn mostly_disagrees(&self) -> bool {
        let solved = || (0..self.solved.len()).filter(|&m| self.solved[m]);
        2 * solved().filter(|&m| self.disagrees(m)).count() > solved().count()
    }

    /// Whether the focal length of the first camera is uncertain. Every direction then is.
    fn has_unclear_lens(&self) -> bool {
        const UNCLEAR: f64 = 0.15;
        self.covariance
            .as_ref()
            .is_some_and(|covariance| covariance[(0, 0)].max(0.0).sqrt() > UNCLEAR)
            || (self.moves_several_parts() && self.has_unusual_lens())
    }

    /// Whether some camera got a lens that is not a usual one. The parts of one motor turn about
    /// parallel axes, which show the lens poorly. In pictures from a webcam of 55 degrees, right
    /// answers had views of 52 to 59 degrees, and the one with wrong directions had 36.
    pub(crate) fn has_unusual_lens(&self) -> bool {
        /// Focal lengths, as multiples of the picture width: views from 80 to 42 degrees.
        const USUAL: std::ops::RangeInclusive<f64> = 0.6..=1.3;
        let share = |lens: &Lens| lens.focal / (2.0 * lens.center[0]);
        !self.lenses.iter().all(|lens| USUAL.contains(&share(lens)))
    }

    /// Whether some motor moves more than one part.
    pub(crate) fn moves_several_parts(&self) -> bool {
        let drives = &self.structure.drives;
        (0..drives.len()).any(|joint| {
            self.is_passive(joint) || (0..joint).any(|other| drives[other] == drives[joint])
        })
    }

    /// Whether the answer needs a lens that webcams do not have. It then usually shows the
    /// mirror image of the arm.
    fn has_odd_lens(&self) -> bool {
        const CLEARLY: f64 = 0.1;
        (0..self.lenses.len()).any(|camera| focal_excess(self, camera).abs() > CLEARLY)
    }

    /// Whether a joint on the base is not understood although it moves a good part of
    /// the points. It may then carry the other joints without being seen to.
    fn has_unclear_base(&self) -> bool {
        const GOOD_PART: usize = 4;
        let base_of = |link: &Option<usize>| link.map(|link| self.structure.chain(link)[0]);
        let bases: Vec<usize> = self
            .structure
            .link_of_track
            .iter()
            .filter_map(base_of)
            .collect();
        (0..self.solved.len()).any(|motor| {
            let own = bases.iter().filter(|&&base| base == motor).count();
            self.solved[motor] && self.disagrees(motor) && GOOD_PART * own > bases.len()
        })
    }

    pub(crate) fn shared_size(&self) -> usize {
        self.pin_start(self.pins.len())
    }

    pub(crate) fn screw_start(&self, motor: usize) -> usize {
        self.lenses.len() * CAMERA_SIZE + motor * SCREW_SIZE
    }

    pub(crate) fn pin_start(&self, pin: usize) -> usize {
        self.lenses.len() * CAMERA_SIZE + self.screws.len() * SCREW_SIZE + pin * PIN_SIZE
    }

    /// Whether no motor drives the joint, so that only a loop moves it.
    pub fn is_passive(&self, joint: usize) -> bool {
        self.structure.drives.get(joint).is_some_and(Vec::is_empty)
    }

    /// Whether every joint that carries the track's point is solved.
    pub(crate) fn uses(&self, track: usize) -> bool {
        self.points[track].is_some()
            && self.structure.link_of_track[track]
                .is_some_and(|link| self.structure.chain(link).iter().all(|&m| self.solved[m]))
    }

    pub(crate) fn apply(&self, shared: &[f64], points: &[Option<Vector3<f64>>]) -> Self {
        let mut next = self.clone();
        for (camera, change) in shared
            .chunks(CAMERA_SIZE)
            .take(self.lenses.len())
            .enumerate()
        {
            let lens = &mut next.lenses[camera];
            lens.focal *= change[0].clamp(-0.5, 0.5).exp();
            lens.radial[0] += change[1];
            lens.radial[1] += change[2];
            let turn = UnitQuaternion::from_scaled_axis(Vector3::from_column_slice(&change[3..6]));
            let shift = Translation3::new(change[6], change[7], change[8]);
            next.to_camera[camera] = shift * turn * self.to_camera[camera];
        }
        for (motor, screw) in next.screws.iter_mut().enumerate() {
            let start = self.screw_start(motor);
            *screw = screw.adjusted([0, 1, 2, 3].map(|i| shared[start + i]));
            next.ratios[motor] *= shared[start + 4].clamp(-0.3, 0.3).exp();
        }
        for (index, pin) in next.pins.iter_mut().enumerate() {
            let start = self.pin_start(index);
            pin.axis = pin.axis.adjusted([0, 1, 2, 3].map(|i| shared[start + i]));
        }
        for (point, change) in next.points.iter_mut().zip(points) {
            if let (Some(point), Some(change)) = (point, change) {
                *point += change;
            }
        }
        next
    }

    /// Adds a joint that carries no points yet. Without motors it is passive.
    pub(crate) fn add_joint(
        &mut self,
        carrier: Option<usize>,
        drives: Vec<Share>,
        screw: Screw,
        ratio: f64,
    ) {
        self.structure.parent.push(carrier);
        self.structure.kinds.push(screw.kind);
        self.geared.push(!drives.is_empty() && ratio != 1.0);
        self.structure.drives.push(drives);
        self.screws.push(screw);
        self.ratios.push(ratio);
        self.solved.push(true);
        self.unclear_kind.push(false);
        self.rivals.push(None);
        self.disagreement.push(f64::INFINITY);
        self.covariance = None;
    }

    /// Puts tracks on the link of a joint, at the given places times `size`.
    pub(crate) fn carry(&mut self, joint: usize, tracks: &[usize], at: &[Point3<f64>], size: f64) {
        for (&track, place) in tracks.iter().zip(at) {
            self.structure.link_of_track[track] = Some(joint);
            self.points[track] = Some(place * size);
        }
    }

    /// Gives each axis by its place beside the points. A place far away on the axis is as good
    /// for a picture, but a pin there hardly holds the links together where they are.
    pub(crate) fn with_near_places(mut self) -> Self {
        if let Some(middle) = usual_place(&used_points(&self)) {
            let pins = self.pins.iter_mut().map(|pin| &mut pin.axis);
            for axis in self.screws.iter_mut().chain(pins) {
                *axis = axis.nearest_to(&middle);
            }
        }
        self
    }

    /// Changes the unit of length. Every picture stays the same.
    pub(crate) fn rescale(&mut self, factor: f64) {
        for place in &mut self.to_camera {
            place.translation.vector *= factor;
        }
        for (screw, ratio) in self.screws.iter_mut().zip(&mut self.ratios) {
            screw.through *= factor;
            if screw.slides() {
                *ratio *= factor;
            }
        }
        for pin in &mut self.pins {
            pin.axis.through *= factor;
        }
        for point in self.points.iter_mut().flatten() {
            *point *= factor;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use mechanism::JointKind;

    fn turning() -> Screw {
        Screw {
            kind: JointKind::Rotating,
            direction: Vector3::z_axis(),
            through: Point3::origin(),
        }
    }

    fn fit(disagreement: [f64; 3]) -> Fit {
        Fit {
            structure: Structure {
                parent: vec![None; 3],
                link_of_track: vec![],
                kinds: vec![],
                drives: vec![],
                notes: vec![],
            },
            lenses: vec![],
            to_camera: vec![],
            screws: vec![turning(); 3],
            pins: vec![],
            parallel: vec![],
            ratios: vec![1.0; 3],
            geared: vec![false; 3],
            solved: vec![true; 3],
            unclear_kind: vec![false; 3],
            rivals: vec![None; 3],
            points: vec![],
            disagreement: disagreement.to_vec(),
            is_strained: false,
            has_unknown_part: false,
            has_short_turn: false,
            others: vec![],
            pixel_error: 0.3,
            noise: 0.4,
            covariance: None,
        }
    }

    #[test]
    fn one_joint_in_doubt_leaves_the_others_known() {
        let fit = fit([0.02, 0.02, 0.5]);
        assert!(fit.doubt(0).is_none() && fit.doubt(2).is_some());
    }

    #[test]
    fn a_joint_of_unclear_kind_puts_what_it_carries_in_doubt() {
        let mut fit = fit([0.02; 3]);
        fit.structure.parent = vec![None, Some(0), None];
        fit.unclear_kind[0] = true;
        assert_eq!(fit.doubt(1), Some(TURNS_OR_SLIDES));
        assert!(fit.doubt(2).is_none());
    }

    #[test]
    fn a_machine_that_only_slides_has_no_known_directions() {
        let mut fit = fit([0.02; 3]);
        for screw in &mut fit.screws[..2] {
            screw.kind = JointKind::Sliding;
        }
        assert!(fit.doubt(0).is_none());
        fit.screws[2].kind = JointKind::Sliding;
        assert!((0..3).all(|motor| fit.doubt(motor).is_some()));
    }

    #[test]
    fn no_joint_is_known_when_most_disagree() {
        let fit = fit([0.02, 0.5, 0.5]);
        assert!((0..3).all(|motor| fit.doubt(motor).is_some()));
    }

    #[test]
    fn no_joint_is_known_with_a_lens_that_webcams_do_not_have() {
        let lens = |focal| Lens {
            focal,
            center: [640.0, 360.0],
            radial: [0.0, 0.0],
        };
        let with = |focal| Fit {
            lenses: vec![lens(focal)],
            ..fit([0.02; 3])
        };
        assert!(with(1200.0).doubt(0).is_none());
        assert!(with(2400.0).doubt(0).is_some());
    }

    #[test]
    fn no_joint_is_known_when_a_large_base_joint_is_unclear() {
        let mut fit = fit([0.5, 0.02, 0.02]);
        fit.structure.link_of_track = [[Some(0); 3], [Some(1); 3], [Some(2); 3]].concat();
        assert!(fit.doubt(1).is_some());
        fit.structure.link_of_track = [vec![Some(0)], vec![Some(1); 5]].concat();
        assert!(fit.doubt(1).is_none());
    }

    #[test]
    fn no_joint_is_known_when_a_part_is_strained_or_the_lens_is_unclear() {
        let strained = Fit {
            is_strained: true,
            ..fit([0.02; 3])
        };
        assert!(strained.doubt(0).is_some());
        let with = |variance| Fit {
            covariance: Some(DMatrix::from_element(1, 1, variance)),
            ..fit([0.02; 3])
        };
        assert!(with(0.0025).doubt(0).is_none());
        assert!(with(0.04).doubt(0).is_some());
    }

    #[test]
    fn no_joint_is_known_when_the_pictures_are_not_explained() {
        let fit = Fit {
            pixel_error: 0.9,
            ..fit([0.02; 3])
        };
        assert!((0..3).all(|motor| fit.doubt(motor).is_some()));
    }

    #[test]
    fn a_loop_with_a_lens_at_the_limit_or_another_answer_is_not_known() {
        let mut linkage = fit([0.0; 3]);
        linkage.structure.drives = (0..3).map(|motor| vec![(motor, 1.0)]).collect();
        linkage.lenses = vec![Lens {
            focal: 1200.0,
            center: [640.0, 360.0],
            radial: [0.0, 0.0],
        }];
        assert!(linkage.doubt(2).is_none());
        linkage.structure.drives[2] = vec![];
        assert!(linkage.doubt(2).is_none());
        let mut other = linkage.clone();
        other.structure.drives[2] = vec![(0, 1.0)];
        linkage.others.push(other);
        assert_eq!(linkage.doubt(2), Some(LOOP_OR_GEARS));
        assert!(linkage.asks_for_wider_moves());
        linkage.others.clear();
        linkage.lenses[0].focal = 1.61 * 1280.0;
        assert!((0..3).all(|joint| linkage.doubt(joint).is_some()));
    }

    #[test]
    fn a_joint_near_the_limit_of_a_plain_arm_asks_for_a_wider_turn() {
        let arm = |disagreement| {
            let mut arm = fit(disagreement);
            arm.structure.drives = (0..3).map(|motor| vec![(motor, 1.0)]).collect();
            arm.structure.notes = vec![None; 3];
            arm
        };
        assert!(!arm([0.0; 3]).asks_for_wider_moves());
        let near = arm([0.0, 0.8 * DISAGREE, 0.9 * DISAGREE]);
        assert!((0..3).all(|joint| near.doubt(joint).is_none()));
        assert!(near.asks_for_wider_moves());
        assert_eq!(near.motors_in_doubt(), [2, 1]);
    }
}
