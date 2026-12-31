//! The unknowns of the calculation, in one type: `Fit`.
//!
//! A `Fit` is a complete guess of the machine: the lens and place of each camera, the axis of
//! each joint, the gear ratios and the place of each followed point. The solver changes these
//! numbers step by step until the predicted pixels agree with the seen ones. All places are in
//! the frame of the first camera (x to the right, y down, z away from the camera) at the
//! reference pose. The unit of length is free, because pictures do not show the size of a
//! machine.
//!
//! This file also decides which joints must not be trusted, and says why in words for the user
//! (`Fit::doubt`).

use crate::{
    Pin, Screw, Structure,
    drives::Share,
    loops::PIN_SIZE,
    solver::focal_excess,
    wild_points::{used_points, usual_place},
};
use mechanism::Lens;
use nalgebra::{DMatrix, Isometry3, Point3, Translation3, UnitQuaternion, Vector3};

/// Unknowns of each lens: the focal length (as a logarithm) and two numbers for distortion,
/// which is how the lens bends the picture.
pub(crate) const LENS_SIZE: usize = 3;
/// Unknowns of the place of each camera: three for its turn and three for its shift.
const PLACE_SIZE: usize = 6;
/// All unknowns of one camera.
pub(crate) const CAMERA_SIZE: usize = LENS_SIZE + PLACE_SIZE;
/// Unknowns of each joint: two for the direction of its axis, two for the place of the axis and
/// one for the gear ratio (as a logarithm).
pub(crate) const SCREW_SIZE: usize = 5;

/// A complete guess of the machine and the cameras, with what is known about its quality. Lists
/// with one entry for each joint use the order of the joints in `structure`.
#[derive(Clone, Debug)]
pub struct Fit {
    /// Which joint carries which, which motors drive it, and which link each track is on.
    pub structure: Structure,
    /// The lens of each camera.
    pub lenses: Vec<Lens>,
    /// Takes a point from the frame of the first camera to the frame of each camera.
    pub to_camera: Vec<Isometry3<f64>>,
    /// The axis of each joint at the reference pose.
    pub screws: Vec<Screw>,
    /// The pins that close rings of links (loops).
    pub pins: Vec<Pin>,
    /// Pairs of joints whose axes are held parallel during the calculation.
    pub parallel: Vec<[usize; 2]>,
    /// Joint movement for each unit of motor movement. It is always positive: the direction of
    /// the axis shows which way the joint goes. A sliding joint moves by a length, so its ratio
    /// has the unit of length of the fit.
    pub ratios: Vec<f64>,
    /// Whether the ratio of each turning joint is an unknown. Otherwise the joint turns exactly
    /// as far as its motor.
    pub geared: Vec<bool>,
    /// Whether each joint was seen well enough to calculate it. The axis of a joint that is not
    /// solved has no meaning.
    pub solved: Vec<bool>,
    /// Whether each joint could turn as well as slide, because the pictures do not show which.
    pub unclear_kind: Vec<bool>,
    /// For a joint with a second possible answer (a mirror image), the angle between the two
    /// axes in radians.
    pub rivals: Vec<Option<f64>>,
    /// The place of the point of each track at the reference pose. `None` when the point was
    /// dropped or never placed.
    pub points: Vec<Option<Point3<f64>>>,
    /// How far apart (radians) different parts of the data put the axis of each joint. Infinite
    /// when it was not checked or cannot be checked. See `agreement`.
    pub disagreement: Vec<f64>,
    /// Whether the points of each joint lie so near its axis in the picture that a slip of all of
    /// them by a pixel would tilt the axis too much, or whether its points slip or drift along the
    /// part. See `picture_size`, `common_slip` and `shared_drift`.
    pub too_small: Vec<bool>,
    /// Whether each joint is on a branch whose size and distance no picture shows. See
    /// `loose_branches`.
    pub loose: Vec<bool>,
    /// Whether each joint is one of two neighbors that the answer does not explain where both moved.
    /// They are probably in the wrong order. See `both_moved`.
    pub unexplained_pair: Vec<bool>,
    /// Whether one joint seems to stand for several joints that were not found: it got a very
    /// slow gear and still misses its points. Such a joint also makes the camera wrong.
    pub is_strained: bool,
    /// Whether some points move together in a way that no joint explains.
    pub has_unknown_part: bool,
    /// Whether the motor of a linkage (several parts on one motor) turned too little to show
    /// how the parts are connected.
    pub has_short_turn: bool,
    /// Only for a flat ring (see `flat_ring`): how far apart (radians) different parts of the
    /// data put the tilt that all axes share. `disagreement` then holds only the rest.
    pub shared_tilt: Option<f64>,
    /// Other machines that explain the pictures nearly as well: a closed ring in place of gears
    /// or the other way around, a mirror image, or two neighboring joints in the other order.
    pub others: Vec<Fit>,
    /// The usual (middle) distance between seen and predicted pixels.
    pub pixel_error: f64,
    /// The usual error of the point tracker, in pixels.
    pub noise: f64,
    /// The covariance (how uncertain each number is, and how the errors depend on each other)
    /// of the camera, joint and pin unknowns, in the order of `apply`. `None` when it was not
    /// calculated for the present numbers.
    pub covariance: Option<DMatrix<f64>>,
    /// For each joint, why it was in doubt before measured facts were used, when these facts
    /// say too little about its axis to end the doubt (see `refine_with`). Empty without facts.
    pub unproven: Vec<Option<&'static str>>,
}

/// The largest difference (radians, 3 degrees) between the axes that parts of the data give for
/// one joint, for a joint that counts as known. In 89 runs with real arm shapes, 507 joints
/// were below this limit and none was wrong by more than 4 degrees. The first joint that was
/// wrong by more than 5 degrees had a difference of 4.2 degrees.
pub(crate) const DISAGREE: f64 = 0.0524;

/// The largest tilt (radians, 6 degrees) that parts of the data may put between the planes of a
/// flat ring. It turns the whole machine, so it hardly changes how the parts move against each
/// other. In 22 of 24 recordings of four-bar linkages, with a tilt of up to 9.7 degrees, no axis
/// was wrong by more than 3.4 degrees and no passive joint by more than 1.2 degrees. Other checks
/// (an unusual lens, a part that nothing explains) reject the two others.
const MOST_TILT: f64 = 0.105;

/// An answer whose usual pixel error is more than this many times the tracking error does not
/// explain the pictures. Right answers for arms with real shapes had errors of up to 1.9 times
/// the tracking error. Answers for bare arms made of plain bars had at least 2 times.
const UNEXPLAINED: f64 = 2.0;

/// The reason for a joint whose kind (turn or slide) is not known.
const TURNS_OR_SLIDES: &str =
    "the motion is too small to tell whether this part turns or slides; let it move farther";

/// The reason for a joint when it is not known whether a motor or a closed ring moves it.
pub(crate) const LOOP_OR_GEARS: &str =
    "a closed loop and gears explain this part equally well; let the motor move farther";

/// The reason for a joint when it is not known which of two joints carries the other.
const UNCLEAR_ORDER: &str =
    "it is not clear which of two joints carries the other; let both motors move farther";

/// The reason for a joint whose points lie too near its axis in the picture, or are so inexact
/// that a common slip would turn the axis too far.
const TOO_SMALL: &str = "this part is too small or too plain in the picture; move the camera closer, use larger pictures or add a sticker";

/// The reason for a linkage after a small turn. On a short arc, a part that turns slower looks
/// the same as a part that is tilted more.
const SHORT_TURN: &str =
    "the motor turned too little to show how its parts are connected; let it move farther";

/// The reason for a branch that only one camera sees.
pub(crate) const LOOSE: &str =
    "one camera cannot tell how large and how far away this part is; add a second camera";

/// The reason for a machine on which every part slides.
pub(crate) const ONLY_SLIDES: &str =
    "every part only slides, so the pictures do not show the true directions";

impl Fit {
    /// Returns why a joint must not be trusted, in words for the user, or `None` when it can
    /// be. `motor` is the number of the joint. Most reasons also count when they hold for a
    /// joint that carries this one, because its error then moves this joint too.
    pub fn doubt(&self, motor: usize) -> Option<&'static str> {
        let is_too_small = |&joint: &usize| self.too_small[joint];
        let chain = self.structure.chain(motor);
        self.doubt_from_motion(motor)
            .or_else(|| chain.iter().any(is_too_small).then_some(TOO_SMALL))
            .or_else(|| self.loose[motor].then_some(LOOSE))
    }

    /// Returns the reason for doubt that more moves could settle, if there is one.
    fn doubt_from_motion(&self, motor: usize) -> Option<&'static str> {
        let chain = self.structure.chain(motor);
        if chain.iter().any(|&m| !self.solved[m]) {
            Some("the camera cannot see this part well enough")
        } else if chain.iter().any(|&m| self.unclear_kind[m]) {
            Some(TURNS_OR_SLIDES)
        } else if self.has_short_turn {
            Some(SHORT_TURN)
        } else if self.has_unclear_order(motor) || chain.iter().any(|&m| self.unexplained_pair[m]) {
            Some(UNCLEAR_ORDER)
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
        } else if !self.explains(self.pixel_error)
            || self.mostly_disagrees()
            || self.has_unclear_base()
            || chain.iter().any(|&m| self.disagrees(m))
        {
            Some("the surface is too plain to follow; add a sticker or a few pen marks")
        } else if self.rivals[motor].is_some() {
            Some("two answers fit equally well; move the camera to the side")
        } else {
            let unproven = |&m: &usize| self.unproven.get(m).copied().flatten();
            chain.iter().find_map(unproven)
        }
    }

    /// Returns whether another answer has at least half of the points of a link on the link
    /// with the same number. Points that one of the two answers does not use do not count.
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

    /// Returns whether the answer has a place for every view and every point of `seen`. It has not
    /// when a camera was bumped since: the camera then got a new view with new points, and
    /// `refine` and `examine` cannot go on from this answer.
    pub fn covers(&self, seen: &crate::Observations) -> bool {
        self.points.len() == seen.tracks.len() && self.lenses.len() == seen.picture_sizes.len()
    }

    /// Returns whether some joint is in doubt or near to it. The motors should then turn
    /// farther: a wide turn shows an axis better, and it settles questions that a small turn
    /// leaves open.
    pub fn asks_for_wider_moves(&self) -> bool {
        (0..self.solved.len()).any(|joint| self.needs_another_look(joint))
    }

    /// Returns the motors whose joints need another look, the least certain first. When a
    /// passive joint is in doubt, every motor is in the list, because no motor belongs to that
    /// joint.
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

    /// Returns whether the answer explains the pictures with one joint for each motor, and nothing
    /// speaks for another division into parts. A wrong division can look right at first when one
    /// motor moves several parts, so an answer with such a motor does not count as sure.
    pub fn is_sure_of_parts(&self) -> bool {
        let is_settled = !(self.is_strained || self.has_unknown_part || self.has_short_turn);
        is_settled
            && self.explains(self.pixel_error)
            && !self.moves_several_parts()
            && !(0..self.solved.len()).any(|joint| self.may_be_driven_otherwise(joint))
    }

    /// Returns whether an answer with this usual pixel error explains the pictures.
    pub fn explains(&self, pixel_error: f64) -> bool {
        pixel_error <= UNEXPLAINED * self.noise
    }

    /// Returns whether one of the other possible machines has the same joints on the same motors,
    /// but reaches this joint from the base in another order.
    fn has_unclear_order(&self, joint: usize) -> bool {
        self.others.iter().any(|other| {
            other.structure.drives == self.structure.drives
                && other.structure.chain(joint) != self.structure.chain(joint)
        })
    }

    /// Returns whether one of the other possible machines moves this joint in another way
    /// (motor or closed ring), or puts its points on another part.
    fn may_be_driven_otherwise(&self, joint: usize) -> bool {
        let mut others = self.others.iter();
        others.any(|other| {
            other.is_passive(joint) != self.is_passive(joint) || !self.shares_link(other, joint)
        })
    }

    /// Returns whether the gear ratio of this turning joint is an unknown of the calculation.
    pub(crate) fn has_gear(&self, motor: usize) -> bool {
        self.geared[motor] && !self.screws[motor].slides() && !self.is_passive(motor)
    }

    /// Returns whether every solved joint slides. Such a machine looks the same through many
    /// lenses, each with other angles between the axes. Only a joint that turns by a known
    /// angle shows the lens.
    fn only_slides(&self) -> bool {
        let mut solved = (0..self.solved.len())
            .filter(|&m| self.solved[m])
            .peekable();
        solved.peek().is_some() && solved.all(|m| self.screws[m].slides())
    }

    /// Returns whether a joint is in doubt, or so near to the limit that more data should
    /// settle it. More moves do not make a part larger in the picture, so that reason does not
    /// count.
    pub fn needs_another_look(&self, motor: usize) -> bool {
        /// A joint is near the limit from this share of `DISAGREE` on.
        const NEAR: f64 = 0.7;
        self.doubt_from_motion(motor).is_some()
            || self.disagreement[motor] > NEAR * DISAGREE
            || self.shared_tilt.is_some_and(|tilt| tilt > NEAR * MOST_TILT)
    }

    /// Returns whether different parts of the data put the axis of the joint too far apart.
    fn disagrees(&self, motor: usize) -> bool {
        self.disagreement[motor] > DISAGREE || self.shared_tilt.is_some_and(|tilt| tilt > MOST_TILT)
    }

    /// Returns how uncertain the direction of an axis is (radians), as far as parts of the data
    /// show it.
    pub(crate) fn direction_apart(&self, joint: usize) -> f64 {
        self.disagreement[joint].max(self.shared_tilt.unwrap_or(0.0))
    }

    /// Returns whether most solved joints disagree. All joints share the cameras and their
    /// lenses, so a wrong camera is then the likely cause, and no joint can be trusted.
    fn mostly_disagrees(&self) -> bool {
        let solved = || (0..self.solved.len()).filter(|&m| self.solved[m]);
        2 * solved().filter(|&m| self.disagrees(m)).count() > solved().count()
    }

    /// Returns whether the lens is uncertain. Every direction then is uncertain too. This is so
    /// when the focal length of the first camera has a large error, or when a linkage gave an
    /// unusual lens. For a flat ring seen by one camera, `agreement` already checked that the
    /// lens does not matter. Two cameras show the lens well, so an unusual one means an error.
    fn has_unclear_lens(&self) -> bool {
        /// Largest usual error of the focal length, as a share of it.
        const UNCLEAR: f64 = 0.15;
        let is_checked = self.shared_tilt.is_some() && self.lenses.len() == 1;
        !is_checked
            && (self
                .covariance
                .as_ref()
                .is_some_and(|covariance| covariance[(0, 0)].max(0.0).sqrt() > UNCLEAR)
                || (self.moves_several_parts() && self.has_unusual_lens()))
    }

    /// Returns whether some camera got a focal length that webcams seldom have. The parts on
    /// one motor turn about parallel axes, which show the lens poorly. In pictures from a
    /// webcam with a view of 55 degrees, right answers had views of 52 to 59 degrees, and the
    /// one with wrong directions had 36.
    pub(crate) fn has_unusual_lens(&self) -> bool {
        /// Focal lengths, as multiples of the picture width: views from 80 to 42 degrees.
        const USUAL: std::ops::RangeInclusive<f64> = 0.6..=1.3;
        let share = |lens: &Lens| lens.focal / (2.0 * lens.center[0]);
        !self.lenses.iter().all(|lens| USUAL.contains(&share(lens)))
    }

    /// Returns whether some motor moves more than one part, through a closed ring or through
    /// gears.
    pub(crate) fn moves_several_parts(&self) -> bool {
        let drives = &self.structure.drives;
        (0..drives.len()).any(|joint| {
            self.is_passive(joint) || (0..joint).any(|other| drives[other] == drives[joint])
        })
    }

    /// Returns whether some camera got a lens that is clearly outside the range of webcams. The
    /// answer is then usually the mirror image of the machine.
    fn has_odd_lens(&self) -> bool {
        /// Distance of the focal length from the range, as a logarithm: about 10 percent.
        const CLEARLY: f64 = 0.1;
        (0..self.lenses.len()).any(|camera| focal_excess(self, camera).abs() > CLEARLY)
    }

    /// Returns whether a joint on the base disagrees although more than a quarter of the points
    /// are on its branch. It may then carry other joints without a sign of it, so no joint can
    /// be trusted.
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

    /// Returns the number of shared unknowns: all of the cameras, joints and pins. The places
    /// of the points are not among them.
    pub(crate) fn shared_size(&self) -> usize {
        self.pin_start(self.pins.len())
    }

    /// Returns the index of the first unknown of a joint in the list of shared unknowns.
    /// `motor` is the number of the joint.
    pub(crate) fn screw_start(&self, motor: usize) -> usize {
        self.lenses.len() * CAMERA_SIZE + motor * SCREW_SIZE
    }

    /// Returns the index of the first unknown of a pin in the list of shared unknowns.
    pub(crate) fn pin_start(&self, pin: usize) -> usize {
        self.lenses.len() * CAMERA_SIZE + self.screws.len() * SCREW_SIZE + pin * PIN_SIZE
    }

    /// Returns whether no motor drives the joint, so that only a closed ring of links moves it.
    pub fn is_passive(&self, joint: usize) -> bool {
        self.structure.drives.get(joint).is_some_and(Vec::is_empty)
    }

    /// Returns whether the track takes part in the calculation: its point has a place, and
    /// every joint between the base and its link is solved.
    pub(crate) fn uses(&self, track: usize) -> bool {
        self.points[track].is_some()
            && self.structure.link_of_track[track]
                .is_some_and(|link| self.structure.chain(link).iter().all(|&m| self.solved[m]))
    }

    /// Returns the fit after one step of the solver. `shared` holds a change for each shared
    /// unknown: the cameras first, then the joints, then the pins. `points` holds the shift of
    /// each point. The changes of focal length and gear ratio are limited, so that one bad step
    /// cannot spoil them.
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

    /// Adds a joint at the end of the list, which carries no points yet. `carrier` is the joint
    /// that carries it, and `ratio` its movement for each unit of motor movement. Without
    /// `drives` it is passive. The new joint counts as solved but not as checked.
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
        self.too_small.push(false);
        self.loose.push(false);
        self.unexplained_pair.push(false);
        self.covariance = None;
    }

    /// Puts tracks on the link of a joint. `at` holds the place of each point, and `size` is a
    /// factor for all of them.
    pub(crate) fn carry(&mut self, joint: usize, tracks: &[usize], at: &[Point3<f64>], size: f64) {
        for (&track, place) in tracks.iter().zip(at) {
            self.structure.link_of_track[track] = Some(joint);
            self.points[track] = Some(place * size);
        }
    }

    /// Returns the same fit, with every axis given by its place nearest the middle of the
    /// points. For a picture, a place far away on the same axis is as good. But a pin is
    /// checked near that place, and far away it would hardly hold the links together where they
    /// are.
    pub(crate) fn with_near_places(mut self) -> Self {
        if let Some(middle) = usual_place(&used_points(&self)) {
            let pins = self.pins.iter_mut().map(|pin| &mut pin.axis);
            for axis in self.screws.iter_mut().chain(pins) {
                *axis = axis.nearest_to(&middle);
            }
        }
        self
    }

    /// Multiplies all lengths by `factor`. Every predicted picture stays the same.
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
            too_small: vec![false; 3],
            loose: vec![false; 3],
            unexplained_pair: vec![false; 3],
            is_strained: false,
            has_unknown_part: false,
            has_short_turn: false,
            shared_tilt: None,
            others: vec![],
            pixel_error: 0.3,
            noise: 0.4,
            covariance: None,
            unproven: vec![],
        }
    }

    #[test]
    fn one_joint_in_doubt_leaves_the_others_known() {
        let fit = fit([0.02, 0.02, 0.5]);
        assert!(fit.doubt(0).is_none() && fit.doubt(2).is_some());
    }

    #[test]
    fn an_unproven_joint_keeps_its_doubt_and_passes_it_on() {
        let mut fit = fit([0.02; 3]);
        fit.structure.parent = vec![None, Some(0), None];
        fit.unproven = vec![Some("why"), None, None];
        assert_eq!(
            [0, 1, 2].map(|j| fit.doubt(j)),
            [Some("why"), Some("why"), None]
        );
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
    fn more_moves_do_not_help_a_part_that_is_too_small() {
        let mut fit = fit([0.02; 3]);
        fit.structure.parent = vec![None, Some(0), None];
        fit.too_small[0] = true;
        assert_eq!(fit.doubt(1), Some(TOO_SMALL));
        assert!(fit.doubt(2).is_none());
        assert!(!fit.needs_another_look(0));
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
    fn an_answer_with_a_doubted_joint_can_be_sure_of_its_parts() {
        let with_drives = |motors: [usize; 3]| {
            let mut fit = fit([0.02, 0.02, 0.5]);
            fit.structure.drives = motors.map(|motor| vec![(motor, 1.0)]).to_vec();
            fit
        };
        let sure = with_drives([0, 1, 2]);
        assert!(sure.doubt(2).is_some() && sure.is_sure_of_parts());
        assert!(!with_drives([0, 0, 1]).is_sure_of_parts());
        let unexplained = Fit {
            pixel_error: 0.9,
            ..sure.clone()
        };
        assert!(!unexplained.is_sure_of_parts());
        let strained = Fit {
            is_strained: true,
            ..sure
        };
        assert!(!strained.is_sure_of_parts());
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

    #[test]
    fn a_pair_that_is_not_explained_and_all_beyond_it_are_in_doubt() {
        let mut arm = fit([0.0; 3]);
        arm.structure.parent = vec![None, Some(0), Some(1)];
        arm.structure.drives = (0..3).map(|motor| vec![(motor, 1.0)]).collect();
        arm.unexplained_pair[1] = true;
        assert_eq!(
            [0, 1, 2].map(|joint| arm.doubt(joint)),
            [None, Some(UNCLEAR_ORDER), Some(UNCLEAR_ORDER)]
        );
        assert!(arm.asks_for_wider_moves());
    }

    #[test]
    fn two_joints_in_an_unclear_order_and_all_beyond_them_are_in_doubt() {
        let mut arm = Fit {
            structure: Structure {
                parent: vec![None, Some(0), Some(1)],
                drives: (0..3).map(|motor| vec![(motor, 1.0)]).collect(),
                ..fit([0.0; 3]).structure
            },
            ..fit([0.0; 3])
        };
        assert!((0..3).all(|joint| arm.doubt(joint).is_none()));
        let mut other = arm.clone();
        other.structure.parent = vec![None, Some(2), Some(0)];
        arm.others.push(other);
        assert_eq!(
            [0, 1, 2].map(|joint| arm.doubt(joint)),
            [None, Some(UNCLEAR_ORDER), Some(UNCLEAR_ORDER)]
        );
        assert!(arm.asks_for_wider_moves());
    }
}
