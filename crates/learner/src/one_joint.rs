//! Chooses the poses that show one joint, which a person picked, as well as possible.
//!
//! Each round has two parts. First the motor of the joint turns far to both sides. Then it turns
//! together with the joint that carries it, and with one that it carries. In each pose the other
//! motors stand where the camera sees the joint best. After a round, the machine is solved again.
//! The usual checks decide whether the joint is known, and then the search ends.

use crate::{
    again::Earlier,
    doubts::neighbors,
    explore::{ELSEWHERE, Explorer},
    look::LearnError,
    places::{PLACES, best_placed, random_pose, turned_pairs},
    wider::{USUAL, way_out},
};
use device::MotorId;
use estimator::{Fit, Observations, examine, find_structure, fit};
use rand::{SeedableRng, rngs::StdRng};
use std::collections::VecDeque;

/// Most rounds for one joint. A round takes one to two minutes.
const ROUNDS: usize = 3;
/// Most neighbors that turn together with the joint: its carrier and one that it carries.
const NEIGHBORS: usize = 2;

/// The explorer for one joint. It always goes one round, also when the joint is already known.
pub struct JointExplorer {
    motor: usize,
    /// Usual tracking error in pixels.
    noise: f64,
    rng: StdRng,
    /// Rounds that may still begin.
    rounds: usize,
    /// Poses of the present round far out, and those within the usual reach.
    wide: VecDeque<Vec<f64>>,
    near: VecDeque<Vec<f64>>,
    /// What the second part of the round has to plan. `None` once it is planned.
    second_part: Option<SecondPart>,
    /// The newest answer.
    answer: Option<Fit>,
    /// A copy of it, until somebody asks for it.
    fresh: Option<Fit>,
}

/// The part of a round within the usual reach.
struct SecondPart {
    /// Whether the motor turned far. If not, it turns alone within the reach.
    went_far: bool,
    neighbors: Vec<usize>,
}

impl JointExplorer {
    /// For the joint that `motor` drives. `noise` is the usual tracking error in pixels, and
    /// `seed` fixes the random poses. Fails when the earlier run had no such motor.
    pub fn new(
        earlier: &Earlier,
        motor: &MotorId,
        noise: f64,
        seed: u64,
    ) -> Result<Self, LearnError> {
        let number = earlier.motors.iter().position(|other| other == motor);
        Ok(Self {
            motor: number.ok_or_else(|| LearnError::NoSuchMotor(motor.clone()))?,
            noise,
            rng: StdRng::seed_from_u64(seed),
            rounds: ROUNDS,
            wide: VecDeque::new(),
            near: VecDeque::new(),
            second_part: None,
            answer: None,
            fresh: None,
        })
    }

    /// Solves the machine with all data so far. The structure of the last answer is tried first,
    /// because that is quick. When it leaves the joint in doubt, the search starts afresh.
    fn solve(&mut self, seen: &Observations) {
        // An answer from before a camera was bumped does not know the new points.
        let last = self.answer.take().filter(|answer| answer.covers(seen));
        let last = last.map(|answer| examine(&answer, seen, self.noise));
        self.answer = last
            .filter(|answer| self.is_known(answer))
            .or_else(|| fit(seen, &find_structure(seen, self.noise), self.noise).ok());
        self.fresh.clone_from(&self.answer);
    }

    /// Whether the joint needs no other look. These are the checks of the usual learning run.
    fn is_known(&self, answer: &Fit) -> bool {
        let joint = answer.structure.joint_of(self.motor);
        joint.is_some_and(|joint| !answer.needs_another_look(joint))
    }

    /// Turns the motor by `turn` to both sides. For each side, the other motors go to the best of
    /// several places within `elsewhere` of their start.
    fn both_ways(&mut self, seen: &Observations, turn: f64, elsewhere: f64) -> Vec<Vec<f64>> {
        let start = &seen.motors[0];
        let turned = |turn: f64| {
            let places = (0..PLACES).map(|_| random_pose(&mut self.rng, start, elsewhere));
            // Without an answer, the first place is taken, where the others stay at their start.
            let mut poses: Vec<Vec<f64>> = [start.clone()].into_iter().chain(places).collect();
            for pose in &mut poses {
                pose[self.motor] = start[self.motor] + turn;
            }
            best_placed(self.answer.as_ref(), seen, self.noise, self.motor, poses)
        };
        [turn, -turn].map(turned).into()
    }

    /// Begins a round: plans the far turns, and notes what the second part has to do.
    fn begin_round(&mut self, seen: &Observations, widest: f64) {
        let structure = match &self.answer {
            Some(answer) => answer.structure.clone(),
            None => find_structure(seen, self.noise),
        };
        let unsure = |motor: usize| match (&self.answer, structure.joint_of(motor)) {
            (Some(answer), Some(joint)) => answer.disagreement[joint],
            _ => f64::INFINITY,
        };
        let neighbors = partners(self.motor, &structure.carriers_of_motors(), unsure);
        let way = way_out(&structure, seen, self.motor);
        self.second_part = Some(SecondPart {
            went_far: way.is_some(),
            neighbors,
        });
        if let Some(share) = way {
            let elsewhere = ELSEWHERE * USUAL * widest;
            self.wide = self.both_ways(seen, share * widest, elsewhere).into();
        }
    }
}

impl Explorer for JointExplorer {
    fn farther(&mut self, seen: &Observations, widest: f64) -> Option<Vec<f64>> {
        let is_between = self.wide.is_empty() && self.near.is_empty();
        if is_between && self.second_part.is_none() && self.rounds > 0 {
            self.solve(seen);
            let is_first = self.rounds == ROUNDS;
            if !is_first && self.answer.as_ref().is_some_and(|fit| self.is_known(fit)) {
                self.rounds = 0;
                return None;
            }
            self.rounds -= 1;
            self.begin_round(seen, widest);
        }
        self.wide.pop_front()
    }

    fn next(&mut self, seen: &Observations, reach: f64) -> Option<Vec<f64>> {
        if let Some(part) = self.second_part.take() {
            if !part.went_far {
                self.near = self.both_ways(seen, reach, reach).into();
            }
            for other in part.neighbors {
                let (answer, pair) = (self.answer.as_ref(), (self.motor, other));
                let turned = turned_pairs(answer, seen, self.noise, pair, reach, &mut self.rng);
                self.near.extend(turned);
            }
        }
        self.near.pop_front()
    }

    fn answer(&mut self) -> Option<Fit> {
        self.fresh.take()
    }

    fn planned(&mut self) -> Option<Vec<f64>> {
        let is_planned = self.second_part.is_none();
        let near = || is_planned.then(|| self.near.pop_front()).flatten();
        self.wide.pop_front().or_else(near)
    }
}

/// The motors that turn together with `motor`: the one that carries it, and the least certain of
/// those that it carries. `parent` names the carrier of each motor.
fn partners(motor: usize, parent: &[Option<usize>], unsure: impl Fn(usize) -> f64) -> Vec<usize> {
    let mut near = neighbors(motor, parent);
    let rank = |other: usize| (parent[motor] == Some(other), unsure(other));
    near.sort_by(|&a, &b| {
        let ((a_carries, a), (b_carries, b)) = (rank(a), rank(b));
        b_carries.cmp(&a_carries).then(b.total_cmp(&a))
    });
    near.truncate(NEIGHBORS);
    near
}

#[cfg(test)]
mod tests {
    use super::*;
    use estimator::Track;
    use nalgebra::Point3;
    use sim::{ArmDesign, SurfacePoint, random_arm, see_points, surface_points, webcam};

    const SIZE: [u32; 2] = [1280, 720];
    const REACH: f64 = 0.45;
    const WIDEST: f64 = 2.4;

    /// An arm that one camera sees exactly.
    struct Watch {
        design: ArmDesign,
        points: Vec<SurfacePoint>,
        seen: Observations,
    }

    impl Watch {
        /// Each joint moved alone, as after the opening of a view.
        fn new() -> Self {
            let design = random_arm(3, 3);
            let points = surface_points(&design, 30, 3);
            let mut watch = Self {
                seen: Observations {
                    picture_sizes: vec![SIZE.map(f64::from)],
                    motors: vec![],
                    tracks: vec![Track::new(0, vec![]); points.len()],
                },
                design,
                points,
            };
            watch.look(vec![0.0; 3]);
            for joint in 0..3 {
                for turn in [-0.45, -0.3, -0.15, 0.15, 0.3, 0.45] {
                    let mut pose = vec![0.0; 3];
                    pose[joint] = turn;
                    watch.look(pose);
                }
            }
            watch
        }

        fn look(&mut self, pose: Vec<f64>) {
            let eye = Point3::new(0.9, -0.5, 0.6);
            let camera = webcam("test", eye, Point3::new(0.0, 0.0, 0.25), 60.0, SIZE);
            let size = SIZE.map(f64::from);
            let places = see_points(&self.design, &camera, size, &pose, &self.points);
            for (track, place) in self.seen.tracks.iter_mut().zip(places) {
                track.pixels.push(place);
            }
            self.seen.motors.push(pose);
        }

        /// Goes where the explorer asks, in the order of the learning routine.
        fn follow(&mut self, explorer: &mut JointExplorer) -> Vec<Vec<f64>> {
            let mut poses = vec![];
            loop {
                let seen = &self.seen;
                let pose = explorer
                    .farther(seen, WIDEST)
                    .or_else(|| explorer.next(seen, REACH))
                    .or_else(|| explorer.farther(seen, WIDEST));
                let Some(pose) = pose else { return poses };
                poses.push(pose.clone());
                self.look(pose);
            }
        }
    }

    fn explorer(motor: usize) -> JointExplorer {
        let earlier = Earlier {
            seen: Observations::default(),
            motors: (0..3).map(|motor| MotorId(motor.to_string())).collect(),
            ranges: vec![[f64::NEG_INFINITY, f64::INFINITY]; 3],
        };
        JointExplorer::new(&earlier, &MotorId(motor.to_string()), 0.4, 1).unwrap()
    }

    #[test]
    fn a_joint_that_is_seen_exactly_needs_one_round() {
        let mut watch = Watch::new();
        let poses = watch.follow(&mut explorer(1));
        // Far to both sides, then four mixes with the carrier and four with the carried joint.
        assert_eq!(poses.len(), 2 + 4 + 4);
        assert_eq!([poses[0][1], poses[1][1]], [1.2, -1.2]);
        assert!(poses[2..].iter().all(|pose| pose[1].abs() < REACH));
        let turned = |motor: usize| {
            let own = poses[2..].iter().map(move |pose| pose[motor].abs());
            own.filter(|turn| (turn - 0.7 * REACH).abs() < 1e-9).count()
        };
        assert_eq!([0, 1, 2].map(turned), [4, 8, 4]);
    }

    #[test]
    fn a_joint_that_stays_in_doubt_ends_after_the_last_round() {
        let mut watch = Watch::new();
        // No camera sees the last motor move anything, so nothing can end the doubt.
        for track in &mut watch.seen.tracks {
            let start = track.pixels[0];
            track.pixels.fill(start);
        }
        let mut explorer = explorer(2);
        let mut poses = 0;
        while let Some(pose) = explorer
            .farther(&watch.seen, WIDEST)
            .or_else(|| explorer.next(&watch.seen, REACH))
            .or_else(|| explorer.farther(&watch.seen, WIDEST))
        {
            assert!(pose.iter().all(|at| at.abs() <= WIDEST));
            poses += 1;
            assert!(poses < 100, "the search does not end");
            watch.seen.motors.push(pose);
            for track in &mut watch.seen.tracks {
                track.pixels.push(track.pixels[0]);
            }
        }
        assert_eq!(explorer.rounds, 0);
        assert_eq!(poses, ROUNDS * (2 + 4));
    }

    #[test]
    fn a_motor_that_the_earlier_run_did_not_have_is_an_error() {
        let earlier = Earlier {
            seen: Observations::default(),
            motors: vec![MotorId("1".into())],
            ranges: vec![[f64::NEG_INFINITY, f64::INFINITY]],
        };
        let other = MotorId("7".into());
        let error = JointExplorer::new(&earlier, &other, 0.4, 1).err();
        assert_eq!(error, Some(LearnError::NoSuchMotor(other)));
    }

    #[test]
    fn the_carrier_comes_first_and_then_the_least_certain_carried_joint() {
        let hand = [None, Some(0), Some(1), Some(1), Some(1)];
        let unsure = [0.0, 0.0, 0.1, 0.3, 0.2];
        assert_eq!(partners(1, &hand, |motor| unsure[motor]), [0, 3]);
        assert_eq!(partners(4, &hand, |motor| unsure[motor]), [1]);
        assert!(partners(0, &[None], |_| 0.0).is_empty());
    }
}
