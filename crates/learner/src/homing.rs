//! Keeps the counts of open-loop motors honest while the machine is watched.
//!
//! A motor that only counts its steps does not notice when it loses some. So after each move the
//! machine goes back to the reference pose, and the followed points must be where they were in the
//! first picture. When they are not, a motor lost steps on the way. The looks of that move are
//! then thrown away, because nothing tells at which look it happened. The motor turns until the
//! points are back in their places, its count is corrected, and the move is made again.
//!
//! So every look that is kept lies between two looks at a machine that surely stood at the
//! reference pose.
//!
//! Motors that measure their position are never checked, and without a motor that counts nothing
//! here runs.

use crate::{
    free_way::FreeWay,
    lane::Lane,
    look::LearnError,
    rest::Rest,
    start_look::StartLook,
    step_check::{Places, Response, Stand},
    watcher::Watcher,
};
use vision::{Gray, Steady};

/// Tries for one move. Steps that are lost on the first two mean that something is in the way, and
/// the last one stays clear of it.
const TRIES: usize = 3;
/// Most looks while the machine turns back toward the reference pose, and most tries to learn how a
/// motor moves the points.
const ROUNDS: usize = 8;
/// Lost steps that no look shows may be this share of the farthest move of the motor. For the usual
/// move of 0.45 radians these are 3 degrees, as much as parts of the data may disagree about an axis.
const HIDDEN: f64 = 0.116;

/// What the learning knows about the motors that count.
pub(crate) struct Homing {
    /// Whether each motor counts its steps.
    counts: Vec<bool>,
    response: Response,
    /// The clearest look at the reference pose with the present views.
    best: Option<Stand>,
    /// How often each motor was found away from its count.
    slips: Vec<usize>,
    free: FreeWay,
}

/// What the check of the counts tells at the end. Both lists have one entry for each motor.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Counted {
    /// How often each motor lost steps while it was watched. The data is corrected for it.
    pub slips: Vec<usize>,
    /// Whether the motor counts its steps and moves its part too little in the pictures to show
    /// lost ones. Its joint must not count as known.
    pub unsure: Vec<bool>,
}

impl Homing {
    /// `None` when every motor measures its position.
    pub fn new(counts: Vec<bool>) -> Option<Self> {
        counts.contains(&true).then(|| Self {
            response: Response::new(counts.len()),
            slips: vec![0; counts.len()],
            free: FreeWay::new(counts.len()),
            counts,
            best: None,
        })
    }

    /// The result for motors that went at most this far (radians) from the reference pose.
    fn told(&self, farthest: &[f64]) -> Counted {
        let is_unsure = |motor: usize| {
            let least = self.best.as_ref().map_or(f64::INFINITY, |b| b.least(motor));
            self.counts[motor] && least > HIDDEN * farthest[motor]
        };
        Counted {
            slips: self.slips.clone(),
            unsure: (0..self.counts.len()).map(is_unsure).collect(),
        }
    }
}

impl Watcher<'_> {
    /// Learns how each counting motor moves the points of the present views, and brings the
    /// machine back to the reference pose if steps were lost meanwhile. The machine must stand at
    /// the start.
    pub fn learn_responses(&mut self) -> Result<(), LearnError> {
        let Some(homing) = &mut self.homing else {
            return Ok(());
        };
        homing.response = Response::new(homing.counts.len());
        homing.best = None;
        let counts = homing.counts.clone();
        self.eyes.move_from_below(&self.start, self.plan.take_up)?;
        let mut before = self.places_now()?;
        for motor in (0..counts.len()).filter(|&motor| counts[motor]) {
            for _ in 0..ROUNDS {
                let step = self.plan.step;
                let mut turned = vec![];
                for turn in [-step, step] {
                    let mut goal = self.start.clone();
                    goal[motor] += turn;
                    self.eyes.move_from_below(&goal, self.plan.take_up)?;
                    turned.push(self.places_now()?);
                }
                self.eyes.move_from_below(&self.start, self.plan.take_up)?;
                let after = self.places_now()?;
                let Some(homing) = &mut self.homing else {
                    break;
                };
                homing
                    .response
                    .learn(motor, &before, [&turned[0], &turned[1]], step);
                // Steps lost on the way make the turn look too large or too small.
                let moved = homing.response.only(motor).stand(&before, &after);
                before = after;
                if moved.away().is_empty() {
                    break;
                }
            }
        }
        let reference = self.reference_places();
        if let Some(homing) = &mut self.homing {
            // All points that the first picture shows are found again at best.
            homing.best = Some(homing.response.stand(&reference, &reference));
        }
        self.go_home(None).map(|_| ())
    }

    /// Goes to a pose and back like `go_out`, and makes sure that no motor lost steps on the way.
    /// `None` when steps were lost in every try. The machine then is at the reference pose, and no
    /// look was kept.
    pub fn go_out_and_home(
        &mut self,
        target: &[f64],
    ) -> Result<Option<Vec<Vec<Gray>>>, LearnError> {
        let mut lost_before = vec![0.0; self.start.len()];
        for _ in 0..TRIES {
            let before = self.seen.motors.len();
            let counts = self.eyes.shift.clone();
            let ways = self.start.iter().zip(target).map(|(from, to)| to - from);
            let ways: Vec<f64> = match &self.homing {
                Some(homing) => ways
                    .enumerate()
                    .map(|(m, w)| homing.free.cut(m, w))
                    .collect(),
                None => ways.collect(),
            };
            let goal: Vec<f64> = self.start.iter().zip(&ways).map(|(a, b)| a + b).collect();
            let looks = self.go_out(&goal)?;
            self.eyes.move_from_below(&self.start, self.plan.take_up)?;
            let pictures = self.eyes.look()?;
            // A moved camera shows nothing about the motors. Another one may.
            let stood = self.lanes.iter().zip(&pictures);
            let stood: Vec<bool> = stood.map(|(lane, now)| !lane.is_bumped(now)).collect();
            if !stood.contains(&true) || self.go_home(Some((pictures, &stood)))? {
                return Ok(Some(looks));
            }
            // The count was corrected by what the motor stood off.
            let off = counts.iter().zip(&self.eyes.shift).map(|(a, b)| a - b);
            let off: Vec<f64> = off.collect();
            if let Some(homing) = &mut self.homing {
                for (motor, (&off, &earlier)) in off.iter().zip(&lost_before).enumerate() {
                    if off * earlier > 0.0 {
                        homing.free.blocked(motor, ways[motor], off);
                    }
                }
            }
            lost_before = off;
            self.seen.motors.truncate(before);
            for (lane, looks) in self.lanes.iter().zip(&looks) {
                (self.rest)(Rest::Dropped {
                    view: lane.view,
                    pictures: looks.len(),
                });
            }
        }
        Ok(None)
    }

    /// What the check of the counts tells. Empty when no motor counts.
    pub fn counted(&self) -> Counted {
        let motors = self.start.len();
        let way = |motor: usize| {
            let ways = (0..self.seen.motors.len()).map(|pose| self.seen.moved(pose, motor).abs());
            ways.fold(0.0, f64::max)
        };
        let farthest: Vec<f64> = (0..motors).map(way).collect();
        let homing = self.homing.as_ref();
        homing.map_or_else(Counted::default, |homing| homing.told(&farthest))
    }

    /// What the start position looks like now, for a check on another day. `None` when no motor
    /// counts.
    pub fn start_look(&self) -> Option<StartLook> {
        let homing = self.homing.as_ref()?;
        let motors = self.eyes.motors.iter().map(|motor| motor.0.clone());
        let view = |lane: &Lane| {
            let own = self.seen.tracks.iter().filter(|t| t.camera == lane.view);
            let places: Option<Vec<_>> = own.map(|track| track.pixels[0]).collect();
            Some((Steady::clone(&lane.steady), places?))
        };
        let views: Option<Vec<_>> = self.lanes.iter().map(view).collect();
        let response = homing.response.clone();
        Some(StartLook::new(
            motors.collect(),
            views?.into_iter(),
            response,
        ))
    }

    /// Turns the counting motors until the points are where they are in the reference pose, and
    /// corrects their counts. Returns whether they were there at once. It begins with a look that
    /// was already taken, and with the cameras that stood still in it, if there is one.
    fn go_home(&mut self, taken: Option<(Vec<Gray>, &[bool])>) -> Result<bool, LearnError> {
        let reference = self.reference_places();
        let stood = taken.as_ref().map(|(_, stood)| stood.to_vec());
        let mut pictures = match taken {
            Some((pictures, _)) => pictures,
            None => self.eyes.look()?,
        };
        let before = self.eyes.shift.clone();
        let mut worst = 0;
        for round in 0..ROUNDS {
            let now = self.places_in(pictures, stood.as_deref());
            let Some(homing) = &mut self.homing else {
                return Ok(true);
            };
            let stand = homing.response.stand(&reference, &now);
            let away = stand.away();
            worst = (0..stand.off.len())
                .max_by(|&a, &b| stand.off[a].abs().total_cmp(&stand.off[b].abs()))
                .unwrap_or(worst);
            let is_clear = homing.best.as_ref().is_none_or(|b| stand.is_as_clear_as(b));
            if away.is_empty() && is_clear {
                let shifts = self.eyes.shift.iter_mut().zip(&before).enumerate();
                for (motor, (shift, before)) in shifts.filter(|(_, (now, old))| *now != *old) {
                    // What this look still shows is nearer to the truth than nothing.
                    *shift -= stand.off[motor];
                    if (*shift - before).abs() > stand.least(motor) {
                        homing.slips[motor] += 1;
                    } else {
                        // It turned a little with the others. Most likely it lost nothing.
                        *shift = *before;
                    }
                }
                return Ok(round == 0);
            }
            for (shift, off) in self.eyes.shift.iter_mut().zip(stand.corrections()) {
                *shift -= off.unwrap_or(0.0);
            }
            self.eyes.move_from_below(&self.start, self.plan.take_up)?;
            pictures = self.eyes.look()?;
        }
        Err(LearnError::LostSteps(self.eyes.motors[worst].clone()))
    }

    /// The places of the points of the present views in the first picture.
    fn reference_places(&self) -> Places {
        let of_lane = |view: usize| {
            let own = self.seen.tracks.iter().filter(move |t| t.camera == view);
            own.map(|track| track.pixels[0].map(|place| (place, 1.0)))
        };
        let lanes = self.lanes.iter();
        lanes.flat_map(|lane| of_lane(lane.view)).collect()
    }

    /// Looks, and finds the points of the present views.
    fn places_now(&mut self) -> Result<Places, LearnError> {
        let pictures = self.eyes.look()?;
        Ok(self.places_in(pictures, None))
    }

    /// Finds the points in one picture of each camera. A camera that did not stand still finds
    /// none.
    fn places_in(&mut self, pictures: Vec<Gray>, stood: Option<&[bool]>) -> Places {
        let lanes = self.lanes.iter_mut().zip(pictures).enumerate();
        lanes
            .flat_map(|(camera, (lane, picture))| {
                let stood = stood.is_none_or(|stood| stood[camera]);
                let found = lane.find(picture).into_iter();
                found.map(move |seen| seen.filter(|_| stood).map(|s| (s.place, s.blur)))
            })
            .collect()
    }
}
