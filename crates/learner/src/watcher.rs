//! Moves the machine, follows the points on it, and keeps what each camera saw.
//!
//! A view is one place where a camera stood. Each view counts as a camera of its own and has its
//! own points. So a camera that was bumped, or that looks again on another day, adds a view, and
//! the earlier data stays useful.

use crate::{
    by_itself::ByItself,
    draft::Draft,
    firm_places::FirmPlaces,
    homing::Homing,
    lane::{Followed, Lane, SendTracker},
    look::{Eyes, LearnError},
    look_again::is_bumped,
    rest::Rest,
    routine::Plan,
};
use estimator::{Fit, Observations, Track};
use std::mem;
use vision::{Gray, Steady, Usual};

/// Steps of the first swings. With one, slow parts near the base hardly move.
const SWING_STEPS: u32 = 2;
/// More background shift than this, in pixels of a picture of the usual width, means that a
/// camera was bumped.
pub(crate) const BUMPED: f64 = 2.0;
/// A camera that is bumped again and again cannot be used.
const MOST_VIEWS: usize = 6;

/// What the cameras saw while each motor moved alone. The first index is the picture.
struct Swings {
    /// Two for each motor, turned one way and then the other.
    moving: Vec<Vec<Gray>>,
    /// The start pose again, after each motor.
    at_start: Vec<Vec<Gray>>,
}

/// The learning run while it moves and looks.
pub(crate) struct Watcher<'a> {
    /// The motor positions of every look and the places of every followed point.
    pub seen: Observations,
    /// Corrects the places in `seen` as soon as there is an answer.
    pub firm: FirmPlaces,
    /// One for each camera.
    pub lanes: Vec<Lane>,
    make_tracker: &'a dyn Fn() -> SendTracker,
    /// The motors and cameras.
    pub eyes: Eyes<'a>,
    /// The sizes of the moves.
    pub plan: &'a Plan,
    /// Motor positions at which the run began, the reference pose.
    pub start: Vec<f64>,
    /// How many views `seen` had before this run.
    earlier_views: usize,
    /// Hears each picture of the resting machine.
    pub rest: &'a mut dyn FnMut(Rest),
    /// Checks the motors that only count their steps. `None` when all motors measure.
    pub homing: Option<Homing>,
    /// The number of poses at each time that `go_on` did not wait since the last `settle`.
    skipped: Vec<usize>,
}

impl<'a> Watcher<'a> {
    /// Goes on from the data in `seen`, which is empty in a first run. `start` holds the goals
    /// that bring the machine to the reference pose.
    pub fn new(
        seen: Observations,
        eyes: Eyes<'a>,
        make_tracker: &'a dyn Fn() -> SendTracker,
        plan: &'a Plan,
        start: Vec<f64>,
        rest: &'a mut dyn FnMut(Rest),
    ) -> Self {
        Self {
            firm: FirmPlaces::after(seen.tracks.len()),
            earlier_views: seen.picture_sizes.len(),
            seen,
            lanes: vec![],
            make_tracker,
            eyes,
            plan,
            start,
            rest,
            homing: None,
            skipped: vec![],
        }
    }

    /// Makes the start pose the reference pose, and opens a view for each camera.
    pub fn begin(&mut self) -> Result<(), LearnError> {
        self.eyes.move_from_below(&self.start, self.plan.take_up)?;
        self.seen.motors.push(self.eyes.positions()?);
        self.open_views()
    }

    /// Looks at the start pose, swings each motor, and opens a view for each camera. The
    /// machine must stand at the reference pose, reached from below.
    pub fn open_views(&mut self) -> Result<(), LearnError> {
        let (first, swings) = self.look_undisturbed()?;
        for (camera, picture) in first.into_iter().enumerate() {
            let lane = self.open_view(camera, picture, &swings);
            self.lanes.push(lane);
        }
        self.learn_responses()
    }

    /// The start pose and what moves, seen from cameras that stood still meanwhile.
    fn look_undisturbed(&mut self) -> Result<(Vec<Gray>, Swings), LearnError> {
        for _ in 0..MOST_VIEWS {
            let first = self.eyes.look()?;
            let mut swings = self.show_movement()?;
            let again = self.eyes.look()?;
            let still = (0..first.len()).all(|camera| {
                !is_bumped(&rest_of(&first[camera], camera, &swings), &again[camera])
            });
            if still {
                swings.at_start.push(again);
                return Ok((first, swings));
            }
        }
        Err(LearnError::CameraKeepsMoving)
    }

    /// Moves each motor a little one way and the other, and takes a picture each time.
    fn show_movement(&mut self) -> Result<Swings, LearnError> {
        let (mut moving, mut at_start) = (vec![], vec![]);
        for motor in 0..self.start.len() {
            for direction in [-1.0, 1.0] {
                // Step by step, because nothing is known about the machine yet.
                for step in 1..=SWING_STEPS {
                    let mut goal = self.start.clone();
                    goal[motor] += direction * f64::from(step) * self.plan.step;
                    self.eyes.move_to(&goal)?;
                }
                moving.push(self.eyes.look()?);
                self.eyes.move_to(&self.start)?;
            }
            // Loose gears must rest as in the first picture.
            self.eyes.move_from_below(&self.start, self.plan.take_up)?;
            at_start.push(self.eyes.look()?);
        }
        Ok(Swings { moving, at_start })
    }

    /// Picks the points to follow from where a camera stands now.
    fn open_view(&mut self, camera: usize, first: Gray, swings: &Swings) -> Lane {
        let view = self.seen.picture_sizes.len();
        let size = [first.width as f64, first.height as f64];
        self.seen.picture_sizes.push(size);
        let at_start = swings.at_start.iter().map(|views| &views[camera]);
        let by_itself = ByItself::new(&first, at_start);
        let moved = swings.moving.iter().map(|views| views[camera].clone());
        let moved: Vec<Gray> = moved.map(|picture| by_itself.hide(picture)).collect();
        let steady = rest_of(&first, camera, swings);
        let mut tracker = (self.make_tracker)();
        for place in tracker.start(first, &moved) {
            let mut pixels = vec![None; self.seen.motors.len()];
            // The arm is at the reference pose, so this is what that pose looks like.
            pixels[0] = Some(place);
            self.firm.begin(steady.first(), place);
            self.seen.tracks.push(Track::new(view, pixels));
        }
        Lane::new(view, steady, tracker)
    }

    /// Goes to a pose and back, and looks at each step on the way out. Returns
    /// whether a camera was bumped meanwhile.
    pub fn visit(&mut self, target: &[f64]) -> Result<bool, LearnError> {
        let before = self.seen.motors.len();
        let moves = match self.homing {
            Some(_) => match self.go_out_and_home(target)? {
                Some(moves) => moves,
                None => return Ok(false),
            },
            None => self.go_out(target)?,
        };
        for (lane, pictures) in self.lanes.iter_mut().zip(moves) {
            lane.follow(before, pictures);
        }
        self.eyes.move_to(&self.start)?;
        self.look_for_bumps(before)
    }

    /// Goes to a pose and looks at each step. Returns the pictures of each camera.
    pub fn go_out(&mut self, target: &[f64]) -> Result<Vec<Vec<Gray>>, LearnError> {
        let farthest = target.iter().zip(&self.start).map(|(a, b)| (a - b).abs());
        let farthest = farthest.fold(0.0, f64::max);
        let steps = (farthest / self.plan.step).ceil().max(1.0) as usize;
        let mut moves: Vec<Vec<Gray>> = vec![vec![]; self.lanes.len()];
        for step in 1..=steps {
            let part = step as f64 / steps as f64;
            let pairs = self.start.iter().zip(target);
            let goal: Vec<f64> = pairs.map(|(a, b)| a + (b - a) * part).collect();
            if part * farthest > self.plan.reach + self.plan.step {
                // Nothing is known of the space out here.
                let below: Vec<f64> = goal.iter().map(|at| at - self.plan.take_up).collect();
                if !(self.eyes.try_move_to(&below)? && self.eyes.try_move_to(&goal)?) {
                    break;
                }
            } else {
                self.eyes.move_from_below(&goal, self.plan.take_up)?;
            }
            self.seen.motors.push(self.eyes.positions()?);
            let motors = &self.seen.motors[self.seen.motors.len() - 1];
            let pictures = self.eyes.look()?.into_iter();
            for ((lane, own), picture) in self.lanes.iter().zip(&mut moves).zip(pictures) {
                (self.rest)(Rest::Seen {
                    view: lane.view,
                    motors,
                    picture: &picture,
                });
                own.push(picture);
            }
        }
        Ok(moves)
    }

    /// Tells a display what is known so far.
    pub fn tell(&self, display: &mut dyn FnMut(Draft), fit: Option<&Fit>) {
        let views: Vec<usize> = self.lanes.iter().map(|lane| lane.view).collect();
        display(Draft {
            fit,
            seen: &self.seen,
            views: &views,
        });
    }

    /// Goes on to a pose that is already decided, without waiting until the pictures so far are
    /// followed. The next `settle` makes up for it.
    pub fn go_on(&mut self) {
        self.skipped.push(self.seen.motors.len());
    }

    /// Waits until all pictures so far are followed, and corrects their places with the present
    /// answer.
    pub fn settle(&mut self) {
        self.catch_up();
        let poses = self.seen.motors.len();
        self.firm.correct(&mut self.seen, poses);
    }

    /// Waits until all pictures so far are followed. A correction uses all places that are noted by
    /// then, so each skipped one is made with those that it would have had. This way the data are
    /// the same as without `go_on`.
    fn catch_up(&mut self) {
        let mut followed: Vec<_> = self.lanes.iter_mut().map(Lane::finish).collect();
        for end in mem::take(&mut self.skipped) {
            let until = followed.iter_mut().map(|own| {
                let later = own.partition_point(|followed| followed.from < end);
                own.drain(..later).collect()
            });
            let until: Vec<_> = until.collect();
            self.note(until);
            self.firm.correct(&mut self.seen, end);
        }
        self.note(followed);
    }

    /// Notes the places that are followed by now, for a display. It waits for none.
    pub fn note_ready(&mut self) {
        let ready = self.lanes.iter_mut().map(Lane::ready).collect();
        self.note(ready);
    }

    /// Notes places, one list for each lane.
    fn note(&mut self, followed: Vec<Vec<Followed>>) {
        let poses = self.seen.motors.len();
        for track in &mut self.seen.tracks {
            track.pixels.resize(poses, None);
            track.blur.resize(poses, 1.0);
        }
        for (lane, followed) in self.lanes.iter().zip(followed) {
            for followed in followed {
                for (pose, places) in (followed.from..).zip(followed.places) {
                    let own = self.seen.tracks.iter_mut().enumerate();
                    let own = own.filter(|(_, track)| track.camera == lane.view);
                    for ((index, track), place) in own.zip(places) {
                        let Some((seen, view)) = place else { continue };
                        self.firm.note(index, pose, &seen, view);
                        track.pixels[pose] = Some(seen.place);
                        track.blur[pose] = seen.blur;
                    }
                }
            }
        }
    }

    /// Opens a new view for each camera that no longer stands where it did, and
    /// drops what it saw since pose `from`.
    fn look_for_bumps(&mut self, from: usize) -> Result<bool, LearnError> {
        let pictures = self.eyes.look()?;
        let shifts = self.lanes.iter().zip(&pictures);
        let bumped: Vec<usize> = shifts
            .map(|(lane, picture)| lane.steady.shift(picture))
            .enumerate()
            .filter(|(_, shift)| shift.is_some_and(|shift| shift > BUMPED))
            .map(|(camera, _)| camera)
            .collect();
        if bumped.is_empty() {
            return Ok(false);
        }
        let views = self.seen.picture_sizes.len() - self.earlier_views;
        if views + bumped.len() > MOST_VIEWS + self.lanes.len() {
            return Err(LearnError::CameraKeepsMoving);
        }
        self.catch_up();
        self.eyes.move_from_below(&self.start, self.plan.take_up)?;
        let (first, swings) = self.look_undisturbed()?;
        for camera in bumped {
            let old = self.lanes[camera].view;
            (self.rest)(Rest::Moved {
                view: old,
                pictures: self.seen.motors.len() - from,
            });
            for track in &mut self.seen.tracks {
                if track.camera == old {
                    track.pixels[from..].fill(None);
                }
            }
            let picture = first[camera].clone();
            self.lanes[camera] = self.open_view(camera, picture, &swings);
        }
        self.learn_responses()?;
        Ok(true)
    }
}

/// What stands still in the first picture of a camera.
fn rest_of(first: &Gray, camera: usize, swings: &Swings) -> Steady {
    let usual = Usual::new(first);
    Steady::new(first.clone(), |x, y| {
        let index = y * first.width + x;
        let mut views = swings.moving.iter().chain(&swings.at_start);
        views.any(|views| usual.differs(&views[camera], index, vision::VISIBLE_CHANGE))
    })
    .without_restless(swings.at_start.iter().map(|views| &views[camera]))
}
