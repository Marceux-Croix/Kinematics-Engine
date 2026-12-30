//! The learning routine: small moves of one motor at a time, then mixed moves.
//!
//! When a camera is bumped, the pictures from before stay useful. The camera then
//! counts as a new one from its new place, and the single moves are repeated for
//! it.

use crate::{
    by_itself::ByItself,
    draft::Draft,
    explore::Explorer,
    firm_places::FirmPlaces,
    lane::{Followed, Lane, SendTracker},
    look::{Eyes, LearnError},
    look_again::is_bumped,
};
use device::{Camera, MotorBus, MotorId};
use estimator::{Fit, Observations, Track};
use std::{collections::VecDeque, time::Duration};
use vision::{Gray, Steady, Usual};

/// The sizes of the moves of the learning routine.
pub struct Plan {
    /// Farthest move of a motor from its start, in radians.
    pub reach: f64,
    /// Farthest move of a motor from its start, in radians, for an answer that needs more
    /// than `reach`. The way there goes step by step, and ends where something holds a motor.
    /// Only a motor that moves its part very little goes as far as this.
    pub widest: f64,
    /// Largest move between two looks. The tracker must bridge it.
    pub step: f64,
    /// Each pose is reached from this far below, in radians. It must be more than
    /// the play in the gears.
    pub take_up: f64,
    /// Pictures averaged for each look.
    pub pictures: usize,
}

impl Default for Plan {
    fn default() -> Self {
        Self {
            reach: 0.45,
            widest: 2.4,
            step: 0.09,
            take_up: 0.05,
            pictures: 4,
        }
    }
}

/// Everything that the learning needs from outside.
pub struct Tools<'a> {
    pub bus: &'a mut dyn MotorBus,
    pub cameras: &'a mut [Box<dyn Camera>],
    pub wait: &'a mut dyn FnMut(Duration),
    /// Makes one tracker for one camera.
    pub tracker: &'a dyn Fn() -> SendTracker,
    pub explorer: &'a mut dyn Explorer,
    /// Hears how much is done, from 0 to 1.
    pub progress: &'a mut dyn FnMut(f64),
    /// Hears each new answer of the explorer, for a display. Before the first answer it hears
    /// what the cameras saw so far.
    pub draft: &'a mut dyn FnMut(Draft),
}

/// What the cameras saw. Each place where a camera stood is one view, and counts
/// as a camera in `seen`.
pub struct Watched {
    /// The motor positions of every look and the places of every followed point.
    pub seen: Observations,
    /// The present view of each camera, as an index of the cameras in `seen`.
    pub views: Vec<usize>,
    /// The first picture of each present view, at the reference pose.
    pub steady: Vec<Steady>,
}

/// Steps of the first swings. With one, slow parts near the base hardly move.
const SWING_STEPS: u32 = 2;
/// More background shift than this, in pixels of a picture of the usual width, means that a
/// camera was bumped.
pub(crate) const BUMPED: f64 = 2.0;
/// A camera that is bumped again and again cannot be used.
const MOST_VIEWS: usize = 6;
/// Mixed poses that the progress display expects.
const USUAL_MIXES: usize = 24;

/// Moves the arm around its present pose and returns what the cameras saw.
pub fn watch_arm(tools: Tools, plan: &Plan) -> Result<Watched, LearnError> {
    let motors: Vec<MotorId> = tools
        .bus
        .scan()?
        .into_iter()
        .filter(|motor| motor.reports_position)
        .map(|motor| motor.id)
        .collect();
    if motors.is_empty() {
        return Err(LearnError::NoMotors);
    }
    let count = motors.len();
    let mut eyes = Eyes {
        bus: tools.bus,
        cameras: tools.cameras,
        wait: tools.wait,
        motors,
        pictures: plan.pictures,
    };
    let start = eyes.positions()?;
    let mut watcher = Watcher {
        seen: Observations::default(),
        firm: FirmPlaces::default(),
        lanes: vec![],
        make_tracker: tools.tracker,
        eyes,
        plan,
        start,
    };
    watcher.begin()?;

    let mut alone: VecDeque<(usize, f64)> = (0..count)
        .flat_map(|motor| [(motor, -plan.reach), (motor, plan.reach)])
        .collect();
    let mut done = vec![];
    let mut mixes = 0;
    let mut has_answer = false;
    loop {
        let expected = done.len() + alone.len() + USUAL_MIXES.max(mixes + 1);
        (tools.progress)((done.len() + mixes) as f64 / expected as f64);
        let single = alone.pop_front();
        let target = match single {
            Some((motor, turn)) => {
                let mut target = watcher.start.clone();
                target[motor] += turn;
                target
            }
            None => {
                watcher.note_places(Lane::finish);
                watcher.firm.correct(&mut watcher.seen);
                let explorer = &mut *tools.explorer;
                let seen = &watcher.seen;
                let target = explorer
                    .farther(seen, plan.widest)
                    .or_else(|| explorer.next(seen, plan.reach))
                    .or_else(|| explorer.farther(seen, plan.widest));
                if let Some(fit) = explorer.answer() {
                    watcher.tell(tools.draft, Some(&fit));
                    watcher.firm.learn(fit);
                    has_answer = true;
                }
                let Some(target) = target else { break };
                target
            }
        };
        if watcher.visit(&target)? {
            // The new view has not seen any motor move alone yet.
            alone.extend(done.drain(..));
            alone.extend(single);
        } else if single.is_some() {
            done.extend(single);
        } else {
            mixes += 1;
        }
        if !has_answer {
            watcher.note_places(Lane::ready);
            watcher.tell(tools.draft, None);
        }
    }
    watcher.firm.correct(&mut watcher.seen);
    let lanes = watcher.lanes.iter();
    let (views, steady) = lanes
        .map(|lane| (lane.view, Steady::clone(&lane.steady)))
        .unzip();
    Ok(Watched {
        seen: watcher.seen,
        views,
        steady,
    })
}

/// What the cameras saw while each motor moved alone. The first index is the picture.
struct Swings {
    /// Two for each motor, turned one way and then the other.
    moving: Vec<Vec<Gray>>,
    /// The start pose again, after each motor.
    at_start: Vec<Vec<Gray>>,
}

/// The learning run while it moves and looks.
struct Watcher<'a> {
    /// The motor positions of every look and the places of every followed point.
    seen: Observations,
    /// Corrects the places in `seen` as soon as there is an answer.
    firm: FirmPlaces,
    /// One for each camera.
    lanes: Vec<Lane>,
    make_tracker: &'a dyn Fn() -> SendTracker,
    /// The motors and cameras.
    eyes: Eyes<'a>,
    /// The sizes of the moves.
    plan: &'a Plan,
    /// Motor positions at which the run began, the reference pose.
    start: Vec<f64>,
}

impl Watcher<'_> {
    /// Looks at the start pose, swings each motor, and opens a view for each camera.
    fn begin(&mut self) -> Result<(), LearnError> {
        self.eyes.move_from_below(&self.start, self.plan.take_up)?;
        self.seen.motors.push(self.eyes.positions()?);
        let (first, swings) = self.look_undisturbed()?;
        for (camera, picture) in first.into_iter().enumerate() {
            let lane = self.open_view(camera, picture, &swings);
            self.lanes.push(lane);
        }
        Ok(())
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
    fn visit(&mut self, target: &[f64]) -> Result<bool, LearnError> {
        let before = self.seen.motors.len();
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
            for (pictures, picture) in moves.iter_mut().zip(self.eyes.look()?) {
                pictures.push(picture);
            }
        }
        for (lane, pictures) in self.lanes.iter_mut().zip(moves) {
            lane.follow(before, pictures);
        }
        self.eyes.move_to(&self.start)?;
        self.look_for_bumps(before)
    }

    /// Tells a display what is known so far.
    fn tell(&self, display: &mut dyn FnMut(Draft), fit: Option<&Fit>) {
        let views: Vec<usize> = self.lanes.iter().map(|lane| lane.view).collect();
        display(Draft {
            fit,
            seen: &self.seen,
            views: &views,
        });
    }

    /// Notes the places of all moves that `followed` gives.
    fn note_places(&mut self, followed: impl Fn(&mut Lane) -> Vec<Followed>) {
        let poses = self.seen.motors.len();
        for track in &mut self.seen.tracks {
            track.pixels.resize(poses, None);
            track.blur.resize(poses, 1.0);
        }
        for lane in &mut self.lanes {
            for followed in followed(lane) {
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
        if self.seen.picture_sizes.len() + bumped.len() > MOST_VIEWS + self.lanes.len() {
            return Err(LearnError::CameraKeepsMoving);
        }
        self.note_places(Lane::finish);
        self.eyes.move_from_below(&self.start, self.plan.take_up)?;
        let (first, swings) = self.look_undisturbed()?;
        for camera in bumped {
            let old = self.lanes[camera].view;
            for track in &mut self.seen.tracks {
                if track.camera == old {
                    track.pixels[from..].fill(None);
                }
            }
            let picture = first[camera].clone();
            self.lanes[camera] = self.open_view(camera, picture, &swings);
        }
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
