//! Follows the points of one camera on a thread of its own, so that the machine can go on
//! to the next pose meanwhile.

use crate::look_again::is_bumped;
use std::{
    mem,
    sync::{Arc, mpsc},
    thread,
};
use vision::{Drift, Gray, Piece, Seen, Steady, Tracker, step_back};

/// Moves that may wait. A far move holds up to 27 large pictures, more than 200 MB.
const MOST_WAITING: usize = 2;

/// A tracker that can work on another thread.
pub type SendTracker = Box<dyn Tracker + Send>;

/// The thread that follows the points of one camera view.
pub(crate) struct Lane {
    /// The camera view, as an index of the cameras in `Observations`.
    pub view: usize,
    pub steady: Arc<Steady>,
    moves: mpsc::SyncSender<Move>,
    followed: mpsc::Receiver<Followed>,
    waiting: usize,
}

/// The pictures of one move, the first of them at pose number `from`.
struct Move {
    from: usize,
    pictures: Vec<Gray>,
    /// Where the answer goes when it is not one of the moves to keep.
    aside: Option<mpsc::Sender<Followed>>,
}

/// Where the points were in a move that began at pose `from`, picture by picture.
pub(crate) struct Followed {
    /// Number of the pose at which the move began.
    pub from: usize,
    /// For each picture, the place of each point, or `None`.
    pub places: Vec<Vec<Option<(Seen, View)>>>,
}

/// The picture around a followed place.
pub(crate) struct View {
    pub piece: Piece,
    /// How the whole picture had changed. The place in `Seen` is already without it.
    pub drift: Drift,
}

impl Lane {
    /// The tracker has already seen its first picture.
    pub fn new(view: usize, steady: Steady, mut tracker: SendTracker) -> Self {
        let steady = Arc::new(steady);
        let (moves, waiting) = mpsc::sync_channel::<Move>(MOST_WAITING);
        let (tell, followed) = mpsc::channel();
        let still = Arc::clone(&steady);
        thread::spawn(move || {
            step_back();
            for Move {
                from,
                pictures,
                aside,
            } in waiting
            {
                let drifts: Vec<_> = pictures.iter().map(|now| still.drift(now)).collect();
                let found = tracker.follow(pictures.clone());
                let found = found.into_iter().zip(&pictures).zip(drifts);
                let places = found.map(|((places, picture), drift)| {
                    let keep = |seen: Seen| {
                        let piece = Piece::cut(picture, seen.place);
                        let place = drift.undo(seen.place);
                        (Seen { place, ..seen }, View { piece, drift })
                    };
                    places.into_iter().map(|seen| seen.map(keep)).collect()
                });
                let places = places.collect();
                let to = aside.as_ref().unwrap_or(&tell);
                if to.send(Followed { from, places }).is_err() {
                    return;
                }
            }
        });
        Self {
            view,
            steady,
            moves,
            followed,
            waiting: 0,
        }
    }

    /// Hands the pictures of a move to the thread. It waits when `MOST_WAITING` moves are
    /// already waiting.
    pub fn follow(&mut self, from: usize, pictures: Vec<Gray>) {
        let sent = self.moves.send(Move {
            from,
            pictures,
            aside: None,
        });
        sent.expect("the worker runs as long as its lane");
        self.waiting += 1;
    }

    /// Finds the points in one picture that was taken at the reference pose or near it. It waits
    /// until the moves before are followed, and the picture is not kept.
    pub fn find(&mut self, picture: Gray) -> Vec<Option<Seen>> {
        let (tell, found) = mpsc::channel();
        let sent = self.moves.send(Move {
            from: 0,
            pictures: vec![picture],
            aside: Some(tell),
        });
        sent.expect("the worker runs as long as its lane");
        let mut found: Followed = found.recv().expect("the worker does not panic");
        let places = found.places.pop().unwrap_or_default();
        let places = places.into_iter();
        places.map(|place| place.map(|(seen, _)| seen)).collect()
    }

    /// Whether a picture shows that the camera no longer stands where it did.
    pub fn is_bumped(&self, now: &Gray) -> bool {
        is_bumped(&self.steady, now)
    }

    /// The moves that are followed by now. It waits for none.
    pub fn ready(&mut self) -> Vec<Followed> {
        let ready: Vec<_> = self.followed.try_iter().collect();
        self.waiting -= ready.len();
        ready
    }

    /// Waits for all moves that are still being followed.
    pub fn finish(&mut self) -> Vec<Followed> {
        (0..mem::take(&mut self.waiting))
            .map(|_| self.followed.recv().expect("the worker does not panic"))
            .collect()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Says how bright each picture is.
    struct Brightness;

    impl Tracker for Brightness {
        fn start(&mut self, _: Gray, _: &[Gray]) -> Vec<[f64; 2]> {
            vec![]
        }
        fn next(&mut self, picture: Gray) -> Vec<Option<Seen>> {
            vec![Some(Seen::sharp([f64::from(picture.values[0]), 0.0]))]
        }
        fn restart(&mut self) {}
    }

    fn picture(brightness: f32) -> Gray {
        Gray {
            width: 64,
            height: 64,
            values: vec![brightness; 64 * 64],
        }
    }

    #[test]
    fn results_come_in_the_order_of_the_moves() {
        let steady = Steady::new(picture(0.0), |_, _| false);
        let mut lane = Lane::new(0, steady, Box::new(Brightness));
        for from in 0..3 {
            let pictures = vec![picture(from as f32), picture(from as f32 + 10.0)];
            lane.follow(from, pictures);
        }
        let found: Vec<_> = lane
            .finish()
            .iter()
            .map(|move_| (move_.from, move_.places[1][0].as_ref().unwrap().0.place[0]))
            .collect();
        assert_eq!(found, [(0, 10.0), (1, 11.0), (2, 12.0)]);
        assert!(lane.finish().is_empty());
    }

    #[test]
    fn a_single_look_is_not_one_of_the_moves() {
        let steady = Steady::new(picture(0.0), |_, _| false);
        let mut lane = Lane::new(0, steady, Box::new(Brightness));
        lane.follow(4, vec![picture(1.0)]);
        assert_eq!(lane.find(picture(9.0))[0].unwrap().place[0], 9.0);
        let kept: Vec<_> = lane.finish().iter().map(|move_| move_.from).collect();
        assert_eq!(kept, [4]);
    }

    #[test]
    fn moves_that_are_ready_are_not_waited_for_again() {
        let steady = Steady::new(picture(0.0), |_, _| false);
        let mut lane = Lane::new(0, steady, Box::new(Brightness));
        lane.follow(0, vec![picture(1.0)]);
        let mut ready = vec![];
        while ready.is_empty() {
            ready = lane.ready();
            thread::yield_now();
        }
        lane.follow(1, vec![picture(2.0)]);
        let left: Vec<_> = lane.finish().iter().map(|move_| move_.from).collect();
        assert_eq!((ready[0].from, left), (0, vec![1]));
    }
}
