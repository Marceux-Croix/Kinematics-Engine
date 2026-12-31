//! Finds the learned points of the tips' parts in the present pictures. Their places
//! in the first picture of the learning run are the start.

use mechanism::{Mechanism, link_poses, solve_passive};
use motion::{Sighting, Tip};
use nalgebra::Point3;
use patches::{ENOUGH, count, search};
use std::time::Duration;
use vision::{Gray, Seen, Steady};

pub use network::Network;

mod network;
mod patches;

/// The first picture of each camera, and the joint positions at which it was taken.
pub struct FirstLook<'a> {
    pub cameras: &'a [Steady],
    pub joints: &'a [f64],
}

/// Points this close to the edge of a picture cannot be followed, in pixels.
const EDGE: f64 = 8.0;
/// Most points of one part that one camera follows, which bounds the time.
const MOST: usize = 32;

/// A point that one camera looks for.
struct Wanted {
    tip: usize,
    /// Its place on the tip's part.
    point: Point3<f64>,
    /// The pixel of the model in the first picture, and in the present one.
    start: [f64; 2],
    rough: [f64; 2],
}

/// For each tip, where each camera sees the points of its part, with the joints at
/// `joints` and the pictures `now`; `None` for a camera that cannot be used. Each
/// point is looked for near the place where the model has it. `network`, the neural
/// tracker, finds those that are not there, for example on a part that has turned far.
pub fn sightings(
    model: &Mechanism,
    first: &FirstLook<'_>,
    now: &[Option<Gray>],
    joints: &[f64],
    tips: &[Tip],
    network: Option<&Network>,
) -> Vec<Vec<Sighting>> {
    let mut found = vec![vec![]; tips.len()];
    let mut spent = Duration::ZERO;
    let poses = |joints: &[f64]| link_poses(model, &solve_passive(model, joints)).ok();
    let (Some(then), Some(here)) = (poses(first.joints), poses(joints)) else {
        return found;
    };
    let cameras = model.cameras.iter().zip(first.cameras).zip(now);
    for (camera, ((eye, steady), now)) in cameras.enumerate() {
        // A camera that saw too little during the learning has no place.
        let Some(now) = now.as_ref().filter(|_| eye.pose.is_known()) else {
            continue;
        };
        let first = steady.first();
        let inside = |p: [f64; 2]| {
            (EDGE..first.width as f64 - EDGE).contains(&p[0])
                && (EDGE..first.height as f64 - EDGE).contains(&p[1])
        };
        let mut wanted: Vec<Wanted> = vec![];
        for (number, tip) in tips.iter().enumerate() {
            let link = tip.link.0;
            let points = model.links[link].points.iter().filter_map(|point| {
                let start = eye.project(&(then[link] * point.value))?;
                let rough = eye.project(&(here[link] * point.value))?;
                let (start, rough) = ([start.x, start.y], [rough.x, rough.y]);
                (inside(start) && inside(rough)).then_some(Wanted {
                    tip: number,
                    point: point.value,
                    start,
                    rough,
                })
            });
            let points: Vec<_> = points.collect();
            let every = points.len().div_ceil(MOST).max(1);
            wanted.extend(points.into_iter().step_by(every));
        }
        if wanted.is_empty() {
            continue;
        }
        let starts: Vec<[f64; 2]> = wanted.iter().map(|w| w.start).collect();
        let rough: Vec<_> = wanted.iter().map(|w| w.rough).collect();
        let mut seen = vec![None; wanted.len()];
        let mut short = vec![false; tips.len()];
        // Each part is off by a way of its own.
        for (number, short) in short.iter_mut().enumerate() {
            let own = (0..wanted.len()).filter(|&i| wanted[i].tip == number);
            let own: Vec<usize> = own.collect();
            let of = |all: &[[f64; 2]]| own.iter().map(|&i| all[i]).collect::<Vec<_>>();
            let found = search(first, &of(&starts), now, &of(&rough));
            *short = count(&found) < ENOUGH;
            for (index, found) in own.into_iter().zip(found) {
                seen[index] = found;
            }
        }
        // The network takes much longer, so it looks only for tips that have too few points
        // near the model.
        let lost: Vec<usize> = (0..seen.len())
            .filter(|&i| seen[i].is_none() && short[wanted[i].tip])
            .collect();
        let places: Vec<_> = lost.iter().map(|&i| starts[i]).collect();
        let network = network.filter(|_| !lost.is_empty());
        if let Some(found) = network.and_then(|n| n.locate(first, &places, now, &mut spent)) {
            for (index, found) in lost.into_iter().zip(found) {
                seen[index] = found;
            }
        }
        // The lens breathes and the picture creeps; the things behind the machine tell how.
        let drift = steady.drift(now);
        for (&Wanted { tip, point, .. }, seen) in wanted.iter().zip(seen) {
            let Some(Seen { place, blur, .. }) = seen else {
                continue;
            };
            found[tip].push(Sighting {
                camera,
                point,
                pixel: drift.undo(place),
                blur,
            });
        }
    }
    found
}

#[cfg(test)]
mod accuracy_tests;
