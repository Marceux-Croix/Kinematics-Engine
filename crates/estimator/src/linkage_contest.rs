//! Solves the machines that one choice of the crank allows, with all the data.

use crate::{
    Fit, Observations,
    bodies::{group_of_link, on_plane},
    dolly::dolly,
    init::{fine_options, rough_options},
    linkage::{Candidates, candidates},
    linkage_parts::Parts,
    parallel::side_by_side,
    reassign::{place_again, reassign},
    settle_linkage::{clear_win, with_columns},
    solver::{fair_cost, solve},
};

/// Every kind of machine is also started this many times as far away.
const DISTANCES: [f64; 4] = [0.5, 0.7, 1.4, 2.0];

/// The best loop and the best machine with gears, each with its error.
pub(crate) type Machines = [Option<(f64, Fit)>; 2];

pub(crate) struct Contest<'a> {
    pub seen: &'a Observations,
    pub parts: Parts<'a>,
    /// The points that the motor moves.
    pub own: &'a [usize],
    pub noise: f64,
}

pub(crate) fn least(machines: &Machines) -> Option<f64> {
    let costs = machines.iter().flatten().map(|(cost, _)| *cost);
    costs.min_by(f64::total_cmp)
}

impl Contest<'_> {
    /// The answers from the parts as they were found.
    pub fn begin(&self) -> Machines {
        let Parts {
            scene,
            crank,
            followers,
        } = &self.parts;
        let turns = scene.amounts(crank.ratios[scene.joint]);
        let found = candidates(crank, scene.joint, &turns, followers, self.noise);
        [&found.closed, &found.geared].map(|starts| self.cheapest(starts))
    }

    /// The same answers after more starts, so that none stays in a wrong place.
    pub fn go_on(&self, mut best: Machines) -> Machines {
        self.start_like_the_better(&mut best);
        let from_elsewhere = |best: &Option<(f64, Fit)>| -> Vec<Fit> {
            let starts = |(_, fit): &(f64, Fit)| DISTANCES.map(|factor| dolly(fit, factor));
            best.iter().flat_map(starts).collect()
        };
        let starts = best.each_ref().map(from_elsewhere);
        self.try_starts(&mut best, [&starts[0], &starts[1]]);
        self.start_like_the_better(&mut best);
        best
    }

    /// The better answer shows the camera and the parts well, so all start from it again.
    fn start_like_the_better(&self, best: &mut Machines) {
        let better = best.iter().flatten().min_by(|a, b| a.0.total_cmp(&b.0));
        if let Some((_, fit)) = better {
            let again = self.candidates_like(fit);
            self.try_starts(best, [&again.closed, &again.geared]);
        }
    }

    fn try_starts(&self, best: &mut Machines, starts: [&[Fit]; 2]) {
        for (kept, starts) in best.iter_mut().zip(starts) {
            let found = self.cheapest(starts);
            let is_better = |new: &(f64, Fit)| kept.as_ref().is_none_or(|old| new.0 < old.0);
            if found.as_ref().is_some_and(is_better) {
                *kept = found;
            }
        }
    }

    fn cheapest(&self, starts: &[Fit]) -> Option<(f64, Fit)> {
        let solved = side_by_side(starts, |start| self.solve(start)).into_iter();
        solved.min_by(|a, b| a.0.total_cmp(&b.0))
    }

    fn solve(&self, start: &Fit) -> (f64, Fit) {
        let (noise, joint) = (self.noise, self.parts.scene.joint);
        let seen = with_columns(self.seen, start);
        let mut fit = solve(start.clone(), &seen, &rough_options(noise));
        for _ in 0..3 {
            if reassign(&mut fit, &seen, noise) == 0 {
                break;
            }
            fit = solve(fit, &seen, &rough_options(noise));
        }
        let fine = fine_options(noise);
        fit = solve(fit, &seen, &fine);
        // All machines are judged by the same points.
        let first = fit.screws.len() - self.parts.followers.len();
        let links: Vec<usize> = std::iter::once(joint)
            .chain(first..fit.screws.len())
            .collect();
        let on_sight = |fit: &Fit, track: usize| {
            let pixel = seen.tracks[track].pixels[0]?;
            Some(on_plane(fit, joint, pixel))
        };
        for &track in self.own {
            fit.structure.link_of_track[track].get_or_insert(joint);
        }
        place_again(&mut fit, &seen, self.own, &links, on_sight, noise);
        let tied = solve(fit, &seen, &fine);
        let free = Fit {
            parallel: vec![],
            ..tied.clone()
        };
        let free = solve(free, &seen, &fine);
        let [tied_cost, free_cost] = [&tied, &free].map(|fit| fair_cost(fit, &seen, &fine));
        // Axes that are not quite parallel must show it clearly.
        if free_cost + clear_win(&free, free_cost) < tied_cost {
            (free_cost, free)
        } else {
            (tied_cost, tied)
        }
    }

    /// The machines that would move much as `answer` does.
    fn candidates_like(&self, answer: &Fit) -> Candidates {
        let (scene, crank) = (&self.parts.scene, &self.parts.crank);
        let parts = self.parts.followers.len();
        let data = with_columns(scene.seen, answer);
        let group = |link: usize| group_of_link(answer, &data, &scene.poses, scene.joint, link);
        let joint = scene.joint;
        let mut start = crank.clone();
        start.lenses.clone_from(&answer.lenses);
        start.screws[joint] = answer.screws[joint];
        start.ratios[joint] = answer.ratios[joint];
        let own = group(joint);
        for track in 0..start.points.len() {
            if start.structure.link_of_track[track] == Some(joint) {
                start.structure.link_of_track[track] = None;
                start.points[track] = None;
            }
        }
        start.carry(joint, &own.tracks, &own.motion.points, 1.0);
        let links = answer.screws.len();
        let followers: Vec<_> = (links - parts..links)
            .map(group)
            .filter(|group| !group.tracks.is_empty())
            .collect();
        let turns = scene.amounts(start.ratios[joint]);
        candidates(&start, joint, &turns, &followers, self.noise)
    }
}
