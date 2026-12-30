//! Finds the facts from outside the pictures that fit to the pictures and to each other.
//!
//! What goes in: the answer from the pictures alone, the observations and all facts. What comes
//! out: the facts and touches that fit, and the machine solved with them.

use crate::{
    Fit, Observations,
    facts::Facts,
    init::fine_options,
    parallel::side_by_side,
    solver::{Options, solve, total_cost, variance},
};

/// A fact that is off by more than this many of its errors does not fit.
const MOST_OFF: f64 = 3.0;
/// Facts may raise the cost of the pixels by this many squared standard deviations of the pixel
/// error, multiplied by how much the pixels overstate what they know (`pixel_trust`). For one true fact and random errors, chance alone goes above this limit about once in
/// 2000 cases.
const CLEAR_RISE: f64 = 12.0;
/// The same for each independent number that the facts say, because every one adds some chance.
const RISE_FOR_EACH: f64 = 2.0;
/// Up to one touch in this many may be wrong. With more, the whole mark or surface is wrong.
const RIGHT_FOR_WRONG: usize = 4;
/// So many of the touches that are farthest off are tried as the wrong one. The strong pull of the
/// facts spreads the error of a wrong touch, so the farthest one need not be it.
const SUSPECTS: usize = 6;
/// A difference of the trouble (squared standard deviations) below this one does not tell which of
/// two lengths is wrong. The clearer choice is then less than 20 times as likely.
const UNCLEAR: f64 = 6.0;

/// The facts that fit, with the machine solved with them.
pub(crate) struct Chosen {
    pub fit: Fit,
    pub used: Facts,
    /// The numbers that the facts in `used` had before others were left out.
    pub kept: Vec<usize>,
}

/// Everything that is the same for each try of a set of facts.
pub(crate) struct Trial<'a> {
    /// The answer from the pictures alone. Every try starts from it, so a wrong fact leaves
    /// nothing behind.
    alone: &'a Fit,
    seen: &'a Observations,
    facts: &'a Facts,
    noise: f64,
    /// The cost of `alone`.
    pixels: f64,
    /// The variance of a pixel, multiplied by how much the pixels overstate what they know. A
    /// rise of the cost counts in this unit.
    variance: f64,
}

impl<'a> Trial<'a> {
    pub fn new(
        alone: &'a Fit,
        seen: &'a Observations,
        facts: &'a Facts,
        noise: f64,
        overstated: f64,
    ) -> Self {
        Self {
            alone,
            seen,
            facts,
            noise,
            pixels: total_cost(alone, seen, &fine_options(noise)),
            variance: variance(alone) * overstated,
        }
    }

    /// Leaves out touches and facts until the remaining ones fit together and to the pictures. It
    /// begins with the facts that have the given numbers.
    pub fn choose(&self, candidates: &[usize]) -> Chosen {
        let mut used = self.facts.only(candidates);
        let mut kept = candidates.to_vec();
        loop {
            if used.equations() == 0 {
                return Chosen {
                    fit: self.alone.clone(),
                    used,
                    kept,
                };
            }
            let fit = self.solve(&used);
            if self.is_good(&fit, &used) {
                return Chosen { fit, used, kept };
            }
            let troubles = self.troubles(&used);
            let worst = least(&troubles).expect("some fact says something");
            if let Some((trimmed, fit)) = self.trimmed(&used, worst) {
                if self.is_good(&fit, &trimmed) {
                    return Chosen {
                        fit,
                        used: trimmed,
                        kept,
                    };
                }
                // Another fact is wrong too. This one stays, and the next round finds the other.
                used = trimmed;
                continue;
            }
            // Lengths can only be judged against each other. When the rest fits about as well
            // without another length, nothing shows which of the two is wrong.
            let is_wrong = |place: usize| {
                place == worst
                    || used.is_length(worst)
                        && used.is_length(place)
                        && troubles[place] < troubles[worst] + UNCLEAR
            };
            let rest: Vec<usize> = (0..used.len()).filter(|&place| !is_wrong(place)).collect();
            used = used.only(&rest);
            kept = rest.iter().map(|&place| kept[place]).collect();
        }
    }

    /// Returns the place of the fact without which the others have the least trouble.
    pub fn worst(&self, facts: &Facts) -> usize {
        least(&self.troubles(facts)).expect("some fact says something")
    }

    /// Returns for each fact how much trouble the others have without it. Infinite for a fact that
    /// says nothing about the shape: a single length.
    fn troubles(&self, facts: &Facts) -> Vec<f64> {
        let places: Vec<usize> = (0..facts.len()).collect();
        let lengths = places.iter().filter(|&&place| facts.is_length(place));
        let is_single = lengths.count() == 1;
        side_by_side(&places, |&left_out| {
            if is_single && facts.is_length(left_out) {
                return f64::INFINITY;
            }
            let rest = places.iter().copied().filter(|&place| place != left_out);
            self.trouble(&facts.only(&rest.collect::<Vec<_>>()))
        })
    }

    /// Leaves out single touches of the fact at `place` until all of its touches fit. `None` when
    /// too many would have to go, or when it has no touches or they all fit.
    fn trimmed(&self, facts: &Facts, place: usize) -> Option<(Facts, Fit)> {
        let all = facts.touches(place)?.count();
        // Other facts that may be wrong too must not confuse the choice of the touch.
        let with_scale: Vec<usize> = (0..facts.len())
            .filter(|&other| other == place || facts.is_length(other))
            .collect();
        let at = with_scale.iter().position(|&other| other == place)?;
        let mut alone = facts.only(&with_scale);
        if self.is_good(&self.solve(&alone), &alone) {
            // The touches agree with the pictures. The trouble comes from another fact.
            return None;
        }
        let mut whole = facts.clone();
        for _ in 0..all / RIGHT_FOR_WRONG {
            let off = alone.touches_off(at, &self.solve(&alone));
            let mut suspects: Vec<usize> = (0..off.len()).collect();
            suspects.sort_by(|&a, &b| off[b].total_cmp(&off[a]));
            suspects.truncate(SUSPECTS);
            let tries: Vec<Option<(f64, Facts)>> = side_by_side(&suspects, |&touch| {
                let rest = alone.without_touch(at, touch, self.alone)?;
                Some((self.trouble(&rest), rest))
            });
            let costs: Vec<f64> = tries
                .iter()
                .map(|one| one.as_ref().map_or(f64::INFINITY, |(trouble, _)| *trouble))
                .collect();
            let best = least(&costs)?;
            whole = whole.without_touch(place, suspects[best], self.alone)?;
            alone = tries.into_iter().nth(best)??.1;
            if self.is_good(&self.solve(&alone), &alone) {
                let fit = self.solve(&whole);
                return Some((whole, fit));
            }
        }
        None
    }

    fn solve(&self, facts: &Facts) -> Fit {
        let options = Options {
            facts: Some(facts),
            ..fine_options(self.noise)
        };
        solve(self.alone.clone(), self.seen, &options)
    }

    /// Returns by how much the cost of the pixels is higher than without facts.
    fn rise(&self, fit: &Fit) -> f64 {
        total_cost(fit, self.seen, &fine_options(self.noise)) - self.pixels
    }

    fn is_good(&self, fit: &Fit, facts: &Facts) -> bool {
        let chance = CLEAR_RISE + RISE_FOR_EACH * facts.equations() as f64;
        let is_near = facts.all_off(fit).iter().all(|off| *off <= MOST_OFF);
        is_near && self.rise(fit) <= chance * self.variance
    }

    /// Returns how badly the facts fit to the pictures and to each other, in squared standard
    /// deviations. Here the pixels and the facts count alike. With the strong pull of the
    /// solver, a true but rough fact would look worse than a wrong one that bent the machine.
    /// Every independent number that a true fact says is off by about one deviation. This much is
    /// no trouble, so that a fact that says much is not blamed for it.
    fn trouble(&self, facts: &Facts) -> f64 {
        if facts.equations() == 0 {
            return 0.0;
        }
        let fit = self.solve(facts);
        self.rise(&fit) / self.variance + facts.sum_of_squares(&fit) - facts.equations() as f64
    }
}

/// Returns the place of the lowest number.
fn least(numbers: &[f64]) -> Option<usize> {
    (0..numbers.len()).min_by(|&a, &b| numbers[a].total_cmp(&numbers[b]))
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_place_of_the_lowest_number_is_found() {
        assert_eq!(least(&[3.0, f64::INFINITY, -1.0]), Some(2));
        assert_eq!(least(&[]), None);
    }
}
