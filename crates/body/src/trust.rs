//! How far a part's place in the pictures can be trusted.
//!
//! The learned joints are not exact, and a part can look like the background. Both make
//! places free that are not. The followed points show how often this happens, because they are
//! surely on the part: a picture that calls such a place free is wrong.

/// Pixels that are always kept as a distance from the machine. Autofocus moves the edge of the
/// picture by up to one pixel.
const LEAST_MARGIN: f64 = 1.0;
/// Largest margin, in pixels. Points with larger errors are on another part.
const MOST_MARGIN: f64 = 20.0;
/// The margin covers this share of the looks at the points.
const COVERED: f64 = 0.99;
/// Fewest looks that must agree before a cube goes.
const FEWEST_VOTES: f64 = 3.0;
/// Of the points, this share must be safe with the chosen number of votes.
const SAFE: f64 = 0.95;
/// A cube goes only when free looks are this many times more usual than wrong ones at the points.
const CLEARLY: f64 = 1.5;
/// Fewest looks at a point before its share of errors says something.
const FEWEST_LOOKS: usize = 5;

/// The rules for the cubes of one part.
#[derive(Clone, Copy, Debug)]
pub(crate) struct Trust {
    /// A place counts as free only this many pixels inside the free area.
    pub margin: f64,
    /// Share of the looks that call a true place of the part free all the same.
    pub wrong: f64,
}

impl Trust {
    /// Learns the rules from the points of a part. `clearances` holds, for each point, how many
    /// pixels each look puts it into the free area.
    pub fn learn(clearances: &[Vec<f64>]) -> Self {
        let all: Vec<f64> = clearances
            .iter()
            .flatten()
            .map(|clear| clear.max(0.0))
            .collect();
        let margin = LEAST_MARGIN + quantile(all, COVERED).min(MOST_MARGIN - LEAST_MARGIN);
        let told = clearances
            .iter()
            .filter(|looks| looks.len() >= FEWEST_LOOKS);
        let shares = told.map(|looks| {
            let wrong = looks.iter().filter(|clear| **clear > margin).count();
            wrong as f64 / looks.len() as f64
        });
        Self {
            margin,
            wrong: quantile(shares.collect(), SAFE),
        }
    }

    /// Whether a cube goes after `free` of `all` looks saw through it.
    pub fn carves(&self, free: u16, all: u16) -> bool {
        f64::from(free) >= FEWEST_VOTES && f64::from(free) > CLEARLY * self.wrong * f64::from(all)
    }
}

/// The value that this share of the values does not exceed. Zero without values.
fn quantile(mut values: Vec<f64>, share: f64) -> f64 {
    values.sort_by(f64::total_cmp);
    let at = (values.len() as f64 * share) as usize;
    values
        .get(at.min(values.len().saturating_sub(1)))
        .copied()
        .unwrap_or(0.0)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_good_model_needs_a_small_margin_and_three_looks() {
        let trust = Trust::learn(&vec![vec![0.0; 50]; 20]);
        assert_eq!(trust.margin, LEAST_MARGIN);
        assert!(!trust.carves(2, 50) && trust.carves(3, 50));
    }

    #[test]
    fn errors_of_the_model_widen_the_margin() {
        let looks: Vec<f64> = (0..50).map(|look| f64::from(look % 5)).collect();
        assert_eq!(Trust::learn(&vec![looks; 20]).margin, LEAST_MARGIN + 4.0);
    }

    #[test]
    fn a_part_that_often_looks_free_needs_more_looks() {
        let looks: Vec<f64> = (0..50)
            .map(|look| if look < 10 { 60.0 } else { 0.0 })
            .collect();
        let trust = Trust::learn(&vec![looks; 20]);
        assert!(!trust.carves(12, 50) && trust.carves(20, 50));
    }
}
