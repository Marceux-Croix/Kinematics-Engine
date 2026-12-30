//! Small changes of the whole picture that are not motion of the arm: autofocus
//! changes its size a little, and a camera on a desk trembles.

/// A change of size and place, with a small turn: `now = then * [a -b; b a] + shift`.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Drift {
    /// `[a, b]`: the change of size and the turn.
    turn: [f64; 2],
    shift: [f64; 2],
}

/// A place then and now.
type Pair = ([f64; 2], [f64; 2]);

impl Drift {
    /// No change at all.
    pub const NONE: Self = Self {
        turn: [1.0, 0.0],
        shift: [0.0, 0.0],
    };

    /// The change that explains most pairs of places, then and now. Things that
    /// moved on their own are left out.
    pub fn between(pairs: &[([f64; 2], [f64; 2])]) -> Option<Self> {
        const FEWEST: usize = 10;
        const ROUNDS: usize = 6;
        let mut kept = pairs.to_vec();
        if kept.len() < FEWEST {
            return None;
        }
        // The usual shift is right even when many things moved.
        let usual = [0, 1].map(|axis| {
            let mut shifts: Vec<f64> = pairs.iter().map(|(a, b)| b[axis] - a[axis]).collect();
            shifts.sort_by(f64::total_cmp);
            shifts[shifts.len() / 2]
        });
        let mut drift = Self {
            shift: usual,
            ..Self::NONE
        };
        for _ in 0..ROUNDS {
            let miss = |(then, now): &Pair| {
                let there = drift.apply(*then);
                (there[0] - now[0]).hypot(there[1] - now[1])
            };
            let mut misses: Vec<f64> = kept.iter().map(miss).collect();
            misses.sort_by(f64::total_cmp);
            let limit = 3.0 * misses[misses.len() / 2] + 0.02;
            let before = kept.len();
            kept.retain(|pair| miss(pair) <= limit);
            if kept.len() < FEWEST {
                return None;
            }
            drift = Self::fit(&kept)?;
            if kept.len() == before {
                break;
            }
        }
        Some(drift)
    }

    /// Least squares for all pairs.
    fn fit(pairs: &[Pair]) -> Option<Self> {
        let count = pairs.len() as f64;
        let middle = |pick: fn(&Pair) -> [f64; 2]| {
            [0, 1].map(|axis| pairs.iter().map(|pair| pick(pair)[axis]).sum::<f64>() / count)
        };
        let (then, now) = (middle(|pair| pair.0), middle(|pair| pair.1));
        let (mut size, mut along, mut across) = (0.0, 0.0, 0.0);
        for (a, b) in pairs {
            let (ax, ay) = (a[0] - then[0], a[1] - then[1]);
            let (bx, by) = (b[0] - now[0], b[1] - now[1]);
            size += ax * ax + ay * ay;
            along += ax * bx + ay * by;
            across += ax * by - ay * bx;
        }
        if size < 1.0 {
            return None;
        }
        let turn = [along / size, across / size];
        let moved = Self {
            turn,
            shift: [0.0, 0.0],
        }
        .apply(then);
        Some(Self {
            turn,
            shift: [now[0] - moved[0], now[1] - moved[1]],
        })
    }

    /// Where a place of the earlier picture is now.
    pub fn apply(&self, [x, y]: [f64; 2]) -> [f64; 2] {
        let [a, b] = self.turn;
        [a * x - b * y + self.shift[0], b * x + a * y + self.shift[1]]
    }

    /// Where a place of the present picture was before the change.
    pub fn undo(&self, [x, y]: [f64; 2]) -> [f64; 2] {
        let [a, b] = self.turn;
        let size = a * a + b * b;
        let (x, y) = (x - self.shift[0], y - self.shift[1]);
        [(a * x + b * y) / size, (a * y - b * x) / size]
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_change_is_found_and_undone_although_some_things_moved() {
        let truth = Drift {
            turn: [1.003, 0.002],
            shift: [-1.5, 0.7],
        };
        let mut pairs: Vec<_> = (0..60)
            .map(|i| [f64::from(i % 10) * 120.0, f64::from(i / 10) * 100.0])
            .map(|place| (place, truth.apply(place)))
            .collect();
        for (_, now) in pairs.iter_mut().step_by(4) {
            now[0] += 25.0;
        }
        let found = Drift::between(&pairs).unwrap();
        let place = [900.0, 30.0];
        let back = found.undo(truth.apply(place));
        assert!((back[0] - place[0]).hypot(back[1] - place[1]) < 1e-6);
    }

    #[test]
    fn too_few_things_say_nothing() {
        assert_eq!(Drift::between(&[([0.0, 0.0], [1.0, 1.0]); 5]), None);
        // All at one place, so the size cannot be seen.
        assert_eq!(Drift::between(&[([3.0, 3.0], [3.0, 3.0]); 20]), None);
    }
}
