//! Notices when a camera has moved, from the things behind the arm.

use crate::{
    Drift, Gray,
    corners::find_corners,
    flow::{Patch, follow},
};

/// The view of one camera at a time when its place was known.
pub struct Steady {
    first: Vec<Gray>,
    background: Vec<[f32; 2]>,
}

const LEVELS: usize = 5;
const POINTS: usize = 80;
const SPACING: f32 = 25.0;
/// With fewer points than this in the background, nothing can be said.
const FEWEST: usize = 12;
const ROUND_TRIP: f32 = 0.7;
const ALIKE: f32 = 0.8;
/// Widest shift that is searched, in pixels of the smallest picture.
const WIDEST: i32 = 12;

impl Steady {
    /// `moves` tells whether the arm has been seen at a pixel.
    pub fn new(first: Gray, moves: impl Fn(usize, usize) -> bool) -> Self {
        let background = find_corners(&first, |x, y| !moves(x, y), POINTS, SPACING);
        Self {
            first: first.pyramid(LEVELS),
            background,
        }
    }

    pub fn first(&self) -> &Gray {
        &self.first[0]
    }

    /// Usual shift of the background since then, in pixels. It is infinite when
    /// the background cannot be found again, and `None` when there never was one.
    pub fn shift(&self, now: &Gray) -> Option<f64> {
        if self.background.len() < FEWEST {
            return None;
        }
        let places: Vec<[f64; 2]> = self.background.iter().map(|spot| outer(*spot)).collect();
        let mut shifts: Vec<f64> = self
            .find(now, &places)
            .iter()
            .zip(&places)
            .filter_map(|(now, then)| now.map(|now| (now[0] - then[0]).hypot(now[1] - then[1])))
            .collect();
        if shifts.len() < FEWEST.max(self.background.len() / 4) {
            return Some(f64::INFINITY);
        }
        shifts.sort_by(f64::total_cmp);
        Some(shifts[shifts.len() / 2])
    }

    /// How the whole picture has changed since then, for example by autofocus.
    /// Without a background to compare, nothing is known and nothing is changed.
    pub fn drift(&self, now: &Gray) -> Drift {
        let places: Vec<[f64; 2]> = self.background.iter().map(|spot| outer(*spot)).collect();
        let found = self.find(now, &places).into_iter();
        let pairs: Vec<_> = places
            .iter()
            .zip(found)
            .filter_map(|(then, now)| Some((*then, now?)))
            .collect();
        Drift::between(&pairs).unwrap_or(Drift::NONE)
    }

    /// Finds places of the first picture again, also after a wide shift.
    pub fn find(&self, now: &Gray, places: &[[f64; 2]]) -> Vec<Option<[f64; 2]>> {
        let now = now.clone().pyramid(LEVELS);
        let shift = rough_shift(&self.first[LEVELS - 1], &now[LEVELS - 1]);
        let shift = shift.map(|cells| (cells << (LEVELS - 1)) as f32);
        let find = |place: &[f64; 2]| {
            let start = place.map(|value| (value - 0.5) as f32);
            let guess = Patch::at([start[0] + shift[0], start[1] + shift[1]]);
            let (found, alike) = follow(&self.first, &now, start, guess)?;
            let (back, _) = follow(&now, &self.first, found.place, Patch::at(start))?;
            let miss = (back.place[0] - start[0]).hypot(back.place[1] - start[1]);
            (alike > ALIKE && miss < ROUND_TRIP).then(|| outer(found.place))
        };
        places.iter().map(find).collect()
    }
}

/// Pixel centers lie half a pixel in from the corner of the picture.
fn outer(place: [f32; 2]) -> [f64; 2] {
    place.map(|value| f64::from(value) + 0.5)
}

/// The whole-pixel shift at which two small pictures are most alike.
fn rough_shift(old: &Gray, new: &Gray) -> [i32; 2] {
    let shifts = (-WIDEST..=WIDEST).flat_map(|y| (-WIDEST..=WIDEST).map(move |x| [x, y]));
    let unlike = |[dx, dy]: [i32; 2]| -> f32 {
        let pairs = || {
            let rows =
                (0..old.height as i32).filter(|y| (0..new.height as i32).contains(&(y + dy)));
            rows.flat_map(|y| {
                let columns =
                    (0..old.width as i32).filter(|x| (0..new.width as i32).contains(&(x + dx)));
                columns.map(move |x| (x, y))
            })
            .map(|(x, y)| {
                let was = old.at(x as usize, y as usize);
                (was, new.at((x + dx) as usize, (y + dy) as usize))
            })
        };
        let count = pairs().count() as f32;
        // A change of the exposure is not a shift.
        let brighter = pairs().map(|(was, is)| is - was).sum::<f32>() / count;
        pairs()
            .map(|(was, is)| (is - was - brighter).abs())
            .sum::<f32>()
            / count
    };
    shifts
        .map(|shift| (unlike(shift), shift))
        .min_by(|a, b| a.0.total_cmp(&b.0))
        .map_or([0, 0], |(_, shift)| shift)
}
