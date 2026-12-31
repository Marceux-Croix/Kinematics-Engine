//! Matches the patches of an earlier picture with a new one, near the places where the
//! model has them.

use vision::{Gray, Seen, Sharpener, center};

/// With this many points of a tip, one camera needs no other way to find more.
pub const ENOUGH: usize = 12;
/// Steps of the wide search, in pixels of pictures of half the size. The matcher finds a
/// patch up to 5 pixels from where it starts, so neighboring steps overlap. All steps
/// together reach about 24 pixels of the full picture. That is about 3 times the
/// usual error of a learned model, for a machine that fills half of a picture 1920 pixels
/// wide.
const STEPS: [f64; 3] = [-7.0, 0.0, 7.0];

/// Finds the points of one part. `starts` are their places in the picture `first`, and
/// `rough` those that the model expects in the picture `now`.
pub fn search(
    first: &Gray,
    starts: &[[f64; 2]],
    now: &Gray,
    rough: &[[f64; 2]],
) -> Vec<Option<Seen>> {
    let found = near(first, starts, now, rough);
    if count(&found) >= ENOUGH {
        return found;
    }
    // A model that is a little wrong shifts all points of a part by nearly the same way.
    let Some(shift) = common_shift(first, starts, now, rough) else {
        return found;
    };
    let shifted: Vec<_> = rough.iter().map(|&place| add(place, shift)).collect();
    let again = near(first, starts, now, &shifted);
    match count(&again) > count(&found) {
        true => again,
        false => found,
    }
}

/// The number of points that were found.
pub fn count(found: &[Option<Seen>]) -> usize {
    found.iter().flatten().count()
}

/// The usual way from the rough places to the found ones, from the step of the wide search
/// that finds the most. It works on pictures of half the size, which is faster and reaches
/// farther.
fn common_shift(
    first: &Gray,
    starts: &[[f64; 2]],
    now: &Gray,
    rough: &[[f64; 2]],
) -> Option<[f64; 2]> {
    let half = |picture: &Gray| picture.clone().pyramid(2).pop();
    let (first, now) = (half(first)?, half(now)?);
    let small = |places: &[[f64; 2]]| -> Vec<[f64; 2]> {
        places.iter().map(|place| place.map(|v| v / 2.0)).collect()
    };
    let (starts, rough) = (small(starts), small(rough));
    let steps = STEPS.iter().flat_map(|&x| STEPS.map(|y| [x, y]));
    let tries = steps.map(|step| {
        let moved: Vec<_> = rough.iter().map(|&place| add(place, step)).collect();
        near(&first, &starts, &now, &moved)
    });
    let best = tries.max_by_key(|found| count(found))?;
    let pairs = || {
        let pairs = best.iter().zip(&rough);
        pairs.filter_map(|(seen, rough)| Some((seen.as_ref()?.place, *rough)))
    };
    let middle = |axis: usize| {
        let mut ways: Vec<f64> = pairs()
            .map(|(seen, rough)| seen[axis] - rough[axis])
            .collect();
        ways.sort_by(f64::total_cmp);
        ways.get(ways.len() / 2).map(|way| 2.0 * way)
    };
    Some([middle(0)?, middle(1)?])
}

fn add(place: [f64; 2], shift: [f64; 2]) -> [f64; 2] {
    [place[0] + shift[0], place[1] + shift[1]]
}

/// Matches each patch of the first picture within a few pixels of a rough place.
fn near(first: &Gray, starts: &[[f64; 2]], now: &Gray, rough: &[[f64; 2]]) -> Vec<Option<Seen>> {
    let pixel = |p: &[f64; 2]| p.map(|value| (value - 0.5) as f32);
    let sharpener = Sharpener::new(first.clone(), starts.iter().map(pixel).collect());
    let rough: Vec<_> = rough.iter().map(|p| Some(pixel(p))).collect();
    let sharp = sharpener.sharpen(now.clone(), &rough);
    sharp
        .into_iter()
        .map(|sharp| sharp.map(|sharp| Seen::sharp(center(sharp.place))))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    const SIDE: usize = 400;

    /// Spots of several sizes on a gray wall, moved by a whole number of pixels.
    fn picture([right, down]: [i32; 2]) -> Gray {
        let value = |index: usize| {
            let x = (index % SIDE) as f32 - right as f32;
            let y = (index / SIDE) as f32 - down as f32;
            let spots = (0..60).map(|n| {
                let n = n as f32;
                let (u, v) = (100.0 + (n * 73.0) % 200.0, 100.0 + (n * 131.0) % 197.0);
                let size = 8.0 + (n * 7.0) % 20.0;
                let far = (x - u).powi(2) + (y - v).powi(2);
                (30.0 + (n * 17.0) % 60.0) * (-far / size).exp()
            });
            90.0 + spots.sum::<f32>()
        };
        Gray {
            width: SIDE,
            height: SIDE,
            values: (0..SIDE * SIDE).map(value).collect(),
        }
    }

    #[test]
    fn a_part_is_found_that_is_farther_from_the_model_than_a_patch_can_jump() {
        let starts: Vec<[f64; 2]> = (0..30)
            .map(|n| {
                [
                    f64::from(100 + n * 73 % 200),
                    f64::from(100 + n * 131 % 197),
                ]
            })
            .map(|place| place.map(|value| value + 0.5))
            .collect();
        let (first, now) = (picture([0, 0]), picture([17, -12]));
        assert!(count(&near(&first, &starts, &now, &starts)) < ENOUGH);
        let found = search(&first, &starts, &now, &starts);
        assert!(count(&found) >= 20, "{}", count(&found));
        for (start, seen) in starts.iter().zip(&found) {
            let Some(seen) = seen else { continue };
            let miss = (seen.place[0] - start[0] - 17.0).hypot(seen.place[1] - start[1] + 12.0);
            assert!(miss < 0.2, "{miss}");
        }
    }
}
