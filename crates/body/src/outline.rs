//! Splits each picture into machine, free and unknown.
//!
//! A wrong "free" removes real material from a shape, and a wrong "unknown" costs nothing but
//! one look. So each rule here calls a pixel free only when the picture clearly shows the
//! background.

use crate::{
    album::Album,
    background::{Background, background},
    behind::Reach,
    distance::{STEPS, distances},
    mask::{Mark, Mask},
    parallel,
    window::{pick, sums},
};
use mechanism::Mechanism;

/// One look at the machine: which camera, the joint positions, and what the picture shows.
#[derive(Clone, Debug)]
pub struct Sight {
    /// Index of the camera in `Mechanism::cameras`.
    pub camera: usize,
    /// The position of each joint.
    pub positions: Vec<f64>,
    pub mask: Mask,
    /// Pixels of the camera for each pixel of the mask, along one side.
    pub shrink: usize,
}

/// Averages of this many pixels to each side are compared with the background.
const SMOOTH: usize = 1;
/// The pattern around a pixel reaches this many pixels to each side.
const PATTERN: usize = 3;
/// A change below this many times the noise, and at least this many steps of brightness, is
/// none.
const SAME: [f32; 2] = [1.2, 4.0];
/// A change above this many times the noise, and at least this many steps, is a certain one.
const OTHER: [f32; 2] = [3.0, 10.0];
/// A background with a spread of this many times the noise has a pattern.
const PATTERNED: f32 = 2.5;
/// Least likeness (correlation) of a pattern that is the same.
const ALIKE: f32 = 0.6;
/// Least likeness of a pattern in a shadow. Higher, because the brightness says otherwise.
const ALIKE_IN_SHADOW: f32 = 0.8;
/// A shadow leaves this share of the light.
const SHADOW: [f32; 2] = [0.5, 1.0];
/// A free gap narrower than this share of the picture width may be a place where the machine
/// looks like the background.
const GAP: f64 = 0.012;
/// So may a free island smaller than this share of the picture.
const ISLAND: f64 = 0.003;

/// Finds the outline of the machine in each picture of an album. The learned machine tells
/// where the pictures can show the background.
pub fn outlines(mechanism: &Mechanism, album: &Album) -> Vec<Sight> {
    let reach = Reach {
        mechanism,
        camera: &mechanism.cameras[album.camera],
        shrink: album.shrink,
        size: [album.width, album.height],
    };
    if album.is_empty() {
        return vec![];
    }
    let plain = Plain::new(&background(album, &reach), album.width);
    parallel::each(&album.pages, |page| Sight {
        camera: album.camera,
        positions: page.positions.clone(),
        mask: Mask::new(album.width, &plain.marks(&page.values)),
        shrink: album.shrink,
    })
}

/// The background, prepared for comparisons.
struct Plain {
    width: usize,
    noise: f32,
    /// 1 where the background is known, else 0.
    known: Vec<f32>,
    values: Vec<f32>,
    /// Number of known pixels in the small and in the large window.
    counts: [Vec<f32>; 2],
    /// Darkest and brightest smoothed background near each pixel. Autofocus moves the picture
    /// by about one pixel.
    range: [Vec<f32>; 2],
    /// Sums of the values and of their squares in the large window.
    sums: [Vec<f32>; 2],
}

impl Plain {
    fn new(background: &Background, width: usize) -> Self {
        let known: Vec<f32> = background
            .values
            .iter()
            .map(|value| f32::from(u8::from(value.is_some())))
            .collect();
        let values: Vec<f32> = background.values.iter().map(|v| v.unwrap_or(0.0)).collect();
        let counts = [SMOOTH, PATTERN].map(|radius| sums(&known, width, radius));
        let smooth = mean(&sums(&values, width, SMOOTH), &counts[0]);
        let squares: Vec<f32> = values.iter().map(|value| value * value).collect();
        Self {
            width,
            noise: background.noise,
            range: [f32::min as fn(f32, f32) -> f32, f32::max].map(|by| pick(&smooth, width, by)),
            sums: [&values, &squares].map(|values| sums(values, width, PATTERN)),
            known,
            values,
            counts,
        }
    }

    /// The mark of each pixel of a picture.
    fn marks(&self, picture: &[u8]) -> Vec<Mark> {
        let seen: Vec<f32> = picture
            .iter()
            .zip(&self.known)
            .map(|(&v, k)| f32::from(v) * k)
            .collect();
        let smooth = mean(&sums(&seen, self.width, SMOOTH), &self.counts[0]);
        let squares: Vec<f32> = seen.iter().map(|value| value * value).collect();
        let both: Vec<f32> = seen.iter().zip(&self.values).map(|(a, b)| a * b).collect();
        let [seen, squares, both] =
            [&seen, &squares, &both].map(|values| sums(values, self.width, PATTERN));
        let mut marks: Vec<Mark> = (0..picture.len())
            .map(|at| {
                let count = self.counts[1][at];
                if self.known[at] == 0.0 || count < 20.0 {
                    return Mark::Unknown;
                }
                let (mean, usual) = (seen[at] / count, self.sums[0][at] / count);
                let change = Change {
                    outside: (self.range[0][at] - smooth[at]).max(smooth[at] - self.range[1][at]),
                    gain: mean / usual.max(1.0),
                    seen: (squares[at] / count - mean * mean).max(0.0),
                    usual: (self.sums[1][at] / count - usual * usual).max(0.0),
                    shared: both[at] / count - mean * usual,
                };
                change.mark(self.noise)
            })
            .collect();
        close_gaps(&mut marks, self.width);
        marks
    }
}

/// Divides sums by their counts.
fn mean(sums: &[f32], counts: &[f32]) -> Vec<f32> {
    sums.iter()
        .zip(counts)
        .map(|(sum, count)| sum / count.max(1.0))
        .collect()
}

/// How the neighborhood of a pixel differs from the background there.
struct Change {
    /// How far the smoothed brightness is outside the usual range.
    outside: f32,
    /// Brightness of the neighborhood as a share of the usual brightness.
    gain: f32,
    /// Variance of the picture, variance of the background, and how much they vary together.
    seen: f32,
    usual: f32,
    shared: f32,
}

impl Change {
    fn mark(&self, noise: f32) -> Mark {
        let least = |[times, steps]: [f32; 2]| (times * noise).max(steps);
        let patterned = self.usual.sqrt() > PATTERNED * noise;
        let alike = self.shared / (self.seen * self.usual).sqrt().max(1e-3);
        if self.outside <= least(SAME) {
            // The machine can be as bright as the background, but it hides the pattern.
            return if patterned && alike < ALIKE {
                Mark::Unknown
            } else {
                Mark::Free
            };
        }
        if (SHADOW[0]..SHADOW[1]).contains(&self.gain) {
            // In a shadow, the pattern gets as much darker as the brightness.
            let contrast = self.shared / self.usual.max(1e-3) / self.gain;
            if patterned && alike > ALIKE_IN_SHADOW && (0.6..1.5).contains(&contrast) {
                return Mark::Free;
            }
            // Without a pattern, a shadow looks like a dark even part.
            if !patterned && self.seen.sqrt() < PATTERNED * noise {
                return Mark::Unknown;
            }
        }
        if self.outside > least(OTHER) {
            Mark::Machine
        } else {
            Mark::Unknown
        }
    }
}

/// Makes narrow free gaps and small free islands unknown.
fn close_gaps(marks: &mut [Mark], width: usize) {
    let half = GAP / 2.0 * width as f64;
    let taken: Vec<bool> = marks.iter().map(|&mark| mark != Mark::Free).collect();
    let wide: Vec<bool> = distances(width, &taken)
        .iter()
        .map(|&far| f64::from(far) > half * STEPS)
        .collect();
    let back = distances(width, &wide);
    for (mark, far) in marks.iter_mut().zip(back) {
        if *mark == Mark::Free && f64::from(far) > half * STEPS {
            *mark = Mark::Unknown;
        }
    }
    let least = (ISLAND * marks.len() as f64) as usize;
    let mut visited = vec![false; marks.len()];
    for start in 0..marks.len() {
        if visited[start] || marks[start] != Mark::Free {
            continue;
        }
        visited[start] = true;
        let mut island = vec![start];
        let mut next = 0;
        while let Some(&at) = island.get(next) {
            next += 1;
            let sides = [
                (at % width > 0).then(|| at - 1),
                (at % width + 1 < width).then_some(at + 1),
                at.checked_sub(width),
                Some(at + width).filter(|&below| below < marks.len()),
            ];
            for side in sides.into_iter().flatten() {
                if !visited[side] && marks[side] == Mark::Free {
                    visited[side] = true;
                    island.push(side);
                }
            }
        }
        if island.len() < least {
            for at in island {
                marks[at] = Mark::Unknown;
            }
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const WIDTH: usize = 200;

    /// A background with stripes in the left half and an even right half.
    fn usual(index: usize) -> f32 {
        let x = index % WIDTH;
        if x < 100 && (x + index / WIDTH) % 8 < 4 {
            100.0
        } else {
            180.0
        }
    }

    fn plain(known: impl Fn(usize) -> bool) -> Plain {
        let values = (0..WIDTH * 100).map(|index| known(index).then(|| usual(index)));
        let background = Background {
            values: values.collect(),
            noise: 2.0,
        };
        Plain::new(&background, WIDTH)
    }

    /// The marks in the middle of a square of 40 pixels, at the left and at the right, when
    /// `change` changes the background there.
    fn look(change: fn(f32) -> f32) -> [Mark; 2] {
        let picture = (0..WIDTH * 100).map(|index| {
            let [x, y] = [index % 100, index / WIDTH];
            let inside = (30..70).contains(&x) && (30..70).contains(&y);
            if inside {
                change(usual(index))
            } else {
                usual(index)
            }
        });
        let picture: Vec<u8> = picture.map(|value| value as u8).collect();
        let marks = plain(|_| true).marks(&picture);
        assert_eq!(marks[10 * WIDTH + 50], Mark::Free);
        [50, 150].map(|x| marks[50 * WIDTH + x])
    }

    #[test]
    fn a_dark_part_is_the_machine() {
        assert_eq!(look(|_| 30.0), [Mark::Machine; 2]);
    }

    #[test]
    fn a_shadow_is_free_on_a_pattern_and_unknown_elsewhere() {
        assert_eq!(look(|value| 0.8 * value), [Mark::Free, Mark::Unknown]);
    }

    #[test]
    fn a_part_as_bright_as_the_background_hides_its_pattern() {
        assert_eq!(look(|_| 140.0)[0], Mark::Unknown);
    }

    #[test]
    fn an_unknown_background_tells_nothing() {
        let picture = vec![30; WIDTH * 100];
        let marks = plain(|index| index % WIDTH < 100).marks(&picture);
        assert_eq!(marks[50 * WIDTH + 150], Mark::Unknown);
        assert_eq!(marks[50 * WIDTH + 50], Mark::Machine);
    }

    #[test]
    fn a_narrow_gap_and_a_small_island_are_not_free() {
        let mut marks = vec![Mark::Machine; 1000 * 100];
        for y in 0..100 {
            marks[y * 1000 + 100..y * 1000 + 108].fill(Mark::Free);
            marks[y * 1000 + 500..y * 1000 + 560].fill(Mark::Free);
        }
        for y in 40..56 {
            marks[y * 1000 + 800..y * 1000 + 816].fill(Mark::Free);
        }
        close_gaps(&mut marks, 1000);
        assert_eq!(marks[50 * 1000 + 104], Mark::Unknown);
        assert_eq!(marks[50 * 1000 + 530], Mark::Free);
        assert_eq!(marks[48 * 1000 + 808], Mark::Unknown);
    }
}
