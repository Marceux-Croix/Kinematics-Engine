//! Tells the machine from the things behind it, from pictures in which each motor turned
//! one way and then the other.
//!
//! A spot on a moving part changes both times, because the part leaves it both times. A
//! spot behind the machine changes only when a part covers it, and a part that swings one
//! way uncovers what lies on the other side.

use crate::{Gray, change::Usual};

/// For each pixel, whether it shows a moving part. `moving` holds two pictures for each
/// motor, turned one way and then the other. A single last picture counts for both ways.
/// `visible` is the least change of brightness that counts.
pub fn on_machine(first: &Gray, moving: &[Gray], visible: f32) -> Vec<bool> {
    let usual = Usual::new(first);
    let mut on = vec![false; first.values.len()];
    for ways in moving.chunks(2) {
        for (index, on) in on.iter_mut().enumerate() {
            *on |= ways.iter().all(|way| usual.differs(way, index, visible));
        }
    }
    on
}

#[cfg(test)]
mod tests {
    use super::*;

    const WIDTH: usize = 90;

    /// A wall with stripes and a bar of another pattern before it.
    fn picture(bar: usize) -> Gray {
        let values = (0..WIDTH * 20).map(|index| {
            let (x, y) = (index % WIDTH, index / WIDTH);
            if (bar..bar + 12).contains(&x) {
                f32::from(u8::from((x - bar + 2 * y) % 5 < 2)) * 60.0 + 100.0
            } else {
                f32::from(u8::from((x + y) % 7 < 3)) * 200.0
            }
        });
        Gray {
            width: WIDTH,
            height: 20,
            values: values.collect(),
        }
    }

    #[test]
    fn a_wall_that_the_bar_covers_on_one_side_is_not_the_bar() {
        let on = on_machine(&picture(40), &[picture(22), picture(58)], 14.0);
        let share = |from: usize, to: usize| {
            let inside = |index: &usize| (from..to).contains(&(index % WIDTH));
            let spots = (0..on.len()).filter(inside).filter(|index| on[*index]);
            spots.count() as f64 / (20 * (to - from)) as f64
        };
        // The outline can look like the wall beside it.
        assert!(share(42, 50) > 0.9, "{}", share(42, 50));
        assert_eq!(share(0, 40) + share(52, WIDTH), 0.0);
    }
}
