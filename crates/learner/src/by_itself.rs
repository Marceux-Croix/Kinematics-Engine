//! Hides what changes in the pictures while the machine stands still, such as a screen or a
//! person in the background, so that it is not taken for a part of the machine.

use vision::{Gray, Usual, VISIBLE_CHANGE};

/// Around a changed pixel, this many pixels to each side are hidden too.
const BORDER: usize = 3;

/// The places of one camera that change by themselves.
pub struct ByItself {
    first: Gray,
    changes: Vec<bool>,
}

impl ByItself {
    /// All pictures show the machine at the same pose, at different times.
    pub fn new<'a>(first: &Gray, later: impl Iterator<Item = &'a Gray>) -> Self {
        let usual = Usual::new(first);
        let mut changes = vec![false; first.values.len()];
        for picture in later {
            for index in 0..changes.len() {
                if usual.differs(picture, index, VISIBLE_CHANGE) {
                    let (x, y) = (index % first.width, index / first.width);
                    let right = (x + BORDER).min(first.width - 1);
                    for row in y.saturating_sub(BORDER)..=(y + BORDER).min(first.height - 1) {
                        let start = row * first.width;
                        changes[start + x.saturating_sub(BORDER)..=start + right].fill(true);
                    }
                }
            }
        }
        Self {
            first: first.clone(),
            changes,
        }
    }

    /// The picture with these places as they were first.
    pub fn hide(&self, mut picture: Gray) -> Gray {
        let places = self.first.values.iter().zip(&self.changes);
        for (value, (first, _)) in picture.values.iter_mut().zip(places).filter(|(_, p)| *p.1) {
            *value = *first;
        }
        picture
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const WIDTH: usize = 60;

    /// A machine at the left and a screen at the right, each with its own brightness.
    fn picture(machine: f32, screen: f32) -> Gray {
        let value = |index: usize| match index % WIDTH {
            5..15 => machine,
            40..50 => screen,
            _ => 120.0,
        };
        Gray {
            width: WIDTH,
            height: 20,
            values: (0..WIDTH * 20).map(value).collect(),
        }
    }

    #[test]
    fn a_screen_is_hidden_and_the_machine_is_not() {
        let first = picture(50.0, 200.0);
        let by_itself = ByItself::new(&first, [picture(50.0, 90.0)].iter());
        let shown = by_itself.hide(picture(180.0, 20.0));
        assert_eq!(shown.values, picture(180.0, 200.0).values);
    }

    #[test]
    fn a_calm_background_hides_nothing() {
        let first = picture(50.0, 200.0);
        let by_itself = ByItself::new(&first, [picture(52.0, 199.0)].iter());
        let moved = picture(180.0, 20.0);
        assert_eq!(by_itself.hide(moved.clone()).values, moved.values);
    }
}
