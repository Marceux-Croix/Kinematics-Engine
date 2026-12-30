//! How far each pixel is from the nearest pixel of a kind.

/// Steps of the result for each pixel of distance.
pub(crate) const STEPS: f64 = 3.0;

/// Returns the distance of each pixel from the nearest one where `is_goal` is true, in thirds
/// of a pixel. The largest value means that far or farther. The edge of the picture is no goal.
///
/// The method adds 3 for a straight step and 4 for a diagonal one (Borgefors, 1986). The result
/// is at most 6% wrong, and it needs only two passes over the picture.
pub(crate) fn distances(width: usize, is_goal: &[bool]) -> Vec<u8> {
    let mut far: Vec<u8> = is_goal
        .iter()
        .map(|&goal| if goal { 0 } else { u8::MAX })
        .collect();
    let height = far.len() / width;
    let relax = |far: &mut [u8], at: usize, from: usize, step: u8| {
        far[at] = far[at].min(far[from].saturating_add(step));
    };
    for y in 0..height {
        for x in 0..width {
            let at = y * width + x;
            if x > 0 {
                relax(&mut far, at, at - 1, 3);
            }
            if y > 0 {
                relax(&mut far, at, at - width, 3);
                if x > 0 {
                    relax(&mut far, at, at - width - 1, 4);
                }
                if x + 1 < width {
                    relax(&mut far, at, at - width + 1, 4);
                }
            }
        }
    }
    for y in (0..height).rev() {
        for x in (0..width).rev() {
            let at = y * width + x;
            if x + 1 < width {
                relax(&mut far, at, at + 1, 3);
            }
            if y + 1 < height {
                relax(&mut far, at, at + width, 3);
                if x > 0 {
                    relax(&mut far, at, at + width - 1, 4);
                }
                if x + 1 < width {
                    relax(&mut far, at, at + width + 1, 4);
                }
            }
        }
    }
    far
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn distances_are_close_to_the_true_ones() {
        let mut goal = vec![false; 41 * 41];
        goal[20 * 41 + 20] = true;
        let far = distances(41, &goal);
        for (index, &got) in far.iter().enumerate() {
            let [x, y] = [index % 41, index / 41].map(|v| v as f64 - 20.0);
            let error = f64::from(got) / STEPS - x.hypot(y);
            assert!(error.abs() <= 0.08 * x.hypot(y), "{x} {y} {error}");
        }
    }

    #[test]
    fn without_a_goal_everything_is_far() {
        assert!(distances(5, &[false; 25]).iter().all(|&far| far == u8::MAX));
    }
}
