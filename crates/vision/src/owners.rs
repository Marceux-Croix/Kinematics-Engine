//! Tells which spots of the machine move with which motor, before anything is known about it.

use crate::{Gray, on_machine::on_machine};

/// A motor that changes fewer pixels than this shows only noise.
const FEWEST: usize = 40;

/// For each pixel the motor that owns it: of all motors that move the spot, the one that moves
/// the least of the picture. On an arm that is the joint nearest to the spot. The second result
/// has the owners in the order of what they move, the smallest first.
pub fn owners(first: &Gray, moving: &[Gray], visible: f32) -> (Vec<Option<usize>>, Vec<usize>) {
    let moved: Vec<Vec<bool>> = moving
        .chunks(2)
        .map(|ways| on_machine(first, ways, visible))
        .collect();
    let areas = moved.iter().map(|on| on.iter().filter(|on| **on).count());
    let mut order: Vec<(usize, usize)> = areas.enumerate().map(|(m, area)| (area, m)).collect();
    order.retain(|(area, _)| *area >= FEWEST);
    order.sort_unstable();
    let order: Vec<usize> = order.into_iter().map(|(_, motor)| motor).collect();
    let owner = |pixel: usize| order.iter().copied().find(|&motor| moved[motor][pixel]);
    ((0..first.values.len()).map(owner).collect(), order)
}

#[cfg(test)]
mod tests {
    use super::*;

    const WIDTH: usize = 80;

    /// An arm of two parts. The first motor shifts both, the second one only the hand.
    fn picture(arm: usize, hand: usize) -> Gray {
        let value = |index: usize| {
            let (x, y) = (index % WIDTH, index / WIDTH);
            match () {
                () if y < 8 && (arm..arm + 10).contains(&x) => 200.0,
                () if (8..14).contains(&y) && (hand..hand + 10).contains(&x) => 200.0,
                () => 40.0,
            }
        };
        Gray {
            width: WIDTH,
            height: 20,
            values: (0..WIDTH * 20).map(value).collect(),
        }
    }

    #[test]
    fn the_hand_belongs_to_the_last_motor_and_the_arm_to_the_first() {
        let moving = [
            picture(20, 20),
            picture(50, 50),
            picture(35, 20),
            picture(35, 50),
        ];
        let (owner, order) = owners(&picture(35, 35), &moving, 14.0);
        assert_eq!(order, [1, 0]);
        assert_eq!(owner[4 * WIDTH + 40], Some(0));
        assert_eq!(owner[10 * WIDTH + 40], Some(1));
        assert_eq!(owner[10 * WIDTH + 70], None);
    }
}
