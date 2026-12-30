//! Which followed points the pictures confirm as material of their part.
//!
//! A followed point can be given to the wrong part. While only the first joint turns, a point
//! of the forearm moves like a point of the first part, and a point of the wall on the axis of
//! a joint never moves at all. A part that starts from such points gets far too large. But a
//! point of a part is on the machine in every position. So a point that the pictures often show
//! as free, after all other joints moved too, is not on this part.
//!
//! The depth of the still things is not used here. It protects material behind the base from
//! being carved, but it also hides that a point on the wall was never on the machine.

use crate::{behind::TILE, look::Look, outline::Sight, parallel};
use mechanism::Mechanism;
use nalgebra::{Isometry3, Point3};

/// Pictures that are unpacked at the same time. This limits the memory.
const AT_ONCE: usize = 16;
/// A point counts as free only this many pixels inside the free area. The learned joints are a
/// little wrong, so a true point at the edge of its part can fall just outside the outline.
const CLEARLY_FREE: f64 = 6.0;
/// A point that is free in more than this share of the pictures is not on its part. In four
/// learning runs, points on their part were never clearly free, and wrong points that showed
/// an error were free in 40% to 60% of the pictures.
const MOST_FREE: f64 = 0.25;
/// With fewer pictures that tell something, the share says nothing.
const FEWEST_LOOKS: u32 = 5;
/// A part with more wrong points than one in this many has no trusted points. In four learning
/// runs, parts with a shape that was far too large had 17% and 33%, the others at most 4%.
const MIXED: usize = 10;

/// Removes from `points`, which holds some points for each part, every point that the pictures
/// contradict. A part that loses more than one point in ten loses all of them: its other points
/// then came the same way, and the pictures cannot show all wrong ones. It then gets no shape.
/// `poses` holds the pose of each part in each picture.
pub(crate) fn confirmed(
    mechanism: &Mechanism,
    sights: &[Sight],
    poses: &[Vec<Isometry3<f64>>],
    points: &mut [Vec<Point3<f64>>],
) {
    // The number of pictures that tell something about each point, and that call it free.
    let mut votes: Vec<Vec<[u32; 2]>> = points.iter().map(|own| vec![[0; 2]; own.len()]).collect();
    let all: Vec<usize> = (0..sights.len()).collect();
    for some in all.chunks(AT_ONCE) {
        let read = parallel::each(some, |&index| {
            let sight = &sights[index];
            let camera = &mechanism.cameras[sight.camera];
            let everywhere = vec![
                f32::INFINITY;
                sight.mask.width.div_ceil(TILE) * sight.mask.height.div_ceil(TILE)
            ];
            let look = Look::new(sight, camera, &everywhere);
            let of_part = |(own, pose): (&Vec<Point3<f64>>, &Isometry3<f64>)| {
                let look = look.at_part(pose);
                let points = own.iter().map(|point| look.clearance(point, 0.0));
                points.collect::<Vec<_>>()
            };
            let parts = points.iter().zip(&poses[index]);
            parts.map(of_part).collect::<Vec<_>>()
        });
        for look in read {
            for (votes, clearances) in votes.iter_mut().zip(look) {
                for (vote, clear) in votes.iter_mut().zip(clearances) {
                    if let Some(clear) = clear {
                        vote[0] += 1;
                        vote[1] += u32::from(clear > CLEARLY_FREE);
                    }
                }
            }
        }
    }
    for (own, votes) in points.iter_mut().zip(votes) {
        let mut votes = votes.into_iter();
        let before = own.len();
        own.retain(|_| {
            votes.next().is_some_and(|[told, free]| {
                told < FEWEST_LOOKS || f64::from(free) <= MOST_FREE * f64::from(told)
            })
        });
        if (before - own.len()) * MIXED > before {
            own.clear();
        }
    }
}
