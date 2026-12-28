//! Printed stickers on the true shape of an arm.

use crate::Mesh;
use nalgebra::{Point3, Vector3};
use rand::{RngExt, SeedableRng, rngs::StdRng};

/// A square sticker with a pattern of its own, in the frame of its link.
#[derive(Clone, Copy, Debug)]
pub struct Sticker {
    pub link: usize,
    middle: Point3<f32>,
    /// Points away from the surface, then along two sides of the sticker.
    frame: [Vector3<f32>; 3],
    /// Half the length of a side in meters.
    half: f32,
    pattern: u64,
}

const EACH_LINK: usize = 3;
/// Side of a sticker, as a share of the arm's reach: 2 cm on a small desktop arm.
const SIDE: f64 = 0.05;
/// Fields along each side of the pattern, without the white border.
const FIELDS: i32 = 6;
const BLACK: [f32; 3] = [0.05; 3];
const WHITE: [f32; 3] = [0.92; 3];

impl Sticker {
    /// The printed color at a place on the surface, or `None` beside the sticker. The
    /// sticker follows a round surface, but it does not go around an edge.
    pub(crate) fn color(&self, place: &Point3<f32>, normal: &Vector3<f32>) -> Option<[f32; 3]> {
        let from = place - self.middle;
        let [out, along, across] = self.frame.map(|axis| from.dot(&axis) / self.half);
        let on = along.abs() < 1.0 && across.abs() < 1.0 && out.abs() < 0.6;
        if !on || normal.dot(&self.frame[0]) < 0.4 {
            return None;
        }
        let field = |value: f32| ((value + 1.0) / 2.0 * (FIELDS + 2) as f32) as i32 - 1;
        let (column, row) = (field(along), field(across));
        let printed = (0..FIELDS).contains(&column) && (0..FIELDS).contains(&row);
        let black = printed && self.pattern >> (row * FIELDS + column) & 1 == 1;
        Some(if black { BLACK } else { WHITE })
    }
}

/// Puts a few stickers on each moving link, on sides that look different ways.
pub(crate) fn place_stickers(mesh: &Mesh, reach: f64, seed: u64) -> Vec<Sticker> {
    let mut rng = StdRng::seed_from_u64(seed);
    let mut stickers: Vec<Sticker> = vec![];
    for (link, facets) in mesh.0.iter().enumerate().skip(1) {
        let areas = facets.iter().map(|facet| {
            let [a, b, c] = &facet.corners;
            (b - a).cross(&(c - a)).norm()
        });
        // Running sums, to pick a place anywhere on the surface with the same chance.
        let sums: Vec<f32> = areas
            .scan(0.0, |sum, area| {
                *sum += area;
                Some(*sum)
            })
            .collect();
        let whole = *sums.last().expect("a link has a shape");
        let mut own: Vec<Sticker> = vec![];
        for _ in 0..EACH_LINK {
            let tries = (0..40).map(|_| {
                let at = rng.random_range(0.0..whole);
                let facet = &facets[sums.partition_point(|sum| *sum <= at).min(facets.len() - 1)];
                let normal = facet.normals[0].normalize();
                let turn: f32 = rng.random_range(-0.5..0.5);
                let side = normal.cross(&Vector3::new(0.3, 0.5, 0.81)).normalize();
                let along = side * turn.cos() + normal.cross(&side) * turn.sin();
                Sticker {
                    link,
                    middle: facet.corners[0],
                    frame: [normal, along, normal.cross(&along)],
                    half: (SIDE * reach / 2.0) as f32,
                    pattern: rng.random(),
                }
            });
            // The outside of the link, turned away from the stickers that it has.
            let hull = facets.iter().map(|facet| facet.corners[0].coords);
            let middle = hull.sum::<Vector3<f32>>() / facets.len() as f32;
            let worth = |new: &Sticker| {
                let outward = (new.middle.coords - middle).dot(&new.frame[0]) / new.half;
                let alike = own.iter().map(|old| old.frame[0].dot(&new.frame[0]));
                0.3 * outward.min(2.0) - alike.fold(-1.0, f32::max)
            };
            let best = tries.max_by(|a, b| worth(a).total_cmp(&worth(b)));
            own.extend(best);
        }
        stickers.extend(own);
    }
    stickers
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cr10;

    #[test]
    fn each_moving_link_has_stickers_that_can_be_seen() {
        let design = cr10();
        let mesh = design.mesh.as_ref().unwrap();
        let stickers = place_stickers(mesh, design.reach(), 1);
        for link in 1..mesh.0.len() {
            let own: Vec<_> = stickers.iter().filter(|s| s.link == link).collect();
            assert_eq!(own.len(), EACH_LINK);
            for sticker in own {
                let color = sticker.color(&sticker.middle, &sticker.frame[0]);
                assert!(color.is_some());
                let beside = sticker.middle + sticker.frame[1] * (1.1 * sticker.half);
                assert_eq!(sticker.color(&beside, &sticker.frame[0]), None);
            }
        }
    }
}
