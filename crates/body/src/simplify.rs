//! Lowers the number of triangles of a closed net and keeps its shape.
//!
//! The method is that of M. Garland and P. Heckbert, "Surface Simplification Using Quadric
//! Error Metrics", 1997: again and again, the edge goes whose removal moves the surface least.

use nalgebra::{Matrix3, Point3, Vector3};
use std::{cmp::Ordering, collections::BinaryHeap};

/// A triangle may turn only so far when an edge goes (as a cosine).
const TURN: f64 = 0.2;
/// Weight that pulls a new corner toward the middle of the old edge, as a share of the area.
/// Without it, a corner on a flat place could be anywhere.
const PULL: f64 = 1e-3;

/// The sum of squared distances from some planes, as a function of a place.
#[derive(Clone, Copy)]
struct Quadric {
    square: Matrix3<f64>,
    line: Vector3<f64>,
    rest: f64,
}

impl Quadric {
    /// The squared distance from a plane through `place`, times `weight`.
    fn plane(normal: Vector3<f64>, place: &Point3<f64>, weight: f64) -> Self {
        let far = -normal.dot(&place.coords);
        Self {
            square: normal * normal.transpose() * weight,
            line: normal * far * weight,
            rest: far * far * weight,
        }
    }

    /// The squared distance from a place, times `weight`.
    fn place(place: &Point3<f64>, weight: f64) -> Self {
        Self {
            square: Matrix3::identity() * weight,
            line: -place.coords * weight,
            rest: place.coords.norm_squared() * weight,
        }
    }

    fn plus(&self, other: &Self) -> Self {
        Self {
            square: self.square + other.square,
            line: self.line + other.line,
            rest: self.rest + other.rest,
        }
    }

    fn at(&self, place: &Point3<f64>) -> f64 {
        let place = place.coords;
        place.dot(&(self.square * place)) + 2.0 * self.line.dot(&place) + self.rest
    }

    fn best(&self) -> Option<Point3<f64>> {
        Some(Point3::from(-(self.square.try_inverse()? * self.line)))
    }
}

/// An edge that can go. It counts only while neither end has changed.
struct Candidate {
    cost: f64,
    ends: [usize; 2],
    ages: [u32; 2],
    place: Point3<f64>,
}

impl Ord for Candidate {
    /// The heap gives the largest one first, so the lowest cost is the largest.
    fn cmp(&self, other: &Self) -> Ordering {
        other.cost.total_cmp(&self.cost)
    }
}

impl PartialOrd for Candidate {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl PartialEq for Candidate {
    fn eq(&self, other: &Self) -> bool {
        self.cmp(other) == Ordering::Equal
    }
}

impl Eq for Candidate {}

/// A net while it gets smaller.
struct Net {
    corners: Vec<Point3<f64>>,
    triangles: Vec<Option<[usize; 3]>>,
    /// The triangles at each corner. Some may be gone.
    at: Vec<Vec<usize>>,
    quadrics: Vec<Quadric>,
    ages: Vec<u32>,
}

/// Removes edges until at most `most` triangles are left, or until no edge can go. The net
/// stays closed.
pub(crate) fn simplify(
    corners: Vec<Point3<f64>>,
    triangles: Vec<[usize; 3]>,
    most: usize,
) -> (Vec<Point3<f64>>, Vec<[usize; 3]>) {
    let mut count = triangles.len();
    let mut net = Net::new(corners, triangles);
    let mut heap: BinaryHeap<Candidate> = (0..net.corners.len())
        .flat_map(|corner| {
            net.neighbors(corner)
                .into_iter()
                .map(move |other| [corner, other])
        })
        .filter(|[a, b]| a < b)
        .map(|ends| net.candidate(ends))
        .collect();
    while count > most {
        let Some(next) = heap.pop() else { break };
        if next.ages != next.ends.map(|end| net.ages[end]) || !net.can_go(&next) {
            continue;
        }
        count -= net.remove(&next);
        let [kept, _] = next.ends;
        for other in net.neighbors(kept) {
            heap.push(net.candidate([kept, other]));
        }
    }
    net.packed()
}

impl Net {
    fn new(corners: Vec<Point3<f64>>, triangles: Vec<[usize; 3]>) -> Self {
        let nothing = Quadric::place(&Point3::origin(), 0.0);
        let mut net = Self {
            at: vec![vec![]; corners.len()],
            quadrics: vec![nothing; corners.len()],
            ages: vec![0; corners.len()],
            corners,
            triangles: triangles.iter().copied().map(Some).collect(),
        };
        for (index, triangle) in triangles.iter().enumerate() {
            let area = net.across(triangle);
            let size = area.norm();
            if size > 0.0 {
                let plane = Quadric::plane(area / size, &net.corners[triangle[0]], size);
                for &corner in triangle {
                    net.quadrics[corner] = net.quadrics[corner].plus(&plane);
                }
            }
            triangle
                .iter()
                .for_each(|&corner| net.at[corner].push(index));
        }
        net
    }

    /// Twice the area of a triangle, along its outward direction.
    fn across(&self, triangle: &[usize; 3]) -> Vector3<f64> {
        let [a, b, c] = triangle.map(|corner| self.corners[corner]);
        (b - a).cross(&(c - a))
    }

    fn triangles_at(&self, corner: usize) -> impl Iterator<Item = [usize; 3]> {
        self.at[corner]
            .iter()
            .filter_map(|&index| self.triangles[index])
    }

    fn neighbors(&self, corner: usize) -> Vec<usize> {
        let mut near: Vec<usize> = self.triangles_at(corner).flatten().collect();
        near.sort_unstable();
        near.dedup();
        near.retain(|&other| other != corner);
        near
    }

    fn candidate(&self, ends: [usize; 2]) -> Candidate {
        let [a, b] = ends.map(|end| self.corners[end]);
        let middle = nalgebra::center(&a, &b);
        let both = self.quadrics[ends[0]].plus(&self.quadrics[ends[1]]);
        let pulled = both.plus(&Quadric::place(
            &middle,
            PULL * both.square.trace().max(1e-30),
        ));
        let near = |place: &Point3<f64>| (place - middle).norm() <= 2.0 * (a - b).norm();
        let place = pulled.best().filter(near).unwrap_or(middle);
        Candidate {
            cost: pulled.at(&place),
            ends,
            ages: ends.map(|end| self.ages[end]),
            place,
        }
    }

    /// Whether the net stays a proper surface without this edge.
    fn can_go(&self, edge: &Candidate) -> bool {
        let [a, b] = edge.ends;
        let near = self.neighbors(b);
        let shared = self
            .neighbors(a)
            .iter()
            .filter(|other| near.contains(other))
            .count();
        let holds_both = |t: &[usize; 3]| t.contains(&a) && t.contains(&b);
        if shared != 2 || self.triangles_at(a).filter(holds_both).count() != 2 {
            return false;
        }
        [a, b].into_iter().all(|end| {
            let moved = self
                .triangles_at(end)
                .filter(|triangle| !holds_both(triangle));
            moved.into_iter().all(|triangle| {
                let old = self.across(&triangle);
                let [p, q, r] = triangle.map(|corner| match corner == end {
                    true => edge.place,
                    false => self.corners[corner],
                });
                let new = (q - p).cross(&(r - p));
                new.dot(&old) > TURN * new.norm() * old.norm()
            })
        })
    }

    /// Joins the second end of an edge to the first. Returns the number of triangles that went.
    fn remove(&mut self, edge: &Candidate) -> usize {
        let [kept, gone] = edge.ends;
        let mut count = 0;
        for index in std::mem::take(&mut self.at[gone]) {
            let Some(triangle) = &mut self.triangles[index] else {
                continue;
            };
            if triangle.contains(&kept) {
                self.triangles[index] = None;
                count += 1;
            } else {
                let corner = triangle.iter_mut().find(|corner| **corner == gone);
                *corner.expect("the triangle is at this corner") = kept;
                self.at[kept].push(index);
            }
        }
        let triangles = &self.triangles;
        self.at[kept].retain(|&index| triangles[index].is_some());
        self.corners[kept] = edge.place;
        self.quadrics[kept] = self.quadrics[kept].plus(&self.quadrics[gone]);
        self.ages[kept] += 1;
        self.ages[gone] += 1;
        count
    }

    /// The net without the corners that are gone.
    fn packed(self) -> (Vec<Point3<f64>>, Vec<[usize; 3]>) {
        let mut numbers = vec![usize::MAX; self.corners.len()];
        let mut corners = vec![];
        let mut triangles: Vec<[usize; 3]> = self.triangles.into_iter().flatten().collect();
        for corner in triangles.iter_mut().flatten() {
            if numbers[*corner] == usize::MAX {
                numbers[*corner] = corners.len();
                corners.push(self.corners[*corner]);
            }
            *corner = numbers[*corner];
        }
        (corners, triangles)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{net::net, solid::tests::solid, surface::tests::is_closed};

    #[test]
    fn a_ball_keeps_its_shape_with_fewer_triangles() {
        let away = |cell: [usize; 3]| {
            cell.map(|at| (at as f64 - 12.0).powi(2))
                .iter()
                .sum::<f64>()
                .sqrt()
        };
        let (corners, triangles) = net(&solid(25, |cell| away(cell) < 10.0));
        assert!(triangles.len() > 3000);
        let (corners, triangles) = simplify(corners, triangles, 400);
        assert!(triangles.len() <= 400 && is_closed(&triangles));
        let middle = Point3::new(12.0, 12.0, 12.0);
        for corner in corners {
            assert!(((corner - middle).norm() - 10.0).abs() < 1.0);
        }
    }
}
