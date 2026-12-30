//! Calculates how far the touches of one flat surface are from a common plane.
//!
//! The same spot of a link touched one flat surface, for example a table, at several places. The
//! joints of a right machine bring the spot to one plane each time. Neither the plane nor the
//! spot is known (three unknowns each). For given joints, the best values follow from a small
//! least squares problem, so they are no unknowns of the solver.
//!
//! Two answers would be worthless. A plane without a direction fits everything, so its normal
//! always has length one. A spot at a place that the joints hardly move also fits every plane,
//! so the spot is pulled weakly to the link, and the touches must come from different directions
//! (`too_little`).

use nalgebra::{Isometry3, Matrix3, Matrix6, Point3, Unit, Vector3, Vector6};

/// The unknowns of the plane and of the spot. As many touches always fit.
const UNKNOWNS: usize = 6;
/// Touches with less of a spread than this share of the size of the machine lie in one place or
/// on one line. They hardly show how the plane is tilted.
pub(crate) const SPREAD: f64 = 0.05;
/// The largest angle (radians, 15 degrees) between the directions from which the arm touched must
/// be at least this. Otherwise the length of the spot and the height of the plane look the same.
const TILTED: f64 = 0.26;

pub(crate) const FEW: &str = "a surface needs at least seven contacts";
pub(crate) const NARROW: &str =
    "the contacts are in one place or on one line; touch the surface at places farther apart";
pub(crate) const ONE_POSTURE: &str =
    "the arm touched the surface from the same direction each time; tilt it between the contacts";

/// Returns how many independent numbers `count` touches of a surface say about the joints.
pub(crate) fn equations(count: usize) -> usize {
    count.saturating_sub(UNKNOWNS)
}

/// A plane and a spot on the link, given at the reference pose.
struct Contact {
    normal: Unit<Vector3<f64>>,
    height: f64,
    spot: Point3<f64>,
}

impl Contact {
    /// Returns the best plane for a given spot: the one through the middle of its places, square
    /// to the direction in which they vary least.
    fn through(links: &[Isometry3<f64>], spot: Point3<f64>) -> Self {
        let (middle, spread) = spread(links, spot);
        let eigen = spread.symmetric_eigen();
        let normal = eigen
            .eigenvectors
            .column(eigen.eigenvalues.imin())
            .into_owned();
        let normal = Unit::new_normalize(normal);
        Self {
            normal,
            height: normal.dot(&middle),
            spot,
        }
    }

    /// Returns the distance of the spot from the plane at each touch, with a sign.
    fn misses(&self, links: &[Isometry3<f64>]) -> Vec<f64> {
        let miss =
            |link: &Isometry3<f64>| self.normal.dot(&(link * self.spot).coords) - self.height;
        links.iter().map(miss).collect()
    }

    /// Returns two directions in the plane, square to each other.
    fn sideways(&self) -> [Vector3<f64>; 2] {
        let start = match self.normal.x.abs() < 0.7 {
            true => Vector3::x(),
            false => Vector3::y(),
        };
        let first = self.normal.cross(&start).normalize();
        [first, self.normal.cross(&first)]
    }

    /// Returns the sum of the squared misses, with the pull of the spot to `usual`.
    fn cost(&self, links: &[Isometry3<f64>], usual: Point3<f64>, looseness: f64) -> f64 {
        let misses: f64 = self.misses(links).iter().map(|miss| miss * miss).sum();
        misses + looseness * looseness * (self.spot - usual).norm_squared()
    }

    /// Returns the nearest best plane and spot, by damped least squares.
    fn improved(mut self, links: &[Isometry3<f64>], usual: Point3<f64>, looseness: f64) -> Self {
        const ROUNDS: usize = 40;
        let mut cost = self.cost(links, usual, looseness);
        let mut damping = 1e-3;
        for _ in 0..ROUNDS {
            let [a, b] = self.sideways();
            let mut square = Matrix6::zeros();
            let mut pull = Vector6::zeros();
            for (link, miss) in links.iter().zip(self.misses(links)) {
                let place = (link * self.spot).coords;
                let along = link.rotation.inverse() * self.normal.into_inner();
                let slope = Vector6::new(
                    a.dot(&place),
                    b.dot(&place),
                    -1.0,
                    along.x,
                    along.y,
                    along.z,
                );
                square += slope * slope.transpose();
                pull -= slope * miss;
            }
            for axis in 0..3 {
                square[(3 + axis, 3 + axis)] += looseness * looseness;
                pull[3 + axis] -= looseness * looseness * (self.spot[axis] - usual[axis]);
            }
            let damped = square + Matrix6::from_diagonal(&square.diagonal()) * damping;
            let Some(step) = damped.cholesky().map(|damped| damped.solve(&pull)) else {
                break;
            };
            let next = Self {
                normal: Unit::new_normalize(self.normal.into_inner() + a * step[0] + b * step[1]),
                height: self.height + step[2],
                spot: self.spot + Vector3::new(step[3], step[4], step[5]),
            };
            let next_cost = next.cost(links, usual, looseness);
            if next_cost < cost {
                (self, cost) = (next, next_cost);
                damping *= 0.01;
            } else {
                damping = (damping * 10.0).max(1e-9);
            }
            // The solver compares nearly equal machines, so the steps must have ended.
            if step.amax() < 1e-13 || damping > 1e6 {
                break;
            }
        }
        self
    }
}

/// Returns the middle of the places of a spot, and how the places vary around it.
fn spread(links: &[Isometry3<f64>], spot: Point3<f64>) -> (Vector3<f64>, Matrix3<f64>) {
    let places: Vec<Vector3<f64>> = links.iter().map(|link| (link * spot).coords).collect();
    let middle = places.iter().sum::<Vector3<f64>>() / places.len() as f64;
    let away = places.iter().map(|place| place - middle);
    let squares: Matrix3<f64> = away.map(|away| away * away.transpose()).sum();
    (middle, squares / places.len() as f64)
}

/// Returns the likely spot on the link. Because the plane and the spot depend on each other, there
/// can be several low places of the error. So the search begins at `usual`, a place on the link,
/// and at places around it.
pub(crate) fn likely_spot(
    links: &[Isometry3<f64>],
    usual: Point3<f64>,
    size: f64,
    looseness: f64,
) -> Point3<f64> {
    let around = (0..3).flat_map(|axis| {
        [0.3, -0.3].map(|share| {
            let mut spot = usual;
            spot[axis] += share * size;
            spot
        })
    });
    std::iter::once(usual)
        .chain(around)
        .map(|spot| Contact::through(links, spot).improved(links, usual, looseness))
        .min_by(|a, b| {
            let cost = |contact: &Contact| contact.cost(links, usual, looseness);
            cost(a).total_cmp(&cost(b))
        })
        .map_or(usual, |best| best.spot)
}

/// Returns the distance of the spot from the best plane at each touch, in units of the fit.
/// `links` holds the motion of the link to each touch. The search begins at the spot `start`.
/// `usual` and `looseness` hold the spot on the machine as in `mark_misses`.
pub(crate) fn surface_misses(
    links: &[Isometry3<f64>],
    start: Point3<f64>,
    usual: Point3<f64>,
    looseness: f64,
) -> Vec<f64> {
    Contact::through(links, start)
        .improved(links, usual, looseness)
        .misses(links)
}

/// Returns why the touches say too little about the machine, or `None` when they say enough.
/// `spot` comes from `likely_spot`.
pub(crate) fn too_little(
    links: &[Isometry3<f64>],
    spot: Point3<f64>,
    size: f64,
) -> Option<&'static str> {
    if equations(links.len()) == 0 {
        return Some(FEW);
    }
    let mut widths: Vec<f64> = spread(links, spot)
        .1
        .symmetric_eigenvalues()
        .iter()
        .map(|variance| variance.max(0.0).sqrt())
        .collect();
    widths.sort_by(f64::total_cmp);
    if widths[1] < SPREAD * size {
        return Some(NARROW);
    }
    // The direction of the surface as the link sees it at each touch.
    let normal = Contact::through(links, spot).normal;
    let seen: Vec<Vector3<f64>> = links
        .iter()
        .map(|link| link.rotation.inverse() * normal.into_inner())
        .collect();
    let angles = seen.iter().flat_map(|a| seen.iter().map(|b| a.angle(b)));
    (angles.fold(0.0, f64::max) < TILTED).then_some(ONE_POSTURE)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{
        Fit,
        test_arm::{JOINTS, SPOT, arm, on_surface},
        touches::Touches,
    };

    const USUAL: Point3<f64> = Point3::new(0.0, -0.3, 1.0);
    const SIZE: f64 = 0.2;

    fn touches(fit: &Fit) -> Touches {
        Touches::new(fit, 4, &[0.0; JOINTS], &on_surface(fit, 14))
    }

    fn largest(links: &[Isometry3<f64>]) -> f64 {
        let start = likely_spot(links, USUAL, SIZE, 1e-4);
        let misses = surface_misses(links, start, USUAL, 1e-4);
        misses.iter().map(|miss| miss.abs()).fold(0.0, f64::max)
    }

    #[test]
    fn the_right_machine_brings_the_spot_to_one_plane() {
        let fit = arm();
        let links = touches(&fit).links(&fit);
        assert!(largest(&links) < 1e-5);
        let spot = likely_spot(&links, USUAL, SIZE, 1e-6);
        assert!((spot - SPOT).norm() < 1e-3, "{spot}");
        assert_eq!(too_little(&links, spot, SIZE), None);
        let mut wrong = fit.clone();
        wrong.screws[2] = wrong.screws[2].adjusted([0.05, 0.05, 0.0, 0.0]);
        assert!(largest(&touches(&fit).links(&wrong)) > 3e-4);
    }

    #[test]
    fn contacts_that_say_too_little_are_told_apart() {
        let fit = arm();
        let links = touches(&fit).links(&fit);
        assert_eq!(too_little(&links[..6], SPOT, SIZE), Some(FEW));
        assert_eq!(too_little(&[links[0]; 9], SPOT, SIZE), Some(NARROW));
        // The arm only moves over the surface and never tilts.
        let slid: Vec<_> = (0..9)
            .map(|n| Isometry3::translation(0.1 * f64::from(n % 3), 0.1 * f64::from(n / 3), 0.0))
            .collect();
        assert_eq!(too_little(&slid, SPOT, SIZE), Some(ONE_POSTURE));
    }
}
