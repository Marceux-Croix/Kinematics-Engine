//! Closed loops in the fit: two links that a pin holds together.
//!
//! No motor drives a passive joint. Its position follows from the driven joints, because
//! the pin must stay on both links. It is found by following the loop from the reference
//! pose in small steps, as `mechanism::solve_passive` does, so it never flips over. How it
//! changes with each unknown of the fit follows from the same equations.

use crate::{Fit, Screw};
use nalgebra::{DMatrix, DVector, Isometry3, Point3, Vector3};

/// Two links, named by their joints, that turn about a common axis. `None` is the link on
/// which the machine stands. The axis is given at the reference pose.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pin {
    pub links: [Option<usize>; 2],
    pub axis: Screw,
}

/// Numbers per pin: two for its direction and two for its place.
pub(crate) const PIN_SIZE: usize = 4;
/// Largest change of a driven joint between two solved poses.
const STRIDE: f64 = 0.1;
const MOST_STRIDES: usize = 200;
const ITERATIONS: usize = 12;
/// The pin is held at two places on its axis, this share of its distance from the camera
/// to each side.
const HALF: f64 = 0.05;

/// The state of all loops in one pose.
#[derive(Clone, Default)]
pub(crate) struct Closed {
    /// Position of every joint.
    pub positions: Vec<f64>,
    /// For each joint, how its position changes with the shared unknowns.
    pub slopes: Vec<Vec<(usize, f64)>>,
    /// What keeps the pins apart, as shares of their distance from the camera, and how it
    /// changes with the shared unknowns.
    pub gap: DVector<f64>,
    pub gap_slopes: DMatrix<f64>,
}

/// `driven` holds the positions of the driven joints. Those of passive joints do not matter.
pub(crate) fn close(fit: &Fit, driven: &[f64], with_slopes: bool) -> Closed {
    let passive: Vec<usize> = (0..driven.len()).filter(|&j| fit.is_passive(j)).collect();
    let mut positions = driven.to_vec();
    for &joint in &passive {
        positions[joint] = 0.0;
    }
    let farthest = driven.iter().map(|q| q.abs()).fold(0.0, f64::max);
    let strides = ((farthest / STRIDE).ceil() as usize).clamp(1, MOST_STRIDES);
    let mut before = vec![0.0; passive.len()];
    for stride in 1..=strides {
        let share = stride as f64 / strides as f64;
        for joint in (0..driven.len()).filter(|&j| !fit.is_passive(j)) {
            positions[joint] = share * driven[joint];
        }
        for (&joint, last) in passive.iter().zip(&mut before) {
            let here = positions[joint];
            if stride > 1 {
                positions[joint] += here - *last;
            }
            *last = here;
        }
        for _ in 0..ITERATIONS {
            let gap = gap(fit, &positions);
            let Some(change) = least_squares(&by_position(fit, &positions, &passive), &gap) else {
                break;
            };
            for (&joint, change) in passive.iter().zip(change.iter()) {
                positions[joint] -= change.clamp(-0.5, 0.5);
            }
            if change.amax() < 1e-10 {
                break;
            }
        }
    }
    let mut closed = Closed {
        gap: gap(fit, &positions),
        slopes: vec![vec![]; driven.len()],
        gap_slopes: DMatrix::zeros(0, 0),
        positions,
    };
    if with_slopes {
        let by_position = by_position(fit, &closed.positions, &passive);
        let by_unknown = by_unknown(fit, &closed.positions);
        let square = by_position.tr_mul(&by_position);
        let pull = by_position.tr_mul(&by_unknown);
        if let Some(inverse) = damped(square).cholesky() {
            let slopes = -inverse.solve(&pull);
            for (row, &joint) in passive.iter().enumerate() {
                let columns = (0..slopes.ncols()).map(|column| (column, slopes[(row, column)]));
                closed.slopes[joint] = columns.filter(|(_, slope)| *slope != 0.0).collect();
            }
            closed.gap_slopes = by_unknown + by_position * slopes;
        }
    }
    closed
}

fn damped(square: DMatrix<f64>) -> DMatrix<f64> {
    let size = square.nrows();
    let damping = 1e-9 * square.trace().max(1e-12);
    square + DMatrix::identity(size, size) * damping
}

fn least_squares(effect: &DMatrix<f64>, error: &DVector<f64>) -> Option<DVector<f64>> {
    let square = damped(effect.tr_mul(effect));
    Some(square.cholesky()?.solve(&effect.tr_mul(error)))
}

/// Two places on the axis of a pin, and one over its distance from the camera.
fn places(pin: &Pin) -> ([Point3<f64>; 2], f64) {
    let distance = pin.axis.through.coords.norm().max(1e-9);
    let along = pin.axis.direction.into_inner() * (HALF * distance);
    (
        [pin.axis.through - along, pin.axis.through + along],
        1.0 / distance,
    )
}

fn chain(fit: &Fit, link: Option<usize>) -> Vec<usize> {
    link.map_or(vec![], |link| fit.structure.chain(link))
}

fn motion(fit: &Fit, positions: &[f64], chain: &[usize]) -> Isometry3<f64> {
    chain.iter().fold(Isometry3::identity(), |total, &joint| {
        total * fit.screws[joint].motion(positions[joint])
    })
}

/// The distance between the two links at both places of each pin.
fn gap(fit: &Fit, positions: &[f64]) -> DVector<f64> {
    let mut gap = DVector::zeros(6 * fit.pins.len());
    for (index, pin) in fit.pins.iter().enumerate() {
        let [a, b] = pin
            .links
            .map(|link| motion(fit, positions, &chain(fit, link)));
        let (places, scale) = places(pin);
        for (half, place) in places.iter().enumerate() {
            let apart = (a * place - b * place) * scale;
            gap.fixed_rows_mut::<3>(6 * index + 3 * half)
                .copy_from(&apart);
        }
    }
    gap
}

/// Calls `visit` for each joint that moves a place of a pin, with the row, the joint, the
/// motion before it, the sign, and the place as seen from the joint after its movement.
fn visit(
    fit: &Fit,
    positions: &[f64],
    mut visit: impl FnMut(usize, usize, &Isometry3<f64>, f64, &Point3<f64>),
) {
    for (index, pin) in fit.pins.iter().enumerate() {
        let (places, scale) = places(pin);
        for (link, sign) in pin.links.iter().zip([scale, -scale]) {
            let chain = chain(fit, *link);
            let whole = motion(fit, positions, &chain);
            for (step, &joint) in chain.iter().enumerate() {
                let before = motion(fit, positions, &chain[..step]);
                for (half, place) in places.iter().enumerate() {
                    let far = before.inverse() * (whole * place);
                    visit(6 * index + 3 * half, joint, &before, sign, &far);
                }
            }
        }
    }
}

fn by_position(fit: &Fit, positions: &[f64], passive: &[usize]) -> DMatrix<f64> {
    let mut effect = DMatrix::zeros(6 * fit.pins.len(), passive.len());
    visit(fit, positions, |row, joint, before, sign, far| {
        if let Some(column) = passive.iter().position(|&other| other == joint) {
            let velocity = before.rotation * fit.screws[joint].velocity(far) * sign;
            add(&mut effect, row, column, &velocity);
        }
    });
    effect
}

fn by_unknown(fit: &Fit, positions: &[f64]) -> DMatrix<f64> {
    let mut effect = DMatrix::zeros(6 * fit.pins.len(), fit.shared_size());
    visit(fit, positions, |row, joint, before, sign, far| {
        let screw = &fit.screws[joint];
        let start = fit.screw_start(joint);
        for (index, by_axis) in screw.by_axis(positions[joint], far).iter().enumerate() {
            add(
                &mut effect,
                row,
                start + index,
                &(before.rotation * by_axis * sign),
            );
        }
        if !fit.is_passive(joint) {
            let sweep = screw.velocity(far) * positions[joint];
            add(
                &mut effect,
                row,
                start + 4,
                &(before.rotation * sweep * sign),
            );
        }
    });
    for (index, pin) in fit.pins.iter().enumerate() {
        let (places, scale) = places(pin);
        let [a, b] = pin
            .links
            .map(|link| motion(fit, positions, &chain(fit, link)));
        let apart = a.rotation.to_rotation_matrix().into_inner()
            - b.rotation.to_rotation_matrix().into_inner();
        for (half, place) in places.iter().enumerate() {
            for (side, vector) in pin.axis.sideways().iter().enumerate() {
                let row = 6 * index + 3 * half;
                let start = fit.pin_start(index) + side;
                let tilted = vector.cross(&(place - pin.axis.through));
                add(&mut effect, row, start, &(apart * tilted * scale));
                add(&mut effect, row, start + 2, &(apart * vector * scale));
            }
        }
    }
    effect
}

fn add(effect: &mut DMatrix<f64>, row: usize, column: usize, value: &Vector3<f64>) {
    let mut place = effect.fixed_view_mut::<3, 1>(row, column);
    place += value;
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::Structure;
    use mechanism::{JointKind, Lens};
    use nalgebra::{Unit, UnitQuaternion};
    use std::f64::consts::FRAC_PI_2;

    /// Lengths of the bars. The crank starts straight up from the ground bar.
    struct FourBar {
        crank: f64,
        coupler: f64,
        rocker: f64,
        ground: f64,
    }

    /// Four-bars whose crank can turn all the way around.
    const BARS: [FourBar; 4] = [
        four_bar(0.050, 0.130, 0.120, 0.130),
        four_bar(0.042, 0.095, 0.150, 0.125),
        four_bar(0.058, 0.165, 0.090, 0.158),
        four_bar(0.045, 0.110, 0.085, 0.102),
    ];

    const fn four_bar(crank: f64, coupler: f64, rocker: f64, ground: f64) -> FourBar {
        FourBar {
            crank,
            coupler,
            rocker,
            ground,
        }
    }

    impl FourBar {
        /// Directions of the coupler and the rocker for a crank angle, by the law of cosines.
        fn angles(&self, crank: f64) -> [f64; 2] {
            let (y, x) = (self.crank * crank.sin(), self.crank * crank.cos());
            let span = (self.ground - x).hypot(y);
            let toward = (-y).atan2(self.ground - x);
            let near = (self.coupler.powi(2) + span.powi(2) - self.rocker.powi(2))
                / (2.0 * self.coupler * span);
            let coupler = toward + near.acos();
            let (sin, cos) = coupler.sin_cos();
            let meet = [x + self.coupler * cos, y + self.coupler * sin];
            [coupler, meet[1].atan2(meet[0] - self.ground)]
        }
    }

    /// A four-bar in a slanted plane in front of the camera. All its joints are at zero.
    fn linkage(bar: &FourBar) -> Fit {
        let plane = Isometry3::from_parts(
            nalgebra::Translation3::new(0.02, -0.03, 0.5),
            UnitQuaternion::from_scaled_axis(Vector3::new(0.4, 0.5, 0.1)),
        );
        let screw = |x: f64, y: f64| Screw {
            kind: JointKind::Rotating,
            direction: Unit::new_normalize(plane * Vector3::z()),
            through: plane * Point3::new(x, y, 0.0),
        };
        let (sin, cos) = FRAC_PI_2.sin_cos();
        let [_, rocker] = bar.angles(FRAC_PI_2);
        let meet = [
            bar.ground + bar.rocker * rocker.cos(),
            bar.rocker * rocker.sin(),
        ];
        Fit {
            structure: Structure {
                parent: vec![None, Some(0), None],
                link_of_track: vec![],
                kinds: vec![JointKind::Rotating; 3],
                drives: vec![vec![(0, 1.0)], vec![], vec![]],
                notes: vec![None],
            },
            lenses: vec![Lens {
                focal: 1200.0,
                center: [640.0, 360.0],
                radial: [0.0; 2],
            }],
            to_camera: vec![Isometry3::identity()],
            screws: vec![
                screw(0.0, 0.0),
                screw(bar.crank * cos, bar.crank * sin),
                screw(bar.ground, 0.0),
            ],
            pins: vec![Pin {
                links: [Some(1), Some(2)],
                axis: screw(meet[0], meet[1]),
            }],
            parallel: vec![],
            ratios: vec![1.0; 3],
            geared: vec![false; 3],
            solved: vec![true; 3],
            unclear_kind: vec![false; 3],
            rivals: vec![None; 3],
            points: vec![],
            disagreement: vec![0.0; 3],
            is_strained: false,
            has_unknown_part: false,
            has_short_turn: false,
            others: vec![],
            pixel_error: 0.3,
            noise: 0.3,
            covariance: None,
        }
    }

    #[test]
    fn passive_joints_follow_the_exact_answer() {
        for bar in &BARS {
            let fit = linkage(bar);
            let start = bar.angles(FRAC_PI_2);
            for turn in [-2.5, -0.4, 0.3, 1.2, 2.7] {
                let [coupler, rocker] = bar.angles(FRAC_PI_2 + turn);
                let closed = close(&fit, &[turn, 0.0, 0.0], false);
                let truth = [coupler - start[0] - turn, rocker - start[1]];
                for (found, truth) in closed.positions[1..].iter().zip(truth) {
                    let turns = (found - truth) / std::f64::consts::TAU;
                    assert!((turns - turns.round()).abs() < 1e-7, "{found} {truth}");
                }
                assert!(closed.gap.norm() < 1e-8);
            }
        }
    }

    #[test]
    fn slopes_match_small_changes_of_each_unknown() {
        let fit = linkage(&BARS[0]);
        let at = |fit: &Fit| close(fit, &[0.7 * fit.ratios[0], 0.0, 0.0], true);
        let here = at(&fit);
        const STEP: f64 = 1e-6;
        for column in 0..fit.shared_size() {
            let mut change = vec![0.0; fit.shared_size()];
            change[column] = STEP;
            let ahead = at(&fit.apply(&change, &[]));
            change[column] = -STEP;
            let behind = at(&fit.apply(&change, &[]));
            for joint in 1..3 {
                let measured = (ahead.positions[joint] - behind.positions[joint]) / (2.0 * STEP);
                let slopes = here.slopes[joint].iter();
                let slope: f64 = slopes.filter(|(c, _)| *c == column).map(|(_, s)| s).sum();
                assert!(
                    (slope - measured).abs() < 1e-3,
                    "{joint} {column}: {slope} {measured}"
                );
            }
            let measured = (&ahead.gap - &behind.gap) / (2.0 * STEP);
            let gap = (here.gap_slopes.column(column) - measured).amax();
            assert!(gap < 1e-3, "gap {column}: {gap}");
        }
    }
}
