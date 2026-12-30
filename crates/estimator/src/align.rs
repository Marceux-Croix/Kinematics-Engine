//! Finds how one answer lies on another by matching the axes of their joints.
//!
//! What goes in: the axes of the same joints as two cameras learned them, each in its own frame
//! and size. What comes out: the size factor, turn and shift that lay one answer on the other.
//! Two cameras never share followed points, but both watch the same joints, so the axes are
//! what they have in common.

use crate::Screw;
use nalgebra::{
    DMatrix, DVector, Isometry3, Matrix3, Rotation3, Translation3, Unit, UnitQuaternion, Vector3,
};

/// Returns the turn that lays each direction in `from` on its partner in `to` as well as
/// possible (least squares, by a singular value decomposition). The lists must have the same
/// length.
pub(crate) fn turn_between(
    from: &[Unit<Vector3<f64>>],
    to: &[Unit<Vector3<f64>>],
) -> Rotation3<f64> {
    let spread: Matrix3<f64> = from
        .iter()
        .zip(to)
        .map(|(a, b)| b.into_inner() * a.transpose())
        .sum();
    let svd = spread.svd(true, true);
    let (left, right) = (svd.u.expect("asked for"), svd.v_t.expect("asked for"));
    let sign = (left * right).determinant().signum();
    let flip = Matrix3::from_diagonal(&Vector3::new(1.0, 1.0, sign));
    Rotation3::from_matrix_unchecked(left * flip * right)
}

/// Returns the size factor and the place that move `from` onto `to`. The size factor applies
/// first. Each axis comes with the movement of its joint for each unit of motor movement.
pub(crate) fn same_frame(from: &[(Screw, f64)], to: &[(Screw, f64)]) -> (f64, Isometry3<f64>) {
    let axes =
        |side: &[(Screw, f64)]| -> Vec<_> { side.iter().map(|(s, _)| s.direction).collect() };
    let turn = turn_between(&axes(from), &axes(to));

    // Each moved axis point must lie on the line of its partner. A sliding joint has no line,
    // but in both answers it must slide equally far. Both rules are linear in the size factor
    // and the shift, so one linear system gives them.
    let mut system = DMatrix::zeros(3 * from.len(), 4);
    let mut target = DVector::zeros(3 * from.len());
    for (index, ((a, travel), (b, goal))) in from.iter().zip(to).enumerate() {
        if b.slides() {
            system[(3 * index, 0)] = *travel;
            target[3 * index] = *goal;
            continue;
        }
        let direction = b.direction.into_inner();
        let off_line = Matrix3::identity() - direction * direction.transpose();
        let turned = off_line * (turn * a.through.coords);
        system
            .fixed_view_mut::<3, 1>(3 * index, 0)
            .copy_from(&turned);
        system
            .fixed_view_mut::<3, 3>(3 * index, 1)
            .copy_from(&off_line);
        let goal = off_line * b.through.coords;
        target.fixed_rows_mut::<3>(3 * index).copy_from(&goal);
    }
    let answer = system
        .svd(true, true)
        .solve(&target, 1e-9)
        .expect("both sides were asked for");
    let shift = Translation3::new(answer[1], answer[2], answer[3]);
    let turn = UnitQuaternion::from_rotation_matrix(&turn);
    (answer[0], Isometry3::from_parts(shift, turn))
}

#[cfg(test)]
mod tests {
    use super::*;
    use mechanism::JointKind;
    use nalgebra::Point3;

    #[test]
    fn recovers_a_known_move() {
        let line = |d: [f64; 3], p: [f64; 3]| Screw {
            kind: JointKind::Rotating,
            direction: Unit::new_normalize(Vector3::from(d)),
            through: Point3::from(p),
        };
        let from = [
            line([0.0, 0.0, 1.0], [0.1, 0.2, 1.0]),
            line([0.0, 1.0, 0.1], [0.0, 0.5, 1.4]),
            line([1.0, 0.0, 0.3], [0.3, 0.1, 0.7]),
        ];
        let place = Isometry3::new(Vector3::new(0.4, -0.2, 0.9), Vector3::new(0.3, 1.1, -0.4));
        let to = from.map(|screw| Screw {
            direction: place * screw.direction,
            through: place * (screw.through * 1.7),
            ..screw
        });
        check(&from.map(|s| (s, 1.0)), &to.map(|s| (s, 1.0)), &place);
        // One joint that slides. The place on its axis says nothing.
        let [mut from, mut to] = [from.map(|s| (s, 0.2)), to.map(|s| (s, 0.34))];
        for (screw, _) in [&mut from[2], &mut to[2]] {
            screw.kind = JointKind::Sliding;
            screw.through = Point3::new(7.0, 7.0, 7.0);
        }
        check(&from, &to, &place);
    }

    fn check(from: &[(Screw, f64)], to: &[(Screw, f64)], place: &Isometry3<f64>) {
        let (scale, found) = same_frame(from, to);
        assert!((scale - 1.7).abs() < 1e-9);
        assert!((found.inverse() * place).translation.vector.norm() < 1e-9);
        assert!(found.rotation.angle_to(&place.rotation) < 1e-9);
    }
}
