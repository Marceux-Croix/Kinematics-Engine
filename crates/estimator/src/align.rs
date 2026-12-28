//! Finds where one answer lies relative to another by matching their joint axes.
//! Two cameras never share tracked points, but both watch the same joints.

use crate::Screw;
use nalgebra::{
    DMatrix, DVector, Isometry3, Matrix3, Rotation3, Translation3, UnitQuaternion, Vector3,
};

/// The size factor and the place that move `from` onto `to`. The size factor
/// applies first.
pub(crate) fn same_frame(from: &[Screw], to: &[Screw]) -> (f64, Isometry3<f64>) {
    let spread: Matrix3<f64> = from
        .iter()
        .zip(to)
        .map(|(a, b)| b.direction.into_inner() * a.direction.transpose())
        .sum();
    let svd = spread.svd(true, true);
    let (left, right) = (svd.u.expect("asked for"), svd.v_t.expect("asked for"));
    let sign = (left * right).determinant().signum();
    let flip = Matrix3::from_diagonal(&Vector3::new(1.0, 1.0, sign));
    let turn = Rotation3::from_matrix_unchecked(left * flip * right);

    // Each moved axis point must lie on its partner's line. That is linear in
    // the size factor and the shift.
    let mut system = DMatrix::zeros(3 * from.len(), 4);
    let mut target = DVector::zeros(3 * from.len());
    for (index, (a, b)) in from.iter().zip(to).enumerate() {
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
    use nalgebra::{Point3, Unit};

    #[test]
    fn recovers_a_known_move() {
        let line = |d: [f64; 3], p: [f64; 3]| Screw {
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
        });
        let (scale, found) = same_frame(&from, &to);
        assert!((scale - 1.7).abs() < 1e-9);
        assert!((found.inverse() * place).translation.vector.norm() < 1e-9);
        assert!(found.rotation.angle_to(&place.rotation) < 1e-9);
    }
}
