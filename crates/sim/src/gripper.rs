//! A plain gripper of our own shape for an arm that ends in a bare flange. It does not
//! open.

use crate::{ArmDesign, Facet, Mesh};
use nalgebra::{Point3, Vector3};
use std::sync::Arc;

/// Two opposite corners in the frame of the flange, in meters, and a color.
type Block = ([f32; 3], [f32; 3], [f32; 3]);

const DARK: [f32; 3] = [0.16, 0.17, 0.19];
const METAL: [f32; 3] = [0.55, 0.56, 0.58];
/// The flange looks along z. The housing sits to one side, as a real one does with its
/// cable plug.
const BLOCKS: [Block; 5] = [
    ([-0.040, -0.040, 0.0], [0.040, 0.040, 0.015], METAL),
    ([-0.070, -0.035, 0.015], [0.070, 0.035, 0.085], DARK),
    ([-0.020, 0.035, 0.030], [0.015, 0.060, 0.065], METAL),
    ([-0.062, -0.012, 0.085], [-0.040, 0.012, 0.165], METAL),
    ([0.040, -0.012, 0.085], [0.062, 0.012, 0.165], METAL),
];
const LENGTH: f64 = 0.165;
const MASS: f64 = 1.0;

pub(crate) fn with_gripper(mut design: ArmDesign) -> ArmDesign {
    let Some(mesh) = &design.mesh else {
        return design;
    };
    let mut links = mesh.0.as_ref().clone();
    if let Some(flange) = links.last_mut() {
        flange.extend(BLOCKS.iter().flat_map(block));
    }
    design.mesh = Some(Mesh(Arc::new(links)));
    if let (Some(link), Some(mass)) = (design.mechanism.links.last_mut(), design.masses.last_mut())
    {
        let (_, end, _) = &mut link.shape[0];
        *end = Point3::new(0.0, 0.0, LENGTH);
        *mass += MASS;
    }
    design
}

/// The twelve triangles of a block.
fn block((low, high, color): &Block) -> Vec<Facet> {
    let corner = |bits: usize| {
        Point3::from([0, 1, 2].map(|axis| {
            if bits >> axis & 1 == 0 {
                low[axis]
            } else {
                high[axis]
            }
        }))
    };
    let mut facets = vec![];
    for axis in 0..3 {
        let (u, v) = (1 << ((axis + 1) % 3), 1 << ((axis + 2) % 3));
        for side in [0, 1 << axis] {
            let mut normal = Vector3::zeros();
            normal[axis] = if side == 0 { -1.0 } else { 1.0 };
            for middle in [u, v] {
                facets.push(Facet {
                    corners: [side, side + middle, side + u + v].map(corner),
                    normals: [normal; 3],
                    color: *color,
                });
            }
        }
    }
    facets
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::{cr10, real_arm::check_start_is_free};

    #[test]
    fn the_arm_with_a_gripper_starts_free() {
        let design = with_gripper(cr10());
        check_start_is_free(&design, 0.5);
        assert_eq!(
            design.mesh.unwrap().0[6].len(),
            cr10().mesh.unwrap().0[6].len() + 60
        );
    }
}
