//! One length that says how large a machine is, for all sizes that depend on it.

use mechanism::Mechanism;

/// The length of the longest chain of joints from the first joint to the farthest point on the
/// last link. All shares of the machine's size in this crate count from it. Zero for a machine
/// without joints or points.
pub fn machine_size(mechanism: &Mechanism) -> f64 {
    let Ok(order) = mechanism.joints_from_root() else {
        return 0.0;
    };
    let mut path = vec![0.0; mechanism.links.len()];
    for id in order {
        let joint = &mechanism.joints[id.0];
        // The way from the root frame to the first joint is no part of the machine.
        let moved = mechanism
            .joints
            .iter()
            .any(|other| other.child == joint.parent);
        let step = joint.origin.value.translation.vector.norm();
        path[joint.child.0] = path[joint.parent.0] + if moved { step } else { 0.0 };
    }
    let farthest = |link: usize| {
        let points = mechanism.links[link].points.iter();
        points
            .map(|point| point.value.coords.norm())
            .fold(0.0, f64::max)
    };
    let ends = (0..path.len()).map(|link| path[link] + farthest(link));
    ends.fold(0.0, f64::max)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_size_is_the_length_of_the_stretched_machine() {
        let design = sim::cr10();
        assert!((machine_size(&design.mechanism) - design.reach()).abs() < 1e-9);
        assert_eq!(machine_size(&Mechanism::default()), 0.0);
    }
}
