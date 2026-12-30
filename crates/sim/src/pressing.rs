//! What happens when a machine presses on a hard table: how hard the table pushes back, how far
//! the gears give way, and what each motor feels.
//!
//! The gears are springs, so a joint is not exactly where its motor says. The lowest place of
//! the machine that would be inside the table is pushed out along the normal of the table. The
//! force follows from how far it is in and from how easily the gears and the table give way.
//! There is no friction along the table.

use crate::{
    ArmDesign, HardTable,
    outline_points::{OutlinePoint, outline_points},
};
use mechanism::{LinkId, link_poses};
use nalgebra::Point3;

/// How the gears between a motor and its joint behave.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Gears {
    /// Turn of the joint against its motor at the rated torque, in radians.
    pub flex: f64,
    /// Free play, in radians. The weight of the machine presses the joint to one side of it.
    pub play: f64,
    /// Torque, as a share of the rated torque, below which the motor does not turn at all. So
    /// it stays a little short of its goal.
    pub sticking: f64,
}

impl Gears {
    /// Returns the gears of a hobby servo: 0.6 degrees of flex, 0.3 degrees of free play, and a
    /// motor that stops up to 0.3 degrees before its goal.
    pub fn hobby() -> Self {
        Self {
            flex: 0.01,
            play: 0.005,
            sticking: 0.04,
        }
    }

    /// Returns the gears of an industrial arm, which are ten times as stiff and exact.
    pub fn industrial() -> Self {
        Self {
            flex: 0.001,
            play: 0.0003,
            sticking: 0.02,
        }
    }
}

/// The part that presses on the table, and how hard, in newtons.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Pressed {
    pub link: LinkId,
    pub force: f64,
}

/// Net torque, as a share of the rated torque, at which a joint has nearly left the middle of
/// its free play.
const SETTLED: f64 = 0.02;

/// A hard table under a machine, and what has happened on it.
pub(crate) struct Stand {
    table: HardTable,
    pub gears: Gears,
    outline: Vec<Vec<OutlinePoint>>,
    pub now: Option<Pressed>,
    pub largest: f64,
}

/// Where the joints are, and what pushes on each of them.
pub(crate) struct Settled {
    pub joints: Vec<f64>,
    /// Torque of the table on each joint, as a share of the rated torque.
    pub pushes: Vec<f64>,
}

impl Stand {
    pub fn new(design: &ArmDesign, table: HardTable, gears: Gears) -> Self {
        Self {
            outline: outline_points(design),
            table,
            gears,
            now: None,
            largest: 0.0,
        }
    }

    /// Finds the joints for the places to which the motors turned them (`driven`). `weights`
    /// holds the torque that carries each joint against gravity, and `pushes` that of the table
    /// a moment ago, both as shares of the rated torque.
    pub fn settle(
        &mut self,
        design: &ArmDesign,
        driven: &[f64],
        weights: &[f64],
        pushes: &[f64],
    ) -> Settled {
        let Gears { flex, play, .. } = self.gears;
        let hanging = |(joint, at): (usize, &f64)| {
            let net = weights[joint] - pushes[joint];
            at - flex * weights[joint] - 0.5 * play * (net / SETTLED).tanh()
        };
        let free: Vec<f64> = driven.iter().enumerate().map(hanging).collect();
        self.now = None;
        let none = vec![0.0; free.len()];
        let Some((link, place, depth)) = self.deepest(design, &free) else {
            return Settled {
                joints: free,
                pushes: none,
            };
        };
        let levers = levers(design, &free, link, place, self.table.normal());
        // Meters that the place gives way for each newton, by the gears and by the table.
        let rated = design.rated_torque;
        let give = levers
            .iter()
            .map(|lever| lever * lever * flex / rated)
            .sum::<f64>()
            + 1.0 / self.table.stiffness;
        let force = depth / give;
        self.now = Some(Pressed {
            link: LinkId(link),
            force,
        });
        self.largest = self.largest.max(force);
        let pushes: Vec<f64> = levers.iter().map(|lever| lever * force / rated).collect();
        Settled {
            joints: free
                .iter()
                .zip(&pushes)
                .map(|(at, push)| at + flex * push)
                .collect(),
            pushes,
        }
    }

    /// Returns the place that is the deepest inside the table: its link, the place and the
    /// depth. The first two links stand on the table.
    fn deepest(&self, design: &ArmDesign, joints: &[f64]) -> Option<(usize, Point3<f64>, f64)> {
        let poses = link_poses(&design.mechanism, joints).expect("valid design");
        let links = self.outline.iter().zip(poses).enumerate().skip(2);
        let places = links.flat_map(|(link, (points, pose))| {
            points.iter().map(move |point| {
                let mut place = pose * point.place;
                place.z -= point.radius;
                (link, place)
            })
        });
        let deep = places.map(|(link, place)| {
            let depth = self.table.height_at(place.x, place.y) - place.z;
            (link, place, depth)
        });
        deep.filter(|(.., depth)| *depth > 0.0)
            .max_by(|a, b| a.2.total_cmp(&b.2))
    }
}

/// Returns how far a place on a link goes along `way` for each radian of each joint.
fn levers(
    design: &ArmDesign,
    joints: &[f64],
    mut link: usize,
    place: Point3<f64>,
    way: nalgebra::Vector3<f64>,
) -> Vec<f64> {
    let poses = link_poses(&design.mechanism, joints).expect("valid design");
    let mut levers = vec![0.0; joints.len()];
    let all = &design.mechanism.joints;
    while let Some(index) = all.iter().position(|joint| joint.child.0 == link) {
        let frame = poses[link];
        let axis = frame * all[index].axis.value;
        levers[index] = axis
            .cross(&(place.coords - frame.translation.vector))
            .dot(&way);
        link = all[index].parent.0;
    }
    levers
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::desktop_arm;

    /// An arm that is stretched out and points down a little, with its tip in the table.
    #[test]
    fn a_pressed_arm_is_lifted_and_its_joints_feel_the_force_by_their_levers() {
        let design = desktop_arm();
        let table = HardTable {
            height: 0.07,
            slope: [0.0; 2],
            waves: 0.0,
            ..HardTable::desk()
        };
        let gears = Gears {
            play: 0.0,
            ..Gears::hobby()
        };
        let mut stand = Stand::new(&design, table, gears);
        let level = [0.0, std::f64::consts::FRAC_PI_2 + 0.06, 0.0, 0.0, 0.05, 0.0];
        let none = [0.0; 6];
        let settled = stand.settle(&design, &level, &none, &none);
        let pressed = stand.now.expect("the tip is in the table");
        assert_eq!(pressed.link, LinkId(6));
        assert!(pressed.force > 0.1 && stand.largest == pressed.force);
        // Turning up lowers the angle of these joints. The shoulder has the longest lever.
        assert!(settled.pushes[1] < settled.pushes[2] && settled.pushes[2] < 0.0);
        assert!(settled.pushes[0].abs() < 1e-9);
        let still_in = stand.deepest(&design, &settled.joints).unwrap().2;
        assert!(
            (still_in - pressed.force / table.stiffness).abs() < 1e-4,
            "{still_in}"
        );
    }

    #[test]
    fn a_free_arm_hangs_down_by_its_weight() {
        let design = desktop_arm();
        let mut stand = Stand::new(&design, HardTable::desk(), Gears::hobby());
        let weights = [0.0, 0.2, 0.0, 0.0, 0.0, 0.0];
        let settled = stand.settle(&design, &[0.0; 6], &weights, &[0.0; 6]);
        assert!(
            (settled.joints[1] + 0.0045).abs() < 1e-6,
            "{:?}",
            settled.joints
        );
        assert_eq!(stand.now, None);
    }
}
