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
use mechanism::{JointKind, LinkId, link_poses};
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
    /// The place that touches, in the frame of the link.
    pub spot: Point3<f64>,
    pub force: f64,
}

/// Net torque, as a share of the rated torque, at which a joint has nearly left the middle of
/// its free play.
const SETTLED: f64 = 0.02;
/// Steps of the search for the force. Each one halves the error.
const HALVINGS: usize = 40;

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

impl Gears {
    /// Returns how far a joint is from its motor when it carries this torque, given as a share of
    /// the rated torque.
    fn sag(&self, torque: f64) -> f64 {
        self.flex * torque + 0.5 * self.play * (torque / SETTLED).tanh()
    }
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
    /// holds the torque that carries each joint against gravity, as a share of the rated torque.
    pub fn settle(&mut self, design: &ArmDesign, driven: &[f64], weights: &[f64]) -> Settled {
        let gears = self.gears;
        let hanging = driven.iter().zip(weights);
        // How far a joint gives way. The gears of a slide give way at its motor.
        let sag = |joint: usize, torque: f64| {
            let turn = match design.mechanism.joints[joint].kind.value {
                JointKind::Sliding => design.mechanism.actuation.terms[joint].ratio,
                _ => 1.0,
            };
            turn * gears.sag(turn * torque)
        };
        let free: Vec<f64> = hanging
            .enumerate()
            .map(|(joint, (at, weight))| at - sag(joint, *weight))
            .collect();
        self.now = None;
        let Some((link, spot, place, depth)) = self.deepest(design, &free) else {
            let pushes = vec![0.0; free.len()];
            return Settled {
                joints: free,
                pushes,
            };
        };
        let levers = levers(design, &free, link, place, self.table.normal());
        let shares: Vec<f64> = levers
            .iter()
            .map(|lever| lever / design.rated_torque)
            .collect();
        // How far a force moves each joint. The free play makes this a curve, not a line.
        let given = |force: f64| {
            let both = weights.iter().zip(&shares);
            both.enumerate().map(move |(joint, (weight, share))| {
                sag(joint, *weight) - sag(joint, weight - share * force)
            })
        };
        // How deep the place still is under this force, less what the table gives way. It falls
        // all the time as the force grows.
        let left = |force: f64| {
            let lifted: f64 = given(force)
                .zip(&levers)
                .map(|(turn, lever)| turn * lever)
                .sum();
            depth - lifted - force / self.table.stiffness
        };
        let (mut low, mut high) = (0.0, depth * self.table.stiffness);
        for _ in 0..HALVINGS {
            let middle = 0.5 * (low + high);
            if left(middle) > 0.0 {
                low = middle;
            } else {
                high = middle;
            }
        }
        let force = high;
        self.now = Some(Pressed {
            link: LinkId(link),
            spot,
            force,
        });
        self.largest = self.largest.max(force);
        Settled {
            joints: free
                .iter()
                .zip(given(force))
                .map(|(at, turn)| at + turn)
                .collect(),
            pushes: shares.iter().map(|share| share * force).collect(),
        }
    }

    /// Returns the place that is the deepest inside the table: its link, the place in the
    /// frame of the link and in the room, and the depth. The first two links stand on the table.
    fn deepest(
        &self,
        design: &ArmDesign,
        joints: &[f64],
    ) -> Option<(usize, Point3<f64>, Point3<f64>, f64)> {
        let poses = link_poses(&design.mechanism, joints).expect("valid design");
        let links = self.outline.iter().zip(poses).enumerate().skip(2);
        let places = links.flat_map(|(link, (points, pose))| {
            points.iter().map(move |point| {
                let mut place = pose * point.place;
                place.z -= point.radius;
                (link, point.place, place)
            })
        });
        let deep = places.map(|(link, spot, place)| {
            let depth = self.table.height_at(place.x, place.y) - place.z;
            (link, spot, place, depth)
        });
        deep.filter(|(.., depth)| *depth > 0.0)
            .max_by(|a, b| a.3.total_cmp(&b.3))
    }
}

/// Returns how far a place on a link goes along `way` for each radian of each turning joint
/// and each unit of length of each sliding one.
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
        levers[index] = match all[index].kind.value {
            JointKind::Sliding => axis.dot(&way),
            _ => axis
                .cross(&(place.coords - frame.translation.vector))
                .dot(&way),
        };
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
        let settled = stand.settle(&design, &level, &none);
        let pressed = stand.now.expect("the tip is in the table");
        assert_eq!(pressed.link, LinkId(6));
        assert!(pressed.force > 0.1 && stand.largest == pressed.force);
        // Turning up lowers the angle of these joints. The shoulder has the longest lever.
        assert!(settled.pushes[1] < settled.pushes[2] && settled.pushes[2] < 0.0);
        assert!(settled.pushes[0].abs() < 1e-9);
        let still_in = stand.deepest(&design, &settled.joints).unwrap().3;
        assert!(
            (still_in - pressed.force / table.stiffness).abs() < 1e-4,
            "{still_in}"
        );
    }

    /// Free play once made the force jump to and fro, because it moves a joint without any force.
    #[test]
    fn free_play_does_not_change_the_balance() {
        let design = desktop_arm();
        let table = HardTable {
            height: 0.07,
            ..HardTable::desk()
        };
        let mut stand = Stand::new(&design, table, Gears::hobby());
        let level = [0.0, std::f64::consts::FRAC_PI_2 + 0.06, 0.0, 0.0, 0.05, 0.0];
        let weights = [0.0, -0.2, -0.05, 0.0, 0.0, 0.0];
        let settled = stand.settle(&design, &level, &weights);
        let force = stand.now.unwrap().force;
        let still_in = stand.deepest(&design, &settled.joints).unwrap().3;
        assert!(
            (still_in - force / table.stiffness).abs() < 1e-4,
            "{still_in}"
        );
    }

    #[test]
    fn a_free_arm_hangs_down_by_its_weight() {
        let design = desktop_arm();
        let mut stand = Stand::new(&design, HardTable::desk(), Gears::hobby());
        let weights = [0.0, 0.2, 0.0, 0.0, 0.0, 0.0];
        let settled = stand.settle(&design, &[0.0; 6], &weights);
        assert!(
            (settled.joints[1] + 0.0045).abs() < 1e-6,
            "{:?}",
            settled.joints
        );
        assert_eq!(stand.now, None);
    }
}
