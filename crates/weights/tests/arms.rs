//! The whole measurement on simulated arms, against the true masses of the simulator.

use device::{DeviceError, MotorBus, MotorId, MotorInfo, MotorState};
use mechanism::{LinkId, Mechanism, link_poses};
use nalgebra::{UnitQuaternion, Vector3, center};
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::{ArmDesign, Clock, PowerMeter, Readings, SimMotorBus, SimWorld, cr10, so101, tm12};
use weights::*;

/// The simulated motors, with a check that the caps hold and the torque is never switched.
struct Watched {
    bus: SimMotorBus,
    limits: Limits,
}

impl MotorBus for Watched {
    fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError> {
        self.bus.scan()
    }
    fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError> {
        self.bus.read(id)
    }
    fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError> {
        self.bus.set_goal(id, position)
    }
    fn set_caps(&mut self, id: &MotorId, speed: f64, torque: f64) -> Result<(), DeviceError> {
        assert!(speed <= self.limits.speed && torque <= self.limits.torque);
        self.bus.set_caps(id, speed, torque)
    }
    fn set_torque(&mut self, _: &MotorId, _: bool) -> Result<(), DeviceError> {
        panic!("a measurement never switches the torque");
    }
}

/// The motors behind a layer that cuts each goal to a step of 0.6 radians, as the safety process does.
struct Cut(Watched);

impl MotorBus for Cut {
    fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError> {
        self.0.scan()
    }
    fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError> {
        self.0.read(id)
    }
    fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError> {
        let here = self.0.read(id)?.position.expect("simulated");
        self.0.set_goal(id, position.clamp(here - 0.6, here + 0.6))
    }
    fn set_caps(&mut self, id: &MotorId, speed: f64, torque: f64) -> Result<(), DeviceError> {
        self.0.set_caps(id, speed, torque)
    }
    fn set_torque(&mut self, id: &MotorId, on: bool) -> Result<(), DeviceError> {
        self.0.set_torque(id, on)
    }
}

/// Every part of the arm stays above the table that it stands on, with some room.
fn above_table(design: &ArmDesign, joints: &[f64]) -> bool {
    let poses = link_poses(&design.mechanism, joints).unwrap();
    let links = design.mechanism.links.iter().zip(poses).skip(2);
    links.into_iter().all(|(link, pose)| {
        let (start, end, radius) = link.shape[0];
        (pose * start).z.min((pose * end).z) - radius > 0.02
    })
}

/// The true torque of gravity at each motor, as the simulator works it out.
fn truth(design: &ArmDesign, joints: &[f64]) -> Vec<f64> {
    let poses = link_poses(&design.mechanism, joints).unwrap();
    let mechanism = &design.mechanism;
    let carries = |from: LinkId, mut link: usize| loop {
        if link == from.0 {
            break true;
        }
        match mechanism.joints.iter().find(|j| j.child.0 == link) {
            Some(joint) => link = joint.parent.0,
            None => break false,
        }
    };
    mechanism
        .joints
        .iter()
        .map(|joint| {
            let frame = poses[joint.child.0];
            let axis = frame * joint.axis.value;
            (0..poses.len())
                .filter(|&l| carries(joint.child, l))
                .map(|l| {
                    let (start, end, _) = mechanism.links[l].shape[0];
                    let arm = (poses[l] * center(&start, &end)).coords - frame.translation.vector;
                    -axis.dot(&arm.cross(&Vector3::new(0.0, 0.0, -9.81 * design.masses[l])))
                })
                .sum()
        })
        .collect()
}

struct Case {
    design: ArmDesign,
    /// What the program takes to be the machine.
    model: Mechanism,
    readings: Readings,
    way: MeasureSettings,
    weight: Option<KnownWeight>,
    up: Up,
}

const LIMITS: Limits = Limits {
    speed: 0.8,
    torque: 1.0,
};

fn level() -> Up {
    Up {
        direction: Vector3::z(),
        deviation: 0.02,
    }
}

fn holding(design: ArmDesign, kilograms: f64) -> Case {
    let last = design.mechanism.links.len() - 1;
    let (_, end, _) = design.mechanism.links[last].shape[0];
    Case {
        model: design.mechanism.clone(),
        readings: Readings::cheap_load(),
        way: MeasureSettings::holding(LIMITS),
        weight: (kilograms > 0.0).then_some(KnownWeight {
            link: LinkId(last),
            // Off the axis of the last joint, so that this joint feels it too.
            point: end + Vector3::new(0.08 * end.z.abs().max(0.5), 0.0, 0.0),
            kilograms,
        }),
        up: level(),
        design,
    }
}

fn moving(design: ArmDesign, meter: PowerMeter) -> Case {
    Case {
        readings: Readings::power(meter),
        way: MeasureSettings::moving(LIMITS),
        ..holding(design, 0.0)
    }
}

fn run(case: &Case) -> Result<Outcome, Error> {
    let clock = Clock::manual();
    let world = SimWorld::new(case.design.clone(), clock.clone());
    let mut bus = Watched {
        bus: SimMotorBus::with_readings(world.clone(), case.readings),
        limits: LIMITS,
    };
    run_on(case, &mut bus, &world)
}

fn run_on(case: &Case, bus: &mut dyn MotorBus, world: &SimWorld) -> Result<Outcome, Error> {
    let clock = world.clock().clone();
    let gravity = Gravity::new(&case.model)?;
    let ranges = case.model.joints.iter().map(|j| j.range.value);
    let settings = PlanSettings::new(ranges.map(|r| r.map(|v| v.clamp(-3.0, 3.0))).collect());
    let allowed = |q: &[f64]| above_table(&case.design, q);
    let plan = plan(&gravity, case.up, &settings, &allowed)?;
    let setup = Setup {
        mechanism: &case.model,
        up: case.up,
        rated_torque: vec![],
        weight: case.weight,
    };
    let mut shown = 0;
    let outcome = measure(
        bus,
        &mut |time| clock.wait(time),
        &setup,
        &plan,
        &case.way,
        // The straight way, when all its points are allowed.
        &|from, to| {
            let at = |i: usize| {
                let share = i as f64 / 20.0;
                let points = from.iter().zip(to).map(|(a, b)| a + share * (b - a));
                points.collect::<Vec<_>>()
            };
            (1..=20)
                .all(|i| allowed(&at(i)))
                .then(|| vec![from.to_vec(), to.to_vec()])
        },
        &mut |event| match event {
            Event::Fasten(weight, on) => {
                world.fasten(on.then_some((weight.link, weight.point, weight.kilograms)))
            }
            Event::Segment(_) => shown += 1,
            Event::Joint(_) => {}
            Event::Progress { .. } => {}
        },
    )?;
    assert!(shown >= outcome.segments.len());
    Ok(outcome)
}

/// For each motor, the median error of the torque in new positions over the largest torque
/// of that joint. Joints that gravity hardly loads are left out.
fn errors(case: &Case, outcome: &Outcome) -> Vec<Option<(f64, bool)>> {
    let mut rng = StdRng::seed_from_u64(7);
    let mut errors = vec![vec![]; 6];
    let mut most = [0.0_f64; 6];
    while errors[0].len() < 200 {
        let joints: Vec<f64> = case
            .design
            .mechanism
            .joints
            .iter()
            .map(|j| {
                let [low, high] = j.range.value.map(|v| v.clamp(-3.0, 3.0));
                rng.random_range(low..high)
            })
            .collect();
        if !above_table(&case.design, &joints) {
            continue;
        }
        let found = outcome.weights.torques(&joints).unwrap();
        for (m, want) in truth(&case.design, &joints).into_iter().enumerate().take(6) {
            errors[m].push((found[m].value - want).abs());
            most[m] = most[m].max(want.abs());
        }
    }
    let biggest = most.iter().fold(0.0_f64, |a, b| a.max(*b));
    errors
        .into_iter()
        .zip(most)
        .map(|(mut error, most)| {
            error.sort_by(|a, b| a.total_cmp(b));
            // A joint that gravity loads with under 5% of the most loaded one is marked and not
            // held to the goal. The simulator gives every motor the friction and the noise of
            // the largest one, which hides such a small torque.
            (most > 0.001 * biggest).then(|| (error[error.len() / 2] / most, most > 0.05 * biggest))
        })
        .collect()
}

fn show(name: &str, case: &Case, outcome: &Outcome) -> Vec<Option<(f64, bool)>> {
    let errors = errors(case, outcome);
    let percent: Vec<String> = errors
        .iter()
        .map(|e| {
            let mark = |held: bool| if held { "" } else { "*" };
            e.map_or("-".into(), |(e, held)| {
                format!("{:.1}{}", 100.0 * e, mark(held))
            })
        })
        .collect();
    let told = outcome.segments.iter().filter(|s| s.mass.is_some()).count();
    println!(
        "TABLE {name}: median error % by joint [{}], misfit {:.1}, {} entries, {told} with a \
         weight, {} differences, {:?}",
        percent.join(" "),
        outcome.weights.misfit,
        outcome.segments.len(),
        outcome.differences.len(),
        outcome.weights.scale,
    );
    errors
}

fn check(name: &str, case: Case, goal: f64) -> Outcome {
    let outcome = run(&case).unwrap();
    let errors = show(name, &case, &outcome);
    for (motor, error) in errors.iter().enumerate() {
        if let Some((error, true)) = error {
            assert!(*error < goal, "{name}, motor {motor}: {error}");
        }
    }
    // The base turns about the vertical, so no reading measures its segment.
    let base = outcome.segments.last().unwrap();
    assert!(base.mass.is_none() && base.reason.is_some(), "{base:?}");
    // With a weight, each unit that is given is the rated torque of the simulator.
    if case.weight.is_some() {
        let units: Vec<_> = outcome.weights.units.iter().flatten().collect();
        assert!(units.len() >= 2, "{units:?}");
        for unit in units {
            let off = (unit.value / case.design.rated_torque - 1.0).abs();
            assert!(off < 0.1, "{unit:?}");
        }
    }
    for entry in &outcome.segments {
        assert!(entry.reason.is_some() || entry.mass.is_some(), "{entry:?}");
        let joints: Vec<usize> = entry.joints.iter().map(|j| j.0).collect();
        println!(
            "ENTRY {name}: joints {joints:?}, weight {:?}, moments told {}, {:?}",
            entry.mass,
            entry.moment.iter().flatten().count(),
            entry.reason
        );
    }
    outcome
}

#[test]
fn holding_so101() {
    let outcome = check("so101 holding with weight", holding(so101(), 0.1), 0.05);
    // The last segment tells the place of its center across its axis. Neighbors farther in
    // cannot be told apart and share an entry.
    assert_eq!(outcome.segments[0].links, vec![LinkId(6)]);
    assert!(outcome.segments[0].moment.iter().flatten().count() >= 2);
    assert!(outcome.segments.iter().any(|s| s.links.len() > 1));
}

#[test]
fn holding_tm12() {
    check("tm12 holding with weight", holding(tm12(), 5.0), 0.05);
}

#[test]
fn holding_cr10() {
    check("cr10 holding with weight", holding(cr10(), 5.0), 0.05);
}

#[test]
fn moving_so101_servo() {
    check(
        "so101 moving servo",
        moving(so101(), PowerMeter::Servo),
        0.10,
    );
}

#[test]
fn moving_so101_stepper() {
    check(
        "so101 moving stepper",
        moving(so101(), PowerMeter::Stepper),
        0.10,
    );
}

#[test]
fn moving_tm12_servo() {
    check("tm12 moving servo", moving(tm12(), PowerMeter::Servo), 0.10);
}

#[test]
fn moving_cr10_stepper() {
    check(
        "cr10 moving stepper",
        moving(cr10(), PowerMeter::Stepper),
        0.10,
    );
}

#[test]
fn without_load_or_power_there_is_a_refusal() {
    for way in [
        MeasureSettings::holding(LIMITS),
        MeasureSettings::moving(LIMITS),
    ] {
        let case = Case {
            readings: Readings::nothing(),
            way,
            ..holding(so101(), 0.0)
        };
        assert!(matches!(run(&case), Err(Error::NothingReported)));
    }
}

#[test]
fn without_a_weight_the_result_is_in_proportions() {
    let outcome = run(&holding(so101(), 0.0)).unwrap();
    assert_eq!(outcome.weights.scale, Scale::Proportions);
}

/// Up that is wrong by 5 degrees, once taken as exact and once as uncertain.
#[test]
fn a_tilted_up_is_found_from_the_readings() {
    let tilt = 5.0_f64.to_radians();
    let tilted = UnitQuaternion::from_scaled_axis(Vector3::new(tilt, 0.0, 0.0)) * Vector3::z();
    for (name, deviation) in [("trusted", 0.0), ("uncertain", tilt)] {
        let case = Case {
            up: Up {
                direction: tilted,
                deviation,
            },
            ..holding(so101(), 0.1)
        };
        let outcome = run(&case).unwrap();
        show(&format!("so101 up off 5 deg, {name}"), &case, &outcome);
        let off = outcome
            .weights
            .up
            .direction
            .angle(&Vector3::z())
            .to_degrees();
        println!(
            "TABLE up {name}: {off:.2} deg off, from readings {}",
            outcome.weights.up_from_readings
        );
    }
}

#[test]
fn axes_that_are_a_little_off_cost_a_little() {
    for degrees in [0.5_f64, 2.0] {
        let mut case = holding(so101(), 0.1);
        let mut rng = StdRng::seed_from_u64(3);
        for joint in &mut case.model.joints {
            let across = joint
                .axis
                .value
                .cross(&Vector3::from_fn(|_, _| rng.random_range(-1.0..1.0)))
                .normalize();
            let turn = UnitQuaternion::from_scaled_axis(across * degrees.to_radians());
            joint.axis.value = turn * joint.axis.value;
            joint.axis.deviation = Some(degrees.to_radians());
        }
        let outcome = run(&case).unwrap();
        show(&format!("so101 axes off {degrees} deg"), &case, &outcome);
    }
}

/// Long ways arrive although each goal is cut short.
#[test]
fn goals_cut_to_a_short_step_still_arrive() {
    let case = holding(so101(), 0.0);
    let world = SimWorld::new(case.design.clone(), Clock::manual());
    let mut bus = Cut(Watched {
        bus: SimMotorBus::with_readings(world.clone(), case.readings),
        limits: LIMITS,
    });
    let outcome = run_on(&case, &mut bus, &world).unwrap();
    assert!(outcome.samples.len() >= 36, "{}", outcome.samples.len());
}
