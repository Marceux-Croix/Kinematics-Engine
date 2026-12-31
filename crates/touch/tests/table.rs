//! A machine with a slightly wrong model touches a simulated table by itself.

use device::{DeviceError, MotorBus, MotorId, MotorInfo, MotorState};
use mechanism::{Learned, Mechanism};
use nalgebra::{Isometry3, Unit, UnitQuaternion, Vector3};
use rand::{RngExt, SeedableRng, rngs::StdRng};
use sim::{ArmDesign, Clock, Gears, HardTable, Readings, SimMotorBus, SimWorld, desktop_arm};
use std::time::Duration;
use touch::{Allowance, Problem, Report, TouchError, Toucher};

const ALLOWED: Allowance = Allowance {
    surroundings_clear: true,
    speed: 0.4,
    torque: 0.7,
    contacts: 10,
};

/// Passes everything on and notes the largest limits and whether anything was asked to move.
struct Noted {
    bus: SimMotorBus,
    limits: [f64; 2],
    goals: usize,
    /// Tells that the positions are counted and not measured.
    counts: bool,
}

impl MotorBus for Noted {
    fn scan(&mut self) -> Result<Vec<MotorInfo>, DeviceError> {
        let mut motors = self.bus.scan()?;
        for motor in &mut motors {
            motor.counts_position = self.counts;
        }
        Ok(motors)
    }
    fn read(&mut self, id: &MotorId) -> Result<MotorState, DeviceError> {
        self.bus.read(id)
    }
    fn set_goal(&mut self, id: &MotorId, position: f64) -> Result<(), DeviceError> {
        self.goals += 1;
        self.bus.set_goal(id, position)
    }
    fn set_caps(&mut self, id: &MotorId, speed: f64, torque: f64) -> Result<(), DeviceError> {
        self.limits = [self.limits[0].max(speed), self.limits[1].max(torque)];
        self.bus.set_caps(id, speed, torque)
    }
    fn set_torque(&mut self, id: &MotorId, on: bool) -> Result<(), DeviceError> {
        self.bus.set_torque(id, on)
    }
}

/// The arm in a bent pose with its tip well above the table.
fn arm() -> ArmDesign {
    let mut design = desktop_arm();
    design.start = vec![0.0, 0.3, 1.2, 0.0, 0.9, 0.0];
    design
}

/// The model with axes that are off by 0.4 degrees and places that are off by 2 mm.
fn learned(design: &ArmDesign) -> Mechanism {
    let mut rng = StdRng::seed_from_u64(4);
    let mut any = || Vector3::from_fn(|_, _| rng.random_range(-1.0..1.0)).normalize();
    let mut model = design.mechanism.clone();
    for joint in &mut model.joints {
        let axis = joint.axis.value;
        let across = Unit::new_normalize(axis.cross(&any()));
        let turn = UnitQuaternion::from_axis_angle(&across, 0.007);
        joint.axis = Learned::estimated(turn * axis, 0.007);
        let mut origin: Isometry3<f64> = joint.origin.value;
        origin.translation.vector += 0.002 * any();
        joint.origin = Learned::estimated(origin, 0.002);
    }
    model
}

struct Outcome {
    result: Result<Report, TouchError>,
    world: SimWorld,
    bus: Noted,
}

fn run(table: HardTable, readings: Readings, free_above: f64, allowance: Allowance) -> Outcome {
    run_arm(arm(), table, readings, free_above, allowance)
}

/// Runs an arm that can differ from the one that was learned.
fn run_arm(
    design: ArmDesign,
    table: HardTable,
    readings: Readings,
    free_above: f64,
    allowance: Allowance,
) -> Outcome {
    let model = learned(&arm());
    let clock = Clock::manual();
    let world = SimWorld::new(design, clock.clone());
    world.put_on(table, Gears::hobby());
    let mut bus = Noted {
        bus: SimMotorBus::with_readings(world.clone(), readings),
        limits: [0.0; 2],
        goals: 0,
        counts: false,
    };
    let result = Toucher {
        bus: &mut bus,
        wait: &mut |time: Duration| clock.wait(time),
        model: &model,
        free_above,
        allowance,
    }
    .run();
    Outcome { result, world, bus }
}

fn encoder(readings: Readings) -> Readings {
    Readings {
        position_step: std::f64::consts::TAU / 4096.0,
        ..readings
    }
}

#[test]
fn without_permission_nothing_moves() {
    let allowance = Allowance {
        surroundings_clear: false,
        ..ALLOWED
    };
    let outcome = run(HardTable::desk(), Readings::exact_load(), 0.08, allowance);
    assert_eq!(outcome.result, Err(TouchError::NotAllowed));
    assert_eq!((outcome.bus.goals, outcome.bus.limits), (0, [0.0; 2]));
}

/// Checks the contacts against the true machine, with and without a load reading.
#[test]
fn the_tip_touches_a_tilted_table_gently_and_within_the_limits() {
    for readings in [Readings::cheap_load(), Readings::nothing()] {
        let outcome = run(HardTable::desk(), encoder(readings), 0.08, ALLOWED);
        let report = outcome.result.unwrap();
        assert_eq!(report.ended, None);
        assert!(report.contacts.len() >= 8, "{:?}", report.failed);
        let [speed, torque] = outcome.bus.limits;
        assert!(speed <= ALLOWED.speed && torque <= ALLOWED.torque);
        let (_, force) = outcome.world.pressed();
        assert!(force < 8.0, "{force} N");
        let design = arm();
        let map = &design.mechanism.actuation;
        for contact in &report.contacts {
            let joints: Vec<f64> = (0..6)
                .map(|joint| {
                    let motor = |address: &mechanism::MotorAddress| {
                        Some(contact.motors[address.0.parse::<usize>().unwrap() - 1])
                    };
                    map.joint_position(mechanism::JointId(joint), motor)
                        .unwrap()
                })
                .collect();
            let poses = mechanism::link_poses(&design.mechanism, &joints).unwrap();
            let end = poses[6] * nalgebra::Point3::new(0.0, 0.0, 0.04);
            let above = end.z - 0.012 - HardTable::desk().height_at(end.x, end.y);
            // The gears hang down by the weight, by up to 0.004 radians in each joint.
            assert!(above.abs() < 0.004, "{above}");
        }
        assert!(report.surface(1000.0).error > 0.0);
        assert_eq!(report.surface(1.0).link, 5);
    }
}

#[test]
fn a_missing_table_is_told() {
    let table = HardTable {
        height: -5.0,
        ..HardTable::desk()
    };
    let outcome = run(table, Readings::cheap_load(), 0.08, ALLOWED);
    let report = outcome.result.unwrap();
    assert!(report.contacts.is_empty());
    assert!(
        report
            .failed
            .iter()
            .all(|failed| failed.problem == Problem::NothingThere)
    );
    assert!(
        matches!(report.ended, Some(TouchError::NoSurface(_))),
        "{:?}",
        report.ended
    );
}

/// The caller said that the space is free down to a height that is far inside a thing.
#[test]
fn a_contact_on_a_free_way_stops_the_machine() {
    let thing = HardTable {
        // A little below the shoulder, which stands in one place.
        height: 0.075,
        ..HardTable::desk()
    };
    let outcome = run(thing, Readings::cheap_load(), 0.0, ALLOWED);
    let report = outcome.result.unwrap();
    assert!(report.contacts.is_empty(), "{:?}", report.contacts);
    assert!(
        matches!(report.ended, Some(TouchError::Bumped(_))),
        "{:?}",
        report.ended
    );
    let force = outcome.world.pressed().1;
    assert!(force < 25.0, "{force} N");
}

/// A bar that the model does not know hangs from the forearm.
#[test]
fn a_contact_of_another_part_ends_the_run() {
    let mut design = arm();
    for side in [-0.2, 0.2] {
        let bar = ([0.0, 0.0, 0.02].into(), [side, 0.0, 0.02].into(), 0.01);
        design.mechanism.links[3].shape.push(bar);
    }
    let outcome = run_arm(
        design,
        HardTable::desk(),
        Readings::cheap_load(),
        0.08,
        ALLOWED,
    );
    let report = outcome.result.unwrap();
    // On the way down or on the way to the next place, whichever comes first.
    let ended = report.ended.unwrap();
    assert!(
        matches!(ended, TouchError::OtherPart | TouchError::Bumped(_)),
        "{ended}"
    );
    assert!(outcome.world.pressed().1 < 20.0);
}

#[test]
fn a_model_that_is_too_uncertain_does_not_move() {
    let design = arm();
    let mut model = learned(&design);
    for joint in &mut model.joints {
        joint.axis.deviation = Some(0.2);
    }
    let clock = Clock::manual();
    let world = SimWorld::new(design, clock.clone());
    let result = Toucher {
        bus: &mut SimMotorBus::new(world),
        wait: &mut |time| clock.wait(time),
        model: &model,
        free_above: 0.08,
        allowance: ALLOWED,
    }
    .run();
    assert_eq!(result, Err(TouchError::TooUncertain));
    assert_eq!(clock.now(), Duration::ZERO);
}

#[test]
fn motors_that_only_count_their_steps_do_not_touch_anything() {
    let design = arm();
    let model = learned(&design);
    let clock = Clock::manual();
    let world = SimWorld::new(design, clock.clone());
    let mut bus = Noted {
        bus: SimMotorBus::with_readings(world, Readings::nothing()),
        limits: [0.0; 2],
        goals: 0,
        counts: true,
    };
    let result = Toucher {
        bus: &mut bus,
        wait: &mut |time: Duration| clock.wait(time),
        model: &model,
        free_above: 0.08,
        allowance: ALLOWED,
    }
    .run();
    assert!(matches!(result, Err(TouchError::OnlyCounts(_))));
    assert_eq!(bus.goals, 0);
}
