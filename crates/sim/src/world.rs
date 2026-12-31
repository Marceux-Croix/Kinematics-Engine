//! The state of the simulated arm over time, shared by its motors and cameras.

use crate::{
    ArmDesign, Clock, Coupling, Gears, HardTable, Pressed,
    motor::Servo,
    pressing::{Settled, Stand},
};
use mechanism::{JointId, JointKind, LinkId, MotorAddress, link_poses};
use nalgebra::{Isometry3, Point3, Vector3, center};
use std::{
    io,
    net::{Ipv4Addr, SocketAddr, UdpSocket},
    sync::{Arc, Mutex, MutexGuard},
    thread,
    time::Duration,
};

/// Length of one simulation step, in seconds.
const STEP: f64 = 0.002;
/// How long the pull of a hand lasts after the last call of `hold`.
const HOLD: Duration = Duration::from_millis(300);
/// Push of a hand for each radian of distance, as a fraction of rated torque, and
/// the most that it pushes.
const HAND_STIFFNESS: f64 = 4.0;
const HAND_STRENGTH: f64 = 0.5;
/// Most time, in seconds, that is simulated at once. A longer pause, such as a sleeping
/// laptop, is skipped.
const LONGEST_CATCH_UP: f64 = 0.5;

/// What changes in a simulated world.
struct State {
    servos: Vec<Servo>,
    joints: Vec<f64>,
    simulated_to: Duration,
    /// Where a hand pulls each joint, and until when it does.
    hands: Vec<Option<f64>>,
    hands_until: Duration,
    /// A weight that a person fastened to a part: link, point in its frame and kilograms.
    weight: Option<(usize, Point3<f64>, f64)>,
    /// A hard table under the machine. It takes the place of `ArmDesign::table`.
    stand: Option<Stand>,
}

/// A handle to one simulated world. Clones share the same arm.
#[derive(Clone)]
pub struct SimWorld {
    design: Arc<ArmDesign>,
    clock: Clock,
    state: Arc<Mutex<State>>,
    /// Where the true pose comes from when the arm runs in another process.
    shown: Option<Arc<Mutex<UdpSocket>>>,
    /// The other process, once it has shown itself.
    shower: Arc<Mutex<Option<SocketAddr>>>,
}

/// What is really true in the simulator. The learning code must never use it.
pub struct Truth {
    pub joints: Vec<f64>,
    pub link_poses: Vec<Isometry3<f64>>,
}

impl SimWorld {
    /// Makes a world with the machine at its start pose.
    pub fn new(design: ArmDesign, clock: Clock) -> Self {
        let joints = design.start.clone();
        let servos: Vec<Servo> = match &design.coupling {
            Coupling::Serial => joints
                .iter()
                .enumerate()
                .map(|(index, position)| Servo::at(to_motor(&design, index, *position)))
                .collect(),
            Coupling::Linked(linkage) => linkage.start.iter().map(|p| Servo::at(*p)).collect(),
        };
        let simulated_to = clock.now();
        Self {
            design: Arc::new(design),
            clock,
            state: Arc::new(Mutex::new(State {
                hands: vec![None; joints.len()],
                hands_until: Duration::ZERO,
                servos,
                joints,
                simulated_to,
                weight: None,
                stand: None,
            })),
            shown: None,
            shower: Arc::default(),
        }
    }

    /// Sends the true joint positions to a viewer on this computer, 100 times a
    /// second, for as long as this process runs.
    pub fn show_to(&self, viewer: SocketAddr) -> io::Result<()> {
        let socket = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0))?;
        socket.connect(viewer)?;
        socket.set_nonblocking(true)?;
        let world = self.clone();
        thread::spawn(move || {
            loop {
                let joints = world.truth().joints;
                let packet: Vec<u8> = joints
                    .iter()
                    .flat_map(|joint| joint.to_le_bytes())
                    .collect();
                // A viewer that is not there yet is no reason to stop.
                let _ = socket.send(&packet);
                let mut hands = [0; 8 * 64];
                while let Ok(size) = socket.recv(&mut hands) {
                    if size == packet.len() {
                        let places = numbers(&hands[..size]);
                        world.hold(
                            &places
                                .map(|p| (!p.is_nan()).then_some(p))
                                .collect::<Vec<_>>(),
                        );
                    }
                }
                thread::sleep(Duration::from_millis(10));
            }
        });
        Ok(())
    }

    /// The same arm as in another process that shows itself to `socket`. Only
    /// simulated cameras use it; it has no motors of its own.
    pub fn shown_on(design: ArmDesign, socket: UdpSocket) -> io::Result<Self> {
        socket.set_nonblocking(true)?;
        Ok(Self {
            shown: Some(Arc::new(Mutex::new(socket))),
            ..Self::new(design, Clock::real())
        })
    }

    /// Takes over the newest pose that the other process sent.
    fn receive(&self, socket: &UdpSocket) -> Vec<f64> {
        let mut state = self.state.lock().expect("simulation state");
        let mut packet = [0; 8 * 64];
        while let Ok((size, sender)) = socket.recv_from(&mut packet) {
            if sender.ip().is_loopback() && size == 8 * state.joints.len() {
                state.joints = numbers(&packet[..size]).collect();
                *self.shower.lock().expect("no panic while locked") = Some(sender);
            }
        }
        state.joints.clone()
    }

    /// Returns the true description of the machine.
    pub fn design(&self) -> &ArmDesign {
        &self.design
    }

    /// Returns the time source of the world.
    pub fn clock(&self) -> &Clock {
        &self.clock
    }

    /// Returns the true joint positions and link poses now. Simulates up to the present
    /// first, or reads the newest pose of the other process.
    pub fn truth(&self) -> Truth {
        let joints = match &self.shown {
            Some(socket) => self.receive(&socket.lock().expect("viewer socket")),
            None => self.advance().joints.clone(),
        };
        let link_poses = link_poses(&self.design.mechanism, &joints).expect("valid design");
        Truth { joints, link_poses }
    }

    /// Takes the torque off every motor, so that `push_joint` can place the joints
    /// for a test picture.
    pub fn let_go(&self) {
        for servo in &mut self.advance().servos {
            servo.torque_on = false;
        }
    }

    /// Moves a joint as a hand would. It has an effect only while torque is off.
    /// A hand has no effect on a linked machine.
    pub fn push_joint(&self, joint: JointId, position: f64) {
        let mut state = self.advance();
        let serial = matches!(self.design.coupling, Coupling::Serial);
        if !serial || state.servos[joint.0].torque_on {
            return;
        }
        let stops = self.design.mechanism.joints[joint.0].range.value;
        let position = position.clamp(stops[0], stops[1]);
        state.joints[joint.0] = position;
        state.servos[joint.0].position = to_motor(&self.design, joint.0, position);
    }

    /// Pulls joints toward places as a hand would, for a short time. Call it again
    /// to keep pulling. The motors resist with the torque that they have.
    pub fn hold(&self, places: &[Option<f64>]) {
        if let Some(socket) = &self.shown {
            let numbers = places.iter().map(|place| place.unwrap_or(f64::NAN));
            let packet: Vec<u8> = numbers.flat_map(f64::to_le_bytes).collect();
            // Released before the socket is taken, because `receive` takes them in
            // the other order.
            let shower = *self.shower.lock().expect("no panic while locked");
            if let Some(shower) = shower {
                let socket = socket.lock().expect("viewer socket");
                let _ = socket.send_to(&packet, shower);
            }
            return;
        }
        let mut state = self.advance();
        if places.len() == state.hands.len() {
            state.hands = places.to_vec();
            state.hands_until = self.clock.now() + HOLD;
        }
    }

    /// Fastens a weight of `kilograms` to a part, at `point` in the frame of the part, or
    /// takes it off with `None`. Only the motors feel it; the pictures do not show it.
    pub fn fasten(&self, weight: Option<(LinkId, Point3<f64>, f64)>) {
        let mut state = self.advance();
        state.weight = weight.map(|(link, point, kilograms)| (link.0, point, kilograms));
    }

    /// Puts the machine on a hard table, on which it can press, and gives it these gears. Only a
    /// machine with one motor for each joint feels the table.
    pub fn put_on(&self, table: HardTable, gears: Gears) {
        let mut state = self.advance();
        state.stand = Some(Stand::new(&self.design, table, gears));
        for servo in &mut state.servos {
            servo.sticking = gears.sticking;
        }
    }

    /// Returns what presses on the hard table now, and the largest force since `put_on`, in
    /// newtons.
    pub fn pressed(&self) -> (Option<Pressed>, f64) {
        let state = self.advance();
        let stand = state.stand.as_ref();
        stand.map_or((None, 0.0), |stand| (stand.now, stand.largest))
    }

    /// Returns the number of the motor with this address.
    pub(crate) fn servo_index(&self, address: &str) -> Option<usize> {
        let address = MotorAddress(address.into());
        let actuators = &self.design.mechanism.actuators;
        actuators.iter().position(|a| a.address == address)
    }

    /// Simulates up to the present, then runs `action` on one servo.
    pub(crate) fn with_servo<T>(&self, index: usize, action: impl FnOnce(&mut Servo) -> T) -> T {
        action(&mut self.advance().servos[index])
    }

    /// Simulates up to the present time of the clock.
    fn advance(&self) -> MutexGuard<'_, State> {
        let mut state = self.state.lock().expect("simulation state");
        let now = self.clock.now();
        let behind = now.saturating_sub(state.simulated_to).as_secs_f64();
        let steps = (behind.min(LONGEST_CATCH_UP) / STEP) as usize;
        if behind > LONGEST_CATCH_UP {
            state.simulated_to = now;
        } else {
            state.simulated_to += Duration::from_secs_f64(steps as f64 * STEP);
        }
        if steps > 0 {
            match &self.design.coupling {
                Coupling::Serial => self.advance_serial(&mut state, now, steps),
                Coupling::Linked(linkage) => {
                    for _ in 0..steps {
                        linkage.step(&mut state.servos, STEP);
                    }
                    let motors: Vec<f64> = state.servos.iter().map(|s| s.position).collect();
                    state.joints = linkage.joints(&motors);
                }
            }
        }
        state
    }

    /// One motor for each joint, with the pull of hands, weight, play and the table.
    fn advance_serial(&self, state: &mut State, now: Duration, steps: usize) {
        let held = now < state.hands_until;
        for index in 0..state.servos.len() {
            let pull = state.hands[index].filter(|_| held).map(|place| {
                let ratio = self.design.mechanism.actuation.terms[index].ratio;
                let away = (place - state.joints[index]) * ratio.signum();
                (HAND_STIFFNESS * away).clamp(-HAND_STRENGTH, HAND_STRENGTH)
            });
            state.servos[index].push = pull.unwrap_or_default();
        }
        let holding = holding_torques(&self.design, &state.joints, state.weight);
        let hands: Vec<f64> = state.servos.iter().map(|servo| servo.push).collect();
        let mut stand = state.stand.take();
        for _ in 0..steps {
            match &mut stand {
                Some(stand) => step_on(stand, &self.design, state, &holding, &hands),
                None => step(&self.design, state, &holding),
            }
        }
        state.stand = stand;
    }
}

/// Reads 8-byte floating point numbers from a network packet.
fn numbers(packet: &[u8]) -> impl Iterator<Item = f64> {
    let value = |bytes: &[u8; 8]| f64::from_le_bytes(*bytes);
    packet.as_chunks::<8>().0.iter().map(value)
}

/// Simulates one step of a serial machine: each servo moves, held back by a sticky
/// place or the table, and its joint follows within the slack (free play).
fn step(design: &ArmDesign, state: &mut State, holding: &[f64]) {
    for (index, servo) in state.servos.iter_mut().enumerate() {
        let ratio = design.mechanism.actuation.terms[index].ratio;
        let range = design.mechanism.joints[index].range.value;
        let ends = range.map(|end| to_motor(design, index, end));
        let slack = design.slack / 2.0;
        let stops = [ends[0].min(ends[1]) - slack, ends[0].max(ends[1]) + slack];
        let stops = match design.sticky {
            // Gravity helps or hinders, so the arm's pose decides if it sticks.
            Some((joint, place, torque)) if joint == index => {
                let place = to_motor(design, index, place);
                let force = servo.torque_cap - holding[index].abs();
                let toward = (place - servo.position) * (servo.goal - servo.position) > 0.0;
                let close = (place - servo.position).abs() < 0.01;
                if close && toward && force < torque {
                    [servo.position, servo.position]
                } else {
                    stops
                }
            }
            _ => stops,
        };
        // A motor that turns farther than its joint needs less torque for the same work.
        let holding = holding[index] * ratio;
        let before = servo.clone();
        servo.step(STEP, holding, stops);
        let reached = to_joint(design, index, servo.position);
        if servo.torque_on && presses_on_table(design, &state.joints, index, reached) {
            let here = before.position;
            *servo = before;
            servo.step(STEP, holding, [here, here]);
        }
        if servo.torque_on {
            let driven = to_joint(design, index, servo.position);
            let joint = &mut state.joints[index];
            *joint = joint
                .clamp(driven - slack, driven + slack)
                .clamp(range[0], range[1]);
        }
    }
}

/// Simulates one step of a serial machine on a hard table. Each motor feels the table, the
/// weight and the pull of a hand (`hands`), and its joint follows as far as the gears allow.
fn step_on(
    stand: &mut Stand,
    design: &ArmDesign,
    state: &mut State,
    holding: &[f64],
    hands: &[f64],
) {
    let ratio = |joint: usize| design.mechanism.actuation.terms[joint].ratio;
    let driven: Vec<f64> = (0..holding.len())
        .map(|joint| to_joint(design, joint, state.servos[joint].position))
        .collect();
    let Settled { joints, pushes } = stand.settle(design, &driven, holding);
    state.joints = joints;
    for (joint, servo) in state.servos.iter_mut().enumerate() {
        servo.push = hands[joint] + pushes[joint] * ratio(joint);
        let range = design.mechanism.joints[joint].range.value;
        let ends = range.map(|end| to_motor(design, joint, end));
        let stops = [ends[0].min(ends[1]), ends[0].max(ends[1])];
        servo.step(STEP, holding[joint] * ratio(joint), stops);
    }
}

/// Whether turning one joint to `reached` pushes a link into the table. The first
/// two links stand on it.
fn presses_on_table(design: &ArmDesign, joints: &[f64], index: usize, reached: f64) -> bool {
    let (Some(table), true) = (design.table, reached != joints[index]) else {
        return false;
    };
    let lowest = |joints: &[f64]| {
        let poses = link_poses(&design.mechanism, joints).expect("valid design");
        let links = design.mechanism.links.iter().zip(poses).skip(2);
        links
            .map(|(link, pose)| {
                let (start, end, radius) = link.shape[0];
                (pose * start).z.min((pose * end).z) - radius
            })
            .fold(f64::INFINITY, f64::min)
    };
    let mut next = joints.to_vec();
    next[index] = reached;
    let after = lowest(&next);
    after < table && after < lowest(joints)
}

/// Torque that each joint needs against gravity, as a fraction of rated torque.
fn holding_torques(
    design: &ArmDesign,
    joints: &[f64],
    weight: Option<(usize, Point3<f64>, f64)>,
) -> Vec<f64> {
    let poses = link_poses(&design.mechanism, joints).expect("valid design");
    let down = Vector3::new(0.0, 0.0, -9.81);
    (0..joints.len())
        .map(|index| {
            let joint = &design.mechanism.joints[index];
            let frame = poses[joint.child.0];
            let axis = frame * joint.axis.value;
            // What a force at `point` does to the joint: a torque for a turning joint, the
            // force along the axis for a sliding one.
            let felt = |point: Point3<f64>, force: Vector3<f64>| match joint.kind.value {
                JointKind::Sliding => axis.dot(&force),
                _ => axis.dot(&(point.coords - frame.translation.vector).cross(&force)),
            };
            let torque: f64 = (0..poses.len())
                .filter(|&link| carries(design, joint.child, link))
                .map(|link| {
                    let (start, end, _) = design.mechanism.links[link].shape[0];
                    let middle = poses[link] * center(&start, &end);
                    felt(middle, down * design.masses[link])
                })
                .sum();
            let added: f64 = weight
                .filter(|&(link, ..)| carries(design, joint.child, link))
                .map(|(link, point, kilograms)| felt(poses[link] * point, down * kilograms))
                .unwrap_or(0.0);
            -(torque + added) / design.rated_torque
        })
        .collect()
}

/// Whether `link` is `from` or hangs on it.
fn carries(design: &ArmDesign, from: LinkId, mut link: usize) -> bool {
    while link != from.0 {
        let joints = &design.mechanism.joints;
        match joints.iter().find(|joint| joint.child.0 == link) {
            Some(joint) => link = joint.parent.0,
            None => return false,
        }
    }
    true
}

/// Returns the motor position that puts a joint at `position`.
fn to_motor(design: &ArmDesign, joint: usize, position: f64) -> f64 {
    let map = &design.mechanism.actuation;
    let goal = map.motor_goal(JointId(joint), position);
    goal.expect("each simulated joint has one motor").1
}

/// Returns the joint position for a motor position.
fn to_joint(design: &ArmDesign, joint: usize, motor: f64) -> f64 {
    let map = &design.mechanism.actuation;
    map.joint_position(JointId(joint), |_| Some(motor))
        .expect("each simulated joint has one motor")
}
