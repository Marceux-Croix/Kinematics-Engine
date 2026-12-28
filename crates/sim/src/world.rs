//! The state of the simulated arm over time, shared by its motors and cameras.

use crate::{ArmDesign, Clock, motor::Servo};
use mechanism::{JointId, MotorAddress, link_poses};
use nalgebra::{Isometry3, Vector3, center};
use std::{
    io,
    net::{Ipv4Addr, SocketAddr, UdpSocket},
    sync::{Arc, Mutex, MutexGuard},
    thread,
    time::Duration,
};

const STEP: f64 = 0.002;
/// A longer pause than this, such as a sleeping laptop, is not simulated.
const LONGEST_CATCH_UP: f64 = 0.5;

struct State {
    servos: Vec<Servo>,
    joints: Vec<f64>,
    simulated_to: Duration,
}

/// A handle to one simulated world. Clones share the same arm.
#[derive(Clone)]
pub struct SimWorld {
    design: Arc<ArmDesign>,
    clock: Clock,
    state: Arc<Mutex<State>>,
    /// Where the true pose comes from when the arm runs in another process.
    shown: Option<Arc<Mutex<UdpSocket>>>,
}

/// What is really true in the simulator. The learning code must never use it.
pub struct Truth {
    pub joints: Vec<f64>,
    pub link_poses: Vec<Isometry3<f64>>,
}

impl SimWorld {
    pub fn new(design: ArmDesign, clock: Clock) -> Self {
        let joints: Vec<f64> = (0..design.mechanism.joints.len())
            .map(|index| if index == 1 || index == 2 { 0.5 } else { 0.0 })
            .collect();
        let servos = joints
            .iter()
            .enumerate()
            .map(|(index, position)| Servo::at(to_motor(&design, index, *position)))
            .collect();
        let simulated_to = clock.now();
        Self {
            design: Arc::new(design),
            clock,
            state: Arc::new(Mutex::new(State {
                servos,
                joints,
                simulated_to,
            })),
            shown: None,
        }
    }

    /// Sends the true joint positions to a viewer on this computer, 100 times a
    /// second, for as long as this process runs.
    pub fn show_to(&self, viewer: SocketAddr) -> io::Result<()> {
        let socket = UdpSocket::bind((Ipv4Addr::LOCALHOST, 0))?;
        socket.connect(viewer)?;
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
                let values = packet[..size].chunks_exact(8);
                let value = |bytes: &[u8]| f64::from_le_bytes(bytes.try_into().expect("8 bytes"));
                state.joints = values.map(value).collect();
            }
        }
        state.joints.clone()
    }

    pub fn design(&self) -> &ArmDesign {
        &self.design
    }

    pub fn clock(&self) -> &Clock {
        &self.clock
    }

    pub fn truth(&self) -> Truth {
        let joints = match &self.shown {
            Some(socket) => self.receive(&socket.lock().expect("viewer socket")),
            None => self.advance().joints.clone(),
        };
        let link_poses = link_poses(&self.design.mechanism, &joints).expect("valid design");
        Truth { joints, link_poses }
    }

    /// Moves a joint as a hand would. It has an effect only while torque is off.
    pub fn push_joint(&self, joint: JointId, position: f64) {
        let mut state = self.advance();
        if state.servos[joint.0].torque_on {
            return;
        }
        let stops = self.design.mechanism.joints[joint.0].range.value;
        let position = position.clamp(stops[0], stops[1]);
        state.joints[joint.0] = position;
        state.servos[joint.0].position = to_motor(&self.design, joint.0, position);
    }

    pub(crate) fn servo_index(&self, address: &str) -> Option<usize> {
        let address = MotorAddress(address.into());
        let actuators = &self.design.mechanism.actuators;
        actuators.iter().position(|a| a.address == address)
    }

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
            let holding = holding_torques(&self.design, &state.joints);
            for _ in 0..steps {
                step(&self.design, &mut state, &holding);
            }
        }
        state
    }
}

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
        servo.step(STEP, holding[index] * ratio.signum(), stops);
        if servo.torque_on {
            let driven = to_joint(design, index, servo.position);
            let joint = &mut state.joints[index];
            *joint = joint
                .clamp(driven - slack, driven + slack)
                .clamp(range[0], range[1]);
        }
    }
}

/// Torque that each joint needs against gravity, as a fraction of rated torque.
fn holding_torques(design: &ArmDesign, joints: &[f64]) -> Vec<f64> {
    let poses = link_poses(&design.mechanism, joints).expect("valid design");
    let down = Vector3::new(0.0, 0.0, -9.81);
    (0..joints.len())
        .map(|index| {
            let joint = &design.mechanism.joints[index];
            let frame = poses[joint.child.0];
            let axis = frame * joint.axis.value;
            let torque: f64 = (joint.child.0..poses.len())
                .map(|link| {
                    let (start, end, _) = design.mechanism.links[link].shape[0];
                    let middle = poses[link] * center(&start, &end);
                    let arm = middle.coords - frame.translation.vector;
                    axis.dot(&arm.cross(&(down * design.masses[link])))
                })
                .sum();
            -torque / design.rated_torque
        })
        .collect()
}

fn to_motor(design: &ArmDesign, joint: usize, position: f64) -> f64 {
    let map = &design.mechanism.actuation;
    let goal = map.motor_goal(JointId(joint), position);
    goal.expect("each simulated joint has one motor").1
}

fn to_joint(design: &ArmDesign, joint: usize, motor: f64) -> f64 {
    let map = &design.mechanism.actuation;
    map.joint_position(JointId(joint), |_| Some(motor))
        .expect("each simulated joint has one motor")
}
