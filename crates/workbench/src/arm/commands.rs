//! What each command does with the arm.

use super::{tips::tips_here, *};
use device::OutputBus;

impl Arm {
    /// Does one command. The error is the reason for the user. It can move motors.
    pub fn obey(&mut self, command: Command) -> Done {
        match command {
            Command::AreaIsClear => {
                self.notice = None;
                self.bus.area_is_clear().map_err(|e| e.to_string())
            }
            Command::Stop => self.stop(),
            Command::Learn => self.learn(),
            Command::LookAgain => self.look_again(),
            Command::CheckStart => self.check_start(),
            Command::StandsAtStart { it_stands_there } => self.stands_at_start(it_stands_there),
            Command::LookAtJoint { joint } => self.look_at_joint(joint),
            Command::TouchTable {
                only_the_table_is_near,
            } => self.touch_table(only_the_table_is_near),
            Command::WeighParts {
                area_is_clear,
                known_grams,
            } => self.weigh_parts(area_is_clear, known_grams),
            Command::WeightIsFastened { on } => self.weight_is_fastened(on),
            Command::AddLength {
                joints,
                millimeters,
                error,
            } => self.add_length(joints, millimeters, error),
            Command::AddRelation {
                joints,
                relation,
                tolerance,
            } => self.add_relation(joints, relation, tolerance),
            Command::AddTouch { joint, mark, error } => self.add_touch(joint, mark, error),
            Command::RemoveFact { id } => self.remove_fact(id),
            Command::SetJoint { joint, position } => {
                self.may_drive()?;
                self.with_scene(|mover, scene| mover.drag(scene, joint, position))
            }
            Command::Click { camera, at, tip } => {
                let place = self.clicked(camera, at, tip)?;
                self.move_tip(tip, place)
            }
            Command::MoveTip { place, tip } => self.move_tip(tip, place),
            Command::MoveTips { targets } => self.go(Action::Tips { targets }),
            Command::JogJoint { joint, speed } => self.jog(Jog::Joint { joint, speed }),
            Command::JogTip { direction, tip } => self.jog(match tip {
                Some(tip) => Jog::TipOf { tip, direction },
                None => Jog::Tip { direction },
            }),
            Command::EndJog => {
                if !self.mover.is_resting() {
                    self.mover.end_jog();
                    self.hold_here();
                }
                Ok(())
            }
            Command::Gripper { open } => self.go(Action::Gripper { open }),
            Command::SetOutput { output, value } => {
                self.may_move()?;
                let sent = self.bus.set_output(&output, value);
                sent.map_err(|error| error.to_string())
            }
            Command::SetGripper {
                joint,
                open,
                closed,
            } => self.set_gripper(joint, open, closed),
            Command::SetLength {
                joints,
                millimeters,
            } => self.set_length(joints, millimeters),
            Command::SetBoxes { boxes } => {
                if !boxes
                    .as_flattened()
                    .as_flattened()
                    .iter()
                    .all(|v| v.is_finite())
                {
                    return Err("The corners of a box must be numbers.".into());
                }
                if self.weighing.running.is_some() {
                    return Err("Stop the weighing before you change the boxes.".into());
                }
                self.knowledge.boxes = boxes;
                self.desk.problem = None;
                self.changed = true;
                Ok(())
            }
            Command::AddStep { name, tip } => self.add_step(name, tip),
            Command::SetSequence { sequence } => {
                self.not_running()?;
                self.desk.replace(sequence);
                self.changed = true;
                Ok(())
            }
            Command::SaveSequence => {
                self.changed = true;
                self.desk.save()
            }
            Command::OpenSequence { name } => {
                self.not_running()?;
                self.changed = true;
                self.desk.open(&name)
            }
            Command::CheckSequence => {
                if !self.mover.is_resting() || self.learning.is_some() {
                    return Err("Wait until the machine rests.".into());
                }
                self.plan(Purpose::Check, self.desk.sequence.clone())
            }
            Command::RunSequence { area_is_clear } => {
                if !area_is_clear {
                    return Err(LOCKED.into());
                }
                self.may_drive()?;
                self.plan(Purpose::Run, self.desk.sequence.clone())
            }
            Command::Pause { paused } => {
                self.mover.pause(paused);
                Ok(())
            }
            Command::Guide => self.guide(),
            Command::EndGuide => self.end_guide(),
            Command::UsePlugin { kind, name } => {
                if self.learning.is_some() {
                    return Err(LEARNING.into());
                }
                match name {
                    Some(name) => self.plugins.take(kind, &name),
                    None => {
                        self.plugins.put_away(kind);
                        Ok(())
                    }
                }
            }
            Command::SwapPlugin { kind } => self.plugins.swap(kind),
            Command::SetControl {
                kind,
                control,
                value,
            } => self.plugins.set(kind, &control, value),
            Command::SimulatedHand { joint, position } => {
                let pull = self.pulls.get_mut(joint).filter(|_| self.hand.is_some());
                *pull.ok_or("This machine has no simulated hand.")? = position;
                Ok(())
            }
        }
    }

    /// Refuses a change while the sequence runs.
    pub(super) fn not_running(&self) -> Done {
        if self.running == Some(Purpose::Run) {
            return Err("Stop the sequence before you change it.".into());
        }
        Ok(())
    }

    /// Ends every motion and the learning, and tells the safety process to stop.
    pub(super) fn stop(&mut self) -> Done {
        self.halt();
        // The machine must not begin a check by itself right after a stop.
        self.zero.interval.restart();
        self.desk.drop_recording();
        if let Some((learning, _)) = self.learning.take() {
            learning.cancel();
        }
        self.helps.looking = None;
        self.drop_weighing();
        if std::mem::take(&mut self.helps.touching) {
            // A run that is stopped can stand close to the table.
            self.lower_floor(vec![]);
        }
        self.drafts.clear();
        self.bus.stop().map_err(|error| error.to_string())
    }

    /// Plans one step on its own and then does it.
    pub(super) fn go(&mut self, action: Action) -> Done {
        self.may_drive()?;
        let model = self.knowledge.model.as_ref().ok_or(NOT_LEARNED)?;
        let sequence = Sequence {
            name: String::new(),
            model: fingerprint(model),
            steps: vec![Step {
                name: String::new(),
                action,
            }],
        };
        self.plan(Purpose::Move, sequence)
    }

    /// Asks the planner for a plan from the present pose. `follow_planner` takes the answer.
    pub(super) fn plan(&mut self, purpose: Purpose, sequence: Sequence) -> Done {
        if self.planner.is_busy() || self.running == Some(Purpose::Run) {
            return Err("The machine is still busy with the last command.".into());
        }
        let present = self.present()?;
        let model = self.knowledge.model.clone().ok_or(NOT_LEARNED)?;
        self.notice = None;
        self.planner.ask(Job {
            purpose,
            sequence,
            model,
            surroundings: self.knowledge.surroundings(),
            present,
        });
        Ok(())
    }

    /// Starts or renews the motion of a held button.
    pub(super) fn jog(&mut self, wanted: Jog) -> Done {
        self.may_drive()?;
        if self.running.is_some() {
            return Err("The machine is still busy with the last command.".into());
        }
        if self.knowledge.model.is_none() {
            return Err(NOT_LEARNED.into());
        }
        let present = self.present()?;
        self.mover.jog(wanted, &present, self.started.elapsed());
        Ok(())
    }

    /// Makes the present position the goal of every joint.
    pub(super) fn hold_here(&mut self) {
        self.goals.clone_from(&self.joints);
        let goals = self.goals.clone();
        let sent = self.send(&goals);
        self.note(sent);
    }

    /// Stores which joint is the gripper, with its open and closed positions.
    pub(super) fn set_gripper(&mut self, joint: Option<usize>, open: f64, closed: f64) -> Done {
        self.not_running()?;
        let model = self.knowledge.model.as_mut().ok_or(NOT_LEARNED)?;
        let gripper = match joint {
            None => None,
            Some(index) => {
                let joint = model.joints.get(index).ok_or("There is no such joint.")?;
                let [low, high] = joint.range.value;
                let inside = |v: f64| v.is_finite() && (low..=high).contains(&v);
                if !inside(open) || !inside(closed) {
                    return Err("The gripper cannot turn that far.".into());
                }
                Some(Gripper {
                    joint: JointId(index),
                    open,
                    closed,
                })
            }
        };
        model.gripper = gripper;
        self.changed = true;
        Ok(())
    }

    /// Adds the present pose, or the places of the tips, to the sequence.
    pub(super) fn add_step(&mut self, name: Option<String>, tip: bool) -> Done {
        self.not_running()?;
        // A step from wrong counts would be wrong for good.
        self.knows_its_place()?;
        let model = self.knowledge.model.as_ref().ok_or(NOT_LEARNED)?;
        let present = self.present()?;
        let action = if tip {
            tips_here(model, &present).ok_or(NOT_LEARNED)?
        } else {
            let motors = self.motors.iter().zip(self.motor_positions()?);
            Action::Pose {
                motors: motors.map(|(m, p)| (m.id.0.clone(), p)).collect(),
            }
        };
        let model = fingerprint(model);
        self.changed = true;
        self.desk.add(name, action, &model)
    }

    /// Lets a person move the arm by hand and starts to record the motor positions.
    pub(super) fn guide(&mut self) -> Done {
        self.may_drive()?;
        if !self.mover.is_resting() || self.planner.is_busy() {
            return Err("Wait until the machine rests.".into());
        }
        self.goals.fill(None);
        let motors = self.motors.iter().map(|motor| motor.id.0.clone());
        self.desk.start_recording(motors.collect());
        self.bus.guide().map_err(|error| error.to_string())
    }

    /// Ends the hand guiding and adds the recording to the sequence.
    pub(super) fn end_guide(&mut self) -> Done {
        if !self.desk.is_recording() {
            return Err("Nobody guides the machine.".into());
        }
        self.pulls.fill(None);
        self.bus.end_guide().map_err(|error| error.to_string())?;
        let model = self.knowledge.model.as_ref().map(fingerprint);
        self.changed = true;
        self.desk.end_recording(&model.unwrap_or_default())
    }

    /// Starts a learning run beside the control loop. It moves motors.
    pub(super) fn learn(&mut self) -> Done {
        self.may_move()?;
        self.halt();
        self.zero.learning_begins();
        self.helps.forget_work();
        self.notice = None;
        self.drafts.clear();
        self.watch.watch(false);
        let cameras = self.cameras.iter().cloned();
        let cameras = cameras.map(|camera| Box::new(camera) as Box<dyn Camera>);
        let blocks = if self.knowledge.learned {
            // The boxes belong to the old model.
            self.knowledge.boxes.clear();
            vec![]
        } else {
            self.knowledge.surroundings().blocks
        };
        let learning = learning::start(Setup {
            bus: self.bus.clone(),
            cameras: cameras.collect(),
            blocks,
            plugins: self.plugins.clone(),
            following: self.following.clone(),
            record_pictures: self.record_pictures,
        });
        self.learning = Some((learning, 0.0));
        Ok(())
    }

    /// Plans the move to the pose of the first pictures. There the moved cameras are looked
    /// for.
    pub(super) fn look_again(&mut self) -> Done {
        self.may_drive()?;
        if self.bumped.is_empty() {
            return Err("No camera was moved.".into());
        }
        let reference = self.knowledge.reference.iter();
        let named = self.motors.iter().zip(reference);
        let action = Action::Pose {
            motors: named.map(|(m, p)| (m.id.0.clone(), *p)).collect(),
        };
        let sequence = Sequence {
            name: String::new(),
            model: String::new(),
            steps: vec![Step {
                name: String::new(),
                action,
            }],
        };
        self.plan(Purpose::LookAgain, sequence)
    }
}
