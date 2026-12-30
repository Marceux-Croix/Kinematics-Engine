//! The list of facts that the person gave, each with a number that stays.

use protocol::{FactShape, Relation};
use serde::{Deserialize, Serialize};

/// The usual error of a ruler and of a touch, in millimeters.
pub const USUAL_ERROR: f64 = 1.0;

/// One fact. Joints have the numbers of the model.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub enum Fact {
    Length {
        joints: [usize; 2],
        millimeters: f64,
        error: f64,
    },
    Relation {
        joints: [usize; 2],
        relation: Relation,
        tolerance: Option<f64>,
    },
    /// Contacts of the tip with a table that the program made itself.
    Table {
        /// The joint that moves the part with the tip.
        joint: usize,
        /// The positions of all motors at each contact, in the order of the recording.
        contacts: Vec<Vec<f64>>,
        /// The usual error of a contact, in units of the model.
        error: f64,
    },
    Mark {
        joint: usize,
        /// The positions of all motors at each touch, in the order of the recording.
        touches: Vec<Vec<f64>>,
        error: f64,
    },
}

impl Fact {
    /// The form for the report.
    pub fn shape(&self) -> FactShape {
        match *self {
            Self::Length {
                joints,
                millimeters,
                error,
            } => FactShape::Length {
                joints,
                millimeters,
                error,
            },
            Self::Relation {
                joints,
                relation,
                tolerance,
            } => FactShape::Relation {
                joints,
                relation,
                tolerance,
            },
            Self::Table {
                joint,
                ref contacts,
                ..
            } => FactShape::Table {
                joint,
                contacts: contacts.len(),
            },
            Self::Mark {
                joint,
                ref touches,
                error,
            } => FactShape::Mark {
                joint,
                touches: touches.len(),
                error,
            },
        }
    }
}

/// All facts in the order in which they came.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct Facts {
    items: Vec<(u32, Fact)>,
    last: u32,
}

impl Facts {
    pub fn iter(&self) -> impl Iterator<Item = (u32, &Fact)> {
        self.items.iter().map(|(id, fact)| (*id, fact))
    }

    pub fn is_empty(&self) -> bool {
        self.items.is_empty()
    }

    /// Adds a fact and returns its number.
    pub fn add(&mut self, fact: Fact) -> u32 {
        self.last += 1;
        self.items.push((self.last, fact));
        self.last
    }

    /// Adds a length. It takes the place of an earlier length between the same joints.
    pub fn set_length(&mut self, joints: [usize; 2], millimeters: f64, error: f64) -> u32 {
        let [a, b] = joints;
        self.items.retain(|(_, fact)| {
            !matches!(fact, Fact::Length { joints, .. } if *joints == [a, b] || *joints == [b, a])
        });
        self.add(Fact::Length {
            joints,
            millimeters,
            error,
        })
    }

    /// Adds contacts with a table. They take the place of the earlier ones, because the table
    /// can have moved.
    pub fn set_table(&mut self, table: Fact) -> u32 {
        self.items
            .retain(|(_, fact)| !matches!(fact, Fact::Table { .. }));
        self.add(table)
    }

    /// Adds a touch to the mark `id`, or starts a new mark.
    pub fn touch(
        &mut self,
        id: Option<u32>,
        joint: usize,
        motors: Vec<f64>,
        error: f64,
    ) -> Result<u32, String> {
        let Some(id) = id else {
            let touches = vec![motors];
            return Ok(self.add(Fact::Mark {
                joint,
                touches,
                error,
            }));
        };
        let found = self.items.iter_mut().find(|(other, _)| *other == id);
        match found {
            Some((
                _,
                Fact::Mark {
                    joint: own,
                    touches,
                    ..
                },
            )) if *own == joint => {
                touches.push(motors);
                Ok(id)
            }
            Some((_, Fact::Mark { .. })) => Err("This mark belongs to another joint.".into()),
            _ => Err("There is no such mark.".into()),
        }
    }

    pub fn remove(&mut self, id: u32) -> Result<(), String> {
        let before = self.items.len();
        self.items.retain(|(other, _)| *other != id);
        match self.items.len() < before {
            true => Ok(()),
            false => Err("There is no such fact.".into()),
        }
    }

    /// Gives each fact new joint numbers. A fact with a joint that has none goes away,
    /// because its old number could name another joint. Returns how many went.
    pub fn renumber(&mut self, number: impl Fn(usize) -> Option<usize>) -> usize {
        let before = self.items.len();
        self.items.retain_mut(|(_, fact)| {
            let joints: &mut [usize] = match fact {
                Fact::Length { joints, .. } | Fact::Relation { joints, .. } => joints,
                Fact::Mark { joint, .. } | Fact::Table { joint, .. } => std::slice::from_mut(joint),
            };
            let new = joints
                .iter()
                .map(|&j| number(j))
                .collect::<Option<Vec<_>>>();
            if let Some(new) = &new {
                joints.copy_from_slice(new);
            }
            new.is_some()
        });
        before - self.items.len()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_new_length_of_the_same_joints_takes_the_place_of_the_old_one() {
        let mut facts = Facts::default();
        facts.set_length([0, 1], 100.0, 1.0);
        let second = facts.set_length([1, 0], 102.0, 1.0);
        assert_eq!(facts.iter().map(|(id, _)| id).collect::<Vec<_>>(), [second]);
    }

    #[test]
    fn a_new_table_takes_the_place_of_the_old_one_and_can_be_removed() {
        let table = |count| Fact::Table {
            joint: 2,
            contacts: vec![vec![0.0]; count],
            error: 0.1,
        };
        let mut facts = Facts::default();
        facts.set_table(table(7));
        let second = facts.set_table(table(9));
        let shape = facts.iter().next().unwrap().1.shape();
        assert_eq!(
            shape,
            FactShape::Table {
                joint: 2,
                contacts: 9
            }
        );
        facts.remove(second).unwrap();
        assert!(facts.is_empty());
    }

    #[test]
    fn several_touches_make_one_mark() {
        let mut facts = Facts::default();
        let mark = facts.touch(None, 2, vec![0.0], 1.0).unwrap();
        facts.touch(Some(mark), 2, vec![1.0], 1.0).unwrap();
        assert!(facts.touch(Some(mark), 1, vec![1.0], 1.0).is_err());
        assert!(facts.touch(Some(99), 2, vec![1.0], 1.0).is_err());
        assert!(matches!(
            facts.iter().next().unwrap().1.shape(),
            FactShape::Mark { touches: 2, .. }
        ));
        facts.remove(mark).unwrap();
        assert!(facts.is_empty() && facts.remove(mark).is_err());
    }

    #[test]
    fn a_fact_whose_joint_is_gone_goes_away() {
        let mut facts = Facts::default();
        let kept = facts.set_length([1, 2], 100.0, 1.0);
        facts.touch(None, 0, vec![0.0], 1.0).unwrap();
        assert_eq!(facts.renumber(|j| (j > 0).then(|| j + 1)), 1);
        let left: Vec<_> = facts.iter().collect();
        assert!(matches!(
            left[..],
            [(id, Fact::Length { joints: [2, 3], .. })] if id == kept
        ));
    }
}
