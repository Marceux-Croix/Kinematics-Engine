//! The sequence that the user works on, its files and its recordings.

use sequence::{Action, FormatError, Recording, Sequence, Step, from_json, to_json};
use std::{
    fs,
    path::PathBuf,
    time::{Duration, Instant},
};

/// The open sequence, the folder of saved ones, and a recording of hand guiding.
pub struct Desk {
    folder: PathBuf,
    /// The sequence that the user works on.
    pub sequence: Sequence,
    /// The step that was found not possible, with the reason.
    pub problem: Option<(usize, String)>,
    recording: Option<(Recording, Instant)>,
}

/// Most characters in the name of a sequence.
const LONGEST_NAME: usize = 60;

/// Whether a step holds places of one tip or of several. Such places are right only for the
/// model with which they were made.
fn holds_places(action: &Action) -> bool {
    matches!(action, Action::Tip { .. } | Action::Tips { .. })
}

impl Desk {
    /// A desk with an empty sequence. `folder` holds the saved ones.
    pub fn new(folder: PathBuf) -> Self {
        Self {
            folder,
            sequence: Sequence {
                name: "New sequence".into(),
                model: String::new(),
                steps: vec![],
            },
            problem: None,
            recording: None,
        }
    }

    /// `model` is the fingerprint of the present model. Steps that hold places
    /// belong to one model, so the first one decides.
    pub fn add(&mut self, name: Option<String>, action: Action, model: &str) -> Result<(), String> {
        if !self
            .sequence
            .steps
            .iter()
            .any(|step| holds_places(&step.action))
        {
            self.sequence.model = model.into();
        } else if self.sequence.model != model && holds_places(&action) {
            return Err("The other places come from an earlier model of the machine.".into());
        }
        let number = self.sequence.steps.len() + 1;
        self.sequence.steps.push(Step {
            name: name.unwrap_or_else(|| format!("Step {number}")),
            action,
        });
        self.problem = None;
        Ok(())
    }

    /// Takes a new sequence in place of the open one.
    pub fn replace(&mut self, sequence: Sequence) {
        self.sequence = sequence;
        self.problem = None;
    }

    /// Names of the saved sequences, in alphabetical order.
    pub fn saved(&self) -> Vec<String> {
        let files = fs::read_dir(&self.folder).into_iter().flatten().flatten();
        let mut names: Vec<String> = files
            .map(|file| file.path())
            .filter(|path| path.extension().is_some_and(|kind| kind == "json"))
            .filter_map(|path| Some(path.file_stem()?.to_str()?.to_string()))
            .collect();
        names.sort();
        names
    }

    /// Writes the open sequence to the folder under its name.
    pub fn save(&self) -> Result<(), String> {
        let path = self.path(&self.sequence.name)?;
        let write = || -> Result<(), FormatErrorOrFile> {
            fs::create_dir_all(&self.folder)?;
            // A crash while writing must not destroy the earlier file.
            let draft = path.with_extension("draft");
            fs::write(&draft, to_json(&self.sequence)?)?;
            Ok(fs::rename(draft, &path)?)
        };
        write().map_err(|error| format!("The sequence was not saved: {error}."))
    }

    /// Reads a saved sequence.
    pub fn open(&mut self, name: &str) -> Result<(), String> {
        let read = |path| -> Result<Sequence, FormatErrorOrFile> {
            Ok(from_json(&fs::read_to_string(path)?)?)
        };
        let sequence = read(self.path(name)?);
        let sequence =
            sequence.map_err(|error| format!("The sequence was not opened: {error}."))?;
        self.replace(sequence);
        Ok(())
    }

    /// A name becomes a file name, so it may not lead to another folder.
    fn path(&self, name: &str) -> Result<PathBuf, String> {
        let allowed = |c: char| c.is_alphanumeric() || " -_".contains(c);
        let fits = (1..=LONGEST_NAME).contains(&name.chars().count());
        if !fits || !name.chars().all(allowed) || name.trim() != name {
            return Err("Use letters, numbers, spaces and dashes for the name.".into());
        }
        Ok(self.folder.join(format!("{name}.json")))
    }

    /// Starts to record hand guiding. `motors` are the ids of the motors.
    pub fn start_recording(&mut self, motors: Vec<String>) {
        self.recording = Some((Recording::new(motors), Instant::now()));
    }

    /// Whether hand guiding is being recorded.
    pub fn is_recording(&self) -> bool {
        self.recording.is_some()
    }

    /// Adds the present motor positions to the recording, if there is one.
    pub fn record(&mut self, positions: &[f64]) {
        if let Some((recording, started)) = &mut self.recording {
            let time: Duration = started.elapsed();
            recording.add(time, positions);
        }
    }

    /// Turns the recording into a step of the sequence. Fails when nothing moved.
    pub fn end_recording(&mut self, model: &str) -> Result<(), String> {
        let (recording, _) = self.recording.take().ok_or("Nothing was recorded.")?;
        let step = recording.into_step("Shown by hand");
        let step = step.ok_or("The machine was not moved, so there is nothing to keep.")?;
        self.add(Some(step.name), step.action, model)
    }

    /// Throws the recording away.
    pub fn drop_recording(&mut self) {
        self.recording = None;
    }
}

/// What can go wrong when a sequence file is read or written.
#[derive(Debug, thiserror::Error)]
enum FormatErrorOrFile {
    #[error(transparent)]
    Format(#[from] FormatError),
    #[error(transparent)]
    File(#[from] std::io::Error),
}

#[cfg(test)]
mod tests {
    use super::*;

    fn desk(name: &str) -> Desk {
        let folder = std::env::temp_dir().join(format!("desk-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&folder);
        Desk::new(folder)
    }

    #[test]
    fn a_saved_sequence_opens_again() {
        let mut desk = desk("save");
        desk.add(None, Action::Wait { seconds: 1.0 }, "m").unwrap();
        desk.sequence.name = "Pick up".into();
        desk.save().unwrap();
        let before = desk.sequence.clone();
        assert_eq!(desk.saved(), ["Pick up"]);
        desk.sequence.steps.clear();
        desk.open("Pick up").unwrap();
        assert_eq!(desk.sequence, before);
        let _ = fs::remove_dir_all(&desk.folder);
    }

    #[test]
    fn a_name_cannot_leave_the_folder() {
        let mut desk = desk("name");
        for name in ["../secret", "a/b", "", ".", "C:\\x", " a", &"x".repeat(61)] {
            assert!(desk.open(name).is_err());
            desk.sequence.name = name.into();
            assert!(desk.save().is_err(), "{name:?} was accepted");
        }
        assert!(!desk.folder.exists());
    }

    #[test]
    fn places_of_two_models_do_not_mix() {
        let mut desk = desk("mix");
        let place = Action::Tip { place: [0.0; 3] };
        desk.add(None, place.clone(), "one").unwrap();
        assert!(desk.add(None, place, "two").is_err());
        desk.add(None, Action::Wait { seconds: 1.0 }, "two")
            .unwrap();
        assert_eq!(desk.sequence.model, "one");
    }

    #[test]
    fn places_of_several_tips_belong_to_one_model_too() {
        let mut desk = desk("tips");
        let targets = vec![sequence::TipTarget {
            tip: 1,
            place: [0.0; 3],
        }];
        desk.add(None, Action::Tips { targets }, "one").unwrap();
        let place = Action::Tip { place: [0.0; 3] };
        assert!(desk.add(None, place, "two").is_err());
        assert_eq!(desk.sequence.model, "one");
    }
}
