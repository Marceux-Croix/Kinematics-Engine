//! What is written comes back the same, also after damage at the end.

use device::{Frame, MotorId};
use session_log::*;
use std::{fs, io::Write, path::PathBuf, time::Duration};

struct Folder(PathBuf);

impl Folder {
    fn new(name: &str) -> Self {
        let path = std::env::temp_dir().join(format!("session-log-{name}-{}", std::process::id()));
        let _ = fs::remove_dir_all(&path);
        Self(path)
    }
}

impl Drop for Folder {
    fn drop(&mut self) {
        let _ = fs::remove_dir_all(&self.0);
    }
}

fn seconds(time: u64) -> Duration {
    Duration::from_secs(time)
}

fn goal(position: f64) -> Event {
    Event::Goal {
        motor: MotorId("1".into()),
        position,
    }
}

fn picture(shade: u8) -> Frame {
    Frame {
        width: 2,
        height: 1,
        time: seconds(2),
        rgb: vec![shade; 6],
    }
}

fn record(folder: &Folder) {
    let mut writer = SessionWriter::create(&folder.0, vec![], vec![]).unwrap();
    writer.add(seconds(1), goal(0.5)).unwrap();
    writer.add_picture(seconds(2), 0, &picture(7)).unwrap();
    writer.add_picture(seconds(2), 1, &picture(9)).unwrap();
    writer.add(seconds(3), goal(0.1)).unwrap();
    writer.flush().unwrap();
}

#[test]
fn a_session_replays_in_order_with_its_pictures() {
    let folder = Folder::new("replay");
    record(&folder);
    let session = SessionReader::open(&folder.0).unwrap();
    assert_eq!(session.entries().len(), 5);
    assert_eq!(session.entries()[1].event, goal(0.5));
    assert_eq!(session.picture(&session.entries()[2]).unwrap(), picture(7));
    assert_eq!(session.picture(&session.entries()[3]).unwrap(), picture(9));
    assert_eq!(session.until(seconds(2)).len(), 4);
}

#[test]
fn an_existing_session_is_never_written_over() {
    let folder = Folder::new("existing");
    record(&folder);
    assert!(SessionWriter::create(&folder.0, vec![], vec![]).is_err());
    assert_eq!(SessionReader::open(&folder.0).unwrap().entries().len(), 5);
}

#[test]
fn a_line_cut_off_by_a_power_loss_is_left_out() {
    let folder = Folder::new("cut");
    record(&folder);
    let path = folder.0.join("entries.jsonl");
    let mut file = fs::OpenOptions::new().append(true).open(path).unwrap();
    file.write_all(b"{\"time\":{\"secs\":4").unwrap();
    assert_eq!(SessionReader::open(&folder.0).unwrap().entries().len(), 5);
}

#[test]
fn damage_in_the_middle_is_reported() {
    let folder = Folder::new("damage");
    record(&folder);
    let path = folder.0.join("entries.jsonl");
    let text = fs::read_to_string(&path)
        .unwrap()
        .replacen("\"goal\"", "\"g", 1);
    fs::write(path, text).unwrap();
    let error = SessionReader::open(&folder.0).unwrap_err();
    assert!(matches!(error, LogError::Damaged { line: 2, .. }));
}

#[test]
fn a_missing_picture_is_reported() {
    let folder = Folder::new("missing");
    record(&folder);
    fs::write(folder.0.join("pictures.rgb"), [1, 2, 3]).unwrap();
    let session = SessionReader::open(&folder.0).unwrap();
    let error = session.picture(&session.entries()[2]).unwrap_err();
    assert!(matches!(error, LogError::MissingPicture));
}
