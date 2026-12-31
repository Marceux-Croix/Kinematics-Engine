//! Lists the webcams of Linux from the files under /sys, which opens no camera.

use crate::Listed;
use std::{fs, path::Path};

/// The capture devices under `class`, normally /sys/class/video4linux. The identifier is the
/// place of the hardware and the node, separated by a tab.
pub(super) fn list_in(class: &Path) -> Result<Vec<Listed>, String> {
    let entries = match fs::read_dir(class) {
        Ok(entries) => entries,
        Err(why) if why.kind() == std::io::ErrorKind::NotFound => return Ok(vec![]),
        Err(why) => return Err(why.to_string()),
    };
    let found = entries.filter_map(|entry| {
        let entry = entry.ok()?;
        let node = entry.file_name().into_string().ok()?;
        let read = |file: &str| fs::read_to_string(entry.path().join(file)).ok();
        // A webcam has more nodes, for extra data; the pictures come from the first.
        if read("index").is_some_and(|index| index.trim() != "0") {
            return None;
        }
        let name = read("name")?.trim().to_string();
        let place = fs::canonicalize(entry.path().join("device"));
        let place = place.map_or_else(|_| node.clone(), |path| path.display().to_string());
        Some(Listed {
            name,
            id: format!("{place}\t/dev/{node}"),
        })
    });
    Ok(found.collect())
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_the_picture_node_of_each_camera_is_listed() {
        let class = std::env::temp_dir().join(format!("webcam-sysfs-{}", std::process::id()));
        for (node, index, name) in [("video0", "0", "Cam\n"), ("video1", "1", "Cam\n")] {
            fs::create_dir_all(class.join(node)).unwrap();
            fs::write(class.join(node).join("index"), index).unwrap();
            fs::write(class.join(node).join("name"), name).unwrap();
        }
        let found = list_in(&class).unwrap();
        fs::remove_dir_all(&class).unwrap();
        let expected = Listed {
            name: "Cam".into(),
            id: "video0\t/dev/video0".into(),
        };
        assert_eq!(found, [expected]);
        assert_eq!(list_in(&class.join("absent")), Ok(vec![]));
    }
}
