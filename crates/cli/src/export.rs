//! Saves the learned machine as a file for other robot software.

use crate::connection::Connection;
use anyhow::Context;
use mechanism::{Mechanism, to_urdf};
use std::{
    fs,
    path::{Path, PathBuf},
};

/// Writes the machine in this format, "urdf" or "mjcf". Returns the files that it wrote.
pub fn export(workbench: &Connection, file: &Path, format: &str) -> anyhow::Result<Vec<PathBuf>> {
    if format == "urdf" {
        let model = workbench.hello()?.model;
        return write_urdf(&model.context("Learn the machine first.")?, file);
    }
    fs::write(file, workbench.model(format)?)?;
    Ok(vec![file.into()])
}

/// Writes the robot file, and its mesh files into the same folder.
fn write_urdf(model: &Mechanism, file: &Path) -> anyhow::Result<Vec<PathBuf>> {
    let name = file.file_stem().context("name a file")?.to_string_lossy();
    let files = to_urdf(model, &name)?;
    fs::write(file, files.text)?;
    let mut written = vec![file.to_path_buf()];
    for mesh in files.meshes {
        let place = file.with_file_name(mesh.name);
        fs::write(&place, mesh.bytes)?;
        written.push(place);
    }
    Ok(written)
}

#[cfg(test)]
mod tests {
    use super::*;
    use mechanism::Body;

    #[test]
    fn the_mesh_files_lie_beside_the_robot_file() {
        let folder = tempfile::tempdir().unwrap();
        let file = folder.path().join("my arm.urdf");
        let mut arm = sim::so101().mechanism;
        assert_eq!(write_urdf(&arm, &file).unwrap().len(), 1);
        arm.links[2].body = Some(Body {
            corners: vec![
                [0.0; 3].into(),
                [0.1, 0.0, 0.0].into(),
                [0.0, 0.1, 0.0].into(),
            ],
            triangles: vec![[0, 1, 2], [0, 2, 1]],
            seen: vec![true; 2],
            capsules: vec![],
        });
        let mesh = folder.path().join("my_arm_link_2.stl");
        assert_eq!(
            write_urdf(&arm, &file).unwrap(),
            [file.clone(), mesh.clone()]
        );
        assert_eq!(fs::read(mesh).unwrap().len(), 184);
        assert!(
            fs::read_to_string(file)
                .unwrap()
                .contains("\"my_arm_link_2.stl\"")
        );
    }
}
