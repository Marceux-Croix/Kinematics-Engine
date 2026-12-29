//! Runs the two model files. The first turns one picture into features. The second takes the
//! features of several pictures and finds the points of the first picture in all of them.

use crate::{
    TrackerFiles,
    quiet_threads::QuietThreads,
    shrink::{HEIGHT, WIDTH},
};
use ort::{
    environment::Environment,
    session::{Session, SessionInputValue},
    value::TensorRef,
};
use std::{borrow::Cow, path::Path, sync::Mutex};
use thiserror::Error;

#[derive(Debug, Error)]
pub enum ModelError {
    #[error("the library for the neural tracker cannot be loaded: {0}")]
    Library(String),
    #[error("the neural tracker failed: {0}")]
    Run(#[from] ort::Error),
}

/// Points for one run. More need more memory and are not faster.
const POINTS_AT_ONCE: usize = 64;

pub struct Model {
    features: Mutex<Session>,
    head: Mutex<Session>,
}

/// What the network keeps of one picture.
#[derive(Clone)]
pub(crate) struct Features(Vec<Map>);

#[derive(Clone)]
struct Map {
    name: String,
    /// Without the first size, which counts the pictures.
    shape: Vec<i64>,
    values: Vec<f32>,
}

/// A point in one picture: its place in the small picture, and how sure the network is that
/// it is seen there, from 0 to 1.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Found {
    pub place: [f32; 2],
    pub score: f32,
}

impl Model {
    pub fn load(files: &TrackerFiles) -> Result<Self, ModelError> {
        let runtime = runtime(&files.library)?;
        let open = |file| -> Result<_, ModelError> {
            let mut builder = Session::builder(&runtime)?
                .with_intra_threads(vision::workers())
                .map_err(ort::Error::from)?
                .with_thread_manager(QuietThreads)
                .map_err(ort::Error::from)?
                // Waiting threads would take the processors from the rest of the program.
                .with_intra_op_spinning(false)
                .map_err(ort::Error::from)?;
            Ok(Mutex::new(builder.commit_from_file(file)?))
        };
        Ok(Self {
            features: open(&files.features)?,
            head: open(&files.head)?,
        })
    }

    /// `small` holds the brightness of the small picture, from -1 to 1.
    pub(crate) fn features(&self, small: &[f32]) -> Result<Features, ModelError> {
        // The network was made for color. Gray is the same value three times.
        let picture = small.repeat(3);
        let shape = [1, 3, HEIGHT as i64, WIDTH as i64];
        let mut session = self.features.lock().expect("no panic while locked");
        let names: Vec<String> = session.outputs().iter().map(|o| o.name().into()).collect();
        let picture = TensorRef::from_array_view((shape, &picture[..]))?;
        let outputs = session.run(ort::inputs!["picture" => picture])?;
        let maps = names.into_iter().map(|name| -> Result<Map, ort::Error> {
            let (shape, values) = outputs[name.as_str()].try_extract_tensor::<f32>()?;
            Ok(Map {
                shape: shape[1..].to_vec(),
                values: values.to_vec(),
                name,
            })
        });
        Ok(Features(maps.collect::<Result<_, _>>()?))
    }

    /// Finds each point of the first picture in all pictures, one list for each point.
    pub(crate) fn find(
        &self,
        pictures: &[&Features],
        points: &[[f32; 2]],
    ) -> Result<Vec<Vec<Found>>, ModelError> {
        let maps: Vec<Map> = (0..pictures[0].0.len())
            .map(|index| stack(pictures, index))
            .collect();
        let mut session = self.head.lock().expect("no panic while locked");
        let mut found = Vec::with_capacity(points.len());
        for points in points.chunks(POINTS_AT_ONCE) {
            let shape = [points.len() as i64, 2];
            let points = TensorRef::from_array_view((shape, points.as_flattened()))?;
            let mut inputs: Vec<(Cow<str>, SessionInputValue)> =
                vec![("points".into(), points.into())];
            for map in &maps {
                let tensor = TensorRef::from_array_view((map.shape.clone(), &map.values[..]))?;
                inputs.push((map.name.as_str().into(), tensor.into()));
            }
            let outputs = session.run(inputs)?;
            let read = |name: &str| outputs[name].try_extract_tensor::<f32>();
            let ((_, tracks), (_, hidden), (_, far)) =
                (read("tracks")?, read("occlusion")?, read("expected_dist")?);
            let (places, _) = tracks.as_chunks::<2>();
            let seen = hidden.iter().zip(far).map(|(hidden, far)| {
                let no = |value: f32| 1.0 / (1.0 + value.exp());
                no(*hidden) * no(*far)
            });
            let all: Vec<Found> = places
                .iter()
                .zip(seen)
                .map(|(&place, score)| Found { place, score })
                .collect();
            found.extend(all.chunks(pictures.len()).map(<[Found]>::to_vec));
        }
        Ok(found)
    }
}

/// The library allows one environment in a program, so all models share it.
fn runtime(library: &Path) -> Result<Environment, ModelError> {
    static SHARED: Mutex<Option<Environment>> = Mutex::new(None);
    let mut shared = SHARED.lock().expect("no panic while locked");
    if let Some(environment) = &*shared {
        return Ok(environment.clone());
    }
    let made = ort::init_from(library)
        .map_err(|error| ModelError::Library(error.to_string()))?
        .with_telemetry(false)
        .build()?;
    Ok(shared.insert(made).clone())
}

/// One map of all pictures, one after the other.
fn stack(pictures: &[&Features], index: usize) -> Map {
    let first = &pictures[0].0[index];
    let values = pictures.iter().map(|picture| &picture.0[index].values[..]);
    let mut shape = vec![pictures.len() as i64];
    shape.extend(&first.shape);
    Map {
        name: first.name.clone(),
        shape,
        values: values.collect::<Vec<_>>().concat(),
    }
}
