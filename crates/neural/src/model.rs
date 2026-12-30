//! Runs the two model files. The first turns one picture into features. The second takes the
//! features of several pictures and finds the points of the first picture in all of them.

use crate::{
    TrackerFiles,
    engine::{Array, Engine, Input, Network},
    memory::use_few_pools,
    pool::spread,
    shrink::{HEIGHT, WIDTH, shrink},
};
use std::{path::Path, sync::Mutex};
use thiserror::Error;
use vision::Gray;

/// Why the neural tracker does not work.
#[derive(Debug, Error)]
pub enum ModelError {
    #[error("the library for the neural tracker cannot be loaded: {0}")]
    Library(String),
    #[error("the neural tracker failed: {0}")]
    Run(#[from] ort::Error),
    #[error("the neural tracker failed: {0}")]
    BuiltIn(String),
}

/// Points for one run. More need more memory and are not faster.
const POINTS_AT_ONCE: usize = 64;
/// Most runs of the second model at the same time. Each needs more than 1 GB.
const HEADS_AT_ONCE: usize = 2;

/// The two model files, loaded once for each worker. All trackers share one.
pub struct Model {
    /// Copies of the first model, each on one processor.
    features: Vec<Mutex<Box<dyn Network>>>,
    /// Copies of the second model, each on one processor.
    head: Vec<Mutex<Box<dyn Network>>>,
}

/// What the network keeps of one picture: the arrays that the first model file gives and the
/// second takes. Their first size counts the pictures.
#[derive(Clone)]
pub(crate) struct Features(Vec<Array>);

/// A point in one picture: its place in the small picture, and how sure the network is that
/// it is seen there, from 0 to 1.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Found {
    pub place: [f32; 2],
    pub score: f32,
}

impl Model {
    /// Loads the two model files. The runtime library runs them, or the engine that is built in
    /// when the library is missing or does not start, for example because Windows has no
    /// Visual C++ library.
    pub fn load(files: &TrackerFiles) -> Result<Self, ModelError> {
        let library = files.library.as_deref().map(Engine::OnnxRuntime);
        match library.map(|engine| Self::load_with(engine, files)) {
            Some(Ok(model)) => Ok(model),
            _ => Self::load_with(Engine::Rten, files),
        }
    }

    pub(crate) fn load_with(engine: Engine, files: &TrackerFiles) -> Result<Self, ModelError> {
        use_few_pools();
        let copies = |file: &Path, most| {
            (0..vision::workers().min(most))
                .map(|_| engine.open(file).map(Mutex::new))
                .collect::<Result<_, _>>()
        };
        Ok(Self {
            features: copies(&files.features, usize::MAX)?,
            head: copies(&files.head, HEADS_AT_ONCE)?,
        })
    }

    /// Makes each picture small and turns it into features, several pictures at once.
    pub(crate) fn features(&self, pictures: &[Gray]) -> Result<Vec<Features>, ModelError> {
        spread(&self.features, pictures, |network, picture| {
            run_features(network.as_mut(), &shrink(picture))
        })
        .into_iter()
        .collect()
    }

    /// Finds each point of the first picture in all pictures, one list for each point.
    pub(crate) fn find(
        &self,
        pictures: &[&Features],
        points: &[[f32; 2]],
    ) -> Result<Vec<Vec<Found>>, ModelError> {
        let maps: Vec<Array> = (0..pictures[0].0.len())
            .map(|index| stack(pictures, index))
            .collect();
        let chunks: Vec<&[[f32; 2]]> = points.chunks(POINTS_AT_ONCE).collect();
        let found = spread(&self.head, &chunks, |network, points| {
            run_head(network.as_mut(), &maps, pictures.len(), points)
        });
        let found: Result<Vec<_>, _> = found.into_iter().collect();
        Ok(found?.concat())
    }
}

/// Runs the first model on one small picture, with brightness from -1 to 1.
fn run_features(network: &mut dyn Network, small: &[f32]) -> Result<Features, ModelError> {
    // The network was made for color. Gray is the same value three times.
    let picture = Input {
        name: "picture",
        shape: &[1, 3, HEIGHT, WIDTH],
        values: &small.repeat(3),
    };
    network.run(&[picture], &[]).map(Features)
}

/// Runs the second model for a few points over the maps of `pictures` pictures. One list
/// for each point.
fn run_head(
    network: &mut dyn Network,
    maps: &[Array],
    pictures: usize,
    points: &[[f32; 2]],
) -> Result<Vec<Vec<Found>>, ModelError> {
    let shape = [points.len(), 2];
    let mut inputs = vec![Input {
        name: "points",
        shape: &shape,
        values: points.as_flattened(),
    }];
    inputs.extend(maps.iter().map(|map| Input {
        name: &map.name,
        shape: &map.shape,
        values: &map.values,
    }));
    let outputs = network.run(&inputs, &["tracks", "occlusion", "expected_dist"])?;
    let [tracks, hidden, far] = [0, 1, 2].map(|index| &outputs[index].values);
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
    Ok(all.chunks(pictures).map(<[Found]>::to_vec).collect())
}

/// One array of all pictures, one after the other.
fn stack(pictures: &[&Features], index: usize) -> Array {
    let first = &pictures[0].0[index];
    let values = pictures.iter().map(|picture| &picture.0[index].values[..]);
    let mut shape = first.shape.clone();
    shape[0] = pictures.len();
    Array {
        name: first.name.clone(),
        shape,
        values: values.collect::<Vec<_>>().concat(),
    }
}
