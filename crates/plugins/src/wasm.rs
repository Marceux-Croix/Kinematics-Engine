//! Runs a WebAssembly component. It gets no imports, so it can only compute. A time
//! limit ends an endless loop, and a memory limit stops it from eating the machine.

use crate::{
    interface::{Answer, Call, Kind, explorer, exporter, tracker},
    runner::{Fault, Runner},
};
use std::{
    path::Path,
    sync::OnceLock,
    thread,
    time::{Duration, Instant},
};
use wasmtime::{
    Config, Engine, Store, StoreLimits, StoreLimitsBuilder, Trap,
    component::{Component, Linker},
};

const MOST_MEMORY: usize = 512 << 20;
/// The clock that ends slow calls ticks this often.
const TICK: Duration = Duration::from_millis(10);

pub struct WasmRunner {
    store: Store<StoreLimits>,
    instance: Instance,
    patience: Duration,
}

enum Instance {
    Exporter(exporter::ExporterPlugin),
    Explorer(explorer::ExplorerPlugin),
    Tracker(tracker::TrackerPlugin),
}

/// One engine for all plugins, with its clock.
fn engine() -> Result<&'static Engine, Fault> {
    static ENGINE: OnceLock<Result<Engine, String>> = OnceLock::new();
    let made = ENGINE.get_or_init(|| {
        let mut config = Config::new();
        config.wasm_component_model(true).epoch_interruption(true);
        let engine = Engine::new(&config).map_err(|error| error.to_string())?;
        let clock = engine.clone();
        thread::spawn(move || {
            // A busy computer wakes this thread late, so it makes up for lost ticks.
            let start = Instant::now();
            let mut ticked = 0;
            loop {
                thread::sleep(TICK);
                while ticked < start.elapsed().as_millis() / TICK.as_millis() {
                    clock.increment_epoch();
                    ticked += 1;
                }
            }
        });
        Ok(engine)
    });
    made.as_ref().map_err(|error| Fault::Load(error.clone()))
}

impl WasmRunner {
    pub fn load(file: &Path, kind: Kind, patience: Duration) -> Result<Self, Fault> {
        let engine = engine()?;
        let load = |error: wasmtime::Error| Fault::Load(format!("{error:#}"));
        let component = Component::from_file(engine, file).map_err(load)?;
        let limits = StoreLimitsBuilder::new().memory_size(MOST_MEMORY).build();
        let mut store = Store::new(engine, limits);
        store.limiter(|limits| limits);
        store.set_epoch_deadline(ticks(patience));
        // An empty linker: a component that asks for any access does not load.
        let linker = Linker::new(engine);
        let instance = match kind {
            Kind::Exporter => {
                exporter::ExporterPlugin::instantiate(&mut store, &component, &linker)
                    .map(Instance::Exporter)
            }
            Kind::Explorer => {
                explorer::ExplorerPlugin::instantiate(&mut store, &component, &linker)
                    .map(Instance::Explorer)
            }
            Kind::Tracker => tracker::TrackerPlugin::instantiate(&mut store, &component, &linker)
                .map(Instance::Tracker),
        };
        Ok(Self {
            instance: instance.map_err(load)?,
            store,
            patience,
        })
    }
}

fn ticks(time: Duration) -> u64 {
    time.as_millis().div_ceil(TICK.as_millis()) as u64
}

impl Runner for WasmRunner {
    fn call(&mut self, call: &Call) -> Result<Answer, Fault> {
        self.store.set_epoch_deadline(ticks(self.patience));
        let store = &mut self.store;
        let answer = match (&self.instance, call) {
            (Instance::Exporter(plugin), Call::Save { model, settings }) => plugin
                .kinematics_plugin_exporter()
                .call_save(store, model, settings)
                .map(Answer::Saved),
            (
                Instance::Explorer(plugin),
                Call::NextPose {
                    poses,
                    reach,
                    settings,
                },
            ) => plugin
                .kinematics_plugin_explorer()
                .call_next(store, poses, *reach, settings)
                .map(Answer::Pose),
            (
                Instance::Tracker(plugin),
                Call::Start {
                    first,
                    moving,
                    settings,
                },
            ) => plugin
                .kinematics_plugin_tracker()
                .call_start(store, first, moving, settings)
                .map(Answer::Points),
            (Instance::Tracker(plugin), Call::Next { now }) => plugin
                .kinematics_plugin_tracker()
                .call_next(store, now)
                .map(Answer::Seen),
            (Instance::Tracker(plugin), Call::Restart) => plugin
                .kinematics_plugin_tracker()
                .call_restart(store)
                .map(|()| Answer::Done),
            _ => return Err(Fault::Nonsense("it is of another type".into())),
        };
        answer.map_err(|error| match error.downcast_ref::<Trap>() {
            Some(Trap::Interrupt) => Fault::Slow,
            Some(trap) => Fault::Crash(trap.to_string()),
            None => Fault::Crash(format!("{error:#}")),
        })
    }
}
