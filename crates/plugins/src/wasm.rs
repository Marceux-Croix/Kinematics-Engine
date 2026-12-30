//! Runs a WebAssembly component (a plugin in a portable format). It gets no imports, so it can only
//! compute. A time limit ends an endless loop, and a memory limit stops it from eating the machine.

use crate::{
    interface::{Answer, Call, Kind, driver, explorer, exporter, tracker},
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

/// Most memory that one plugin may use, in bytes (512 MiB).
const MOST_MEMORY: usize = 512 << 20;
/// The clock that ends slow calls ticks this often.
const TICK: Duration = Duration::from_millis(10);

/// A loaded WebAssembly plugin.
pub struct WasmRunner {
    store: Store<StoreLimits>,
    instance: Instance,
    patience: Duration,
}

/// The component, by plugin type.
enum Instance {
    Exporter(exporter::ExporterPlugin),
    Explorer(explorer::ExplorerPlugin),
    Tracker(tracker::TrackerPlugin),
    Driver(driver::DriverPlugin),
}

/// Returns the one engine for all plugins. The first call also starts the thread that counts ticks.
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
    /// Loads the component in `file` as a plugin of this `kind`, with `patience` as the time limit
    /// of one call. Fails with `Fault::Load`, also when it asks for any access.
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
            Kind::Driver => driver::DriverPlugin::instantiate(&mut store, &component, &linker)
                .map(Instance::Driver),
        };
        Ok(Self {
            instance: instance.map_err(load)?,
            store,
            patience,
        })
    }
}

/// Carries out a driver call. `None` when the call is not one for a driver.
fn drive(
    plugin: &driver::DriverPlugin,
    store: &mut Store<StoreLimits>,
    call: &Call,
) -> Option<wasmtime::Result<Answer>> {
    let driver = plugin.kinematics_plugin_driver();
    let done = |result: Result<(), String>| result.map_or_else(Answer::Failed, |()| Answer::Done);
    Some(match call {
        Call::Scan => driver.call_scan(store).map(Answer::Inventory),
        Call::ReadMotor { motor } => driver
            .call_read_motor(store, motor)
            .map(|result| result.map_or_else(Answer::Failed, Answer::Motor)),
        Call::SetGoal { motor, position } => {
            driver.call_set_goal(store, motor, *position).map(done)
        }
        Call::SetCaps {
            motor,
            speed,
            torque,
        } => driver
            .call_set_caps(store, motor, *speed, *torque)
            .map(done),
        Call::SetTorque { motor, on } => driver.call_set_torque(store, motor, *on).map(done),
        Call::SetOutput { output, value } => {
            driver.call_set_output(store, output, *value).map(done)
        }
        Call::ReadInput { input } => driver
            .call_read_input(store, input)
            .map(|result| result.map_or_else(Answer::Failed, Answer::Input)),
        _ => return None,
    })
}

/// Converts a time limit to clock ticks, rounded up.
fn ticks(time: Duration) -> u64 {
    time.as_millis().div_ceil(TICK.as_millis()) as u64
}

impl Runner for WasmRunner {
    fn drive(&mut self, patience: Duration) {
        self.patience = patience;
    }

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
            (Instance::Driver(plugin), call) => drive(plugin, store, call)
                .ok_or_else(|| Fault::Nonsense("it is of another type".into()))?,
            _ => return Err(Fault::Nonsense("it is of another type".into())),
        };
        answer.map_err(|error| match error.downcast_ref::<Trap>() {
            Some(Trap::Interrupt) => Fault::Slow,
            Some(trap) => Fault::Crash(trap.to_string()),
            None => Fault::Crash(format!("{error:#}")),
        })
    }
}
