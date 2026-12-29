//! A driver plugin for a motor family that the program itself does not know. The
//! motors are simulated, so this program is also the machine.

mod driver;

use driver::CountDriver;
use plugins::serve_driver;
use sim::{Clock, CountServoBus, SimChannels, SimWorld, VIEW_VARIABLE, design_by_name};
use std::{env, error::Error, io};

fn main() -> Result<(), Box<dyn Error>> {
    let shape = env::args().nth(1).ok_or("name the arm, for example cr10")?;
    let world = SimWorld::new(design_by_name(&shape)?, Clock::real());
    // Simulated cameras in another process look at this arm.
    if let Ok(viewer) = env::var(VIEW_VARIABLE) {
        world.show_to(viewer.parse()?)?;
    }
    let channels = SimChannels::new(world.clock().clone());
    let mut driver = CountDriver::new(CountServoBus::new(world), channels);
    serve_driver(&mut driver, io::stdin().lock(), io::stdout().lock())?;
    Ok(())
}
