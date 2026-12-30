//! The one set of commands and reports that the window, the command line and
//! other programs share.

mod command;
mod helps;
mod plugin;
mod report;

pub use command::{Answer, Command};
pub use helps::{Advice, FactReport, FactShape, FactStatus, Helps, Relation, Step};
pub use plugin::{ControlInfo, ControlShape, PluginInfo, PluginKind};
pub use report::{
    ArmState, Draft, DraftLine, DraftPose, Hello, Job, Measurable, OutputValue, Preview, Running,
    TipMark, ToWindow,
};
