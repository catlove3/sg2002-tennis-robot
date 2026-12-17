//! Host-replay core for the fixed tennis field. Contains no hardware backend.
#![forbid(unsafe_code)]
pub mod arm;
pub mod tuning;
pub mod coast;
pub mod arcs;
pub mod tactics;
pub mod calibration;
pub mod cap;
pub mod control;
pub mod counted;
pub mod course;
mod charts;
pub mod encoder;
pub mod filter;
pub mod geom;
pub mod motion;
pub mod profile;
pub mod red;
pub mod regulator;
pub mod speed_map;
pub mod sphere;
pub mod vision;
pub const GRIP: f64 = 0.210;
pub const DROP: f64 = 0.305;
/// Legacy simulation assumption. Use Calibration::measured for a known
/// effective turning track. A firmware default is not a measurement.
pub const TRACK: f64 = 0.192;
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Fault {
    Course,
    Calibration,
    InvalidMotion,
    InvalidState,
    BadFrame,
    Unconfirmed,
    Actuator,
    Grip,
    Release,
    Deadline,
    Stop,
    NoJawEvidence,
    NoRimEvidence,
}

mod terminal;
pub mod lens;
pub mod world;
pub mod field;
pub mod wheels;
pub mod driver;
pub mod preview;
mod planning;
pub mod single;
