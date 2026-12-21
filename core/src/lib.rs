pub mod geom;
pub mod encoder;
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
