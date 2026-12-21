// Per-worker immutable controller configuration. Only predeclared gains and
// timing choices are installed, never layout perturbations or scene IDs.
use std::cell::Cell;
#[derive(Clone, Copy)]
pub struct Tuning {
    pub wait: f64, pub near: f64, pub far: f64, pub pickup: f64, pub bin: f64,
    pub aim: f64, pub horizon: f64, pub fusion: f64, pub retry: f64,
    pub slip: f64, pub stage: f64, pub heading: f64, pub delay: f64,
    pub short: f64, pub map: f64,
}
impl Tuning {
    pub const DEFAULT: Self = Self {
        wait:0., near:0.410, far:1., pickup:-0.003, bin:0.008,
        aim:0.026, horizon:0.54, fusion:0.52, retry:0.076, slip:1.,
        stage:0.235, heading:0.27, delay:0., short:0., map:1.,
    };
}
thread_local! { static TUNE: Cell<Tuning> = const { Cell::new(Tuning::DEFAULT) }; }
pub fn policy()->Tuning { TUNE.get() }
pub fn install(v:Tuning) { TUNE.set(v); }
