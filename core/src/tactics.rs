// A policy is installed from a declared map and rule before the first step.
// All defaults reproduce V4. Tuning never reaches the physical referee.
use std::cell::Cell;

#[derive(Clone, Copy, Debug)]
pub struct Tactics {
    pub wall: f64,
    pub inward: f64,
    pub corridor: f64,
    pub away: f64,
    pub cross: f64,
    pub rim_fusion: f64,
    pub rim_offset: f64,
    pub light_bin: f64,
    pub next_wait: f64,
    pub ball_wait: f64,
    pub drive_noise: f64,
    pub turn_noise: f64,
    pub rim_wait: f64,
    pub bin_far: f64,
}

impl Tactics {
    pub const DEFAULT: Self = Self {
        wall:0.220,inward:0.090,corridor:0.310,away:0.025,cross:0.030,
        rim_fusion:0.65,rim_offset:0.,light_bin:0.,next_wait:0.,ball_wait:0.,
        drive_noise:1.,turn_noise:1.,rim_wait:0.,bin_far:0.,
    };
}
thread_local! {static CURRENT:Cell<Tactics> = const { Cell::new(Tactics::DEFAULT) };}
pub fn tactics() -> Tactics { CURRENT.get() }
pub fn install(v:[f64;14]) {
    const BOUNDS:[(f64,f64);14]=[
        (0.12,0.32),(0.,0.15),(0.,0.45),(0.,0.10),(-0.02,0.11),
        (0.,1.),(-0.04,0.13),(-0.015,0.015),(0.,0.18),(0.,0.16),
        (0.25,8.),(0.25,8.),(0.,0.16),(-0.16,0.18)
    ];
    for (x,(lo,hi)) in v.into_iter().zip(BOUNDS) {
        assert!(x.is_finite() && (lo..=hi).contains(&x));
    }
    CURRENT.set(Tactics{
        wall:v[0],inward:v[1],corridor:v[2],away:v[3],cross:v[4],
        rim_fusion:v[5],rim_offset:v[6],light_bin:v[7],next_wait:v[8],
        ball_wait:v[9],drive_noise:v[10],turn_noise:v[11],rim_wait:v[12],bin_far:v[13],
    });
}
#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn installation_is_local() {
        let mut t=[0.22,0.09,0.31,0.025,0.03,0.65,0.,0.,0.,0.,1.,1.,0.,0.];
        t[8]=0.11;
        install(t);
        assert_eq!(tactics().next_wait,0.11);
        assert_eq!(std::thread::spawn(||tactics().next_wait).join().unwrap(),0.);
    }
    #[test]
    #[should_panic]
    fn reject_negative_wait() {
        install([0.22,0.09,0.31,0.025,0.03,0.65,0.,0.,-0.04,0.,1.,1.,0.,0.]);
    }
}
