pub(super) const FIELD: u8 = 1;
pub(super) const RULE: Rule = Rule::Either;
const CHART: &str = "11050.csv";
const RPM: f64 = 120.0;
fn install() {
    tennis_route::tuning::install(tennis_route::tuning::Tuning {
        wait: 0.05146,
        near: 0.43681,
        far: 1.02537,
        pickup: 0.00298,
        bin: 0.01075,
        aim: 0.01052,
        horizon: 0.37048,
        fusion: 0.41255,
        retry: 0.06647,
        slip: 2.85879,
        stage: 0.235,
        heading: 0.31229,
        delay: 0.00212,
        short: 0.0236,
        map: 0.65,
    });
    tennis_route::tactics::install([0.22, 0.09, 0.21619, 0.02909, 0.02224, 0.53783, 0.0, 0.00569, 0.03273, 0.0, 1.0, 1.0, 0.01675, 0.0]);
    tennis_route::arcs::configure(7);
    tennis_route::coast::reset(3);
}
