//! Decision layer for single-ball and two-bin courses. Distances use the axle centre.
//! Angle gains are dimensionless. Distances and times are SI, with integer
//! percentages and millimetres converted as in the replay sweep.
use crate::{
    calibration::Pulse,
    course::{Kind, Leg},
    driver::Estimate,
    geom::{angle, Point},
    world::Landmark,
};

#[derive(Default, Debug, Clone, Copy)]
pub struct Strategy {
    pub settle: f64,
    pub schedule: f64,
    pub arc: f64,
    pub recover: bool,
    pub align: bool,
    pub tracked: bool,
    pub load: i8,
    pub mpc: f64,
    pub pursuit: f64,
    pub inertia: bool,
    pub search: Option<f64>,
    pub retry_hold: Option<f64>,
    pub aim_realign: f64,
    pub skip_far: bool,
    pub survey: f64,
    pub scout: bool,
    pub verify_red: bool,
    pub detour: f64,
    pub tangent: bool,
    pub fan: f64,
    pub trigger: f64,
    pub tool: f64,
    pub side_margin: Option<f64>,
    pub no_cut: bool,
    pub space: bool,
    pub second_look: bool,
    pub all_edges: bool,
    pub turn_wait: Option<f64>,
    pub reverse_scan: bool,
    pub bracket: bool,
    pub probe: f64,
    pub coarse: bool,
    pub visibility: bool,
    pub scan_rest: Option<f64>,
    pub second_pass: bool,
    pub preopen: f64,
    pub extend: f64,
    pub skip: f64,
    pub via: Option<f64>,
    pub corner: f64,
    pub entry: f64,
    pub lookahead: f64,
    pub no_preopen: bool,
    pub serial: bool,
    pub blend: f64,
    pub risk: f64,
    pub confidence: f64,
    pub distance_learning: f64,
    pub angle_learning: f64,
    pub bin_angle: Option<f64>,
    pub roll: f64,
    pub delay_drop: f64,
    pub arm_sync: Option<f64>,
    pub bin_shift: Option<f64>,
    pub car_delay: f64,
    pub pickup_bias: f64,
    pub drop_bias: f64,
    pub shutter_shift: f64,
    pub turn_length: f64,
    pub arc_bin: Option<f64>,
    pub wait_bin: Option<f64>,
    pub arc_slow: Option<f64>,
    pub wait_slow: Option<f64>,
}
impl Strategy {
    pub fn for_leg(mut self, kind: Kind, slow: bool) -> Self {
        if kind == Kind::Bin {
            self.arc = self.arc_bin.unwrap_or(self.arc);
            self.shutter_shift = self.bin_shift.unwrap_or(self.shutter_shift);
            self.angle_learning = self.bin_angle.unwrap_or(self.angle_learning);
            self.settle = self.wait_bin.unwrap_or(self.settle);
        }
        if slow {
            self.arc *= self.arc_slow.unwrap_or(1.);
            self.settle *= self.wait_slow.unwrap_or(1.);
        }
        self
    }
}
// Only the replay binary with feature "sweep" reads a mode from CTRL.
// The default build selects once per route, including all wheel callbacks
// on the calling thread. Nested runs restore the previous strategy.
#[cfg(not(feature = "sweep"))]
thread_local! { static ACTIVE: std::cell::Cell<Option<Strategy>> = const {std::cell::Cell::new(None)}; }

#[cfg(not(feature = "sweep"))]
pub(crate) struct Scope(Option<Strategy>);
#[cfg(not(feature = "sweep"))]
impl Drop for Scope {
    fn drop(&mut self) {
        ACTIVE.set(self.0);
    }
}
#[cfg(feature = "sweep")]
pub(crate) struct Scope;

pub(crate) fn select(single: bool, unsurveyed: bool, dual: bool) -> Scope {
    #[cfg(feature = "sweep")]
    {
        let _ = (single, unsurveyed, dual);
        Scope
    }
    #[cfg(not(feature = "sweep"))]
    {
        Scope(ACTIVE.replace(Some(profile(single, unsurveyed, dual))))
    }
}

#[cfg(not(feature = "sweep"))]
fn profile(single: bool, unsurveyed: bool, dual: bool) -> Strategy {
    if !single {
        return Strategy {
            arc: 1.2,
            schedule: 1.,
            pursuit: 0.180,
            via: Some(0.),
            corner: 0.500,
            angle_learning: 16. * 0.01,
            bin_angle: Some(20. * 0.01),
            aim_realign: 80. * 0.01,
            settle: 85. * 0.01,
            wait_bin: Some(40. * 0.01),
            shutter_shift: -15. * 0.001,
            bin_shift: Some(8. * 0.001),
            pickup_bias: -0.001,
            drop_bias: -0.001,
            ..Strategy::default()
        };
    }
    let mut s = Strategy {
        arc: 1986. * 0.001,
        schedule: 103. * 0.01,
        pursuit: 146. * 0.001,
        roll: 196. * 0.001,
        arm_sync: Some(0.001),
        shutter_shift: -73. * 0.001,
        bin_shift: Some(2. * 0.001),
        pickup_bias: 0.001,
        car_delay: 151. * 0.01,
        turn_length: 554. * 0.001,
        ..Strategy::default()
    };
    if unsurveyed {
        s.survey = 105. * 0.01;
        s.bracket = true;
        s.scan_rest = Some(0.);
        s.second_pass = true;
        s.coarse = true;
        s.probe = 290. * 0.001;
        // A missing red channel must never masquerade as an empty lane.
        // Only request an early survey if the backend has both detectors.
        if dual {
            s.scout = true;
            s.tangent = true;
            s.second_look = true;
            s.no_cut = true;
        }
    }
    if !unsurveyed || dual {
        s.detour = 410. * 0.001;
        s.space = true;
        s.trigger = 295. * 0.001;
        s.tool = 45. * 0.001;
    }
    s
}

#[cfg(not(feature = "sweep"))]
pub fn strategy() -> Strategy {
    ACTIVE.get().unwrap_or_default()
}

#[cfg(all(test, not(feature = "sweep")))]
#[test]
fn profiles_restore_after_nested_attempts() {
    assert_eq!(strategy().arc, 0.);
    {
        let _one = select(true, true, true);
        assert!(strategy().survey > 0. && strategy().scout);
        {
            let _ten = select(false, false, false);
            assert_eq!(strategy().survey, 0.);
            assert!(strategy().angle_learning > 0.);
            assert_eq!(std::thread::spawn(|| strategy().arc).join().unwrap(), 0.);
        }
        assert!(strategy().survey > 0.);
        let _only_ball = select(true, true, false);
        assert!(!strategy().scout && strategy().detour == 0.);
    }
    assert_eq!(strategy().arc, 0.);
}
#[cfg(feature = "sweep")]
pub fn strategy() -> Strategy {
    static MODE: std::sync::OnceLock<Strategy> = std::sync::OnceLock::new();
    *MODE.get_or_init(|| {
        let mut s = Strategy::default();
        let name = std::env::var("CTRL").unwrap_or_else(|_| "off".into());
        for tag in name.split('-') {
            match tag {
                "off" => {}
                "light" => s.load = 1,
                "heavy" => s.load = 2,
                "recover" => s.recover = true,
                "align" => s.align = true,
                "inertia" => s.inertia = true,
                x if x.starts_with("blend") => s.blend = x[5..].parse::<f64>().unwrap() * 0.01,
                x if x.starts_with("risk") => s.risk = x[4..].parse::<f64>().unwrap() * 0.01,
                x if x.starts_with("conf") => s.confidence = x[4..].parse::<f64>().unwrap() * 0.01,
                x if x.starts_with("ilc") => {
                    s.distance_learning = x[3..].parse::<f64>().unwrap() * 0.01
                }
                x if x.starts_with("yaw") => {
                    s.bin_angle = Some(x[3..].parse::<f64>().unwrap() * 0.01)
                }
                x if x.starts_with("ang") => {
                    s.angle_learning = x[3..].parse::<f64>().unwrap() * 0.01
                }
                x if x.starts_with("sync") => {
                    s.arm_sync = Some(x[4..].parse::<f64>().unwrap() * 0.001)
                }
                x if x.starts_with("shbin") => {
                    s.bin_shift = Some((x[5..].parse::<f64>().unwrap() - 100.) * 0.001)
                }
                x if x.starts_with("pace") => s.car_delay = x[4..].parse::<f64>().unwrap() * 0.01,
                x if x.starts_with("roll") => s.roll = x[4..].parse::<f64>().unwrap() * 0.001,
                x if x.starts_with("ready") => {
                    s.delay_drop = x[5..].parse::<f64>().unwrap() * 0.001
                }
                x if x.starts_with("reach") => {
                    s.pickup_bias = (x[5..].parse::<f64>().unwrap() - 20.) * 0.001
                }
                x if x.starts_with("rim") => {
                    s.drop_bias = (x[3..].parse::<f64>().unwrap() - 20.) * 0.001
                }
                x if x.starts_with("shot") => {
                    s.shutter_shift = (x[4..].parse::<f64>().unwrap() - 100.) * 0.001
                }
                x if x.starts_with("scan") => {
                    s.search = Some(x[4..].parse::<f64>().unwrap() * 0.01)
                }
                x if x.starts_with("hold") => {
                    s.retry_hold = Some(x[4..].parse::<f64>().unwrap() * 0.01)
                }
                x if x.starts_with("aim") => s.aim_realign = x[3..].parse::<f64>().unwrap() * 0.01,
                x if x.starts_with("survey") => s.survey = x[6..].parse::<f64>().unwrap() * 0.01,
                "coarse" => s.coarse = true,
                "scout" => s.scout = true,
                "space" => s.space = true,
                "uncut" => s.no_cut = true,
                x if x.starts_with("tool") => s.tool = x[4..].parse::<f64>().unwrap() * 0.001,
                x if x.starts_with("margin") => {
                    s.side_margin = Some(x[6..].parse::<f64>().unwrap() * 0.001)
                }
                "again" => s.second_look = true,
                "edges" => s.all_edges = true,
                x if x.starts_with("infl") => s.trigger = x[4..].parse::<f64>().unwrap() * 0.001,
                x if x.starts_with("pivot") => {
                    s.turn_wait = Some(x[5..].parse::<f64>().unwrap() * 0.001)
                }
                "tangent" => s.tangent = true,
                x if x.starts_with("fan") => s.fan = x[3..].parse::<f64>().unwrap() * 0.01,
                "recheck" => s.verify_red = true,
                x if x.starts_with("twin") => {
                    x[4..].parse::<u32>().unwrap();
                }
                x if x.starts_with("bypass") => s.detour = x[6..].parse::<f64>().unwrap() * 0.001,
                "visible" => s.visibility = true,
                x if x.starts_with("probe") => s.probe = x[5..].parse::<f64>().unwrap() * 0.001,
                "bracket" => s.bracket = true,
                "twice" => s.second_pass = true,
                x if x.starts_with("rest") => {
                    s.scan_rest = Some(x[4..].parse::<f64>().unwrap() * 0.001)
                }
                "right" => s.reverse_scan = true,
                "far" => s.skip_far = true,
                "closed" => s.no_preopen = true,
                "serial" => s.serial = true,
                x if x.starts_with("pre") => s.preopen = x[3..].parse::<f64>().unwrap() * 0.001,
                x if x.starts_with("ext") => s.extend = x[3..].parse::<f64>().unwrap() * 0.001,
                x if x.starts_with("skip") => s.skip = x[4..].parse::<f64>().unwrap() * 0.001,
                x if x.starts_with("via") => s.via = Some(x[3..].parse::<f64>().unwrap() * 0.001),
                x if x.starts_with("cut") => s.corner = x[3..].parse::<f64>().unwrap() * 0.001,
                x if x.starts_with("entry") => s.entry = x[5..].parse::<f64>().unwrap() * 0.001,
                x if x.starts_with("lead") => s.lookahead = x[4..].parse::<f64>().unwrap() * 0.001,
                x if x.starts_with("mpc") => s.mpc = x[3..].parse::<f64>().unwrap() * 0.001,
                x if x.starts_with("pp") => s.pursuit = x[2..].parse::<f64>().unwrap() * 0.001,
                x if x.starts_with("dur") => s.turn_length = x[3..].parse::<f64>().unwrap() * 0.001,
                x if x.starts_with("loaded") => {
                    s.arc_bin = Some(x[6..].parse::<f64>().unwrap() * 0.001)
                }
                x if x.starts_with("dwell") => {
                    s.wait_bin = Some(x[5..].parse::<f64>().unwrap() * 0.01)
                }
                x if x.starts_with("drag") => {
                    s.arc_slow = Some(x[4..].parse::<f64>().unwrap() * 0.01)
                }
                x if x.starts_with("coast") => {
                    s.wait_slow = Some(x[5..].parse::<f64>().unwrap() * 0.01)
                }
                "track" => s.tracked = true,
                x if x.starts_with("arc") => s.arc = x[3..].parse::<f64>().unwrap() * 0.001,
                x if x.starts_with("wait") => s.settle = x[4..].parse::<f64>().unwrap() * 0.01,
                x if x.starts_with("view") => s.schedule = x[4..].parse::<f64>().unwrap() * 0.01,
                _ => panic!("unknown decision mode"),
            }
        }
        s
    })
}

#[derive(Clone, Copy, Debug)]
pub struct Look {
    pub range: f64,
    pub bearing: f64,
    pub uncertainty: f64,
    pub margin: f64,
    pub frame: f64,
    pub slow: bool,
    pub top: f64,
    pub track: f64,
}
impl Look {
    pub fn new(
        state: &Estimate,
        leg: Leg,
        stand: f64,
        offset: Point,
        top: f64,
        track: f64,
        slow: bool,
    ) -> Option<Self> {
        if leg.via {
            return None;
        }
        let lens = state.lens?;
        let lens = lens.sensor.lens;
        let (id, radius) = if leg.kind == Kind::Bin {
            (Landmark::Bin(leg.id), lens.bin_radius)
        } else {
            (Landmark::Ball(leg.id), lens.ball_diameter * 0.5)
        };
        let t = state.world.target(id)?;
        let fov = (lens.cx.min(640. - lens.cx) / lens.fx).atan();
        let uncertainty = t.relative_sigma_m;
        let edge = (radius + offset.norm() + 2. * uncertainty).atan2(stand);
        let margin = fov - edge;
        Some(Self {
            range: t.relative.range,
            bearing: t.relative.bearing,
            uncertainty,
            margin,
            frame: state.frame_time(),
            slow,
            top,
            track,
        })
    }
    pub fn brake(self) -> f64 {
        if self.slow {
            0.122
        } else {
            0.034
        }
    }
    pub fn first(self, first: f64, near: f64, strength: f64) -> f64 {
        let transit = self.top * self.frame;
        let space = (self.range - near).max(0.);
        let before = (space - transit).max(0.) * 0.50;
        let room = (before - self.uncertainty).max(0.);
        let move_to = (self.range - room).min(first);
        // Extra room can move the first exposure deeper into the approach.
        // A near target can already be closer than the original first mark.
        if strength > 1. {
            (self.range - strength * room).min(first)
        } else {
            first + (move_to - first) * strength
        }
    }
    // A small yaw error can be corrected by ordinary differential drive.
    // Bound yaw authority by the actual distance to the next exposure.
    pub fn rolling(self, yaw: f64, near: f64, factor: f64) -> bool {
        let run = (self.range - near - self.top * (self.frame + self.brake())).max(0.);
        let spin = run / self.track * (52. / (65. - 26.));
        yaw.abs() <= factor * self.margin.max(0.).min(spin)
    }
    pub fn turn(self, p: crate::geom::Pose, mark: Point, first: f64, gain: f64) -> Point {
        let q = p.predict(mark);
        let run = (q.range - first).max(0.);
        let authority = (run / (self.track + run)) * self.margin.max(0.);
        let delta = (authority * gain).min(q.bearing.abs());
        p.p + (mark - p.p).rotated(-q.bearing.signum() * delta)
    }
    pub fn settle(self, wait: f64, turn: Pulse, bias: f64, first: f64, s: Strategy) -> f64 {
        if turn.request == 0
            || s.settle == 0.
            || (s.load == 1 && self.slow)
            || (s.load == 2 && !self.slow)
        {
            return wait;
        }
        let coast = self.brake();
        let end_yaw = 2. * turn.settled_metres * (1. + bias) / self.track;
        let error = angle(self.bearing - end_yaw).abs();
        let transit = (self.range - first).max(0.) / self.top;
        let tail = 2. * turn.velocity.abs() * coast / self.track;
        // Exponential drift left when we expect the first exposure.
        let leftover = tail * (-transit / coast).exp();
        let margin = (self.margin - error).max(0.);
        let a = margin / (margin + leftover + f64::EPSILON);
        let scale = if s.settle > 1. {
            s.settle - 1.
        } else {
            s.settle * a
        };
        (wait * (1. - scale)).max(0.)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::geom::Pose;

    fn lens() -> Look {
        Look {
            range: 1.10,
            bearing: 0.12,
            uncertainty: 0.02,
            margin: 0.2,
            frame: 0.06,
            slow: false,
            top: 0.45,
            track: 0.192,
        }
    }

    #[test]
    fn clipping_and_short_approach_do_not_enable_rolling() {
        let mut q = lens();
        assert!(q.rolling(0.08, 0.42, 0.7));
        q.margin = -0.01;
        assert!(!q.rolling(0.08, 0.42, 0.7));
        q.margin = 0.2;
        q.range = 0.44;
        assert!(!q.rolling(0.08, 0.42, 0.7));
        let p = Pose::default();
        let t = Point::polar(q.range, 0.4);
        assert_eq!(q.turn(p, t, 0.45, 1.2), t);
    }

    #[test]
    fn longer_frame_or_larger_uncertainty_moves_the_first_view_outward() {
        let mut q = lens();
        let first = q.first(0.90, 0.42, 1.);
        q.frame *= 2.;
        let early = q.first(0.90, 0.42, 1.);
        assert!(early > first && early <= 0.90);
        q.uncertainty *= 2.;
        assert!(q.first(0.90, 0.42, 1.) > early);
        assert_eq!(q.first(0.90, 0.42, 0.), 0.90);
    }

    #[test]
    fn loaded_dwell_and_shutter_are_not_applied_to_the_pickup() {
        let q = Strategy {
            settle: 0.35,
            wait_bin: Some(0.88),
            shutter_shift: -0.015,
            bin_shift: Some(0.008),
            wait_slow: Some(0.5),
            ..Strategy::default()
        };
        assert_eq!(q.for_leg(Kind::Bin, true).settle, 0.44);
        assert_eq!(q.for_leg(Kind::Ball, false).settle, 0.35);
        assert_eq!(q.for_leg(Kind::Bin, false).shutter_shift, 0.008);
        assert_eq!(q.for_leg(Kind::Ball, false).shutter_shift, -0.015);
    }
}
