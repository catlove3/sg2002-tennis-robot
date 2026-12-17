//! Opt-in policies for the encoder-backed fixed-course replay.
//!
//! These use only the map, pickup order, calibration and wheel snapshots.
//! They have no access to a judge's pose, object identities or collision flags.
use crate::{
    course::{Kind, Leg},
    geom::Point,
    Fault,
};

/// What to require *in addition* to four fresh, stable optical observations.
/// Neither wheel travel nor time on its own can authorize arm movement.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum Settling {
    Images,
    Observe { minimum_s: f64 },
    WheelSpeed { maximum_m_s: f64 },
}
impl Settling {
    pub(crate) fn ready(
        self,
        elapsed: f64,
        interval: f64,
        travel: [f64; 2],
    ) -> Result<bool, Fault> {
        if !(elapsed.is_finite() && interval.is_finite() && interval > 0. && elapsed >= interval) {
            return Err(Fault::BadFrame);
        }
        Ok(match self {
            Self::Images => true,
            Self::Observe { minimum_s } => elapsed + 1e-9 >= minimum_s,
            Self::WheelSpeed { maximum_m_s } => {
                if !travel.into_iter().all(f64::is_finite) {
                    return Err(Fault::BadFrame);
                }
                travel
                    .into_iter()
                    .all(|d| d.abs() / interval <= maximum_m_s)
            }
        })
    }
}
#[derive(Debug, Copy, Clone, PartialEq)]
pub enum Clearance {
    Direct,
    /// Bias only the initial aim and first moving segment, in metres.
    Inward {
        wall_margin: f64,
        inward: f64,
        corridor: f64,
        away: f64,
    },
}
impl Clearance {
    pub(crate) fn validate(self) -> Result<(), Fault> {
        if let Self::Inward {
            wall_margin,
            inward,
            corridor,
            away,
        } = self
        {
            if !(0.12..=0.32).contains(&wall_margin)
                || !(0.0..=0.15).contains(&inward)
                || !(0.0..=0.45).contains(&corridor)
                || !(0.0..=0.10).contains(&away)
            {
                return Err(Fault::Calibration);
            }
        }
        Ok(())
    }

    pub(crate) fn offset(self, from: Point, leg: Leg, rest: &[Leg]) -> Point {
        let Self::Inward {
            wall_margin,
            inward,
            corridor,
            away,
        } = self
        else {
            return Point::default();
        };
        if leg.kind != Kind::Bin || leg.via {
            return Point::default();
        }
        let p = leg.nominal.p;
        let direction = |v: f64| {
            if v < wall_margin {
                1.
            } else if v > 2.40 - wall_margin {
                -1.
            } else {
                0.
            }
        };
        let mut bias = Point::new(direction(p.x), direction(p.y)) * inward;
        let path = p - from;
        let length = path.norm();
        if length <= 0.25 {
            return bias;
        }
        let tangent = path * (1. / length);
        let normal = Point::new(-tangent.y, tangent.x);
        let mut closest = corridor;
        // Projection is onto the finite centre path. Waypoints and balls
        // already visited do not describe another ball on the floor.
        for other in rest.iter().filter(|r| r.kind == Kind::Ball && !r.via) {
            let v = other.target - from;
            let along = v.x * tangent.x + v.y * tangent.y;
            let side = v.x * normal.x + v.y * normal.y;
            if along > 0. && along < length && side.abs() < closest {
                closest = side.abs();
                bias = normal * (-side.signum() * away);
            }
        }
        bias
    }
}

/// A platform-specific offline hypothesis. No default is enabled.
#[derive(Debug, Copy, Clone, PartialEq)]
pub struct Counted {
    pub advance_m: f64,
    pub settling: Settling,
    pub clearance: Clearance,
}
impl Counted {
    pub(crate) fn validate(self) -> Result<(), Fault> {
        if !(0.025..=0.075).contains(&self.advance_m) {
            return Err(Fault::Calibration);
        }
        match self.settling {
            Settling::Observe { minimum_s } if !(0.10..=2.).contains(&minimum_s) => {
                return Err(Fault::Calibration)
            }
            Settling::WheelSpeed { maximum_m_s } if !(0.00005..=0.005).contains(&maximum_m_s) => {
                return Err(Fault::Calibration)
            }
            _ => {}
        }
        self.clearance.validate()
    }
}

/// Remaining wheel-axis distance when the final approach starts or changes
/// speed. This is an estimate; it can be negative if it is time to brake.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Arrival {
    pub remaining_m: f64,
    pub last: bool,
    pub kind: Kind,
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::course::{Course, Rule};

    fn standard() -> Counted {
        Counted {
            advance_m: 0.055,
            settling: Settling::Images,
            clearance: Clearance::Inward {
                wall_margin: 0.22,
                inward: 0.09,
                corridor: 0.31,
                away: 0.025,
            },
        }
    }
    #[test]
    fn shaft_confirmation_uses_both_sides_and_fresh_time() {
        let stop = Settling::WheelSpeed { maximum_m_s: 0.001 };
        assert!(stop.ready(0.6, 0.15, [0.00014, -0.00014]).unwrap());
        assert!(!stop.ready(0.6, 0.15, [0., -0.00016]).unwrap());
        assert!(!stop.ready(0.6, 0.15, [0.00016, 0.]).unwrap());
        assert_eq!(stop.ready(0.6, 0., [0.; 2]), Err(Fault::BadFrame));
        assert_eq!(stop.ready(0.6, 0.15, [0., f64::NAN]), Err(Fault::BadFrame));
        let t = Settling::Observe { minimum_s: 1.05 };
        assert!(!t.ready(0.9, 0.15, [0.; 2]).unwrap());
        assert!(t.ready(1.05 - 1e-12, 0.15, [0.; 2]).unwrap());
    }
    #[test]
    fn bounded_geometry_and_time() {
        assert!(standard().validate().is_ok());
        for advance_m in [0., 0.099, f64::NAN] {
            assert_eq!(
                Counted {
                    advance_m,
                    ..standard()
                }
                .validate(),
                Err(Fault::Calibration)
            );
        }
        for settling in [
            Settling::Observe { minimum_s: 2.1 },
            Settling::Observe {
                minimum_s: f64::NAN,
            },
            Settling::WheelSpeed { maximum_m_s: 0. },
            Settling::WheelSpeed { maximum_m_s: 0.020 },
        ] {
            assert_eq!(
                Counted {
                    settling,
                    ..standard()
                }
                .validate(),
                Err(Fault::Calibration)
            );
        }
        let c = Clearance::Inward {
            wall_margin: 0.22,
            inward: 0.09,
            corridor: f64::INFINITY,
            away: 0.025,
        };
        assert_eq!(c.validate(), Err(Fault::Calibration));
    }
    #[test]
    fn first_delivery_avoids_the_remaining_front_ball_on_both_sides() {
        let c = standard().clearance;
        for field in [1, 2] {
            for rule in [Rule::Left, Rule::Right] {
                let plan = Course::example(field, rule).unwrap();
                let legs = plan.legs();
                let prev = legs[0].nominal.p;
                let elbow = c.offset(prev, legs[1], &legs[2..]);
                assert!((elbow.norm() - 0.025).abs() < 1e-9);
                assert!(elbow.y > 0.);
                assert_eq!(c.offset(prev, legs[1], &[]), Point::new(0., -0.09));
            }
        }
    }
    #[test]
    fn waypoint_and_pickup_targets_never_shift() {
        for rule in [Rule::Left, Rule::Right, Rule::Either, Rule::Split] {
            for field in [1, 2] {
                let plan = Course::example(field, rule).unwrap();
                let mut prev = plan.start().p;
                for (idx, &leg) in plan.legs().iter().enumerate() {
                    let rest = &plan.legs()[idx + 1..];
                    assert_eq!(Clearance::Direct.offset(prev, leg, rest), Point::default());
                    let shift = standard().clearance.offset(prev, leg, rest);
                    if leg.via || leg.kind == Kind::Ball {
                        assert_eq!(shift, Point::default());
                    }
                    assert!(shift.norm() <= 0.09 + 1e-10);
                    prev = leg.nominal.p;
                }
            }
        }
    }
}
