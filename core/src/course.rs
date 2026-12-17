//! Read a nominal map and a precomputed route. Distances are in metres.
//! CSV commands are never trusted without checking the map and obstacle layout.
use crate::{
    geom::{angle, Point, Pose},
    Fault, DROP, GRIP,
};
use std::f64::consts::PI;

#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Rule {
    Either,
    Split,
    Left,
    Right,
}
#[derive(Debug, Copy, Clone, PartialEq, Eq)]
pub enum Kind {
    Ball,
    Bin,
}
#[derive(Debug, Copy, Clone)]
pub struct Leg {
    pub seq: usize,
    pub kind: Kind,
    pub id: usize,
    pub via: bool,
    pub target: Point,
    pub nominal: Pose,
    pub action: f64,
}
impl Leg {
    pub fn stage(self) -> usize {
        2 * (self.seq - 1) + usize::from(self.kind == Kind::Bin)
    }
    pub fn stand(self) -> f64 {
        if self.via {
            0.
        } else if self.kind == Kind::Bin {
            DROP
        } else {
            GRIP
        }
    }
}
#[derive(Debug, Clone)]
pub struct Course {
    pub(crate) start: Pose,
    pub(crate) red_known: bool,
    pub(crate) balls: [Point; 10],
    pub(crate) bins: [Point; 2],
    pub(crate) legs: Vec<Leg>,
}
const HEADER: &str = "seq,phase,object,via,x,y,yaw,distance_m,turn_rad,motion_s,action_s,until_s";
fn parse_num(s: &str) -> Result<f64, Fault> {
    s.parse::<f64>()
        .ok()
        .filter(|x| x.is_finite())
        .ok_or(Fault::Course)
}
impl Course {
    /// Load one of the pinned layouts. Field 1 and field 2 are separate arenas.
    pub fn example(field: u8, rule: Rule) -> Result<Self, Fault> {
        use Rule::*;
        macro_rules! pair {
            ($map:literal,$path:literal) => {
                Self::parse(
                    include_str!(concat!("../data/field", $map, ".map")),
                    include_str!(concat!("../data/", $path, ".csv")),
                    rule,
                )
            };
        }
        match (field, rule) {
            (1, Either) => pair!("1", "50"),
            (1, Split) => pair!("1", "109"),
            (1, Left) => pair!("1", "133"),
            (1, Right) => pair!("1", "142"),
            (2, Either) => pair!("2", "186"),
            (2, Split) => pair!("2", "239"),
            (2, Left) => pair!("2", "244"),
            (2, Right) => pair!("2", "251"),
            _ => Err(Fault::Course),
        }
    }
    /// Conservative route from the camera and dropout reranking. On field 2
    /// the balanced route also satisfies Either. Keep example() unchanged so
    /// that the original faster six-to-four run is reproducible.
    pub fn preferred(field: u8, rule: Rule) -> Result<Self, Fault> {
        match (field, rule) {
            (2, Rule::Either) => Self::parse(
                include_str!("../data/field2.map"),
                include_str!("../data/239.csv"),
                Rule::Either,
            ),
            _ => Self::example(field, rule),
        }
    }
    /// Timed replay selection from the separate two-field validation.
    /// The balanced field-2 chart can be used for either double-bin rule.
    /// Both single-bin rules and the first layout retain their original chart.
    pub fn adaptive(field: u8, rule: Rule) -> Result<Self, Fault> {
        match (field, rule) {
            (2, Rule::Either | Rule::Split) => Self::parse(
                include_str!("../data/field2.map"),
                include_str!("../data/228.csv"),
                rule,
            ),
            _ => Self::example(field, rule),
        }
    }
    pub fn start(&self) -> Pose {
        self.start
    }
    pub fn legs(&self) -> &[Leg] {
        &self.legs
    }
    pub fn bins(&self) -> &[Point; 2] {
        &self.bins
    }
    pub fn balls(&self) -> &[Point; 10] {
        &self.balls
    }
    /// These slices omit inactive storage and unsurveyed landmarks.
    pub fn active_balls(&self) -> &[Point] {
        &self.balls[..if self.single() { 1 } else { 10 }]
    }
    pub fn surveyed_bins(&self) -> &[Point] {
        &self.bins[..if self.single() {
            usize::from(self.red_known)
        } else {
            2
        }]
    }
    /// Extra movements for the guarded replay assume a high-y start and
    /// both bins on that side. The outer radius bounds the simulated rounded
    /// 220 x 210 mm body through a rotation. This nominal check cannot certify
    /// a real manoeuvre under drift or replace swept-body simulation.
    pub(crate) fn check_launch(&self) -> Result<(), Fault> {
        self.check_path(0.030)
    }
    pub(crate) fn check_path(&self, forward_m: f64) -> Result<(), Fault> {
        let start = self.start.p;
        let end = start + Point::polar(forward_m, self.start.yaw);
        let radius = 0.146;
        if self.single() {
            return if (self.red_known && self.bins[0].to_segment(start, end) <= radius + 0.110)
                || self.balls[0].to_segment(start, end) <= radius + 0.0335
            {
                Err(Fault::Course)
            } else {
                Ok(())
            };
        }
        if self.legs.first().is_none_or(|leg| leg.via)
            || start.y <= 1.2
            || end.y >= start.y
            || !start.inside(radius)
            || !end.inside(radius)
            || self
                .bins
                .iter()
                .any(|p| p.y <= 1.2 || p.to_segment(start, end) <= radius + 0.110)
            || self
                .balls
                .iter()
                .any(|p| p.to_segment(start, end) <= radius + 0.0335)
        {
            return Err(Fault::Course);
        }
        Ok(())
    }
    pub fn parse(map: &str, route: &str, rule: Rule) -> Result<Self, Fault> {
        if map.len() > 4096 || route.len() > 16384 {
            return Err(Fault::Course);
        }
        let a = map
            .split_whitespace()
            .map(parse_num)
            .collect::<Result<Vec<_>, _>>()?;
        if a.len() != 27 || a[0].abs() > PI + 1e-9 {
            return Err(Fault::Course);
        }
        let pt = |i: usize| Point::new(a[1 + 2 * i], a[2 + 2 * i]);
        let start = Pose {
            p: pt(0),
            yaw: a[0],
        };
        let bins = [pt(1), pt(2)];
        let balls: [Point; 10] = std::array::from_fn(|i| pt(3 + i));
        if !start.p.inside(0.105)
            || !bins.iter().all(|b| b.inside(0.110))
            || bins[0].x >= bins[1].x
            || (bins[0] - bins[1]).norm() <= 0.22
        {
            return Err(Fault::Course);
        }
        for (i, b) in balls.iter().enumerate() {
            if !b.inside(0.0335)
                || bins.iter().any(|u| (*b - *u).norm() <= 0.1435)
                || balls[..i].iter().any(|x| (*x - *b).norm() <= 0.067)
            {
                return Err(Fault::Course);
            }
        }
        let mut rows = route.lines();
        if rows.next() != Some(HEADER) {
            return Err(Fault::Course);
        }
        let mut legs = Vec::with_capacity(24);
        let mut left = 0;
        let mut floor = 1023_u16;
        let mut curr = start;
        let mut via = None;
        let mut stage = 0;
        let mut prev_time = 0.;
        for row in rows {
            let c = row.split(',').collect::<Vec<_>>();
            if c.len() != 12 || stage >= 20 {
                return Err(Fault::Course);
            }
            let idx = |s: &str| s.parse::<usize>().map_err(|_| Fault::Course);
            let seq = idx(c[0])?;
            let kind = match c[1] {
                "pickup" => Kind::Ball,
                "drop" => Kind::Bin,
                _ => return Err(Fault::Course),
            };
            let id = idx(c[2])?;
            let by = match c[3] {
                "1" => true,
                "0" => false,
                _ => return Err(Fault::Course),
            };
            if seq != stage / 2 + 1
                || usize::from(kind == Kind::Bin) != stage % 2
                || via.is_some_and(|i| i != id || by)
            {
                return Err(Fault::Course);
            }
            let obj = match kind {
                Kind::Ball if id < 10 && floor & (1 << id) != 0 => balls[id],
                Kind::Bin if id < 2 => bins[id],
                _ => return Err(Fault::Course),
            };
            let v = c[4..]
                .iter()
                .map(|s| parse_num(s))
                .collect::<Result<Vec<_>, _>>()?;
            let pose = Pose {
                p: Point::new(v[0], v[1]),
                yaw: v[2],
            };
            if !pose.p.inside(0.105)
                || pose.yaw.abs() > PI + 1e-8
                || !(0.0..=3.5).contains(&v[3])
                || v[4].abs() > PI + 1e-8
                || !(0.0..=40.0).contains(&v[5])
                || v[7] <= prev_time
                || (curr.p + Point::polar(v[3], pose.yaw) - pose.p).norm() > 1e-6
                || angle(pose.yaw - curr.yaw - v[4]).abs() > 1e-6
            {
                return Err(Fault::Course);
            }
            prev_time = v[7];
            if bins.iter().any(|p| p.to_segment(curr.p, pose.p) <= 0.215)
                || balls
                    .iter()
                    .enumerate()
                    .any(|(i, b)| floor & (1 << i) != 0 && b.to_segment(curr.p, pose.p) <= 0.1385)
            {
                return Err(Fault::Course);
            }
            let leg = Leg {
                seq,
                kind,
                id,
                via: by,
                target: if by { pose.p } else { obj },
                nominal: pose,
                action: v[6],
            };
            if by {
                if leg.action != 0. {
                    return Err(Fault::Course);
                }
                via = Some(id);
            } else {
                via = None;
                if (pose.p + Point::polar(leg.stand(), pose.yaw) - obj).norm() > 1e-6
                    || !(0.15..=15.).contains(&leg.action)
                {
                    return Err(Fault::Course);
                }
                match kind {
                    Kind::Ball => floor &= !(1 << id),
                    Kind::Bin if id == 0 => left += 1,
                    _ => {}
                }
                stage += 1;
            }
            legs.push(leg);
            curr = pose;
        }
        if stage != 20
            || floor != 0
            || via.is_some()
            || !match rule {
                Rule::Either => true,
                Rule::Split => left == 5,
                Rule::Left => left == 10,
                Rule::Right => left == 0,
            }
        {
            return Err(Fault::Course);
        }
        Ok(Self {
            start,
            red_known: true,
            balls,
            bins,
            legs,
        })
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn additional_launch_requires_the_correct_edge_and_clearance() {
        for field in [1, 2] {
            for rule in [Rule::Either, Rule::Split, Rule::Left, Rule::Right] {
                let mut c = Course::adaptive(field, rule).unwrap();
                assert_eq!(c.check_launch(), Ok(()));
                c.start.yaw = 0.;
                assert_eq!(c.check_launch(), Err(Fault::Course));
                c.start.yaw = -0.5 * PI;
                c.balls[3] = c.start.p + Point::new(0., -0.2);
                assert_eq!(c.check_launch(), Err(Fault::Course));
            }
        }
    }
    #[test]
    fn timed_routes_preserve_the_nominal_mission() {
        for f in [1, 2] {
            for r in [Rule::Either, Rule::Split, Rule::Left, Rule::Right] {
                let c = Course::adaptive(f, r).unwrap();
                let ids: Vec<_> = c.legs().iter().filter(|x| !x.via).map(|x| x.id).collect();
                let mut balls = ids.iter().step_by(2).copied().collect::<Vec<_>>();
                balls.sort();
                assert_eq!(balls, (0..10).collect::<Vec<_>>());
                let left = ids
                    .iter()
                    .skip(1)
                    .step_by(2)
                    .filter(|&&bin| bin == 0)
                    .count();
                match r {
                    Rule::Either => assert!(left <= 10),
                    Rule::Split => assert_eq!(left, 5),
                    Rule::Right => assert_eq!(left, 0),
                    Rule::Left => assert_eq!(left, 10),
                }
            }
        }
        assert!(matches!(
            Course::adaptive(0, Rule::Split),
            Err(Fault::Course)
        ));
    }
    #[test]
    fn selected_routes() {
        for f in 1..=2 {
            for r in [Rule::Either, Rule::Split, Rule::Left, Rule::Right] {
                let c = Course::example(f, r).unwrap();
                assert_eq!(c.legs().iter().filter(|l| !l.via).count(), 20);
            }
        }
    }
    #[test]
    fn robust_route_splits_when_allowed() {
        let count_left = |c: Course| {
            c.legs()
                .iter()
                .filter(|l| !l.via && l.kind == Kind::Bin && l.id == 0)
                .count()
        };
        assert!(count_left(Course::example(2, Rule::Either).unwrap()) <= 10);
        assert_eq!(count_left(Course::preferred(2, Rule::Either).unwrap()), 5);
        for field in 1..=2 {
            assert_eq!(
                count_left(Course::preferred(field, Rule::Left).unwrap()),
                10
            );
            assert_eq!(
                count_left(Course::preferred(field, Rule::Right).unwrap()),
                0
            );
        }
        assert!(Course::preferred(3, Rule::Either).is_err());
    }
    #[test]
    fn reject_invalid() {
        let m = include_str!("../data/field1.map");
        let r = include_str!("../data/133.csv");
        assert!(Course::parse(m, r, Rule::Right).is_err());
        let row = r.lines().nth(1).unwrap();
        let first = row.split(',').collect::<Vec<_>>();
        let mutate = |i: usize, value: &'static str| {
            let mut bad = first.clone();
            bad[i] = value;
            r.replacen(row, &bad.join(","), 1)
        };
        assert!(Course::parse(m, &mutate(2, "17"), Rule::Left).is_err());
        assert!(Course::parse(&m.replacen("1.200000000", "NaN", 1), r, Rule::Left).is_err());
        assert!(Course::parse(m, &mutate(4, "0.0"), Rule::Left).is_err());
    }
}
