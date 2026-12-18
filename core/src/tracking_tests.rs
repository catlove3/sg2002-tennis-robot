//! Replay the physical controller with timestamped captures and signed counts.
use super::*;
use crate::{
    calibration::fixture,
    counted::{Clearance, Settling},
    course::Rule,
    encoder::Snapshot,
    geom::Polar,
    lens::Lens,
    vision::Detections,
    GRIP,
};
use verified::{Adaptive, ArmTimes, Departure, Evidence, Options};

struct Replay {
    frames: std::vec::IntoIter<Detections>,
    now: u64,
    ticks: i32,
    step: i32,
    stop_after: Option<usize>,
    predictive: bool,
    commands: Vec<Command>,
    rolling_views: usize,
    feed_ticks: Option<i32>,
    stalled_pivot: bool,
    rim: Option<verified::Rim>,
}
impl Replay {
    fn new(frames: Vec<Detections>) -> Self {
        Self {
            frames: frames.into_iter(),
            now: 100_000,
            ticks: 0,
            step: 0,
            stop_after: None,
            predictive: true,
            commands: vec![],
            rolling_views: 0,
            feed_ticks: None,
            stalled_pivot: false,
            rim: None,
        }
    }
}
impl Backend for Replay {
    fn predictive_vision(&self) -> bool {
        self.predictive
    }
    fn encoders(&mut self) -> Result<Reading, Fault> {
        let snapshot = |at_us, count: i32| Snapshot {
            at_us,
            raw: [-count, count],
        };
        Ok(Reading {
            previous: snapshot(self.now - 10_000, self.ticks - self.step / 5),
            latest: snapshot(self.now, self.ticks),
            now_us: self.now,
        })
    }
    fn wheel_history(&self) -> Result<&[Snapshot], Fault> {
        Ok(&[])
    }
    fn begin(&mut self, _: u8, _: bool) -> Result<(), Fault> {
        Ok(())
    }
    fn command(&mut self, c: Command) -> Result<(), Fault> {
        self.commands.push(c);
        if self.stalled_pivot && matches!(c, Command::Pulse { pivot: true, .. }) {
            self.now += 700_000;
            return Ok(());
        }
        if let (
            Some(ticks),
            Command::Pulse {
                key: 8001,
                pivot: false,
                ..
            },
        ) = (self.feed_ticks.take(), c)
        {
            self.ticks += ticks;
            self.now += 700_000;
            return Ok(());
        }
        // Stop the experiment at the first requested correction.
        Err(Fault::Actuator)
    }
    fn capture(&mut self, kind: Kind, _: u32) -> Result<Frame, Fault> {
        if self.stop_after == Some(0) {
            self.step = 0;
        }
        self.stop_after = self.stop_after.map(|n| n.saturating_sub(1));
        self.now += 47_000;
        self.ticks += self.step;
        Ok(Frame {
            kind,
            serial: self.now - 37_000,
            before: 0.010,
            after: 0.037,
            detections: self.frames.next().ok_or(Fault::BadFrame)?,
        })
    }
    fn inspect(&mut self, kind: Kind, key: u32) -> Result<Evidence, Fault> {
        Ok(Evidence {
            frame: self.capture(kind, key)?,
            rim: self.rim,
        })
    }
    fn capture_in_stride(&mut self, kind: Kind, key: u32) -> Result<Frame, Fault> {
        self.rolling_views += 1;
        self.capture(kind, key)
    }
    fn action(&mut self, _: Kind, _: f64) -> Result<Receipt, Fault> {
        panic!("no real arm")
    }
    fn stop(&mut self) -> Result<(), Fault> {
        Ok(())
    }
}

fn at_range<'a>(
    plant: &'a mut Replay,
    cal: &'a Calibration,
    range: f64,
) -> (Driver<'a, Replay>, Leg) {
    let mut c = Course::example(1, Rule::Split).unwrap();
    let leg = c.legs()[0];
    c.start = leg.nominal.arc(GRIP - range, 0.);
    let settings = Settings::example(Response::example(0.084, 0.10));
    let counts = EncoderConfig {
        scale: [-0.00004, 0.00004],
        extrapolate: false,
        update_speeds: true,
    };
    let tracker = Tracker::new(counts, plant.encoders().unwrap()).unwrap();
    let motion = Counted {
        advance_m: 0.055,
        settling: Settling::Images,
        clearance: Clearance::Direct,
    };
    let d = Driver {
        plant,
        cal,
        settings,
        model: Rolling::new(settings.response, cal)
            .unwrap()
            .with_counts(true),
        state: Estimate::start(&c, Some(Lens::default())).unwrap(),
        last_frame: None,
        report: Report::default(),
        proof: Some(Options::example()),
        preview_m: 0.,
        counted: Some(motion),
        tracked: true,
        adaptive: Some(Adaptive {
            motion,
            arm: ArmTimes::RACE,
            feed_limit_m_s: Some(0.005),
        }),
        guarded: true,
        last_travel: [0.; 2],
        bin_stands: (0.98, 0.65),
        ball_view: 0.87,
        odometry: Some(tracker),
        departure: Departure::Retreat80,
        reliable_views: 2,
        exposed_yaw: c.start.yaw,
        en_route: Default::default(),
        held_at: None,
        lift_left: 0.,
        learned: Default::default(),
    };
    (d, leg)
}
fn ball(range: f64, bearing: f64) -> Detections {
    Detections::from_slice(&[Polar { range, bearing }], 0).unwrap()
}

#[test]
fn bridge_needs_a_recent_fix_on_this_leg_and_braking_clearance() {
    let cal = fixture();
    for (end_range, age, step, permitted) in [
        (0.437, 2_450_000, 200, true),
        (0.437, 3_100_000, 200, false),
        (0.300, 2_800_000, 200, false),
        (0.540, 1_200_000, 380, false),
    ] {
        let mut r = Replay::new(vec![ball(0.87, 0.), ball(end_range, 0.)]);
        let (mut d, leg) = at_range(&mut r, &cal, 0.87);
        // A surveyed map point alone never authorizes a rolling retry.
        d.plant.step = step;
        d.model.drive(
            Cruise {
                left_pwm: 65,
                right_pwm: 65,
                seconds: 0.5,
            },
            &cal,
        );
        assert!(!d.can_bridge(leg, 100_000).unwrap());
        assert!(d.observe(leg, false, 0).unwrap().0.is_some());
        assert_eq!(d.plant.rolling_views, 0);
        d.plant.now += age;
        d.plant.ticks = ((0.87 - end_range) / 0.00004).round() as i32;
        d.integrate(Default::default()).unwrap();
        assert!(d.observe(leg, true, 1).unwrap().0.is_some());
        assert_eq!(d.plant.rolling_views, usize::from(permitted));
        assert_eq!(d.report.accepted, 2);
        assert_eq!(d.report.terminal_images, 0);
        assert!(
            (d.state.pose().predict(d.state.aim(leg)).range
                - (end_range - 0.00004 * f64::from(step)))
            .abs()
                < 0.004
        );
    }
}

#[test]
fn blank_followup_never_becomes_a_fix_or_another_rolling_retry() {
    let cal = fixture();
    let mut r = Replay::new(vec![ball(0.55, 0.), Detections::default()]);
    let (mut d, leg) = at_range(&mut r, &cal, 0.55);
    d.plant.step = 150;
    d.model.drive(
        Cruise {
            left_pwm: 55,
            right_pwm: 55,
            seconds: 0.3,
        },
        &cal,
    );
    d.observe(leg, false, 0).unwrap();
    d.settings.retries = 1;
    // Mock aborts at the first command and records it.
    assert_eq!(d.view(leg, true, 0), Err(Fault::Actuator));
    assert!(matches!(
        d.plant.commands.as_slice(),
        [Command::Brake { .. }]
    ));
    assert_eq!(d.plant.rolling_views, 1);
    assert_eq!(d.report.accepted, 1);
    assert_eq!(d.reliable_views, 0);
}
fn confirm(plant: &mut Replay) -> Result<f64, Fault> {
    let cal = fixture();
    let (mut d, leg) = at_range(plant, &cal, GRIP);
    d.confirm(leg, Options::example(), leg.target)
}

#[test]
fn cropped_camera_needs_fresh_boxes_and_measured_feed_before_grip() {
    use crate::sphere::Policy;
    let cal = fixture();
    let opt = Options::example();
    for rows in [360, 480] {
        let mut lens = Lens::default();
        lens.sensor.rows = rows;
        lens.sensor.cy = f64::from(rows) / 2.;
        let centre = Polar {
            range: GRIP + 0.070,
            bearing: 0.,
        };
        // At 360 rows the lower edge cuts above the widest section.
        // Use the visible cap width, not the full sphere's silhouette.
        let b = lens.sensor.visible_bounds([centre.range, 0.]).unwrap();
        assert_eq!(b.bottom, f64::from(rows));
        let obs = lens
            .sensor
            .scored_balls(&[b], Policy::Cap, &[0.78])
            .unwrap();
        assert_eq!(obs.points().len(), 1);
        // 40 micrometres per tick. Readbacks cover 70, 10 and 110 mm.
        for (ticks, expected) in [
            (1750, Ok(0.188)),
            (250, Err(Fault::NoJawEvidence)),
            (2750, Err(Fault::NoJawEvidence)),
        ] {
            let mut r = Replay::new(vec![obs; 18]);
            r.feed_ticks = Some(ticks);
            let (mut d, leg) = at_range(&mut r, &cal, centre.range);
            d.state.lens = Some(lens);
            let profile = d.adaptive.unwrap();
            assert!(verified::Approach::Guarded(profile)
                .use_preview(opt, Some((lens.sensor, cal.top())))
                .unwrap());
            d.preview_m = 0.070;
            assert_eq!(
                d.confirm(leg, opt, leg.target),
                expected,
                "rows={rows} ticks={ticks}"
            );
            assert_eq!(d.report.terminal_images, 4);
            let [Command::Pulse { key: 8001, cmd, .. }] = d.plant.commands.as_slice() else {
                panic!("unexpected feed {:?}", d.plant.commands)
            };
            assert!(
                (cmd.settled_metres - 0.070).abs() < 0.001,
                "rows={rows} obs={:?} cmd={cmd:?}",
                obs.points()
            );
        }
    }
}

#[test]
fn single_ball_twenty_zero_rpm_boxes_pull_the_prior_closer() {
    // Logged 640x360 observations 9454172..9641528 us, both RPMs zero.
    // Simulated 47 ms readout and initial range. No physical distance label.
    use crate::sphere::{Bounds, Policy};
    let sensor = Lens::default().sensor;
    let boxes = [
        (318.8, 213.1, 295.0, 293.8, 0.799),
        (312.5, 211.9, 292.5, 296.2, 0.820),
        (312.5, 211.9, 292.5, 296.2, 0.820),
        (312.5, 211.9, 292.5, 296.2, 0.820),
        (312.5, 211.9, 292.5, 296.2, 0.799),
    ];
    let mut r = Replay::new(
        boxes
            .map(|(x, y, w, h, s)| {
                let mut b = Bounds::from_center(x, y, w, h);
                b.bottom = b.bottom.min(360.);
                sensor.scored_balls(&[b], Policy::Cap, &[s]).unwrap()
            })
            .to_vec(),
    );
    let cal = fixture();
    let (mut d, leg) = at_range(&mut r, &cal, GRIP);
    let opts = Options {
        max_frames: 5,
        ..Options::example()
    };
    assert_eq!(d.confirm(leg, opts, leg.target), Err(Fault::NoJawEvidence));
    let t = d
        .state
        .world
        .target(crate::world::Landmark::Ball(leg.id))
        .unwrap();
    assert_eq!(t.last_seen_us, Some(298_000));
    assert!((0.170..0.185).contains(&t.relative.range));
    assert!(d.plant.commands.is_empty());
}

#[test]
fn centred_jitter_passes_with_fresh_evidence_without_a_pulse() {
    // Synthetic jitter at the single-ball cadence. Raw spread exceeds 20 mm.
    let frames: Vec<_> = [-0.012, 0.012]
        .into_iter()
        .cycle()
        .take(18)
        .map(|x| ball(GRIP + x, 0.))
        .collect();
    let mut before = Replay::new(frames.clone());
    before.predictive = false;
    assert_eq!(confirm(&mut before), Err(Fault::NoJawEvidence));
    let mut after = Replay::new(frames);
    assert_eq!(confirm(&mut after), Ok(0.188));
    assert!(after.commands.is_empty());
    assert_eq!(after.now, 288_000);
}

#[test]
fn braking_does_not_spend_the_stationary_ball_views() {
    let cal = fixture();
    let opt = Options {
        max_frames: Options::TRACKED_FRAMES,
        ..Options::example()
    };
    for (step, stop, seen, expected, passed) in [
        (35, Some(12), true, 17, true),
        (35, None, true, 32, false),
        (0, None, false, 18, false),
        (35, Some(12), false, 31, false),
    ] {
        let z = if seen {
            ball(GRIP, 0.)
        } else {
            Detections::default()
        };
        let mut r = Replay::new(vec![z; 32]);
        // Use the board's pre-feed position for missing images. At GRIP
        // itself the independent cropped-ball recovery requests a retreat.
        let ahead = if seen { 0. } else { 0.055 };
        let (mut d, leg) = at_range(
            &mut r,
            &cal,
            GRIP + ahead + if stop.is_some() { 0.0168 } else { 0. },
        );
        d.preview_m = ahead;
        d.plant.step = step;
        d.plant.stop_after = stop;
        let result = d.confirm(leg, opt, leg.target);
        if passed {
            assert_eq!(result, Ok(0.60));
        } else {
            assert_eq!(result, Err(Fault::NoJawEvidence));
        }
        assert_eq!(d.report.terminal_images, expected);
        assert!(d.plant.commands.is_empty());
    }
}

#[test]
fn sustained_real_offset_still_requests_the_correct_direction() {
    for distance in [0.176, 0.244] {
        let mut r = Replay::new(vec![ball(distance, 0.); 18]);
        assert_eq!(confirm(&mut r), Err(Fault::Actuator));
        let [Command::Pulse {
            cmd, pivot: false, ..
        }] = r.commands.as_slice()
        else {
            panic!("unexpected trim {:?}", r.commands)
        };
        assert!(cmd.settled_metres * (distance - GRIP) > 0.);
    }
}

#[test]
fn missing_image_restarts_the_four_fresh_observations() {
    let mut frames = vec![ball(GRIP, 0.); 8];
    frames[3] = Detections::default();
    let mut r = Replay::new(frames);
    let seconds = confirm(&mut r).unwrap();
    assert!((seconds - 8. * 0.047).abs() < 1e-9);
    assert!(r.commands.is_empty());
}

#[test]
fn ambiguous_moving_or_unmatched_boxes_cannot_grant_a_pick() {
    let p = Polar {
        range: GRIP,
        bearing: 0.,
    };
    let both = Detections::from_slice(&[p, p], 0).unwrap();
    for (z, step) in [(both, 0), (ball(GRIP, 0.), 35), (ball(GRIP, 0.28), 0)] {
        let mut r = Replay::new(vec![z; 18]);
        r.step = step;
        assert_eq!(confirm(&mut r), Err(Fault::NoJawEvidence));
        assert!(r.commands.is_empty());
    }
}

#[test]
fn a_failed_turn_at_the_waypoint_never_starts_the_long_straight() {
    let cal = fixture();
    for (yaw, expected_turns) in [(0.20, 2), (0.50, 1)] {
        let mut r = Replay::new(vec![]);
        r.stalled_pivot = true;
        let (mut d, _) = at_range(&mut r, &cal, 0.8);
        let pose = d.state.pose();
        let target = pose.p + Point::polar(0.98, pose.yaw + yaw);
        assert_eq!(d.measured_via(target, 176, 0.1), Err(Fault::Unconfirmed));
        assert_eq!(r.commands.len(), expected_turns);
        assert!(r
            .commands
            .iter()
            .all(|c| matches!(c, Command::Pulse { pivot: true, .. })));
    }
}

#[test]
fn measured_feed_uses_the_observed_range_on_either_side_of_the_inspection_point() {
    let cal = fixture();
    for (range, ticks) in [(0.252, 1050), (0.310, 2500)] {
        let mut r = Replay::new(vec![ball(range, 0.); 18]);
        r.feed_ticks = Some(ticks);
        let (mut d, leg) = at_range(&mut r, &cal, range);
        d.preview_m = 0.070;
        assert_eq!(d.confirm(leg, Options::example(), leg.target), Ok(0.188));
        assert_eq!(d.report.terminal_images, 4);
        let [Command::Pulse {
            key: 8001,
            pivot: false,
            cmd,
            ..
        }] = r.commands.as_slice()
        else {
            panic!("unexpected commands {:?}", r.commands)
        };
        assert!((cmd.settled_metres - (range - GRIP)).abs() < 0.001);
    }
}

#[test]
fn both_race_charts_keep_the_bend_outside_the_next_ball_and_clear_of_the_wall() {
    for (field, path) in [
        (
            include_str!("../data/field1.map"),
            include_str!("../data/15109.csv"),
        ),
        (
            include_str!("../data/field2.map"),
            include_str!("../data/29239.csv"),
        ),
    ] {
        let course = Course::parse(field, path, Rule::Split).unwrap();
        let legs = course.legs();
        let index = legs.iter().position(|l| l.via).unwrap();
        let via = legs[index];
        let target = Driver::<Replay>::via_target(via, legs[index + 1]).unwrap();
        assert!((target - via.target).norm() > 0.139);
        assert!(target.y < 2.18);
        let ball = legs[index + 2].target;
        for (a, b) in [
            (legs[index - 1].nominal.p, target),
            (target, legs[index + 1].nominal.p),
        ] {
            let segment = b - a;
            let local = (ball - a).rotated(-segment.arg());
            let closest = Point::new(local.x.clamp(0., segment.norm()), 0.);
            assert!((local - closest).norm() > 0.25);
        }
    }
}

#[test]
fn bin_confirmation_uses_fresh_rims_only_after_a_measured_stop() {
    let cal = fixture();
    let opt = Options {
        max_frames: Options::TRACKED_FRAMES,
        ..Options::example()
    };
    let valid = opt.rim_at_goal().unwrap();
    let weak = verified::Rim {
        area: 0.50,
        ..valid
    };
    let invalid = verified::Rim {
        area: f64::NAN,
        ..valid
    };
    for (step, stop, rim, count, result) in [
        (0, None, Some(valid), 4, Ok(0.188)),
        (35, Some(12), Some(valid), 17, Ok(0.45)),
        (35, None, Some(valid), 32, Err(Fault::NoRimEvidence)),
        (0, None, None, 18, Err(Fault::NoRimEvidence)),
        (0, None, Some(weak), 18, Err(Fault::NoRimEvidence)),
        (35, None, Some(invalid), 1, Err(Fault::BadFrame)),
    ] {
        let mut r = Replay::new(vec![Detections::default(); 32]);
        r.rim = rim;
        let (mut d, mut leg) = at_range(
            &mut r,
            &cal,
            crate::DROP + if stop.is_some() { 0.0168 } else { 0. },
        );
        leg.kind = Kind::Bin;
        d.plant.step = step;
        d.plant.stop_after = stop;
        assert_eq!(d.confirm(leg, opt, leg.target), result);
        assert_eq!(d.report.terminal_images, count);
        assert!(d.plant.commands.is_empty());
    }
}
