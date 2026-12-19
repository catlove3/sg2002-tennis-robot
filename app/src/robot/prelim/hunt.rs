//! Map-free 10-ball visual + dual-Kalman controller for a single red bucket
//! at an arbitrary arena location and arbitrary robot starting pose.
//!
//! Architecture:
//!   1. `EncoderOdom` — integrates differential-drive pose `(x, y, yaw)` and
//!      smoothed velocity `(v, omega)` from cumulative `GET_ENCODER` counts.
//!      Never teleported mid-drive by noisy monocular red blobs.
//!   2. `ArenaBounds` — adapts the 2.4 m x 2.4 m arena envelope online from
//!      observed interior points and physical wall contacts when the robot's
//!      starting pose is unknown (Round 1), or locks the exact rotated 4-wall
//!      arena from frame 0 when Round 2 `prior.toml` provides `start` + heading.
//!   3. `BallMap` — world-frame multi-target 2D Kalman filter (Joseph-form)
//!      fusing monocular ball projections across all frames, with Mahalanobis
//!      association, duplicate merging, FOV negative-observation pruning, and
//!      wall-aware 2D obstacle-avoiding waypoint planning.
//!   4. `SingleBin` — multi-hypothesis 2D Kalman tracker that discovers the
//!      single red bucket anywhere inside the 2.4 m x 2.4 m arena, rejects
//!      distant/wall-blocked red doors outside the fence, and locks onto the
//!      real bucket permanently once ball #1 is dropped so balls #2..#10 dash
//!      straight home at full speed.
//!   5. `BallTracker` (image-space 3-axis Kalman) — smooth, low-overshoot
//!      outbound visual servoing with wheel-speed coast compensation so the
//!      claw grips cleanly without pushing balls away.

use super::settings::Tune;
use crate::{
    bucket::BucketResult,
    config::Config,
    detector::Detection,
    robot::ball_bottom_clipped,
    tracking::{valid_box, BallTracker, Estimate},
};
use court_predict::geom::{angle, Point, Pose};
use std::time::Duration;

pub(super) const TARGET_BALLS: u32 = 10;

/// Calibrated on real 640x360 SG2002 captures (Dec 17: 39.1 px width at 1.0 m).
const FX_640: f64 = 584.0;
const BALL_DIAMETER_M: f64 = 0.067;
const BIN_DIAMETER_M: f64 = 0.190;
const CAM_FORWARD_M: f64 = 0.055;
const GRAB_REACH_M: f64 = 0.210;
const DROP_REACH_M: f64 = 0.300;
const BALL_CLEARANCE_M: f64 = 0.27;
const BIN_CLEARANCE_M: f64 = 0.33;
const ARENA_SIZE_M: f64 = 2.40;
const MAX_TRACKS: usize = 24;

/// Exact 2.4 m x 2.4 m arena geometry expressed in the robot's start frame
/// when Round 2 `prior.toml` specifies `frame = arena` + `start` (+ heading).
#[derive(Clone, Copy, Debug)]
pub(super) struct ExactArena {
    pub sx: f64,
    pub sy: f64,
    pub u_fwd: (f64, f64),
    pub u_left: (f64, f64),
}

impl ExactArena {
    /// `heading_deg`: clockwise degrees from arena `-y` (up):
    /// `0 = up (-y)`, `90 = right (+x)`, `180 = down (+y)`, `-90/270 = left (-x)`.
    pub(super) fn from_start_mm(sx_mm: f64, sy_mm: f64, heading_deg: f64) -> Self {
        let rad = heading_deg.to_radians();
        let (s, c) = rad.sin_cos();
        Self {
            sx: sx_mm * 0.001,
            sy: sy_mm * 0.001,
            u_fwd: (s, -c),
            u_left: (-c, -s),
        }
    }

    pub(super) fn to_arena(self, p: Point) -> (f64, f64) {
        (
            self.sx + p.x * self.u_fwd.0 + p.y * self.u_left.0,
            self.sy + p.x * self.u_fwd.1 + p.y * self.u_left.1,
        )
    }

    pub(super) fn from_arena(self, ax: f64, ay: f64) -> Point {
        let dx = ax - self.sx;
        let dy = ay - self.sy;
        Point::new(
            dx * self.u_fwd.0 + dy * self.u_fwd.1,
            dx * self.u_left.0 + dy * self.u_left.1,
        )
    }

    pub(super) fn wall_margin(self, p: Point) -> f64 {
        let (ax, ay) = self.to_arena(p);
        ax.min(ARENA_SIZE_M - ax).min(ay).min(ARENA_SIZE_M - ay)
    }

    pub(super) fn clamp_safe(self, p: Point, margin: f64) -> Point {
        let (ax, ay) = self.to_arena(p);
        let m = margin.clamp(0.05, 0.5 * ARENA_SIZE_M - 0.05);
        self.from_arena(
            ax.clamp(m, ARENA_SIZE_M - m),
            ay.clamp(m, ARENA_SIZE_M - m),
        )
    }

    pub(super) fn center(self) -> Point {
        self.from_arena(0.5 * ARENA_SIZE_M, 0.5 * ARENA_SIZE_M)
    }

    pub(super) fn explore_waypoint(self, idx: u32) -> Point {
        const GRID: [(f64, f64); 5] = [
            (0.50, 0.50),
            (0.30, 0.30),
            (0.70, 0.30),
            (0.70, 0.70),
            (0.30, 0.70),
        ];
        let (fx, fy) = GRID[(idx as usize) % GRID.len()];
        self.from_arena(fx * ARENA_SIZE_M, fy * ARENA_SIZE_M)
    }
}

/// Self-adapting 2.4 m x 2.4 m arena wall fence tracked in the robot's
/// start-pose frame (`+x` forward at start, `+y` left at start).
///
/// Works with ZERO assumptions about where or which direction the robot starts
/// (Round 1), and seamlessly upgrades to exact rotated 4-wall bounds when
/// Round 2 `prior.toml` supplies `frame = arena` + `start` (+ heading).
#[derive(Clone, Copy, Debug)]
pub(super) struct ArenaBounds {
    pub seen_x_min: f64,
    pub seen_x_max: f64,
    pub seen_y_min: f64,
    pub seen_y_max: f64,
    pub wall_x_min: Option<f64>,
    pub wall_x_max: Option<f64>,
    pub wall_y_min: Option<f64>,
    pub wall_y_max: Option<f64>,
    pub exact: Option<ExactArena>,
}

impl Default for ArenaBounds {
    fn default() -> Self {
        Self {
            seen_x_min: -0.15,
            seen_x_max: 0.15,
            seen_y_min: -0.15,
            seen_y_max: 0.15,
            wall_x_min: None,
            wall_x_max: None,
            wall_y_min: None,
            wall_y_max: None,
            exact: None,
        }
    }
}

impl ArenaBounds {
    pub(super) fn set_exact(&mut self, exact: ExactArena) {
        self.exact = Some(exact);
    }

    pub(super) fn observe_interior(&mut self, p: Point, margin: f64) {
        if !p.x.is_finite() || !p.y.is_finite() {
            return;
        }
        self.seen_x_min = self.seen_x_min.min(p.x - margin);
        self.seen_x_max = self.seen_x_max.max(p.x + margin);
        self.seen_y_min = self.seen_y_min.min(p.y - margin);
        self.seen_y_max = self.seen_y_max.max(p.y + margin);
        // Never keep a stale physical wall contact inside newly visited space.
        if self.wall_x_min.is_some_and(|w| w > self.seen_x_min) {
            self.wall_x_min = None;
        }
        if self.wall_x_max.is_some_and(|w| w < self.seen_x_max) {
            self.wall_x_max = None;
        }
        if self.wall_y_min.is_some_and(|w| w > self.seen_y_min) {
            self.wall_y_min = None;
        }
        if self.wall_y_max.is_some_and(|w| w < self.seen_y_max) {
            self.wall_y_max = None;
        }
    }

    /// Record a physical wall bump in robot-start coordinates so adaptive
    /// bounds immediately learn walls even on a blind start.
    pub(super) fn observe_wall_contact(&mut self, pose: Pose) {
        if self.exact.is_some() {
            return;
        }
        let hit = pose.p + Point::polar(0.14, pose.yaw);
        let (sy, cy) = pose.yaw.sin_cos();
        if cy.abs() >= 0.75 {
            if cy > 0.0 {
                let w = hit.x.max(self.seen_x_max);
                self.wall_x_max = Some(self.wall_x_max.map_or(w, |old| old.min(w)));
            } else {
                let w = hit.x.min(self.seen_x_min);
                self.wall_x_min = Some(self.wall_x_min.map_or(w, |old| old.max(w)));
            }
        } else if sy.abs() >= 0.75 {
            if sy > 0.0 {
                let w = hit.y.max(self.seen_y_max);
                self.wall_y_max = Some(self.wall_y_max.map_or(w, |old| old.min(w)));
            } else {
                let w = hit.y.min(self.seen_y_min);
                self.wall_y_min = Some(self.wall_y_min.map_or(w, |old| old.max(w)));
            }
        }
    }

    /// Effective `(x_min, x_max, y_min, y_max)` wall envelope in adaptive mode.
    ///
    /// IMPORTANT: When the robot's initial pose AND heading are unknown (Round 1),
    /// an axis-aligned 2.4 m box would build a false invisible wall inside the
    /// arena whenever the robot starts diagonally (where the projected span of a
    /// 2.4 m square reaches 2.4 * sqrt(2) = 3.39 m!). So in blind mode we NEVER
    /// invent fake tight walls at `seen + 2.40` — we use the rotation-safe
    /// diagonal envelope (`3.40 m`) plus any physically observed wall contacts.
    fn adaptive_box(&self) -> (f64, f64, f64, f64) {
        const DIAG: f64 = 3.40;
        let mut x_min = (self.seen_x_max - DIAG).min(self.seen_x_min - 0.50);
        let mut x_max = (self.seen_x_min + DIAG).max(self.seen_x_max + 0.50);
        let mut y_min = (self.seen_y_max - DIAG).min(self.seen_y_min - 0.50);
        let mut y_max = (self.seen_y_min + DIAG).max(self.seen_y_max + 0.50);
        if let Some(w) = self.wall_x_min {
            x_min = x_min.max(w);
        }
        if let Some(w) = self.wall_x_max {
            x_max = x_max.min(w);
        }
        if let Some(w) = self.wall_y_min {
            y_min = y_min.max(w);
        }
        if let Some(w) = self.wall_y_max {
            y_max = y_max.min(w);
        }
        (x_min, x_max, y_min, y_max)
    }

    pub(super) fn wall_margin(&self, p: Point) -> f64 {
        if let Some(ex) = self.exact {
            return ex.wall_margin(p);
        }
        let (x_min, x_max, y_min, y_max) = self.adaptive_box();
        (p.x - x_min)
            .min(x_max - p.x)
            .min(p.y - y_min)
            .min(y_max - p.y)
    }

    /// True if a projected red blob at `z` (range `range`) can plausibly lie
    /// inside the 2.4 m x 2.4 m arena rather than being a distant red door.
    pub(super) fn is_plausible_bin(&self, z: Point, range: f64, close_strong: bool) -> bool {
        if !z.x.is_finite() || !z.y.is_finite() {
            return false;
        }
        if let Some(ex) = self.exact {
            let tol = if close_strong { -0.55 } else { -0.42 };
            return ex.wall_margin(z) >= tol && (close_strong || range <= 3.15);
        }
        // In Round-1 blind mode, never reject a close interior bucket (<= 1.65 m)
        // via drifted global coordinates; only reject impossibly far (> 3.10 m)
        // red objects outside the arena's diagonal reach.
        if close_strong || range <= 1.65 {
            return true;
        }
        range <= 3.10
    }

    pub(super) fn center(&self) -> Point {
        if let Some(ex) = self.exact {
            return ex.center();
        }
        let sx = self.seen_x_max - self.seen_x_min;
        let sy = self.seen_y_max - self.seen_y_min;
        if sx < 0.70 && sy < 0.70 {
            // Very early in a blind run before seeing arena extent: step forward into open floor.
            return self.clamp_safe(Point::new(0.85, 0.0), 0.25);
        }
        Point::new(
            0.5 * (self.seen_x_min + self.seen_x_max),
            0.5 * (self.seen_y_min + self.seen_y_max),
        )
    }

    pub(super) fn clamp_safe(&self, p: Point, margin: f64) -> Point {
        if let Some(ex) = self.exact {
            return ex.clamp_safe(p, margin);
        }
        let (x_min, x_max, y_min, y_max) = self.adaptive_box();
        let lo_x = x_min + margin;
        let hi_x = x_max - margin;
        let lo_y = y_min + margin;
        let hi_y = y_max - margin;
        Point::new(
            if lo_x <= hi_x {
                p.x.clamp(lo_x, hi_x)
            } else {
                0.5 * (x_min + x_max)
            },
            if lo_y <= hi_y {
                p.y.clamp(lo_y, hi_y)
            } else {
                0.5 * (y_min + y_max)
            },
        )
    }

    pub(super) fn explore_waypoint(&self, idx: u32) -> Point {
        if let Some(ex) = self.exact {
            return ex.explore_waypoint(idx);
        }
        const OFFSETS: [(f64, f64); 5] = [
            (0.0, 0.0),
            (0.60, 0.55),
            (0.60, -0.55),
            (-0.55, -0.55),
            (-0.55, 0.55),
        ];
        let c = self.center();
        let (dx, dy) = OFFSETS[(idx as usize) % OFFSETS.len()];
        self.clamp_safe(Point::new(c.x + dx, c.y + dy), 0.30)
    }
}

fn seg_proj_perp(a: Point, b: Point, p: Point) -> (f64, f64) {
    let ab = b - a;
    let len = ab.norm();
    if len < 1e-6 {
        return (0.0, (p - a).norm());
    }
    let ux = ab.x / len;
    let uy = ab.y / len;
    let ap = p - a;
    let s = ap.x * ux + ap.y * uy;
    let perp = (ap.x * uy - ap.y * ux).abs();
    (s, perp)
}

/// 2x2 symmetric covariance matrix `[[p00, p01], [p01, p11]]`.
#[derive(Clone, Copy, Debug)]
pub(super) struct Cov2 {
    pub p00: f64,
    pub p01: f64,
    pub p11: f64,
}

impl Cov2 {
    pub(super) fn iso(var: f64) -> Self {
        let v = var.max(1e-6);
        Self {
            p00: v,
            p01: 0.0,
            p11: v,
        }
    }

    /// Build world-frame measurement covariance rotated along ray `theta`.
    pub(super) fn polar(theta: f64, var_r: f64, var_t: f64) -> Self {
        let (s, c) = theta.sin_cos();
        let vr = var_r.max(1e-6);
        let vt = var_t.max(1e-6);
        Self {
            p00: vr * c * c + vt * s * s,
            p01: (vr - vt) * c * s,
            p11: vr * s * s + vt * c * c,
        }
    }

    fn add(self, other: Self) -> Self {
        Self {
            p00: self.p00 + other.p00,
            p01: self.p01 + other.p01,
            p11: self.p11 + other.p11,
        }
    }

    /// Squared Mahalanobis distance `(z - x)^T (P + R)^{-1} (z - x)`.
    pub(super) fn mahalanobis_sq(self, r: Self, dx: f64, dy: f64) -> f64 {
        let s = self.add(r);
        let det = s.p00 * s.p11 - s.p01 * s.p01;
        if !det.is_finite() || det <= 1e-12 {
            return f64::INFINITY;
        }
        (s.p11 * dx * dx - 2.0 * s.p01 * dx * dy + s.p00 * dy * dy) / det
    }

    /// Exact 2D Joseph-form Kalman update: returns `(updated_x, updated_P)`.
    pub(super) fn kalman_update(self, x: Point, z: Point, r: Self) -> (Point, Self) {
        let s = self.add(r);
        let det = s.p00 * s.p11 - s.p01 * s.p01;
        if !det.is_finite() || det <= 1e-12 {
            return (x, self);
        }
        let inv00 = s.p11 / det;
        let inv01 = -s.p01 / det;
        let inv11 = s.p00 / det;

        let k00 = self.p00 * inv00 + self.p01 * inv01;
        let k01 = self.p00 * inv01 + self.p01 * inv11;
        let k10 = self.p01 * inv00 + self.p11 * inv01;
        let k11 = self.p01 * inv01 + self.p11 * inv11;

        let ix = z.x - x.x;
        let iy = z.y - x.y;
        let nx = Point::new(x.x + k00 * ix + k01 * iy, x.y + k10 * ix + k11 * iy);

        let a00 = 1.0 - k00;
        let a01 = -k01;
        let a10 = -k10;
        let a11 = 1.0 - k11;

        let ap00 = a00 * self.p00 + a01 * self.p01;
        let ap01 = a00 * self.p01 + a01 * self.p11;
        let ap10 = a10 * self.p00 + a11 * self.p01;
        let ap11 = a10 * self.p01 + a11 * self.p11;

        let kr00 = k00 * r.p00 + k01 * r.p01;
        let kr01 = k00 * r.p01 + k01 * r.p11;
        let kr10 = k10 * r.p00 + k11 * r.p01;
        let kr11 = k10 * r.p01 + k11 * r.p11;

        let p00 = (ap00 * a00 + ap01 * a01 + kr00 * k00 + kr01 * k01).max(1e-6);
        let p11 = (ap10 * a10 + ap11 * a11 + kr10 * k10 + kr11 * k11).max(1e-6);
        let p01 = 0.5
            * ((ap00 * a10 + ap01 * a11 + kr00 * k10 + kr01 * k11)
                + (ap10 * a00 + ap11 * a01 + kr10 * k00 + kr11 * k01));
        let max_off = (p00 * p11).sqrt() * 0.999;
        let p01 = p01.clamp(-max_off, max_off);

        if !nx.x.is_finite() || !nx.y.is_finite() || !p00.is_finite() || !p11.is_finite() {
            return (x, self);
        }
        (nx, Self { p00, p01, p11 })
    }
}

/// Cumulative encoder odometry (`GET_ENCODER` shaft counts, signed `[-pitch, +pitch]`).
#[derive(Clone, Copy, Debug)]
pub(super) struct EncoderOdom {
    pub pose: Pose,
    pub speed: f64,
    pub omega: f64,
    scale: [f64; 2],
    track: f64,
    last_counts: Option<[i32; 2]>,
    last_us: u64,
}

impl EncoderOdom {
    pub(super) fn new(t: Tune, ppr: u16) -> Self {
        let ppr = ppr.max(1) as f64;
        let pitch = std::f64::consts::PI * (t.wheel_mm as f64 / 1000.0) / ppr;
        let track = (t.track_mm as f64 / (10.0 * t.yaw_percent.max(1) as f64)).clamp(0.08, 0.40);
        Self {
            pose: Pose::default(),
            speed: 0.0,
            omega: 0.0,
            scale: [-pitch, pitch],
            track,
            last_counts: None,
            last_us: 0,
        }
    }

    pub(super) fn observe(&mut self, at_us: u64, counts: [i32; 2]) -> (f64, f64) {
        let Some(prev) = self.last_counts else {
            self.last_counts = Some(counts);
            self.last_us = at_us;
            return (0.0, 0.0);
        };
        let dl = f64::from(counts[0].wrapping_sub(prev[0])) * self.scale[0];
        let dr = f64::from(counts[1].wrapping_sub(prev[1])) * self.scale[1];
        self.last_counts = Some(counts);
        let dt_us = at_us.saturating_sub(self.last_us);
        self.last_us = at_us;

        if !dl.is_finite() || !dr.is_finite() || dl.abs() > 1.2 || dr.abs() > 1.2 {
            return (0.0, 0.0);
        }
        let ds = 0.5 * (dl + dr);
        let dyaw = (dr - dl) / self.track;
        self.pose = self.pose.arc(ds, dyaw);
        if dt_us >= 1_000 {
            let dt = dt_us as f64 * 1e-6;
            let v_inst = (ds / dt).clamp(-1.2, 1.2);
            let w_inst = (dyaw / dt).clamp(-6.0, 6.0);
            self.speed = 0.55 * self.speed + 0.45 * v_inst;
            self.omega = 0.55 * self.omega + 0.45 * w_inst;
        }
        (ds, dyaw)
    }

    pub(super) fn sync_stationary(&mut self, at_us: u64, counts: [i32; 2]) {
        let _ = self.observe(at_us, counts);
        self.speed = 0.0;
        self.omega = 0.0;
    }

    pub(super) fn stopped(&self) -> bool {
        self.speed.abs() <= 0.015 && self.omega.abs() <= 0.08
    }

    /// Gently shift odometry position only when anchored at drop release.
    pub(super) fn correct_position(&mut self, shift: Point) {
        if shift.x.is_finite() && shift.y.is_finite() && shift.norm() <= 0.30 {
            self.pose.p = self.pose.p + shift;
        }
    }
}

/// Project a monocular ball bounding box into world `(x, y)` with anisotropic covariance.
pub(super) fn project_ball(
    pose: Pose,
    d: &Detection,
    img_w: i32,
    img_h: i32,
    fx_640: f64,
) -> Option<(Point, Cov2, f64, f64)> {
    if !valid_box(d, img_w, img_h) {
        return None;
    }
    let b = d.bbox;
    let w = img_w as f64;
    let fx = fx_640 * (w / 640.0);
    let cx_mid = 0.5 * w;
    let bearing = ((cx_mid - f64::from(b.x)) / fx).atan();
    let clipped = ball_bottom_clipped(d, img_h);
    let horiz_clipped = b.x - 0.5 * b.w <= 4.0 || b.x + 0.5 * b.w >= img_w as f32 - 4.0;
    if horiz_clipped && !clipped && b.w < b.h * 0.65 {
        return None;
    }
    let d_px = if clipped {
        f64::from(b.w)
    } else {
        f64::from(b.w.max(b.h))
    };
    if d_px < 4.0 {
        return None;
    }
    let range_cam = (fx * BALL_DIAMETER_M) / (d_px * bearing.cos().max(0.35));
    let range = (range_cam + CAM_FORWARD_M).clamp(0.14, 3.20);
    let theta = pose.yaw + bearing;
    let world = pose.p + Point::polar(range, theta);
    let conf = f64::from(d.score).clamp(0.25, 1.0);
    let sigma_r = (0.04 + 0.10 * range + 0.04 * range * range) / conf.sqrt();
    let sigma_t = (0.015 + 0.03 * range) / conf.sqrt();
    let cov = Cov2::polar(theta, sigma_r * sigma_r, sigma_t * sigma_t);
    Some((world, cov, range, bearing))
}

/// Project a segmented red bucket into world `(x, y)` with covariance.
pub(super) fn project_bin(
    pose: Pose,
    r: BucketResult,
    img_w: i32,
    _img_h: i32,
    fx_640: f64,
) -> Option<(Point, Cov2, f64, f64)> {
    if img_w <= 0 || r.area_ratio < 0.010 || r.w < 14 || r.h < 12 {
        return None;
    }
    let w = img_w as f64;
    let fx = fx_640 * (w / 640.0);
    let bearing = ((0.5 * w - f64::from(r.cx)) / fx).atan();
    let unclipped_h = r.x > 6 && r.x + r.w < img_w - 6 && r.w >= 14;
    let top_clipped = r.y <= 4;
    let range_width = if unclipped_h {
        Some((fx * BIN_DIAMETER_M) / (f64::from(r.w) * bearing.cos().max(0.35)) + CAM_FORWARD_M)
    } else {
        None
    };
    let range_area = 0.28 / f64::from(r.area_ratio.clamp(0.008, 1.0)).sqrt();
    let range = match range_width {
        Some(rw) if (0.22..=3.2).contains(&rw) => {
            if !top_clipped && rw < 0.78 * range_area {
                // Unclipped wide distant red object (e.g. red door wider than
                // 19 cm): width underestimates distance; trust area range.
                range_area
            } else if top_clipped {
                // On a 16°-downward camera, far buckets are cropped at y=0 so
                // area_ratio is artificially small; trust unclipped width!
                rw
            } else {
                0.65 * rw + 0.35 * range_area
            }
        }
        _ => range_area,
    }
    .clamp(0.24, 3.40);
    let theta = pose.yaw + bearing;
    let world = pose.p + Point::polar(range, theta);
    let sigma_r = if unclipped_h {
        0.08 + 0.14 * range
    } else {
        0.14 + 0.22 * range
    };
    let sigma_t = 0.03 + 0.05 * range;
    let cov = Cov2::polar(theta, sigma_r * sigma_r, sigma_t * sigma_t);
    Some((world, cov, range, bearing))
}

/// Optional soft prior for one ball loaded at runtime (no recompile needed).
#[derive(Clone, Copy, Debug, PartialEq)]
pub(super) struct PriorBall {
    pub pos: Point,
}

/// Optional on-site soft prior loaded from `/root/phase2-inbox/prior.toml`
/// (especially useful for Round 2 once the layout becomes known!).
///
/// Always optional and 100% adaptable:
/// - Missing or empty file => 100% pure map-free Round-1 mode (unknown start,
///   unknown bucket location, unknown ball formation).
/// - `frame = arena` + `start` + `start_yaw` => also locks exact rotated 4-wall
///   arena geometry from frame 0.
/// - Rough/shifted ball or bucket coordinates => live YOLO / red vision snaps
///   Kalman tracks to exact positions immediately.
/// - Missing/moved prior balls or bucket => pruned cleanly by FOV negative
///   observation or wall-stall rejection.
#[derive(Clone, Debug, Default)]
pub(super) struct PriorPlan {
    pub balls: Vec<PriorBall>,
    pub bin: Option<Point>,
    pub exact_arena: Option<ExactArena>,
    pub order_bonus_m: Option<f64>,
    pub search_side: Option<i32>,
    pub warnings: Vec<String>,
}

impl PriorPlan {
    pub(super) fn is_empty(&self) -> bool {
        self.balls.is_empty()
            && self.bin.is_none()
            && self.exact_arena.is_none()
            && self.search_side.is_none()
    }

    pub(super) fn parse(text: &str) -> Self {
        let mut plan = Self::default();
        let mut arena_frame = false;
        let mut start_x_mm = 1200.0_f64;
        let mut start_y_mm = 2220.0_f64;
        let mut start_heading_deg = 0.0_f64;
        let mut has_start = false;
        let mut raw_bin: Option<(f64, f64, usize)> = None;
        let mut raw_balls: Vec<(f64, f64, usize)> = Vec::new();

        for (line_no, raw_line) in text.lines().enumerate() {
            let line = raw_line.split('#').next().unwrap_or("").trim();
            if line.is_empty() {
                continue;
            }
            let Some((raw_key, raw_val)) = line.split_once('=').or_else(|| line.split_once(':'))
            else {
                plan.warnings
                    .push(format!("line {}: missing '='", line_no + 1));
                continue;
            };
            let key = raw_key.trim().to_ascii_lowercase();
            let clean = raw_val.replace(['[', ']', '(', ')', '"', '\''], " ");
            let toks: Vec<&str> = clean
                .split(|c: char| c == ',' || c.is_whitespace())
                .filter(|s| !s.is_empty())
                .collect();
            if toks.is_empty() {
                continue;
            }
            match key.as_str() {
                "frame" => match toks[0].to_ascii_lowercase().as_str() {
                    "arena" | "map" | "field" => arena_frame = true,
                    "robot" | "car" => arena_frame = false,
                    other => plan
                        .warnings
                        .push(format!("line {}: unknown frame '{other}'", line_no + 1)),
                },
                "start" | "robot_start" => {
                    if toks.len() >= 2 {
                        if let (Ok(x), Ok(y)) = (toks[0].parse::<f64>(), toks[1].parse::<f64>()) {
                            if x.is_finite() && y.is_finite() {
                                start_x_mm = x;
                                start_y_mm = y;
                                has_start = true;
                            }
                        }
                    }
                    if let Some(h) = toks.get(2) {
                        if let Some(deg) = parse_heading_deg(h) {
                            start_heading_deg = deg;
                        }
                    }
                }
                "start_yaw" | "start_heading" | "heading" | "yaw" => {
                    if let Some(deg) = parse_heading_deg(toks[0]) {
                        start_heading_deg = deg;
                    } else {
                        plan.warnings
                            .push(format!("line {}: invalid heading '{}'", line_no + 1, toks[0]));
                    }
                }
                "order_weight" | "order_weight_mm" | "order_bonus_mm" => {
                    if let Ok(mm) = toks[0].parse::<f64>() {
                        if mm.is_finite() {
                            plan.order_bonus_m = Some((mm * 0.001).clamp(0.0, 1.50));
                        }
                    }
                }
                "search_first" | "scan_first" => match toks[0].to_ascii_lowercase().as_str() {
                    "left" | "l" => plan.search_side = Some(-1),
                    "right" | "r" => plan.search_side = Some(1),
                    _ => {}
                },
                "bin" | "bucket" | "red_bin" | "target_bin" | "left_bin" | "bin_left"
                | "right_bin" | "bin_right" => {
                    if matches!(
                        toks[0].to_ascii_lowercase().as_str(),
                        "none" | "off" | "absent" | "false"
                    ) {
                        continue;
                    }
                    if toks.len() >= 2 {
                        if let (Ok(a), Ok(b)) = (toks[0].parse::<f64>(), toks[1].parse::<f64>()) {
                            if a.is_finite() && b.is_finite() {
                                raw_bin = Some((a, b, line_no + 1));
                            }
                        }
                    }
                }
                "ball" | "balls" => {
                    if toks.len() >= 2 {
                        if let (Ok(a), Ok(b)) = (toks[0].parse::<f64>(), toks[1].parse::<f64>()) {
                            if a.is_finite() && b.is_finite() && raw_balls.len() < 16 {
                                raw_balls.push((a, b, line_no + 1));
                            }
                        } else {
                            plan.warnings
                                .push(format!("line {}: invalid ball coordinates", line_no + 1));
                        }
                    }
                }
                other => {
                    plan.warnings
                        .push(format!("line {}: ignored key '{other}'", line_no + 1));
                }
            }
        }

        let exact = if arena_frame && has_start {
            Some(ExactArena::from_start_mm(
                start_x_mm,
                start_y_mm,
                start_heading_deg,
            ))
        } else if arena_frame {
            Some(ExactArena::from_start_mm(
                start_x_mm,
                start_y_mm,
                start_heading_deg,
            ))
        } else {
            None
        };
        if arena_frame && has_start {
            plan.exact_arena = exact;
        }

        let to_robot = |a: f64, b: f64| -> Option<Point> {
            let p = if let Some(ex) = exact {
                ex.from_arena(a * 0.001, b * 0.001)
            } else {
                Point::new(a * 0.001, b * 0.001)
            };
            if p.x.is_finite() && p.y.is_finite() && p.norm() <= 3.60 {
                Some(p)
            } else {
                None
            }
        };

        if let Some((a, b, ln)) = raw_bin {
            if let Some(p) = to_robot(a, b) {
                plan.bin = Some(p);
            } else {
                plan.warnings.push(format!("line {ln}: bin out of range"));
            }
        }
        for (a, b, ln) in raw_balls {
            if let Some(pos) = to_robot(a, b) {
                plan.balls.push(PriorBall { pos });
            } else {
                plan.warnings
                    .push(format!("line {ln}: ball out of arena bounds"));
            }
        }
        plan
    }
}

fn parse_heading_deg(tok: &str) -> Option<f64> {
    match tok.to_ascii_lowercase().as_str() {
        "up" | "north" | "n" | "-y" => Some(0.0),
        "right" | "east" | "e" | "+x" | "x" => Some(90.0),
        "down" | "south" | "s" | "+y" | "y" => Some(180.0),
        "left" | "west" | "w" | "-x" => Some(-90.0),
        other => other.parse::<f64>().ok().filter(|v| v.is_finite()),
    }
}

#[derive(Clone, Copy, Debug)]
pub(super) struct BallTrack {
    pub pos: Point,
    pub cov: Cov2,
    pub hits: u32,
    pub misses: u32,
    pub last_seen_us: u64,
    pub active: bool,
    pub is_prior: bool,
    pub prior_order: Option<u8>,
}

impl Default for BallTrack {
    fn default() -> Self {
        Self {
            pos: Point::default(),
            cov: Cov2::iso(0.25),
            hits: 0,
            misses: 0,
            last_seen_us: 0,
            active: false,
            is_prior: false,
            prior_order: None,
        }
    }
}

/// World-frame multi-ball 2D Kalman map (supports optional soft runtime priors).
#[derive(Clone, Debug)]
pub(super) struct BallMap {
    tracks: [BallTrack; MAX_TRACKS],
    last_us: u64,
    pub order_bonus_m: f64,
}

impl Default for BallMap {
    fn default() -> Self {
        Self {
            tracks: [BallTrack::default(); MAX_TRACKS],
            last_us: 0,
            order_bonus_m: 0.65,
        }
    }
}

fn min_opt_order(a: Option<u8>, b: Option<u8>) -> Option<u8> {
    match (a, b) {
        (Some(x), Some(y)) => Some(x.min(y)),
        (Some(x), None) | (None, Some(x)) => Some(x),
        (None, None) => None,
    }
}

impl BallMap {
    pub(super) fn seed_prior_balls(&mut self, priors: &[PriorBall], order_bonus_m: Option<f64>) {
        if let Some(b) = order_bonus_m {
            self.order_bonus_m = b.clamp(0.0, 1.50);
        }
        for (i, pb) in priors.iter().enumerate() {
            if let Some(slot) = self.alloc_slot() {
                self.tracks[slot] = BallTrack {
                    pos: pb.pos,
                    cov: Cov2::iso(0.24 * 0.24),
                    hits: 0,
                    misses: 0,
                    last_seen_us: 0,
                    active: true,
                    is_prior: true,
                    prior_order: Some(i.min(250) as u8),
                };
            }
        }
    }

    pub(super) fn min_active_prior_order(&self) -> Option<u8> {
        self.tracks
            .iter()
            .filter(|t| t.active)
            .filter_map(|t| t.prior_order)
            .min()
    }

    pub(super) fn prior_rank_bonus(&self, order: Option<u8>, min_order: Option<u8>) -> f64 {
        let (Some(ord), Some(min_ord)) = (order, min_order) else {
            return 0.0;
        };
        match ord.saturating_sub(min_ord) {
            0 => self.order_bonus_m,
            1 => 0.35 * self.order_bonus_m,
            2 => 0.12 * self.order_bonus_m,
            _ => 0.0,
        }
    }

    /// Look up the closest active track near `pt` to inherit its soft prior rank.
    pub(super) fn prior_order_near(&self, pt: Point, radius_m: f64) -> Option<u8> {
        let mut best: Option<(f64, u8)> = None;
        for t in &self.tracks {
            if !t.active {
                continue;
            }
            let Some(ord) = t.prior_order else {
                continue;
            };
            let d = (t.pos - pt).norm();
            if d <= radius_m && best.is_none_or(|(bd, _)| d < bd) {
                best = Some((d, ord));
            }
        }
        best.map(|(_, ord)| ord)
    }

    /// Feed well-confirmed close balls into adaptive `ArenaBounds` so unknown
    /// starting poses quickly discover real wall positions.
    pub(super) fn observe_bounds(&self, pose: Pose, bounds: &mut ArenaBounds) {
        for t in &self.tracks {
            if t.active && t.hits >= 3 && (t.pos - pose.p).norm() <= 1.85 {
                bounds.observe_interior(t.pos, 0.06);
            }
        }
    }

    pub(super) fn active_count(&self) -> usize {
        self.tracks.iter().filter(|t| t.active).count()
    }

    pub(super) fn confirmed_count(&self) -> usize {
        self.tracks
            .iter()
            .filter(|t| t.active && t.hits >= 2)
            .count()
    }

    fn diffuse(&mut self, now_us: u64) {
        if self.last_us == 0 || now_us <= self.last_us {
            self.last_us = now_us;
            return;
        }
        let dt = ((now_us - self.last_us) as f64 * 1e-6).min(1.0);
        self.last_us = now_us;
        let q = 2.5e-4 * dt;
        for t in &mut self.tracks {
            if !t.active {
                continue;
            }
            t.cov.p00 = (t.cov.p00 + q).min(0.25);
            t.cov.p11 = (t.cov.p11 + q).min(0.25);
            if t.is_prior && t.hits == 0 {
                // Soft unvisited priors stay alive until sighted, picked, or
                // negatively observed as empty in central FOV.
                continue;
            }
            let age = now_us.saturating_sub(t.last_seen_us);
            if !t.is_prior && ((t.hits == 1 && age > 10_000_000) || age > 45_000_000) {
                t.active = false;
            }
        }
    }

    /// Fuse all ball detections from the current frame into the 2D Kalman map.
    pub(super) fn update(
        &mut self,
        now_us: u64,
        pose: Pose,
        omega: f64,
        detections: &[Detection],
        img_w: i32,
        img_h: i32,
        fx_640: f64,
        bin_positions: &[Point],
        allow_negative: bool,
    ) {
        self.diffuse(now_us);
        let mut matched = [false; MAX_TRACKS];

        for d in detections {
            let Some((z, r, _range, _bearing)) = project_ball(pose, d, img_w, img_h, fx_640) else {
                continue;
            };
            if bin_positions.iter().any(|&b| (z - b).norm() < 0.20) {
                continue;
            }
            let mut best: Option<(usize, f64)> = None;
            for (i, t) in self.tracks.iter().enumerate() {
                if !t.active {
                    continue;
                }
                let dx = z.x - t.pos.x;
                let dy = z.y - t.pos.y;
                let dist = dx.hypot(dy);
                let d2 = t.cov.mahalanobis_sq(r, dx, dy);
                let max_d = if t.is_prior && t.hits == 0 { 0.48 } else { 0.45 };
                if (d2 < 16.0 && dist < max_d) || dist < 0.20 {
                    let score = d2.min(dist * dist * 100.0);
                    if best.is_none_or(|(_, b)| score < b) {
                        best = Some((i, score));
                    }
                }
            }
            if let Some((idx, _)) = best {
                let t = &mut self.tracks[idx];
                let (nx, np) = t.cov.kalman_update(t.pos, z, r);
                t.pos = nx;
                t.cov = np;
                t.hits = t.hits.saturating_add(1);
                t.misses = 0;
                t.last_seen_us = now_us;
                matched[idx] = true;
            } else if let Some(slot) = self.alloc_slot() {
                self.tracks[slot] = BallTrack {
                    pos: z,
                    cov: r.add(Cov2::iso(0.02 * 0.02)),
                    hits: 1,
                    misses: 0,
                    last_seen_us: now_us,
                    active: true,
                    is_prior: false,
                    prior_order: None,
                };
                matched[slot] = true;
            }
        }

        // Negative observation: prune tracks (including stale/moved priors!)
        // that should be clearly visible in central FOV but were absent.
        if allow_negative && omega.abs() < 0.70 {
            for (i, t) in self.tracks.iter_mut().enumerate() {
                if !t.active || matched[i] {
                    continue;
                }
                let rel = pose.predict(t.pos);
                let fov_half = if t.is_prior && t.hits == 0 { 0.30 } else { 0.34 };
                if (0.22..=1.85).contains(&rel.range) && rel.bearing.abs() <= fov_half {
                    t.misses = t.misses.saturating_add(1);
                    let prune_at = if t.is_prior && t.hits == 0 {
                        3
                    } else if t.hits <= 1 {
                        2
                    } else {
                        4
                    };
                    if t.misses >= prune_at {
                        t.active = false;
                    }
                }
            }
        }

        // Merge duplicate tracks that converged within 11 cm while preserving
        // the lowest prior visiting order.
        for i in 0..MAX_TRACKS {
            if !self.tracks[i].active {
                continue;
            }
            for j in (i + 1)..MAX_TRACKS {
                if !self.tracks[j].active {
                    continue;
                }
                if (self.tracks[i].pos - self.tracks[j].pos).norm() < 0.11 {
                    let (keep, drop) = if self.tracks[i].hits >= self.tracks[j].hits {
                        (i, j)
                    } else {
                        (j, i)
                    };
                    let other = self.tracks[drop];
                    let (nx, np) = self.tracks[keep].cov.kalman_update(
                        self.tracks[keep].pos,
                        other.pos,
                        other.cov,
                    );
                    let keep_ord = self.tracks[keep].prior_order;
                    let other_ord = other.prior_order;
                    self.tracks[keep].pos = nx;
                    self.tracks[keep].cov = np;
                    self.tracks[keep].hits = self.tracks[keep].hits.saturating_add(other.hits);
                    self.tracks[keep].last_seen_us =
                        self.tracks[keep].last_seen_us.max(other.last_seen_us);
                    self.tracks[keep].is_prior |= other.is_prior;
                    self.tracks[keep].prior_order = min_opt_order(keep_ord, other_ord);
                    self.tracks[drop].active = false;
                }
            }
        }
    }

    fn alloc_slot(&self) -> Option<usize> {
        if let Some(i) = self.tracks.iter().position(|t| !t.active) {
            return Some(i);
        }
        self.tracks
            .iter()
            .enumerate()
            .min_by_key(|(_, t)| (t.is_prior, t.hits, t.last_seen_us))
            .map(|(i, _)| i)
    }

    pub(super) fn clear_near(&mut self, center: Point, radius_m: f64) {
        for t in &mut self.tracks {
            if t.active && (t.pos - center).norm() <= radius_m {
                t.active = false;
            }
        }
    }

    fn is_known_obstacle(t: &BallTrack, now_us: u64, max_age_us: u64) -> bool {
        if !t.active {
            return false;
        }
        if t.hits > 0 {
            return now_us.saturating_sub(t.last_seen_us) <= max_age_us;
        }
        t.is_prior
    }

    pub(super) fn point_clear_of_balls(&self, now_us: u64, pt: Point, min_r: f64) -> bool {
        self.tracks
            .iter()
            .filter(|t| Self::is_known_obstacle(t, now_us, 18_000_000))
            .all(|t| (t.pos - pt).norm() >= min_r)
    }

    pub(super) fn ball_behind(&self, pose: Pose, max_back: f64) -> bool {
        for t in &self.tracks {
            if !t.active || (t.hits == 0 && !t.is_prior) {
                continue;
            }
            let rel = pose.predict(t.pos);
            let dx = rel.range * rel.bearing.cos();
            let dy = rel.range * rel.bearing.sin();
            if dx <= 0.03 && dx >= -max_back && dy.abs() < 0.24 {
                return true;
            }
        }
        false
    }

    /// True if an observed (or prior-known) floor ball sits inside the robot's
    /// corner-sweep zone beside the chassis, where an immediate in-place spin
    /// could knock it.
    pub(super) fn has_side_ball(&self, pose: Pose) -> bool {
        for t in &self.tracks {
            if !t.active || (t.hits == 0 && !t.is_prior) {
                continue;
            }
            let rel = pose.predict(t.pos);
            let dx = rel.range * rel.bearing.cos();
            let dy = rel.range * rel.bearing.sin();
            if (-0.15..=0.18).contains(&dx) && (0.09..=0.24).contains(&dy.abs()) {
                return true;
            }
        }
        false
    }

    pub(super) fn close_front_ball(&self, pose: Pose, max_range: f64) -> Option<(Point, f64, f64)> {
        let mut best: Option<(Point, f64, f64, f64)> = None;
        for t in &self.tracks {
            if !t.active || t.hits == 0 {
                continue;
            }
            let rel = pose.predict(t.pos);
            let dx = rel.range * rel.bearing.cos();
            let dy = rel.range * rel.bearing.sin();
            if dx >= -0.02 && dx <= max_range && dy.abs() < 0.26 {
                if best.is_none_or(|(_, _, _, r)| rel.range < r) {
                    best = Some((t.pos, dx, dy, rel.range));
                }
            }
        }
        best.map(|(p, dx, dy, _)| (p, dx, dy))
    }

    /// Count how many camera-observed balls obstruct the corridor `pose -> target`.
    pub(super) fn corridor_blockers(
        &self,
        now_us: u64,
        pose: Pose,
        target: Point,
        clear_r: f64,
    ) -> u32 {
        let dist = (target - pose.p).norm();
        if dist < 0.25 {
            return 0;
        }
        let mut count = 0u32;
        for t in &self.tracks {
            if !Self::is_known_obstacle(t, now_us, 20_000_000) || (t.pos - target).norm() < 0.16 {
                continue;
            }
            let (s, perp) = seg_proj_perp(pose.p, target, t.pos);
            if s > -0.02 && s < dist - 0.14 && perp < clear_r {
                count += 1;
            }
        }
        count
    }

    /// Compute a wall-safe 2D bypass waypoint from `pose.p` toward `goal`,
    /// routing around any blocking balls in `BallMap` (and any avoided buckets).
    /// Returns `(waypoint, is_detour, blocked_by_ball, obstacle_pos)`.
    pub(super) fn plan_waypoint(
        &self,
        now_us: u64,
        pose: Pose,
        goal: Point,
        ignore_ball: Option<Point>,
        avoid_bins: &[Point],
        bounds: ArenaBounds,
        extra_clear: f64,
    ) -> (Point, bool, bool, Option<Point>) {
        const OBSTACLE_MAX_AGE_US: u64 = 18_000_000;
        let ab = goal - pose.p;
        let len = ab.norm();
        if len < 0.18 {
            return (goal, false, false, None);
        }

        let mut blocker: Option<(Point, f64, f64, bool)> = None;
        for t in &self.tracks {
            if !Self::is_known_obstacle(t, now_us, OBSTACLE_MAX_AGE_US) {
                continue;
            }
            if ignore_ball.is_some_and(|ig| (t.pos - ig).norm() < 0.24) {
                continue;
            }
            let r_req = BALL_CLEARANCE_M + extra_clear;
            let (s, perp) = seg_proj_perp(pose.p, goal, t.pos);
            if s > -0.04 && s < len - 0.14 && perp < r_req {
                if blocker.is_none_or(|(_, _, bs, _)| s < bs) {
                    blocker = Some((t.pos, BALL_CLEARANCE_M, s, true));
                }
            }
        }
        for &bp in avoid_bins {
            if (bp - goal).norm() < 0.24 {
                continue;
            }
            let r_req = BIN_CLEARANCE_M + extra_clear;
            let (s, perp) = seg_proj_perp(pose.p, goal, bp);
            // Only detour around a bucket that is genuinely AHEAD along our
            // path (s > 0.08), never one sitting beside/behind us after a drop.
            if s > 0.08 && s < len - 0.14 && perp < r_req {
                if blocker.is_none_or(|(_, _, bs, _)| s < bs) {
                    blocker = Some((bp, BIN_CLEARANCE_M, s, false));
                }
            }
        }

        let Some((obs, obs_r, _, is_ball)) = blocker else {
            return (goal, false, false, None);
        };

        let u = Point::new(ab.x / len, ab.y / len);
        let n = Point::new(-u.y, u.x);
        let off1 = obs_r + 0.11;
        let off2 = obs_r + 0.16;
        let cands = [
            obs + n * off1,
            obs - n * off1,
            obs + n * off2 - u * 0.08,
            obs - n * off2 - u * 0.08,
        ];

        let mut best_pt = cands[0];
        let mut best_cost = f64::INFINITY;
        let center = bounds.center();
        for c in cands {
            let mut cost = (c - pose.p).norm() + (goal - c).norm();
            if bounds.exact.is_none() {
                // When arena walls aren't pre-specified (Round 1 blind start),
                // prefer detouring toward the interior of the observed arena.
                cost += 0.25 * (c - center).norm();
            }
            let wm = bounds.wall_margin(c);
            if wm < 0.175 {
                cost += 24.0 + 60.0 * (0.175 - wm);
            } else if wm < 0.23 {
                cost += 2.0 + 18.0 * (0.23 - wm);
            }
            let mid = Point::new(0.5 * (pose.p.x + c.x), 0.5 * (pose.p.y + c.y));
            let wm_mid = bounds.wall_margin(mid);
            if wm_mid < 0.165 {
                cost += 18.0 + 45.0 * (0.165 - wm_mid);
            } else if wm_mid < 0.21 {
                cost += 1.5 + 12.0 * (0.21 - wm_mid);
            }
            let seg_len = (c - pose.p).norm();
            for t in &self.tracks {
                if !Self::is_known_obstacle(t, now_us, OBSTACLE_MAX_AGE_US)
                    || ignore_ball.is_some_and(|ig| (t.pos - ig).norm() < 0.24)
                {
                    continue;
                }
                if (c - t.pos).norm() < BALL_CLEARANCE_M {
                    cost += 20.0;
                }
                let (s, perp) = seg_proj_perp(pose.p, c, t.pos);
                if s > 0.02 && s < seg_len - 0.04 && perp < BALL_CLEARANCE_M - 0.02 {
                    cost += 18.0;
                }
            }
            for &bp in avoid_bins {
                if (c - bp).norm() < BIN_CLEARANCE_M {
                    cost += 22.0;
                }
                let (s, perp) = seg_proj_perp(pose.p, c, bp);
                if s > 0.02 && s < seg_len - 0.04 && perp < BIN_CLEARANCE_M - 0.02 {
                    cost += 20.0;
                }
            }
            if cost < best_cost {
                best_cost = cost;
                best_pt = c;
            }
        }
        (bounds.clamp_safe(best_pt, 0.19), true, is_ball, Some(obs))
    }

    pub(super) fn best_target(
        &self,
        now_us: u64,
        pose: Pose,
        bin_positions: &[Point],
    ) -> Option<Point> {
        let valid = |t: &BallTrack| {
            t.active && bin_positions.iter().all(|&b| (t.pos - b).norm() >= 0.22)
        };
        let has_confirmed = self.tracks.iter().any(|t| valid(t) && t.hits >= 2);
        let min_hits = if has_confirmed { 2 } else { 1 };
        let min_order = self.min_active_prior_order();
        self.tracks
            .iter()
            .filter(|t| valid(t) && (t.hits >= min_hits || t.is_prior))
            .min_by(|a, b| {
                let score = |t: &BallTrack| {
                    let p = pose.predict(t.pos);
                    let blocks = self.corridor_blockers(now_us, pose, t.pos, 0.24) as f64;
                    let order_bonus = if blocks == 0.0 {
                        self.prior_rank_bonus(t.prior_order, min_order)
                    } else {
                        0.0
                    };
                    p.range + 0.25 * p.bearing.abs() + 0.80 * blocks - order_bonus
                };
                score(a).total_cmp(&score(b))
            })
            .map(|t| t.pos)
    }
}

const MAX_BIN_CANDS: usize = 4;

/// World-frame 2D Kalman hypothesis for the single red bucket.
#[derive(Clone, Copy, Debug)]
pub(super) struct BinCandidate {
    pub active: bool,
    pub pos: Point,
    pub cov: Cov2,
    pub observations: u32,
    pub max_area: f32,
    pub confirmed: bool,
    pub anchored: bool,
    pub is_prior: bool,
    pub rejected: bool,
    pub last_seen_us: u64,
    pub visible: Option<BucketResult>,
    disagree_streak: u32,
    misses: u32,
}

impl Default for BinCandidate {
    fn default() -> Self {
        Self {
            active: false,
            pos: Point::default(),
            cov: Cov2::iso(0.35 * 0.35),
            observations: 0,
            max_area: 0.0,
            confirmed: false,
            anchored: false,
            is_prior: false,
            rejected: false,
            last_seen_us: 0,
            visible: None,
            disagree_streak: 0,
            misses: 0,
        }
    }
}

impl BinCandidate {
    fn fuse(
        &mut self,
        z: Point,
        cov_r: Cov2,
        r: BucketResult,
        now_us: u64,
        confirm_frames: u32,
        allow_relock: bool,
    ) {
        self.active = true;
        self.rejected = false;
        self.visible = Some(r);
        self.last_seen_us = now_us;
        self.misses = 0;
        self.max_area = self.max_area.max(r.area_ratio);
        if self.observations == 0 {
            self.pos = z;
            self.cov = cov_r;
            self.observations = 1;
            self.disagree_streak = 0;
            self.confirmed = self.observations >= confirm_frames;
            return;
        }
        let dist = (z - self.pos).norm();
        let d2 = self.cov.mahalanobis_sq(cov_r, z.x - self.pos.x, z.y - self.pos.y);
        if !self.confirmed && !self.anchored && dist > 0.70 {
            self.pos = z;
            self.cov = cov_r;
            self.observations = 1;
            self.disagree_streak = 0;
            return;
        }
        if d2 <= 36.0 || dist <= 0.78 {
            let (nx, np) = self.cov.kalman_update(self.pos, z, cov_r);
            self.pos = nx;
            self.cov = np;
            self.observations = self.observations.saturating_add(1);
            self.disagree_streak = 0;
            if self.observations >= confirm_frames {
                self.confirmed = true;
            }
        } else if r.area_ratio >= 0.12
            || (allow_relock && (r.area_ratio >= 0.020 || (r.y <= 4 && r.w >= 45)))
        {
            // Unmistakable close red bucket (or active scan re-acquisition of a
            // top-cropped bucket after cumulative wheel slip): softly re-anchor
            // after 2 consistent frames so we NEVER spin past the real bucket!
            self.disagree_streak = self.disagree_streak.saturating_add(1);
            if self.disagree_streak >= 2 {
                self.pos = z;
                self.cov = cov_r;
                self.observations = self.observations.max(confirm_frames);
                self.confirmed = true;
                self.disagree_streak = 0;
            }
        }
    }

    fn anchor_at_drop(&mut self, pose: Pose, now_us: u64) -> Point {
        let z = pose.p + Point::polar(DROP_REACH_M, pose.yaw);
        let r = Cov2::iso(0.05 * 0.05);
        self.active = true;
        self.rejected = false;
        self.last_seen_us = now_us;
        self.misses = 0;
        let shift = if self.confirmed {
            let err = self.pos - z;
            if err.norm() <= 0.45 {
                let s = err * 0.45;
                let (nx, np) = self.cov.kalman_update(self.pos, z + s, r);
                self.pos = nx;
                self.cov = np;
                s
            } else {
                self.pos = z;
                self.cov = r;
                Point::default()
            }
        } else {
            self.pos = z;
            self.cov = r;
            self.confirmed = true;
            self.observations = self.observations.max(2);
            Point::default()
        };
        self.anchored = true;
        shift
    }
}

/// Multi-hypothesis 2D Kalman tracker for a single red bucket located anywhere
/// inside the 2.4 m x 2.4 m arena.
///
/// - Round 1 (no prior): starts with zero hardcoded location hints, discovers
///   red candidates across the arena, rejects distant/wall-blocked red doors,
///   and locks permanently onto the real bucket after drop #1.
/// - Round 2 (with `prior.toml`): seeds the known `bin` position as a soft
///   prior so ball #1 dashes straight home without scanning, while still
///   adapting if the bucket shifted or was moved.
#[derive(Clone, Copy, Debug, Default)]
pub(super) struct SingleBin {
    pub cands: [BinCandidate; MAX_BIN_CANDS],
    pub active_idx: Option<usize>,
}

impl SingleBin {
    pub(super) fn new() -> Self {
        Self::default()
    }

    /// Seed an optional Round-2 soft prior for the single red bucket.
    pub(super) fn seed_prior(&mut self, pos: Point) {
        self.cands[0] = BinCandidate {
            active: true,
            pos,
            cov: Cov2::iso(0.28 * 0.28),
            observations: 0,
            max_area: 0.0,
            confirmed: false,
            anchored: false,
            is_prior: true,
            rejected: false,
            last_seen_us: 0,
            visible: None,
            disagree_streak: 0,
            misses: 0,
        };
        self.active_idx = Some(0);
    }

    pub(super) fn anchored_idx(&self) -> Option<usize> {
        self.cands.iter().position(|c| c.active && c.anchored)
    }

    pub(super) fn is_anchored(&self) -> bool {
        self.anchored_idx().is_some()
    }

    pub(super) fn active_slot(&self) -> Option<&BinCandidate> {
        let idx = self.anchored_idx().or(self.active_idx)?;
        let c = &self.cands[idx];
        (c.active && !c.rejected).then_some(c)
    }

    pub(super) fn confirmed_pos(&self) -> Option<Point> {
        self.active_slot().and_then(|c| c.confirmed.then_some(c.pos))
    }

    pub(super) fn active_goal(&self) -> Option<Point> {
        self.active_slot().map(|c| c.pos)
    }

    pub(super) fn active_visible(&self) -> Option<BucketResult> {
        self.active_slot().and_then(|c| c.visible)
    }

    pub(super) fn confirmed_positions(&self) -> ([Point; 1], usize) {
        if let Some(p) = self.confirmed_pos() {
            ([p], 1)
        } else {
            ([Point::default()], 0)
        }
    }

    pub(super) fn visible_regions(&self) -> [Option<BucketResult>; MAX_BIN_CANDS] {
        let mut out = [None; MAX_BIN_CANDS];
        for (i, c) in self.cands.iter().enumerate() {
            if c.active && !c.rejected {
                out[i] = c.visible;
            }
        }
        out
    }

    fn alloc_slot(&self) -> Option<usize> {
        if let Some(i) = self.cands.iter().position(|c| !c.active && !c.rejected) {
            return Some(i);
        }
        if let Some(i) = self.cands.iter().position(|c| !c.active) {
            return Some(i);
        }
        self.cands
            .iter()
            .enumerate()
            .filter(|(_, c)| !c.anchored)
            .min_by_key(|(_, c)| (c.is_prior, c.confirmed, c.observations, c.last_seen_us))
            .map(|(i, _)| i)
    }

    /// Observe all red connected components in the current frame without ever
    /// teleporting `odom.pose`.
    pub(super) fn observe(
        &mut self,
        now_us: u64,
        pose: Pose,
        omega: f64,
        red_regions: &[BucketResult],
        img_w: i32,
        img_h: i32,
        fx_640: f64,
        bounds: ArenaBounds,
        confirm_frames: u32,
        returning: bool,
        scanning: bool,
    ) {
        for c in &mut self.cands {
            c.visible = None;
        }

        // Once drop #1 has anchored the real single bucket, only track red blobs
        // consistent with it so distant red doors can never hijack balls #2..#10.
        // Still allow an unmistakable nearby red bucket (area >= 0.12) while
        // returning (or >= 0.08 while scanning) to re-lock after wheel slip.
        if let Some(aidx) = self.anchored_idx() {
            self.active_idx = Some(aidx);
            let anchor_pos = self.cands[aidx].pos;
            let mut best: Option<(f64, BucketResult, Point, Cov2)> = None;
            for &r in red_regions {
                let Some((z, cov_r, range, _)) = project_bin(pose, r, img_w, img_h, fx_640) else {
                    continue;
                };
                let close_strong = r.area_ratio >= 0.20;
                if !bounds.is_plausible_bin(z, range, close_strong) {
                    continue;
                }
                if r.area_ratio < 0.28
                    && self
                        .cands
                        .iter()
                        .any(|c| c.rejected && (z - c.pos).norm() <= 0.85)
                {
                    continue;
                }
                let dist = (z - anchor_pos).norm();
                let clear_bin = r.area_ratio >= 0.020 || (r.y <= 4 && r.w >= 45);
                let gate = if returning && r.area_ratio >= 0.12 {
                    1.85
                } else if scanning && clear_bin {
                    1.55
                } else if close_strong {
                    1.35
                } else {
                    0.85
                };
                if dist <= gate && best.is_none_or(|(b, _, _, _)| dist < b) {
                    best = Some((dist, r, z, cov_r));
                }
            }
            if let Some((_, r, z, cov_r)) = best {
                self.cands[aidx].fuse(z, cov_r, r, now_us, confirm_frames, scanning);
            }
            return;
        }

        // Pre-anchor discovery: associate red blobs to up to 4 world hypotheses.
        for &r in red_regions {
            let Some((z, cov_r, range, _)) = project_bin(pose, r, img_w, img_h, fx_640) else {
                continue;
            };
            let close_strong = r.area_ratio >= 0.22;
            if !bounds.is_plausible_bin(z, range, close_strong) {
                continue;
            }
            // Skip blobs matching a previously wall-rejected red door (unless
            // unmistakable full-frame bucket right against the bumper).
            if r.area_ratio < 0.30
                && self
                    .cands
                    .iter()
                    .any(|c| c.rejected && (z - c.pos).norm() <= 0.75)
            {
                continue;
            }

            let mut best_match: Option<(usize, f64)> = None;
            for (i, c) in self.cands.iter().enumerate() {
                if !c.active || c.rejected {
                    continue;
                }
                let dist = (z - c.pos).norm();
                let d2 = c.cov.mahalanobis_sq(cov_r, z.x - c.pos.x, z.y - c.pos.y);
                let gate = if close_strong && returning && self.active_idx == Some(i) {
                    1.45
                } else {
                    0.85
                };
                if dist <= gate || (d2 <= 36.0 && dist <= 1.15) {
                    if best_match.is_none_or(|(_, bd)| dist < bd) {
                        best_match = Some((i, dist));
                    }
                }
            }
            if let Some((idx, _)) = best_match {
                self.cands[idx].fuse(z, cov_r, r, now_us, confirm_frames, scanning);
            } else if let Some(slot) = self.alloc_slot() {
                let mut c = BinCandidate::default();
                c.fuse(z, cov_r, r, now_us, confirm_frames, scanning);
                self.cands[slot] = c;
            }
        }

        // Negative observation for unanchored/unconfirmed candidates (including
        // stale Round-2 priors if the bucket was actually moved!).
        if omega.abs() < 0.65 {
            for (i, c) in self.cands.iter_mut().enumerate() {
                if !c.active || c.rejected || c.anchored || c.visible.is_some() {
                    continue;
                }
                let rel = pose.predict(c.pos);
                if (0.35..=1.65).contains(&rel.range) && rel.bearing.abs() <= 0.28 {
                    c.misses = c.misses.saturating_add(1);
                    let prune_at = if c.is_prior && c.observations == 0 {
                        6
                    } else if !c.confirmed {
                        5
                    } else {
                        10
                    };
                    if c.misses >= prune_at {
                        c.active = false;
                        c.rejected = true;
                        if self.active_idx == Some(i) {
                            self.active_idx = None;
                        }
                    }
                }
            }
        }

        // If no active target yet (or active disappeared), select the best seen candidate.
        if self.active_slot().is_none() {
            let _ = self.select_best(pose, &bounds);
        } else if !returning {
            // While still hunting ball #1, keep active_idx pointed at the best
            // overall bucket hypothesis discovered so far.
            let _ = self.select_best(pose, &bounds);
        }
    }

    /// Rank all non-rejected red-bucket hypotheses and select the most plausible
    /// real bucket inside the arena.
    pub(super) fn select_best(&mut self, pose: Pose, bounds: &ArenaBounds) -> Option<Point> {
        if let Some(aidx) = self.anchored_idx() {
            self.active_idx = Some(aidx);
            return Some(self.cands[aidx].pos);
        }
        let best = self
            .cands
            .iter()
            .enumerate()
            .filter(|(_, c)| c.active && !c.rejected)
            .min_by(|(_, a), (_, b)| {
                let score = |c: &BinCandidate| {
                    let dist = (c.pos - pose.p).norm();
                    let prior_bonus = if c.is_prior { -1.25 } else { 0.0 };
                    let conf_bonus = if c.confirmed { -0.35 } else { 0.0 };
                    let area_bonus = -3.2 * f64::from(c.max_area.min(0.35));
                    let obs_bonus = -0.10 * (c.observations.min(8) as f64);
                    let outside_pen = if bounds.wall_margin(c.pos) < -0.05 {
                        1.60
                    } else {
                        0.0
                    };
                    dist + prior_bonus + conf_bonus + area_bonus + obs_bonus + outside_pen
                };
                score(a).total_cmp(&score(b))
            })
            .map(|(i, c)| (i, c.pos));
        self.active_idx = best.map(|(i, _)| i);
        best.map(|(_, p)| p)
    }

    /// Blacklist the current unanchored hypothesis (e.g., red door behind a
    /// wall or empty prior spot) and immediately promote the next best one.
    pub(super) fn reject_active(&mut self, pose: Pose, bounds: &ArenaBounds) -> bool {
        if self.is_anchored() {
            return false;
        }
        let Some(idx) = self.active_idx else {
            return false;
        };
        self.cands[idx].active = false;
        self.cands[idx].rejected = true;
        self.cands[idx].visible = None;
        self.active_idx = None;
        let _ = self.select_best(pose, bounds);
        true
    }

    /// Anchor the single red bucket permanently at drop #1 (and softly refine
    /// odometry on subsequent drops). Clears any competing red-door hypotheses.
    pub(super) fn anchor_at_drop(&mut self, pose: Pose, now_us: u64) -> Point {
        let idx = self
            .anchored_idx()
            .or(self.active_idx)
            .or_else(|| self.alloc_slot())
            .unwrap_or(0);
        let shift = self.cands[idx].anchor_at_drop(pose, now_us);
        for (i, c) in self.cands.iter_mut().enumerate() {
            if i != idx {
                c.active = false;
                c.visible = None;
            }
        }
        self.active_idx = Some(idx);
        shift
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum HuntAction {
    Brake,
    Drive(i32, i32),
    /// Short sub-frame timed wheel pulse (`left, right, duration_ms`) followed
    /// immediately by brake — breaks static friction cleanly while rotating
    /// only 1.5°–4° for crisp final alignment without oscillation.
    Pulse(i32, i32, u16),
    Pick,
    Release,
    Done,
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum Phase {
    SeekBall,
    ChaseBall,
    ReturnToBin,
    PostDropBackoff,
    PostDropTurn,
    Explore,
    Complete,
}

#[derive(Clone, Copy, Debug)]
pub(super) struct SensorFrame<'a> {
    pub stamp_us: u64,
    pub now_us: u64,
    pub w: i32,
    pub h: i32,
    pub balls: &'a [Detection],
    pub red_regions: &'a [BucketResult],
    pub encoder_valid: bool,
    pub pose: Pose,
    pub speed: f64,
    pub omega: f64,
    pub stopped: bool,
    pub step_ds: f64,
    pub step_dyaw: f64,
}

/// Physical forward-stall unstick: ONLY activates when commanding forward drive
/// after having moved >= 4 cm and both wheels physically stop (< 6 mm/s) for
/// 0.85 s. Backs up briefly (0.55 s) then turns toward the arena interior.
#[derive(Default)]
struct StallUnstick {
    last_us: u64,
    travel: f64,
    quiet_us: u64,
    reverse_until: u64,
    turn_until: u64,
    turn_dir: i32,
}

impl StallUnstick {
    fn reset_watch(&mut self) {
        self.last_us = 0;
        self.travel = 0.0;
        self.quiet_us = 0;
    }

    fn active_action(&mut self, v: &SensorFrame<'_>, backward_spd: i32, turn_spd: i32) -> Option<HuntAction> {
        if self.reverse_until != 0 {
            if v.now_us < self.reverse_until {
                return Some(HuntAction::Drive(-backward_spd, -backward_spd));
            }
            self.reverse_until = 0;
            return Some(HuntAction::Brake);
        }
        if self.turn_until != 0 {
            if v.now_us < self.turn_until {
                let d = self.turn_dir * turn_spd;
                return Some(HuntAction::Drive(d, -d));
            }
            self.turn_until = 0;
            return Some(HuntAction::Brake);
        }
        None
    }

    fn check_blocked(&mut self, v: &SensorFrame<'_>, action: HuntAction, track_mm: i32) -> bool {
        if !v.encoder_valid || !matches!(action, HuntAction::Drive(l, r) if l > 0 && r > 0) {
            self.reset_watch();
            return false;
        }
        let dt = v.now_us.saturating_sub(self.last_us);
        self.last_us = v.now_us;
        if dt == 0 || dt > 250_000 {
            self.travel = 0.0;
            self.quiet_us = 0;
            return false;
        }
        let wheel = v.step_ds.abs() + v.step_dyaw.abs() * f64::from(track_mm) * 0.0005;
        if wheel > 0.006 * dt as f64 * 1e-6 {
            self.travel += v.step_ds.max(0.0);
            self.quiet_us = 0;
        } else if self.travel >= 0.04 {
            self.quiet_us += dt;
        }
        self.quiet_us >= 850_000
    }
}

#[derive(Clone, Copy)]
struct LiveBall {
    index: usize,
    pos: Point,
    range: f64,
    bearing: f64,
}

pub(super) struct HuntController {
    t: Tune,
    cfg: Config,
    pub phase: Phase,
    pub deposited: u32,
    pub target_balls: u32,
    pub balls: BallMap,
    pub bins: SingleBin,
    pub bounds: ArenaBounds,
    stall: StallUnstick,
    tracker: BallTracker,
    pub estimate: Option<Estimate>,
    search_side: i32,
    scan_turned: f64,
    phase_dist: f64,
    phase_start_us: u64,
    chase_misses: u32,
    brake_frames: u32,
    backup_frames: u32,
    bin_miss_frames: u32,
    bin_scan_mode: bool,
    active_detour: Option<(Point, u64)>,
    align_stall_frames: u32,
    align_last_sign: i32,
    align_flip_count: u32,
    creep_stall_frames: u32,
    last_fine_pivot: bool,
    pub fx_est: f64,
    prev_flow: Option<(f64, u64, bool)>,
    explore_count: u32,
    backoff_goal_m: f64,
    pre_return_backoff_m: f64,
    turn_goal_rad: f64,
    turn_dir: i32,
    return_stall_count: u8,
    pub preview: f32,
}

impl HuntController {
    pub(super) fn new(t: Tune, cfg: Config, target_balls: u32) -> Self {
        Self {
            t,
            cfg,
            phase: Phase::SeekBall,
            deposited: 0,
            target_balls,
            balls: BallMap::default(),
            bins: SingleBin::new(),
            bounds: ArenaBounds::default(),
            stall: StallUnstick::default(),
            tracker: BallTracker::default(),
            estimate: None,
            search_side: -1,
            scan_turned: 0.0,
            phase_dist: 0.0,
            phase_start_us: 0,
            chase_misses: 0,
            brake_frames: 0,
            backup_frames: 0,
            bin_miss_frames: 0,
            bin_scan_mode: false,
            active_detour: None,
            align_stall_frames: 0,
            align_last_sign: 0,
            align_flip_count: 0,
            creep_stall_frames: 0,
            last_fine_pivot: false,
            fx_est: FX_640,
            prev_flow: None,
            explore_count: 0,
            backoff_goal_m: 0.16,
            pre_return_backoff_m: 0.0,
            turn_goal_rad: 0.0,
            turn_dir: 1,
            return_stall_count: 0,
            preview: 0.0,
        }
    }

    pub(super) fn apply_prior(&mut self, plan: &PriorPlan) {
        if let Some(ex) = plan.exact_arena {
            self.bounds.set_exact(ex);
        }
        if let Some(bp) = plan.bin {
            self.bins.seed_prior(bp);
        }
        if !plan.balls.is_empty() {
            self.balls
                .seed_prior_balls(&plan.balls, plan.order_bonus_m);
        } else if let Some(b) = plan.order_bonus_m {
            self.balls.order_bonus_m = b.clamp(0.0, 1.50);
        }
        if let Some(side) = plan.search_side {
            self.search_side = side;
        } else if let Some(first) = plan.balls.first() {
            self.search_side = if first.pos.y >= 0.0 { -1 } else { 1 };
        }
    }

    pub(super) fn active_bin_goal(&self) -> Option<Point> {
        self.bins.active_goal()
    }

    pub(super) fn active_red(&self) -> Option<BucketResult> {
        self.bins.active_visible()
    }

    /// True when the vision pipeline can skip YOLO to maximize red-bin servo rate.
    pub(super) fn skip_yolo_for_close_bin(&self) -> bool {
        self.phase == Phase::ReturnToBin
            && self
                .bins
                .active_visible()
                .is_some_and(|r| r.area_ratio >= 0.35)
    }

    pub(super) fn on_camera_braked(&mut self) {
        self.stall.reset_watch();
        self.tracker.reset();
        self.estimate = None;
        self.preview = 0.0;
        self.reset_align();
    }

    /// Asymmetric speed scale:
    /// - Outbound (`SeekBall`/`ChaseBall`): controlled calibrated `base` scale
    ///   (slow & accurate so pickup never overshoots or scatters balls).
    /// - Return (`ReturnToBin`, clear straight dash): boost up to 100% (~150 RPM)
    ///   when driving straight toward the red bucket without detours,
    ///   tapering smoothly back to `base` before `area_brake`.
    pub(super) fn drive_scale(&self, left: i32, right: i32, pose: Pose) -> i32 {
        let base = self.cfg.motor.speed_scale;
        if self.phase != Phase::ReturnToBin
            || self.active_detour.is_some()
            || left <= 0
            || right <= 0
            || (left - right).abs() > 16
            || self.bounds.wall_margin(pose.p) < 0.28
        {
            return base;
        }
        let straight = ((left.min(right) - 65) as f32 / 35.0).clamp(0.0, 1.0);
        if straight <= 0.0 {
            return base;
        }
        if let Some(red) = self.bins.active_visible() {
            let brake = self.cfg.bucket.area_brake.max(0.10);
            // Full boost up to 30% of area_brake, tapering to base at 75% of area_brake.
            let far = ((0.75 * brake - red.area_ratio) / (0.45 * brake)).clamp(0.0, 1.0);
            return base + ((100 - base) as f32 * straight * far).round() as i32;
        }
        // Also dash fast toward a confirmed/prior bucket when far away (> 0.90 m) on a clear straight line.
        if let Some(bp) = self
            .bins
            .confirmed_pos()
            .or_else(|| self.bins.active_slot().and_then(|c| c.is_prior.then_some(c.pos)))
        {
            let rel = pose.predict(bp);
            if rel.range > 0.90 && rel.bearing.abs() < 0.18 {
                let far = ((rel.range - 0.90) / 0.50).clamp(0.0, 1.0) as f32;
                let max_blind = base.max(88);
                return base + ((max_blind - base) as f32 * straight * far).round() as i32;
            }
        }
        base
    }

    /// Called right after the arm completes a pick cycle.
    /// `held`: false ONLY if claw readback positively confirmed empty jaw (`Missed`).
    pub(super) fn after_pick(&mut self, pose: Pose, now_us: u64, held: bool) {
        self.stall = StallUnstick::default();
        self.tracker.reset();
        self.estimate = None;
        self.preview = 0.0;
        self.chase_misses = 0;
        self.brake_frames = 0;
        self.backup_frames = 0;
        self.scan_turned = 0.0;
        self.bin_miss_frames = 0;
        self.bin_scan_mode = false;
        self.active_detour = None;
        self.creep_stall_frames = 0;
        self.return_stall_count = 0;
        self.reset_align();
        self.phase_start_us = now_us;
        self.phase_dist = 0.0;

        if held {
            let grab_pt = pose.p + Point::polar(GRAB_REACH_M, pose.yaw);
            self.bounds.observe_interior(grab_pt, 0.06);
            self.balls.clear_near(grab_pt, 0.22);
            // If an adjacent ball sits inside our in-place turn sweep zone and
            // backing up 10 cm is safe, clear it before spinning toward the bin.
            let p_back = pose.p - Point::polar(0.12, pose.yaw);
            self.pre_return_backoff_m = if self.balls.has_side_ball(pose)
                && self.bounds.wall_margin(p_back) >= 0.18
                && !self.balls.ball_behind(pose, 0.28)
            {
                0.10
            } else {
                0.0
            };
            if self.bins.select_best(pose, &self.bounds).is_none() {
                // Unknown single bucket hasn't entered camera FOV yet:
                // spin 360° in place immediately rather than driving blind!
                self.bin_scan_mode = true;
                self.turn_dir = self.search_side;
            }
            self.phase = Phase::ReturnToBin;
        } else {
            self.pre_return_backoff_m = 0.0;
            self.phase = Phase::SeekBall;
        }
    }

    /// Called right after the arm opens over the bucket. Returns an optional
    /// soft odometry position correction derived from the anchored bucket.
    pub(super) fn after_release(&mut self, pose: Pose, now_us: u64) -> Point {
        self.deposited = self.deposited.saturating_add(1);
        let shift = self.bins.anchor_at_drop(pose, now_us);
        let corrected_pose = Pose {
            p: pose.p + shift,
            yaw: pose.yaw,
        };
        if let Some(bin_pos) = self.bins.active_goal() {
            self.bounds.observe_interior(bin_pos, 0.13);
            self.balls.clear_near(bin_pos, 0.22);
        }
        self.stall = StallUnstick::default();
        self.tracker.reset();
        self.estimate = None;
        self.preview = 0.0;
        self.brake_frames = 0;
        self.backup_frames = 0;
        self.scan_turned = 0.0;
        self.bin_miss_frames = 0;
        self.bin_scan_mode = false;
        self.active_detour = None;
        self.creep_stall_frames = 0;
        self.return_stall_count = 0;
        self.reset_align();
        self.phase_dist = 0.0;
        self.phase_start_us = now_us;
        if self.deposited >= self.target_balls {
            self.phase = Phase::Complete;
            return shift;
        }

        // Back straight away from the bucket rim (~16 cm) while keeping the arm
        // raised at the lift pose so folding to ready never knocks over the bucket.
        let p_back_check = corrected_pose.p - Point::polar(0.16, corrected_pose.yaw);
        let wall_tight = self.bounds.wall_margin(p_back_check) < 0.17;
        self.backoff_goal_m = if wall_tight { 0.08 } else { 0.16 };

        let (bpts, bn) = self.bins.confirmed_positions();
        if let Some(next_ball) = self.balls.best_target(now_us, corrected_pose, &bpts[..bn]) {
            let bearing = corrected_pose.predict(next_ball).bearing;
            self.turn_dir = if bearing >= 0.0 { -1 } else { 1 };
            self.turn_goal_rad = bearing.abs().max(1.25);
        } else {
            let to_center = corrected_pose.predict(self.bounds.center()).bearing;
            self.turn_dir = if to_center >= 0.0 { -1 } else { 1 };
            self.turn_goal_rad = to_center.abs().max(2.00);
        }
        self.phase = Phase::PostDropBackoff;
        shift
    }

    fn steer(&self, speed: i32, right: i32) -> HuntAction {
        let bias = if self.cfg.chassis.turn_reverse {
            -right
        } else {
            right
        };
        let speed = if speed > 0 {
            speed.min(100 - bias.abs())
        } else {
            speed
        };
        HuntAction::Drive(speed + bias, speed - bias)
    }

    fn steer_pulse(&self, right: i32, ms: u16) -> HuntAction {
        let bias = if self.cfg.chassis.turn_reverse {
            -right
        } else {
            right
        };
        HuntAction::Pulse(bias, -bias, ms)
    }

    fn reset_align(&mut self) {
        self.last_fine_pivot = false;
        self.align_stall_frames = 0;
        self.align_last_sign = 0;
        self.align_flip_count = 0;
    }

    /// Sub-frame micro-pulse fine alignment:
    /// - Large errors (>= 120 px): full-frame slew at `t.search`.
    /// - Small errors (< 120 px): timed `Pulse(l, r, ms)` at torque cleanly
    ///   above motor static friction (`22..32`) for `18..38 ms` + immediate
    ///   brake, eliminating single-frame overshoot and back-and-forth chatter.
    fn fine_pivot(
        &mut self,
        v: &SensorFrame<'_>,
        err_px: i32,
        dead_px: i32,
        fx: f64,
        ahead: f64,
    ) -> HuntAction {
        if self.last_fine_pivot {
            if v.step_dyaw.abs() < 0.004 {
                self.align_stall_frames = self.align_stall_frames.saturating_add(1);
            } else {
                self.align_stall_frames = 0;
            }
        }
        let abs_err = err_px.abs();
        let sign = err_px.signum();
        if self.align_last_sign != 0 && sign != 0 && sign == -self.align_last_sign {
            self.align_flip_count = self.align_flip_count.saturating_add(1).min(3);
            self.align_stall_frames = 0;
        }
        let x_pred = err_px as f64 + v.omega * (ahead + 0.145) * fx;

        if x_pred.abs() <= f64::from(dead_px)
            || (err_px as f64) * x_pred < 0.0
            || (abs_err < 120 && v.omega.abs() > 0.14)
        {
            self.last_fine_pivot = false;
            return HuntAction::Brake;
        }

        self.align_last_sign = sign;
        self.last_fine_pivot = true;

        if abs_err >= 120 {
            return self.steer(0, sign * self.t.search);
        }

        let err_rad = f64::from(abs_err) / fx.max(200.0);
        let mut ms = (err_rad * 380.0).round() as i32;
        if self.align_flip_count >= 1 {
            ms = ((ms * 72) / 100).clamp(18, 28);
        } else {
            ms = ms.clamp(20, 38);
        }
        if self.align_stall_frames >= 1 {
            ms = (ms + 7 * self.align_stall_frames as i32).min(44);
        }
        let turn_spd = if self.align_stall_frames >= 2 {
            self.t.search
        } else {
            self.t.search.clamp(22, 32)
        };
        self.steer_pulse(sign * turn_spd, ms as u16)
    }

    /// Online focal-length self-calibration from pure rotational optical flow.
    fn calibrate_fx(&mut self, v: &SensorFrame<'_>, playable: &[Detection]) {
        if v.w <= 0 {
            return;
        }
        let scale_640 = 640.0 / v.w as f64;
        let obs: Option<(f64, bool)> = if playable.len() == 1 {
            let cx = f64::from(playable[0].bbox.x) * scale_640;
            ((90.0..=550.0).contains(&cx)).then_some((cx, false))
        } else if let Some(r) = self.bins.active_visible() {
            if r.x > 25 && r.x + r.w < v.w - 25 && r.w >= 20 {
                let cx = f64::from(r.cx) * scale_640;
                ((90.0..=550.0).contains(&cx)).then_some((cx, true))
            } else {
                None
            }
        } else {
            None
        };
        let Some((cur_cx, is_bin)) = obs else {
            self.prev_flow = None;
            return;
        };
        if let Some((prev_cx, prev_us, prev_bin)) = self.prev_flow {
            let dt_us = v.now_us.saturating_sub(prev_us);
            if prev_bin == is_bin
                && (15_000..=120_000).contains(&dt_us)
                && v.step_ds.abs() < 0.005
                && v.step_dyaw.abs() >= 0.020
                && v.step_dyaw.abs() <= 0.30
            {
                let mid = 0.5 * (prev_cx + cur_cx);
                let tan_b = (320.0 - mid) / self.fx_est;
                let sec2 = 1.0 + tan_b * tan_b;
                let fx_meas = (cur_cx - prev_cx) / (v.step_dyaw * sec2);
                if fx_meas.is_finite() && (420.0..=920.0).contains(&fx_meas) {
                    self.fx_est = 0.82 * self.fx_est + 0.18 * fx_meas;
                }
            }
        }
        self.prev_flow = Some((cur_cx, v.now_us, is_bin));
    }

    /// Live-camera close-ball shield when actively driving forward in ReturnToBin.
    fn live_ball_shield(
        &mut self,
        v: &SensorFrame<'_>,
        playable: &[Detection],
        min_area: f32,
        max_dx_px: f32,
    ) -> Option<HuntAction> {
        let frame_area = (v.w * v.h).max(1) as f32;
        let cx_mid = v.w as f32 * 0.5;
        let mut worst: Option<(f32, f32)> = None;
        for d in playable {
            let eff_area = if ball_bottom_clipped(d, v.h) {
                (d.bbox.w * d.bbox.w) / frame_area
            } else {
                (d.bbox.w * d.bbox.h) / frame_area
            };
            let dx_px = d.bbox.x - cx_mid;
            if eff_area >= min_area && dx_px.abs() < max_dx_px {
                if worst.is_none_or(|(a, _)| eff_area > a) {
                    worst = Some((eff_area, dx_px));
                }
            }
        }
        let (eff_area, dx_px) = worst?;
        let left_pt = v.pose.p + Point::polar(0.36, v.pose.yaw + 0.90);
        let right_pt = v.pose.p + Point::polar(0.36, v.pose.yaw - 0.90);
        let lm = self.bounds.wall_margin(left_pt);
        let rm = self.bounds.wall_margin(right_pt);
        let go_left = if lm < 0.21 && rm >= 0.21 {
            false
        } else if rm < 0.21 && lm >= 0.21 {
            true
        } else {
            dx_px >= 0.0
        };
        let wp = self
            .bounds
            .clamp_safe(if go_left { left_pt } else { right_pt }, 0.21);
        self.active_detour = Some((wp, v.now_us));
        if eff_area >= 0.18 && dx_px.abs() < 130.0 {
            let p_back = v.pose.p - Point::polar(0.10, v.pose.yaw);
            if self.bounds.wall_margin(p_back) >= 0.18 && !self.balls.ball_behind(v.pose, 0.28) {
                return Some(self.steer(-self.cfg.chassis.backward_speed.min(20), 0));
            }
        }
        let turn_right = if go_left { -1 } else { 1 };
        Some(self.steer(0, turn_right * self.t.search))
    }

    /// Navigate smoothly to a world waypoint while respecting the 2.4 m arena wall fence.
    /// `is_pass_through`: true for intermediate detour waypoints so we never crawl at
    /// `near` speed while breezing past a detour point.
    fn drive_to_point(
        &mut self,
        v: &SensorFrame<'_>,
        target: Point,
        max_speed: i32,
        is_pass_through: bool,
    ) -> HuntAction {
        self.reset_align();
        let rel = v.pose.predict(target);
        let err = angle(rel.bearing - v.omega * 0.075);
        if err.abs() > 0.42 {
            let turn_right = if err >= 0.0 { -1 } else { 1 };
            let speed = if err.abs() > 0.75 {
                self.t.return_turn.max(self.t.search)
            } else {
                self.t.search
            };
            return self.steer(0, turn_right * speed);
        }
        // Wall fence check: never push straight into an arena boundary when driving blind.
        let p_ahead = v.pose.p + Point::polar(0.16, v.pose.yaw);
        let cur_m = self.bounds.wall_margin(v.pose.p);
        let next_m = self.bounds.wall_margin(p_ahead);
        if next_m < 0.18 && next_m < cur_m {
            self.active_detour = None;
            let to_center = v.pose.predict(self.bounds.center()).bearing;
            let turn_right = if to_center >= 0.0 { -1 } else { 1 };
            return self.steer(0, turn_right * self.t.search);
        }
        let max_bias = self.cfg.chassis.turn_pulse_speed_diff.max(16);
        let bias = ((-err * 42.0) as i32).clamp(-max_bias, max_bias);
        let spd = if !is_pass_through && rel.range < 0.28 {
            max_speed.min(self.t.near)
        } else {
            max_speed
        };
        self.steer(spd, bias)
    }

    fn filter_playable_balls(&self, v: &SensorFrame<'_>) -> Vec<Detection> {
        let (bpts, bn) = self.bins.confirmed_positions();
        let visible_bins = self.bins.visible_regions();
        v.balls
            .iter()
            .copied()
            .filter(|d| {
                if !valid_box(d, v.w, v.h) {
                    return false;
                }
                // Exclude balls already sitting inside any visible red bucket box.
                for r in visible_bins.into_iter().flatten() {
                    if r.area_ratio >= 0.04 {
                        let bx = d.bbox.x as i32;
                        let by = d.bbox.y as i32;
                        if bx >= r.x - 8
                            && bx <= r.x + r.w + 8
                            && by >= r.y - 12
                            && by <= r.y + r.h + 8
                        {
                            return false;
                        }
                    }
                }
                // Exclude detections projecting inside the confirmed bucket.
                for &bp in &bpts[..bn] {
                    if let Some((wp, _, _, _)) = project_ball(v.pose, d, v.w, v.h, self.fx_est) {
                        if (wp - bp).norm() < 0.20 {
                            return false;
                        }
                    }
                }
                true
            })
            .collect()
    }

    pub(super) fn step(&mut self, v: &SensorFrame<'_>) -> HuntAction {
        if self.phase == Phase::Complete || self.deposited >= self.target_balls {
            self.phase = Phase::Complete;
            return HuntAction::Done;
        }
        if self.phase_start_us == 0 {
            self.phase_start_us = v.now_us;
        }
        self.bounds.observe_interior(v.pose.p, 0.15);

        // Passively track red bucket hypotheses on every frame without ever
        // teleporting odometry pose mid-drive.
        let confirm_n = self.cfg.bucket.confirm_frames.max(2) as u32;
        self.bins.observe(
            v.now_us,
            v.pose,
            v.omega,
            v.red_regions,
            v.w,
            v.h,
            self.fx_est,
            self.bounds,
            confirm_n,
            self.phase == Phase::ReturnToBin,
            self.phase == Phase::ReturnToBin && self.bin_scan_mode,
        );
        if self.bins.is_anchored() {
            if let Some(p) = self.bins.confirmed_pos() {
                self.bounds.observe_interior(p, 0.13);
            }
        }

        // Physical wall/obstacle stall recovery (only when already triggered).
        if let Some(unstick) = self.stall.active_action(
            v,
            self.cfg.chassis.backward_speed,
            self.t.search,
        ) {
            return unstick;
        }

        let playable = self.filter_playable_balls(v);
        self.calibrate_fx(v, &playable);

        let (bpts, bn) = self.bins.confirmed_positions();
        let allow_negative = matches!(self.phase, Phase::SeekBall | Phase::ChaseBall);
        if !v.balls.is_empty() || allow_negative {
            self.balls.update(
                v.now_us,
                v.pose,
                v.omega,
                &playable,
                v.w,
                v.h,
                self.fx_est,
                &bpts[..bn],
                allow_negative,
            );
            self.balls.observe_bounds(v.pose, &mut self.bounds);
        }

        let ahead =
            v.now_us.saturating_sub(v.stamp_us) as f64 * 1e-6 + self.t.lead_ms as f64 * 0.001;

        let action = match self.phase {
            Phase::SeekBall => self.step_seek(v, &playable),
            Phase::ChaseBall => self.step_chase(v, &playable, ahead as f32),
            Phase::ReturnToBin => self.step_return(v, &playable, ahead),
            Phase::PostDropBackoff => self.step_post_drop_backoff(v),
            Phase::PostDropTurn => self.step_post_drop_turn(v, &playable),
            Phase::Explore => self.step_explore(v, &playable),
            Phase::Complete => HuntAction::Done,
        };

        // Physical forward-stall unstick: ONLY triggers if commanding forward drive
        // and both wheels physically stop moving for 0.85 s after advancing >= 4 cm.
        if self.stall.check_blocked(v, action, self.t.track_mm) {
            // If we stalled far from any confirmed bucket, record a physical
            // arena wall contact so adaptive bounds learn real walls online.
            let near_confirmed_bin = self
                .bins
                .confirmed_pos()
                .is_some_and(|bp| (bp - v.pose.p).norm() <= 0.45);
            if !near_confirmed_bin {
                self.bounds.observe_wall_contact(v.pose);
            }
            let to_center = v.pose.predict(self.bounds.center()).bearing;
            self.stall.reverse_until = v.now_us + 550_000;
            self.stall.turn_until = v.now_us + 1_100_000;
            self.stall.turn_dir = if to_center >= 0.0 { -1 } else { 1 };
            self.stall.reset_watch();
            self.active_detour = None;
            self.tracker.reset();
            self.estimate = None;
            if self.phase == Phase::ReturnToBin {
                self.return_stall_count = self.return_stall_count.saturating_add(1);
                // If we slammed into a wall while staring straight at a distant
                // unanchored red blob (< 25% area), it is behind the wall (a red
                // door!): blacklist it immediately and scan for the real bucket.
                let staring_at_door = !self.bins.is_anchored()
                    && self.bins.active_visible().is_some_and(|r| {
                        r.area_ratio < 0.25 && (r.cx - v.w / 2).abs() < 150
                    });
                if !self.bins.is_anchored()
                    && (staring_at_door || self.return_stall_count >= 2)
                {
                    if self.bins.reject_active(v.pose, &self.bounds) {
                        println!(
                            "TEN_BIN_REJECT {} reason={} stalls={}",
                            v.now_us,
                            if staring_at_door { "door_behind_wall" } else { "wall_stall" },
                            self.return_stall_count
                        );
                    }
                    self.bin_scan_mode = self.bins.active_goal().is_none();
                    self.scan_turned = 0.0;
                    self.phase_dist = 0.0;
                    self.return_stall_count = 0;
                }
            }
            println!(
                "TEN_BLOCKED {} {:?} anchored={}",
                v.now_us,
                self.phase,
                self.bins.is_anchored()
            );
            return self.steer(-self.cfg.chassis.backward_speed, 0);
        }

        action
    }

    /// Pick the best visible ball: prefers close, unobstructed-lane balls, and
    /// outer-edge balls when several balls touch in a cluster.
    fn pick_best_visible(&self, v: &SensorFrame<'_>, playable: &[Detection]) -> Option<LiveBall> {
        let live: Vec<_> = playable
            .iter()
            .enumerate()
            .filter_map(|(index, d)| {
                let (pos, _, range, bearing) = project_ball(v.pose, d, v.w, v.h, self.fx_est)?;
                Some(LiveBall {
                    index,
                    pos,
                    range,
                    bearing,
                })
            })
            .collect();
        if live.is_empty() {
            return None;
        }
        let lane_half = f64::from(self.t.track_mm) * 0.0005 + BALL_DIAMETER_M * 0.5;
        let clear_lane = |ball: &LiveBall| {
            !live.iter().any(|peer| {
                if peer.range + BALL_DIAMETER_M * 0.75 >= ball.range {
                    return false;
                }
                let (along, side) = seg_proj_perp(v.pose.p, ball.pos, peer.pos);
                along > 0.0 && side < lane_half
            })
        };
        let min_order = self.balls.min_active_prior_order();
        let cost = |b: &LiveBall| {
            let cluster_neighbors = live
                .iter()
                .filter(|p| p.index != b.index && (p.pos - b.pos).norm() < 1.5 * BALL_DIAMETER_M)
                .count();
            let map_blockers = if b.range > 0.38 {
                self.balls.corridor_blockers(v.now_us, v.pose, b.pos, 0.24)
            } else {
                0
            };
            // Soft visiting-order tie-breaker: respects prior order when balls are
            // unobstructed, yet never walks past a free ball right under the nose.
            let order_bonus = if map_blockers == 0 {
                let ord = self.balls.prior_order_near(b.pos, 0.28);
                0.55 * self.balls.prior_rank_bonus(ord, min_order)
            } else {
                0.0
            };
            // On ball #1, when the single bucket is already known (e.g. Round 2
            // prior or early sighting), mildly prefer balls closer to the bucket
            // so the first round-trip stays short and clears the bucket apron.
            let first_bin_cost = if self.deposited == 0 && min_order.is_none() {
                self.bins
                    .active_goal()
                    .map_or(0.0, |bp| 0.20 * (b.pos - bp).norm())
            } else {
                0.0
            };
            let close_free_bonus = if b.range < 0.45 && map_blockers == 0 {
                0.35
            } else {
                0.0
            };
            b.range
                + first_bin_cost
                + 0.08 * cluster_neighbors as f64
                + 0.45 * map_blockers as f64
                + 0.20 * b.bearing.abs()
                - order_bonus
                - close_free_bonus
        };
        live.iter()
            .copied()
            .filter(clear_lane)
            .min_by(|a, b| cost(a).total_cmp(&cost(b)))
            .or_else(|| live.iter().copied().min_by(|a, b| cost(a).total_cmp(&cost(b))))
    }

    fn enter_chase(&mut self, v: &SensorFrame<'_>, playable: &[Detection], idx: usize) -> HuntAction {
        self.tracker.reset();
        self.active_detour = None;
        let stamp = Duration::from_micros(v.stamp_us);
        let single = [playable[idx]];
        self.estimate = self.tracker.observe(stamp, v.w, v.h, &single);
        self.phase = Phase::ChaseBall;
        self.phase_start_us = v.now_us;
        self.chase_misses = 0;
        self.brake_frames = 0;
        self.backup_frames = 0;
        self.scan_turned = 0.0;
        self.creep_stall_frames = 0;
        self.reset_align();
        let ahead =
            v.now_us.saturating_sub(v.stamp_us) as f64 * 1e-6 + self.t.lead_ms as f64 * 0.001;
        self.chase_from_estimate(v, &single, ahead as f32)
    }

    fn step_seek(&mut self, v: &SensorFrame<'_>, playable: &[Detection]) -> HuntAction {
        self.reset_align();
        // 1. Live visible ball always wins immediately.
        if let Some(best) = self.pick_best_visible(v, playable) {
            return self.enter_chase(v, playable, best.index);
        }

        // 2. Otherwise consult the world-frame 2D Kalman ball map and route safely.
        let (bpts, bn) = self.bins.confirmed_positions();
        if let Some(mem_pt) = self.balls.best_target(v.now_us, v.pose, &bpts[..bn]) {
            let rel = v.pose.predict(mem_pt);
            if rel.range < 0.24 {
                self.balls.clear_near(mem_pt, 0.28);
            } else {
                let (wp, is_detour, _, _) = self.balls.plan_waypoint(
                    v.now_us,
                    v.pose,
                    mem_pt,
                    Some(mem_pt),
                    &bpts[..bn],
                    self.bounds,
                    0.0,
                );
                return self.drive_to_point(v, wp, self.t.mid, is_detour);
            }
        }

        // 3. No remembered balls: clean 360° visual scan BEFORE exploring.
        self.scan_turned += v.step_dyaw.abs();
        let elapsed_us = v.now_us.saturating_sub(self.phase_start_us);
        if self.scan_turned >= 6.6 || elapsed_us > 8_500_000 {
            self.phase = Phase::Explore;
            self.phase_start_us = v.now_us;
            self.phase_dist = 0.0;
            self.scan_turned = 0.0;
            self.explore_count = self.explore_count.saturating_add(1);
            return HuntAction::Brake;
        }
        self.steer(0, self.search_side * self.t.search)
    }

    fn step_chase(
        &mut self,
        v: &SensorFrame<'_>,
        playable: &[Detection],
        ahead: f32,
    ) -> HuntAction {
        if let Some((wp, since_us)) = self.active_detour {
            if (wp - v.pose.p).norm() < 0.16 || v.now_us.saturating_sub(since_us) > 1_800_000 {
                self.active_detour = None;
            } else {
                return self.drive_to_point(v, wp, self.t.mid, true);
            }
        }
        let stamp = Duration::from_micros(v.stamp_us);
        self.preview = 0.0;
        let obs = self.tracker.observe(stamp, v.w, v.h, playable);

        // Only switch mid-chase if a clearly closer ball sits right in our bumper lane.
        if let (Some(e), Some(closest)) = (obs, self.pick_best_visible(v, playable)) {
            let cur = &playable[e.index];
            let cand = &playable[closest.index];
            let frame_area = (v.w * v.h).max(1) as f32;
            let cur_area = cur.bbox.w * cur.bbox.h / frame_area;
            let cand_area = cand.bbox.w * cand.bbox.h / frame_area;
            let aim = (v.w / 2 + self.t.aim_px) as f32;
            if closest.index != e.index
                && cand_area >= 0.025
                && cand_area > cur_area * 1.8
                && (cand.bbox.x - aim).abs() < 160.0
            {
                return self.enter_chase(v, playable, closest.index);
            }
        }

        if obs.is_some() {
            self.estimate = obs;
            self.chase_misses = 0;
            return self.chase_from_estimate(v, playable, ahead);
        }

        // Lost tracked ball: if we were right next to a ball (horizontal edge clip),
        // back up slightly or pivot gently rather than jumping onto a far ball behind it.
        self.chase_misses = self.chase_misses.saturating_add(1);
        if let Some((_bp, dx, dy)) = self.balls.close_front_ball(v.pose, 0.36) {
            if dx < 0.24 && self.backup_frames < 8 {
                let p_back = v.pose.p - Point::polar(0.10, v.pose.yaw);
                if self.bounds.wall_margin(p_back) >= 0.18 && !self.balls.ball_behind(v.pose, 0.30) {
                    self.backup_frames = self.backup_frames.saturating_add(1);
                    return self.steer(-self.cfg.chassis.backward_speed.min(24), 0);
                }
            }
            if self.chase_misses <= 8 {
                let turn_right = if dy >= 0.0 { -1 } else { 1 };
                return self.steer(0, turn_right * self.t.search.min(26));
            }
        }

        if !playable.is_empty() && self.chase_misses >= 2 {
            if let Some(best) = self.pick_best_visible(v, playable) {
                return self.enter_chase(v, playable, best.index);
            }
        }
        if self.chase_misses <= 3 {
            return HuntAction::Brake;
        }
        self.tracker.reset();
        self.estimate = None;
        self.phase = Phase::SeekBall;
        self.phase_start_us = v.now_us;
        self.scan_turned = 0.0;
        self.steer(0, self.search_side * self.t.search)
    }

    fn chase_from_estimate(
        &mut self,
        v: &SensorFrame<'_>,
        detections: &[Detection],
        ahead: f32,
    ) -> HuntAction {
        let Some(e) = self.estimate else {
            return HuntAction::Brake;
        };
        let target = &detections[e.index];
        let b = target.bbox;
        let clipped = ball_bottom_clipped(target, v.h);
        let frame_area = (v.w * v.h).max(1) as f32;
        let area = if clipped {
            (b.w * b.w) / frame_area
        } else {
            (b.w * b.h) / frame_area
        };
        let aim = v.w / 2 + self.t.aim_px;
        let raw = b.x.round() as i32 - aim;
        if raw != 0 {
            self.search_side = raw.signum();
        }
        let fx = self.fx_est * (v.w as f64 / 640.0);
        // Relax centering slightly after 2 PWM-quantum flips, and allow 10% of
        // ball diameter (~7 mm) at final approach.
        let eff_center = if self.align_flip_count >= 2 {
            (self.t.center_px + 20).min((0.085 * fx) as i32)
        } else {
            self.t.center_px
        }
        .max((b.w * 0.10) as i32);
        let centered = raw.abs() <= eff_center;
        let close = self.cfg.grab.grab_area;
        let c = self.cfg.chassis;

        // Only back up if clearly overshot or dangerously close while uncentered.
        let too_close = area >= self.cfg.grab.grab_area_max.max(close * 1.15).min(close * 1.35)
            || (!centered && area >= close * 1.15);
        if too_close && self.backup_frames < 14 {
            let p_back = v.pose.p - Point::polar(0.10, v.pose.yaw);
            if self.bounds.wall_margin(p_back) >= 0.17 {
                self.backup_frames = self.backup_frames.saturating_add(1);
                self.brake_frames = 0;
                self.creep_stall_frames = 0;
                self.reset_align();
                return self.steer(-c.backward_speed.min(20), 0);
            }
        }
        self.backup_frames = 0;

        // Wheel-speed coast-compensated grab trigger (Round 38/40 proven):
        // brake smoothly so chassis reaches <= 0.04 m/s before lowering the claw.
        let depth_at_grab = fx * BALL_DIAMETER_M / f64::from(frame_area * close).sqrt();
        let coast_m = v.speed.max(0.0) * 0.085;
        let brake_area = close / (1.0 + coast_m / depth_at_grab).powi(2) as f32;
        let settle_ok = self.brake_frames >= 2
            && v.speed.abs() <= 0.025
            && v.omega.abs() <= 0.08
            && v.step_ds.abs() <= 0.003
            && v.step_dyaw.abs() <= 0.008;
        if centered && area >= close {
            self.reset_align();
            self.creep_stall_frames = 0;
            self.brake_frames = self.brake_frames.saturating_add(1);
            return if settle_ok || self.brake_frames >= 8 {
                self.brake_frames = 0;
                HuntAction::Pick
            } else {
                HuntAction::Brake
            };
        }
        self.brake_frames = 0;
        if centered && v.speed > 0.04 && area >= brake_area {
            self.creep_stall_frames = 0;
            return HuntAction::Brake;
        }

        // If we already committed to a bucket-bypass waypoint in ChaseBall,
        // finish passing it cleanly instead of oscillating at the FOV edge.
        if let Some((wp, since_us)) = self.active_detour {
            if (wp - v.pose.p).norm() < 0.16 || v.now_us.saturating_sub(since_us) > 1_800_000 {
                self.active_detour = None;
            } else {
                return self.drive_to_point(v, wp, self.t.mid, true);
            }
        }

        // While still far (> 52 cm) and unclipped, check whether a confirmed
        // bucket or closer ball blocks our path to the target:
        // - Blocked by a closer ball => turn directly toward that closer ball
        //   (picks it first if real, or prunes it via FOV negative observation if stale!).
        // - Blocked by a confirmed bucket => commit a smooth bypass waypoint.
        let horiz_clipped = b.x - 0.5 * b.w <= 8.0 || b.x + 0.5 * b.w >= v.w as f32 - 8.0;
        if area < 0.11 && !horiz_clipped {
            if let Some((target_wp, _, rng, _)) =
                project_ball(v.pose, target, v.w, v.h, self.fx_est)
            {
                if rng > 0.52 {
                    let (bpts, bn) = self.bins.confirmed_positions();
                    let (wp, is_detour, blocked_by_ball, obs_pt) = self.balls.plan_waypoint(
                        v.now_us,
                        v.pose,
                        target_wp,
                        Some(target_wp),
                        &bpts[..bn],
                        self.bounds,
                        -0.01,
                    );
                    if is_detour {
                        if blocked_by_ball {
                            if let Some(obs) = obs_pt {
                                if (obs - v.pose.p).norm() < rng - 0.12 {
                                    self.tracker.reset();
                                    self.estimate = None;
                                    self.phase = Phase::SeekBall;
                                    self.phase_start_us = v.now_us;
                                    self.scan_turned = 0.0;
                                    return self.drive_to_point(v, obs, self.t.mid, false);
                                }
                            }
                        } else {
                            self.active_detour = Some((wp, v.now_us));
                            return self.drive_to_point(v, wp, self.t.mid, true);
                        }
                    }
                }
            }
        }

        // Center cleanly in place before entering the final 8 cm approach.
        let need_inplace = raw.abs() > 135
            || (!centered && area >= 0.15)
            || (!centered && area >= c.turn_inplace_area.min(close));
        if need_inplace {
            self.creep_stall_frames = 0;
            return self.fine_pivot(v, raw, eff_center, fx, f64::from(ahead));
        }

        self.reset_align();
        self.preview = e.approach_area(Duration::from_secs_f32(ahead));
        // Outbound slow-and-steady deceleration into pickup.
        if area >= close * 0.68 && v.speed > 0.10 {
            self.creep_stall_frames = 0;
            return HuntAction::Brake;
        }
        let size = area.max(self.preview);
        let speed = if size < c.chase_far_area {
            self.creep_stall_frames = 0;
            self.t.far
        } else if size < c.chase_mid_area {
            self.creep_stall_frames = 0;
            let span = (c.chase_mid_area - c.chase_far_area).max(0.01) * 0.5;
            let frac = ((c.chase_mid_area - size) / span).clamp(0.0, 1.0);
            self.t.near + ((self.t.mid - self.t.near) as f32 * frac).round() as i32
        } else if area >= close * 0.68 {
            if v.speed.abs() < 0.015 {
                self.creep_stall_frames = self.creep_stall_frames.saturating_add(1);
            } else {
                self.creep_stall_frames = 0;
            }
            if self.creep_stall_frames >= 2 {
                self.t.near.min(self.t.creep)
            } else {
                self.t.near.min(24)
            }
        } else {
            self.creep_stall_frames = 0;
            self.t.near
        };
        let x = (e.cx + e.vx_px_s * ahead - aim as f32) as i32;
        let max_b = c.turn_pulse_speed_diff.max(18);
        let bias = if x.abs() <= c.lane_break_px {
            0
        } else {
            (x / 4).clamp(-max_b, max_b)
        };
        self.steer(speed, bias)
    }

    fn step_return(
        &mut self,
        v: &SensorFrame<'_>,
        playable: &[Detection],
        ahead: f64,
    ) -> HuntAction {
        // Optional short straight clearance backup before spinning when an
        // adjacent loose ball sits right beside the chassis after pickup.
        if self.pre_return_backoff_m > 0.0 {
            self.reset_align();
            self.phase_dist += v.step_ds.abs();
            let p_back = v.pose.p - Point::polar(0.08, v.pose.yaw);
            let done = self.phase_dist >= self.pre_return_backoff_m
                || v.now_us.saturating_sub(self.phase_start_us) >= 650_000
                || self.bounds.wall_margin(p_back) < 0.17
                || self.balls.ball_behind(v.pose, 0.24);
            if done {
                self.pre_return_backoff_m = 0.0;
                self.phase_dist = 0.0;
                return HuntAction::Brake;
            }
            return self.steer(-self.cfg.chassis.backward_speed.min(24), 0);
        }

        let cfg = self.cfg.bucket;
        let active_red = self.bins.active_visible();
        let active_is_prior = self.bins.active_slot().is_some_and(|c| c.is_prior);
        // During a blind ball-#1 360° discovery scan, don't immediately break
        // onto a tiny distant red speck (< 5.5% area) before finishing the spin
        // — finish collecting all 360° candidates unless a clear nearby bucket
        // (>= 5.5% area, within ~1.4 m) pops straight into view!
        let blind_scanning = self.bin_scan_mode
            && !self.bins.is_anchored()
            && !active_is_prior
            && active_red.is_none_or(|r| r.area_ratio < 0.055);
        let servo_red = if blind_scanning { None } else { active_red };
        let near_bin_visual = servo_red.is_some_and(|r| r.area_ratio >= cfg.area_brake);
        let bin_goal = self.bins.active_goal();

        // Corner/wall-edge inward staging: ONLY when approaching a wall/corner
        // bucket along a wall-hugging line (`wall_margin(p_near) < 0.19`) from
        // afar (`> 0.65 m`, not yet locked close visually) AND the staging
        // corridor is strictly forward and free of balls.
        let mut approach_goal = bin_goal;
        let mut staging_inward = false;
        if !near_bin_visual
            && !self.bin_scan_mode
            && servo_red.is_none_or(|r| r.area_ratio < 0.06)
        {
            if let Some(goal) = bin_goal {
                let goal_dist = (goal - v.pose.p).norm();
                if goal_dist > 0.65 && self.bounds.wall_margin(goal) < 0.25 {
                    let from_goal = v.pose.p - goal;
                    let p_near = goal + from_goal * (0.36 / goal_dist);
                    if self.bounds.wall_margin(p_near) < 0.19 {
                        let to_center = self.bounds.center() - goal;
                        let clen = to_center.norm();
                        if clen > 0.20 {
                            let inward = to_center * (1.0 / clen);
                            let stage_pt = self.bounds.clamp_safe(goal + inward * 0.44, 0.34);
                            let stage_dist = (stage_pt - v.pose.p).norm();
                            if stage_dist > 0.24
                                && stage_dist < goal_dist - 0.10
                                && self.balls.point_clear_of_balls(
                                    v.now_us,
                                    stage_pt,
                                    BALL_CLEARANCE_M,
                                )
                                && self.balls.corridor_blockers(
                                    v.now_us,
                                    v.pose,
                                    stage_pt,
                                    BALL_CLEARANCE_M,
                                ) == 0
                            {
                                approach_goal = Some(stage_pt);
                                staging_inward = true;
                            }
                        }
                    }
                }
            }
        }

        // Wall-safe 2D bypass around loose floor balls (only before the close
        // bucket braking zone), passing through at brisk carry speed.
        if near_bin_visual || self.bin_scan_mode {
            self.active_detour = None;
        } else if let Some(goal) = approach_goal {
            let goal_dist = (goal - v.pose.p).norm();
            if goal_dist > 0.42 || staging_inward {
                if let Some((wp, since_us)) = self.active_detour {
                    let (_, still_blocked, _, _) = self.balls.plan_waypoint(
                        v.now_us,
                        v.pose,
                        goal,
                        None,
                        &[],
                        self.bounds,
                        0.02,
                    );
                    if (wp - v.pose.p).norm() < 0.16
                        || v.now_us.saturating_sub(since_us) > 2_400_000
                        || !still_blocked
                    {
                        self.active_detour = None;
                    } else {
                        if v.pose.predict(wp).bearing.abs() < 0.42 {
                            if let Some(evade) = self.live_ball_shield(v, playable, 0.125, 195.0) {
                                return evade;
                            }
                        }
                        return self.drive_to_point(
                            v,
                            wp,
                            self.t.carry.min(self.t.mid.max(60)),
                            true,
                        );
                    }
                }
                if self.active_detour.is_none() {
                    let (wp, is_detour, _, _) = self.balls.plan_waypoint(
                        v.now_us,
                        v.pose,
                        goal,
                        None,
                        &[],
                        self.bounds,
                        0.0,
                    );
                    if is_detour {
                        self.active_detour = Some((wp, v.now_us));
                        return self.drive_to_point(
                            v,
                            wp,
                            self.t.carry.min(self.t.mid.max(60)),
                            true,
                        );
                    }
                    if servo_red.is_some() || v.pose.predict(goal).bearing.abs() < 0.48 {
                        if let Some(evade) = self.live_ball_shield(v, playable, 0.095, 225.0) {
                            return evade;
                        }
                    }
                    if staging_inward {
                        return self.drive_to_point(v, goal, self.t.carry, true);
                    }
                }
            } else {
                self.active_detour = None;
            }
        }

        // Direct visual servoing straight into the red bucket!
        if let Some(r) = servo_red {
            self.bin_miss_frames = 0;
            self.bin_scan_mode = false;
            self.scan_turned = 0.0;
            let fx = self.fx_est * (v.w as f64 / 640.0);
            let x = r.cx - v.w / 2 - self.t.bin_aim_px;
            let base_dead = cfg.center_dead_zone.clamp(32, 52);
            let dead = if self.align_flip_count >= 2 {
                (base_dead + 28).min((0.120 * fx) as i32)
            } else {
                base_dead
            };
            let centered = x.abs() <= dead;
            let near = r.area_ratio >= cfg.area_brake;
            let at_bin = r.area_ratio >= cfg.area_deposit;

            // Never trap in an overshoot-backup loop on real 90-99% red bucket fill:
            // only back up if deposit threshold is low (e.g. cropped simulator < 0.70)
            // and clearly overshot.
            let too_close_bin =
                cfg.area_deposit < 0.70 && r.area_ratio >= (cfg.area_deposit * 1.15).min(0.96);
            if too_close_bin && self.backup_frames < 10 {
                let p_back = v.pose.p - Point::polar(0.10, v.pose.yaw);
                if self.bounds.wall_margin(p_back) >= 0.18 && !self.balls.ball_behind(v.pose, 0.28)
                {
                    self.backup_frames = self.backup_frames.saturating_add(1);
                    self.brake_frames = 0;
                    self.reset_align();
                    return self.steer(-self.cfg.chassis.backward_speed.min(20), 0);
                }
            }
            self.backup_frames = 0;

            let settle_ok = self.brake_frames >= 2
                && v.speed.abs() <= 0.020
                && v.omega.abs() <= 0.07
                && v.step_ds.abs() <= 0.0025
                && v.step_dyaw.abs() <= 0.006;
            if centered && at_bin {
                self.reset_align();
                self.brake_frames = self.brake_frames.saturating_add(1);
                return if settle_ok || self.brake_frames >= 8 {
                    self.brake_frames = 0;
                    HuntAction::Release
                } else {
                    HuntAction::Brake
                };
            }
            self.brake_frames = 0;

            if x.abs() > 95 || ((near || at_bin) && !centered) {
                return self.fine_pivot(v, x, dead, fx, ahead);
            }

            self.reset_align();
            // Early deceleration right ahead of area_deposit so coasting stops dead on rim.
            if centered && v.speed > 0.05 && !v.stopped && r.area_ratio >= cfg.area_deposit * 0.90 {
                return HuntAction::Brake;
            }
            let next = x as f64 + v.omega * ahead * fx;
            let max_b = cfg.max_bias.max(20);
            let bias = if x.abs() <= 14 {
                0
            } else {
                ((next / 5.0) as i32).clamp(-max_b, max_b)
            };
            return self.steer(if near { self.t.creep } else { self.t.carry }, bias);
        }

        // Red bucket not currently servoed in FOV: drive straight toward its
        // known/estimated position if far (> 0.70 m), or scan 360° immediately
        // if no bucket has been sighted yet (Round 1 blind start).
        self.brake_frames = 0;
        self.reset_align();
        if !self.bin_scan_mode {
            if let Some(goal) = bin_goal {
                let rel = v.pose.predict(goal);
                if rel.range > 0.70 {
                    self.bin_miss_frames = 0;
                    let (wp, is_detour, _, _) = self.balls.plan_waypoint(
                        v.now_us,
                        v.pose,
                        goal,
                        None,
                        &[],
                        self.bounds,
                        0.0,
                    );
                    return self.drive_to_point(v, wp, self.t.carry, is_detour);
                }
                let err = angle(rel.bearing - v.omega * ahead);
                if err.abs() > 0.28 {
                    let speed = if err.abs() > 0.65 {
                        self.t.return_turn.max(self.t.search)
                    } else {
                        self.t.search
                    };
                    let turn_right = if err >= 0.0 { -1 } else { 1 };
                    return self.steer(0, turn_right * speed);
                }
                self.bin_miss_frames = self.bin_miss_frames.saturating_add(1);
                if self.bin_miss_frames >= 6 {
                    self.bin_scan_mode = true;
                    self.bin_miss_frames = 0;
                    self.scan_turned = 0.0;
                    self.phase_dist = 0.0;
                    self.turn_dir = if err >= 0.0 { -1 } else { 1 };
                }
                let turn_right = if err >= 0.0 { -1 } else { 1 };
                return self.steer(0, turn_right * self.t.search);
            } else {
                self.bin_scan_mode = true;
                self.bin_miss_frames = 0;
                self.scan_turned = 0.0;
                self.phase_dist = 0.0;
                self.turn_dir = self.search_side;
            }
        }

        // 360° visual scan for the single red bucket anywhere in the arena.
        self.scan_turned += v.step_dyaw.abs();
        if self.scan_turned >= 6.4 {
            // If we scanned right next to an unanchored candidate (e.g., stale
            // Round-2 prior or ghost) and STILL never saw a bucket, reject it!
            if !self.bins.is_anchored() {
                let stale_close = self.bins.active_slot().is_some_and(|c| {
                    (c.observations == 0 || v.now_us.saturating_sub(c.last_seen_us) > 4_000_000)
                        && (c.pos - v.pose.p).norm() <= 0.85
                });
                if stale_close {
                    let _ = self.bins.reject_active(v.pose, &self.bounds);
                }
            }
            // Pick the strongest candidate gathered during this 360° sweep!
            if let Some(best_goal) = self.bins.select_best(v.pose, &self.bounds) {
                let seen_recently = self.bins.active_slot().is_some_and(|c| {
                    c.observations > 0 && v.now_us.saturating_sub(c.last_seen_us) <= 4_500_000
                });
                if seen_recently && (best_goal - v.pose.p).norm() > 0.50 {
                    self.bin_scan_mode = false;
                    self.scan_turned = 0.0;
                    self.phase_dist = 0.0;
                    return HuntAction::Brake;
                }
            }
            // Still nothing visible from here (e.g. occluded): reposition toward
            // the arena interior and scan again.
            self.phase_dist += v.step_ds.abs();
            let scan_goal = self
                .bounds
                .explore_waypoint(self.explore_count.wrapping_add(1));
            if self.phase_dist < 0.65 && (scan_goal - v.pose.p).norm() > 0.25 {
                let (wp, is_detour, _, _) = self.balls.plan_waypoint(
                    v.now_us,
                    v.pose,
                    scan_goal,
                    None,
                    &[],
                    self.bounds,
                    0.0,
                );
                if v.pose.predict(wp).bearing.abs() < 0.42 {
                    if let Some(evade) = self.live_ball_shield(v, playable, 0.11, 200.0) {
                        return evade;
                    }
                }
                return self.drive_to_point(v, wp, self.t.mid, is_detour);
            }
            self.explore_count = self.explore_count.wrapping_add(1);
            self.phase_dist = 0.0;
            self.scan_turned = 0.0;
        }
        self.steer(0, self.turn_dir * self.t.search)
    }

    fn step_post_drop_backoff(&mut self, v: &SensorFrame<'_>) -> HuntAction {
        self.reset_align();
        if self.backoff_goal_m <= 0.005 {
            self.phase = Phase::PostDropTurn;
            self.phase_start_us = v.now_us;
            self.scan_turned = 0.0;
            return HuntAction::Brake;
        }
        self.phase_dist += v.step_ds.abs();
        let elapsed_us = v.now_us.saturating_sub(self.phase_start_us);
        let p_back = v.pose.p - Point::polar(0.08, v.pose.yaw);
        let hit_guard = self.bounds.wall_margin(p_back) < 0.17;
        if hit_guard || self.phase_dist >= self.backoff_goal_m || elapsed_us >= 1_100_000 {
            self.phase = Phase::PostDropTurn;
            self.phase_start_us = v.now_us;
            self.scan_turned = 0.0;
            return HuntAction::Brake;
        }
        self.steer(-self.cfg.chassis.backward_speed, 0)
    }

    fn step_post_drop_turn(&mut self, v: &SensorFrame<'_>, playable: &[Detection]) -> HuntAction {
        self.reset_align();
        self.scan_turned += v.step_dyaw.abs();
        let elapsed_us = v.now_us.saturating_sub(self.phase_start_us);
        // Require turning >= 40° away from staring straight into the bucket
        // before locking onto the next visible ball.
        if self.scan_turned >= 0.70 {
            if let Some(best) = self.pick_best_visible(v, playable) {
                return self.enter_chase(v, playable, best.index);
            }
        }
        if self.scan_turned >= self.turn_goal_rad || elapsed_us >= 2_800_000 {
            self.phase = Phase::SeekBall;
            self.phase_start_us = v.now_us;
            self.scan_turned = 0.0;
            return HuntAction::Brake;
        }
        let speed = self.t.return_turn.max(self.t.search);
        self.steer(0, self.turn_dir * speed)
    }

    fn step_explore(&mut self, v: &SensorFrame<'_>, playable: &[Detection]) -> HuntAction {
        self.reset_align();
        if let Some(best) = self.pick_best_visible(v, playable) {
            return self.enter_chase(v, playable, best.index);
        }
        let goal = self.bounds.explore_waypoint(self.explore_count);
        let elapsed_us = v.now_us.saturating_sub(self.phase_start_us);
        let stalled = elapsed_us >= 550_000 && v.speed.abs() < 0.03 && v.omega.abs() < 0.15;
        if stalled || (goal - v.pose.p).norm() < 0.24 || elapsed_us >= 3_200_000 {
            self.phase = Phase::SeekBall;
            self.phase_start_us = v.now_us;
            self.scan_turned = 0.0;
            self.search_side = -self.search_side;
            return HuntAction::Brake;
        }
        let (bpts, bn) = self.bins.confirmed_positions();
        let (wp, is_detour, _, _) = self.balls.plan_waypoint(
            v.now_us,
            v.pose,
            goal,
            None,
            &bpts[..bn],
            self.bounds,
            0.0,
        );
        self.drive_to_point(v, wp, self.t.mid, is_detour)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::detector::Box2d;

    fn test_tune_and_cfg() -> (Tune, Config) {
        let toml = "model = 7
score_milli = 500
far = 70
mid = 54
near = 32
aim_px = 0
center_px = 36
grab_milli = 260
max_milli = 520
lead_ms = 45
turn_ms = 250
gap_ms = 100
down_ms = 600
close_ms = 600
lift_ms = 600
open_ms = 400
pad_ms = 40
bin_left_mm = 0
bin_forward_mm = 0
wheel_mm = 62
track_mm = 175
yaw_percent = 100
return_turn = 52
search = 35
carry = 84
creep = 32
bin_aim_px = 0
bin_brake_milli = 500
deposit_milli = 850
";
        let t = Tune::parse(toml).unwrap();
        let mut cfg = t.apply(Config::default());
        cfg.motor.speed_scale = 50;
        (t, cfg)
    }

    struct SimWorld {
        pose: Pose,
        balls: Vec<(Point, bool)>,
        bins: Vec<Point>,
        red_door: Option<Point>,
        holding: Option<usize>,
        deposited: u32,
        drops_by_bin: [u32; 2],
        ticks: [i32; 2],
        pitch: f64,
        track: f64,
        now_us: u64,
        rng: u64,
        odo_slip: f64,
        fx_true: f64,
        dropout_prob: f64,
        perturbed: bool,
    }

    impl SimWorld {
        fn next_f64(&mut self) -> f64 {
            self.rng = self
                .rng
                .wrapping_mul(6364136223846793005)
                .wrapping_add(1442695040888963407);
            ((self.rng >> 11) as f64) / ((1u64 << 53) as f64)
        }

        fn gauss(&mut self) -> f64 {
            let u1 = self.next_f64().max(1e-9);
            let u2 = self.next_f64();
            (-2.0 * u1.ln()).sqrt() * (std::f64::consts::TAU * u2).cos()
        }

        fn new_random_with_start(
            seed: u64,
            n_balls: usize,
            start_pose: Pose,
            bin: Point,
            red_door: Option<Point>,
            odo_slip: f64,
            fx_true: f64,
            dropout_prob: f64,
        ) -> Self {
            let mut s = Self {
                pose: start_pose,
                balls: Vec::new(),
                bins: vec![bin],
                red_door,
                holding: None,
                deposited: 0,
                drops_by_bin: [0; 2],
                ticks: [0, 0],
                pitch: std::f64::consts::PI * 0.062 / 4680.0,
                track: 0.175,
                now_us: 0,
                rng: seed ^ 0x9E37_79B9_7F4A_7C15,
                odo_slip,
                fx_true,
                dropout_prob,
                perturbed: false,
            };
            let mut tries = 0;
            while s.balls.len() < n_balls && tries < 6000 {
                tries += 1;
                let p = Point::new(0.28 + s.next_f64() * 1.84, 0.28 + s.next_f64() * 1.84);
                if s.bins.iter().any(|&b| (p - b).norm() < 0.42) || (p - s.pose.p).norm() < 0.38 {
                    continue;
                }
                if s.balls.iter().any(|(q, _)| (p - *q).norm() < 0.22) {
                    continue;
                }
                s.balls.push((p, true));
            }
            assert_eq!(s.balls.len(), n_balls);
            s
        }

        fn displace_some_balls(&mut self) {
            if self.perturbed {
                return;
            }
            self.perturbed = true;
            let mut moved = 0;
            for i in 0..self.balls.len() {
                if !self.balls[i].1 || moved >= 2 {
                    continue;
                }
                let ang = self.next_f64() * std::f64::consts::TAU;
                let np = self.balls[i].0 + Point::polar(0.35, ang);
                let clamped = Point::new(np.x.clamp(0.26, 2.14), np.y.clamp(0.26, 2.14));
                if self.bins.iter().all(|&b| (clamped - b).norm() >= 0.40) {
                    self.balls[i].0 = clamped;
                    moved += 1;
                }
            }
        }

        fn render(&mut self) -> (Vec<Detection>, Vec<BucketResult>) {
            let w = 640.0;
            let h = 360.0;
            let fx = self.fx_true;
            let mut dets = Vec::new();
            let drop_frame = self.next_f64() < self.dropout_prob;
            for i in 0..self.balls.len() {
                let (bp, active) = self.balls[i];
                if !active || drop_frame {
                    continue;
                }
                let rel = self.pose.predict(bp);
                if rel.range < 0.12 || rel.range > 3.2 || rel.bearing.abs() > 0.52 {
                    continue;
                }
                let range_cam = (rel.range - CAM_FORWARD_M).max(0.08);
                let cx = 0.5 * w - fx * rel.bearing.tan() + self.gauss() * 1.5;
                let d_px = ((fx * BALL_DIAMETER_M) / (range_cam * rel.bearing.cos().max(0.4))
                    * (1.0 + self.gauss() * 0.02))
                    .clamp(8.0, 320.0);
                let box_w = d_px;
                let box_h = (d_px * 1.05).min(340.0);
                let cy = (188.0 + (0.155 / range_cam).min(1.2) * 21.0).clamp(box_h * 0.5, h - 2.0);
                let left = (cx - 0.5 * box_w).max(0.0);
                let right = (cx + 0.5 * box_w).min(w);
                let top = (cy - 0.5 * box_h).max(0.0);
                let bottom = (cy + 0.5 * box_h).min(h);
                if right - left >= 6.0 && bottom - top >= 6.0 {
                    dets.push(Detection {
                        bbox: Box2d {
                            x: ((left + right) * 0.5) as f32,
                            y: ((top + bottom) * 0.5) as f32,
                            w: (right - left) as f32,
                            h: (bottom - top) as f32,
                        },
                        score: 0.82,
                        cls: 0,
                        batch_idx: 0,
                    });
                }
            }
            let mut reds = Vec::new();
            let all_red: Vec<(Point, f64)> = self
                .bins
                .iter()
                .map(|&p| (p, BIN_DIAMETER_M))
                .chain(self.red_door.map(|p| (p, 0.45)))
                .collect();
            for (bp, diam) in all_red {
                let rel_bin = self.pose.predict(bp);
                if rel_bin.range >= 0.16 && rel_bin.range <= 4.2 && rel_bin.bearing.abs() <= 0.56 {
                    let cx = (0.5 * w - fx * rel_bin.bearing.tan() + self.gauss() * 2.0)
                        .clamp(0.0, w - 1.0);
                    let bw = ((fx * diam)
                        / ((rel_bin.range - CAM_FORWARD_M).max(0.10)
                            * rel_bin.bearing.cos().max(0.4)))
                    .clamp(12.0, w);
                    let left = (cx - 0.5 * bw).max(0.0);
                    let right = (cx + 0.5 * bw).min(w);
                    let area = ((0.28 / rel_bin.range).powi(2) * (diam / BIN_DIAMETER_M)
                        * (1.0 + self.gauss() * 0.02))
                        .clamp(0.02, 0.98) as f32;
                    reds.push(BucketResult {
                        area_ratio: area,
                        x: left.round() as i32,
                        y: 40,
                        w: (right - left).round().max(1.0) as i32,
                        h: 260,
                        cx: ((left + right) * 0.5).round() as i32,
                        cy: 170,
                    });
                }
            }
            (dets, reds)
        }

        fn step_physics(&mut self, left_cmd: i32, right_cmd: i32, scale: i32, dt_s: f64) {
            let s_mul = (scale.clamp(20, 100) as f64) / 50.0;
            let to_mps = |cmd: i32| -> f64 {
                if cmd == 0 {
                    0.0
                } else {
                    (cmd as f64 / 100.0) * 0.34 * s_mul
                }
            };
            let vl = to_mps(left_cmd);
            let vr = to_mps(right_cmd);
            let dl = vl * dt_s;
            let dr = vr * dt_s;
            let ds = 0.5 * (dl + dr);
            let dyaw = (dr - dl) / self.track;
            let mut next = self.pose.arc(ds, dyaw);
            next.p.x = next.p.x.clamp(0.12, 2.28);
            next.p.y = next.p.y.clamp(0.12, 2.28);
            let actual_ds = (next.p - self.pose.p).norm() * ds.signum();
            let actual_dl = actual_ds - 0.5 * dyaw * self.track;
            let actual_dr = actual_ds + 0.5 * dyaw * self.track;
            self.pose = next;
            let slip = 1.0 + self.odo_slip;
            let dt0 = (-actual_dl * slip / self.pitch).round() as i32;
            let dt1 = (actual_dr * slip / self.pitch).round() as i32;
            self.ticks[0] = self.ticks[0].wrapping_add(dt0);
            self.ticks[1] = self.ticks[1].wrapping_add(dt1);
            self.now_us += (dt_s * 1e6).round() as u64;
        }

        fn try_pick(&mut self) -> bool {
            let grab_pt = self.pose.p + Point::polar(GRAB_REACH_M, self.pose.yaw);
            if let Some((idx, _)) = self
                .balls
                .iter()
                .enumerate()
                .filter(|(_, (_, active))| *active)
                .min_by(|(_, (a, _)), (_, (b, _))| {
                    (*a - grab_pt).norm().total_cmp(&(*b - grab_pt).norm())
                })
            {
                if (self.balls[idx].0 - grab_pt).norm() <= 0.14 {
                    self.balls[idx].1 = false;
                    self.holding = Some(idx);
                    self.now_us += 2_100_000;
                    return true;
                }
            }
            self.now_us += 2_100_000;
            false
        }

        fn try_release(&mut self) -> bool {
            let drop_pt = self.pose.p + Point::polar(DROP_REACH_M, self.pose.yaw);
            self.now_us += 450_000;
            if self.holding.take().is_some() {
                for (i, &bp) in self.bins.iter().enumerate() {
                    if (drop_pt - bp).norm() <= 0.25 {
                        self.deposited += 1;
                        if i < 2 {
                            self.drops_by_bin[i] += 1;
                        }
                        return true;
                    }
                }
            }
            false
        }
    }

    fn run_sim_episode(
        seed: u64,
        start_pose: Pose,
        bin: Point,
        red_door: Option<Point>,
        odo_slip: f64,
        fx_true: f64,
        dropout_prob: f64,
        displace_midrun: bool,
        prior: Option<&PriorPlan>,
    ) -> (u32, f64, String) {
        let (t, cfg) = test_tune_and_cfg();
        let mut world = SimWorld::new_random_with_start(
            seed,
            10,
            start_pose,
            bin,
            red_door,
            odo_slip,
            fx_true,
            dropout_prob,
        );
        let mut odom = EncoderOdom::new(t, cfg.motor.ppr);
        odom.observe(0, world.ticks);
        let mut ctrl = HuntController::new(t, cfg, 10);
        if let Some(p) = prior {
            ctrl.apply_prior(p);
        }
        let mut cmd = (0, 0);
        let mut pulse_ms = 0u16;
        let mut scale = cfg.motor.speed_scale;

        for _ in 0..6500 {
            if pulse_ms > 0 {
                let dt_on = (f64::from(pulse_ms) * 0.001).min(0.048);
                world.step_physics(cmd.0, cmd.1, cfg.motor.speed_scale, dt_on);
                world.step_physics(0, 0, cfg.motor.speed_scale, (0.050 - dt_on).max(0.002));
                pulse_ms = 0;
            } else {
                world.step_physics(cmd.0, cmd.1, scale, 0.050);
            }
            let (ds, dyaw) = odom.observe(world.now_us, world.ticks);
            let (balls, reds) = world.render();
            let frame = SensorFrame {
                stamp_us: world.now_us.saturating_sub(30_000),
                now_us: world.now_us,
                w: 640,
                h: 360,
                balls: &balls,
                red_regions: &reds,
                encoder_valid: true,
                pose: odom.pose,
                speed: odom.speed,
                omega: odom.omega,
                stopped: odom.stopped(),
                step_ds: ds,
                step_dyaw: dyaw,
            };
            match ctrl.step(&frame) {
                HuntAction::Brake => {
                    cmd = (0, 0);
                    scale = cfg.motor.speed_scale;
                }
                HuntAction::Drive(l, r) => {
                    cmd = (l, r);
                    scale = ctrl.drive_scale(l, r, odom.pose);
                }
                HuntAction::Pulse(l, r, ms) => {
                    cmd = (l, r);
                    pulse_ms = ms;
                    scale = cfg.motor.speed_scale;
                }
                HuntAction::Pick => {
                    cmd = (0, 0);
                    let held = world.try_pick();
                    odom.sync_stationary(world.now_us, world.ticks);
                    ctrl.after_pick(odom.pose, world.now_us, held);
                }
                HuntAction::Release => {
                    cmd = (0, 0);
                    world.try_release();
                    if displace_midrun && world.deposited == 3 {
                        world.displace_some_balls();
                    }
                    odom.sync_stationary(world.now_us, world.ticks);
                    let shift = ctrl.after_release(odom.pose, world.now_us);
                    odom.correct_position(shift);
                }
                HuntAction::Done => break,
            }
        }
        let diag = format!(
            "phase={:?} anch={} bin={:?} pose=({:.2},{:.2},{:.2}) fx={:.0}",
            ctrl.phase,
            ctrl.bins.is_anchored(),
            ctrl.bins.active_goal(),
            world.pose.p.x,
            world.pose.p.y,
            world.pose.yaw,
            ctrl.fx_est,
        );
        (world.deposited, world.now_us as f64 * 1e-6, diag)
    }

    #[test]
    fn kalman_2d_fuses_observations_and_prunes_empty_fov() {
        let mut map = BallMap::default();
        let pose = Pose::default();
        let det = Detection {
            bbox: Box2d {
                x: 320.0,
                y: 190.0,
                w: 39.0,
                h: 39.0,
            },
            score: 0.85,
            cls: 0,
            batch_idx: 0,
        };
        for i in 1..=4 {
            map.update(i * 50_000, pose, 0.0, &[det], 640, 360, FX_640, &[], true);
        }
        assert_eq!(map.confirmed_count(), 1);
        let p = map.best_target(200_000, pose, &[]).unwrap();
        assert!((p.x - 1.05).abs() < 0.12 && p.y.abs() < 0.05);
        for i in 5..=10 {
            map.update(i * 50_000, pose, 0.0, &[], 640, 360, FX_640, &[], true);
        }
        assert_eq!(map.active_count(), 0);
    }

    #[test]
    fn single_bin_rejects_far_door_ranks_real_bucket_and_locks_after_drop() {
        let mut bins = SingleBin::new();
        let mut bounds = ArenaBounds::default();
        bounds.set_exact(ExactArena::from_start_mm(1200.0, 2220.0, 0.0));
        // Far red door 3.0 m straight ahead (outside 2.4 m arena) must be rejected.
        let door = BucketResult {
            area_ratio: 0.010,
            x: 300,
            y: 40,
            w: 37,
            h: 220,
            cx: 318,
            cy: 150,
        };
        bins.observe(
            100_000,
            Pose::default(),
            0.0,
            &[door],
            640,
            360,
            FX_640,
            bounds,
            2,
            false,
            false,
        );
        assert!(bins.active_goal().is_none());

        // Real red bucket at far-left corner inside the 2.4 m arena (~1.8 m away).
        let real_bin = BucketResult {
            area_ratio: 0.05,
            x: 200,
            y: 120,
            w: 62,
            h: 120,
            cx: 231,
            cy: 180,
        };
        for step in 1..=3 {
            bins.observe(
                step * 50_000,
                Pose::default(),
                0.0,
                &[real_bin],
                640,
                360,
                FX_640,
                bounds,
                2,
                false,
                false,
            );
        }
        assert!(bins.confirmed_pos().is_some());

        // After anchoring on drop #1, unrelated distant red blobs are ignored.
        let drop_pose = Pose {
            p: Point::new(1.50, 0.40),
            yaw: 0.0,
        };
        let _ = bins.anchor_at_drop(drop_pose, 500_000);
        assert!(bins.is_anchored());
        let anchored_pos = bins.confirmed_pos().unwrap();
        let distractor = BucketResult {
            area_ratio: 0.06,
            x: 500,
            y: 110,
            w: 75,
            h: 140,
            cx: 538,
            cy: 180,
        };
        bins.observe(
            550_000,
            Pose::default(),
            0.0,
            &[distractor],
            640,
            360,
            FX_640,
            bounds,
            2,
            true,
            false,
        );
        assert!(bins.active_visible().is_none());
        assert!((bins.confirmed_pos().unwrap() - anchored_pos).norm() < 1e-6);
    }

    #[test]
    fn runtime_prior_supports_arbitrary_start_heading_and_adapts_when_shifted() {
        // 1. Parse Round-2 arena prior with rotated start heading (top edge facing down).
        let text_down = "
            frame = arena
            start = 1200, 180
            start_yaw = down
            order_weight = 700
            bin = 150, 150
            ball = 558, 533
        ";
        let plan_down = PriorPlan::parse(text_down);
        assert!(plan_down.warnings.is_empty(), "warnings={:?}", plan_down.warnings);
        assert!(plan_down.exact_arena.is_some());
        // Facing down (+y): top-left corner (150, 150) is behind by 30 mm and RIGHT by 1050 mm (y=-1.05).
        let bp = plan_down.bin.unwrap();
        assert!((bp.x + 0.03).abs() < 1e-3, "bp={bp:?}");
        assert!((bp.y + 1.05).abs() < 1e-3, "bp={bp:?}");
        // Ball at (558, 533): forward = +353 mm, right = 642 mm (y=-0.642).
        assert!((plan_down.balls[0].pos.x - 0.353).abs() < 1e-3);
        assert!((plan_down.balls[0].pos.y + 0.642).abs() < 1e-3);
        // Exact arena walls check: start (0,0) has wall_margin = 0.18 m, center = (1.02, 0.0).
        let ex = plan_down.exact_arena.unwrap();
        assert!((ex.wall_margin(Point::default()) - 0.18).abs() < 1e-3);
        assert!((ex.center().x - 1.02).abs() < 1e-3 && ex.center().y.abs() < 1e-3);

        // 2. Parse 45° diagonal corner start!
        let text_diag = "
            frame = arena
            start = 250, 2150
            start_yaw = 45
            bin = 2150, 250
        ";
        let plan_diag = PriorPlan::parse(text_diag);
        let bp_diag = plan_diag.bin.unwrap();
        // Directly ahead along the diagonal: dx = +1.9 m, dy = -1.9 m -> fwd = 1.9 * sqrt(2) ≈ 2.687 m, left = 0!
        assert!((bp_diag.x - 1.9 * std::f64::consts::SQRT_2).abs() < 1e-3);
        assert!(bp_diag.y.abs() < 1e-3);

        // 3. Simulation with intentionally shifted balls AND a completely wrong
        //    prior bin location (real bin was moved to opposite corner!): must
        //    prune wrong prior via FOV/scan and STILL complete 10/10!
        let start_pose = Pose {
            p: Point::new(0.26, 0.26),
            yaw: 0.785, // 45° corner start!
        };
        let real_bin = Point::new(2.20, 2.20); // opposite far corner!
        let wrong_prior = PriorPlan {
            balls: vec![
                PriorBall { pos: Point::new(0.90, 0.25) },
                PriorBall { pos: Point::new(1.50, -0.30) },
                PriorBall { pos: Point::new(2.10, 0.10) },
            ],
            bin: Some(Point::new(0.95, 0.65)), // wrong phantom bucket spot!
            exact_arena: None,
            order_bonus_m: Some(0.65),
            search_side: None,
            warnings: Vec::new(),
        };
        let (dep, secs, diag) = run_sim_episode(
            9001,
            start_pose,
            real_bin,
            Some(Point::new(1.20, 3.40)),
            0.03,
            610.0,
            0.05,
            false,
            Some(&wrong_prior),
        );
        assert_eq!(
            dep, 10,
            "wrong bin prior + 45° corner start must adapt and deposit 10/10 (got {dep} in {secs:.1}s, {diag})"
        );
    }

    #[test]
    fn asymmetric_speed_boosts_clear_return_only() {
        let (t, cfg) = test_tune_and_cfg();
        let mut ctrl = HuntController::new(t, cfg, 10);
        ctrl.bounds
            .set_exact(ExactArena::from_start_mm(1200.0, 2220.0, 0.0));
        let open_pose = Pose {
            p: Point::new(0.80, 0.0),
            yaw: 0.0,
        };
        // Outbound chase always keeps calibrated base scale (50).
        ctrl.phase = Phase::ChaseBall;
        assert_eq!(ctrl.drive_scale(100, 100, open_pose), 50);
        // Sighted clear straight return in open arena boosts to 100!
        ctrl.phase = Phase::ReturnToBin;
        ctrl.bins.seed_prior(Point::new(1.80, 0.0));
        ctrl.bins.cands[0].visible = Some(BucketResult {
            area_ratio: 0.10,
            x: 270,
            y: 60,
            w: 100,
            h: 180,
            cx: 320,
            cy: 150,
        });
        assert_eq!(ctrl.drive_scale(100, 100, open_pose), 100);
        // Hard steering or wall proximity keeps calibrated base scale (50).
        assert_eq!(ctrl.drive_scale(100, 70, open_pose), 50);
        assert_eq!(ctrl.drive_scale(100, 100, Pose::default()), 50);
        // Close to bucket (area_brake=0.50) tapers cleanly back to base scale (50).
        ctrl.bins.cands[0].visible.as_mut().unwrap().area_ratio = 0.45;
        assert_eq!(ctrl.drive_scale(100, 100, open_pose), 50);
    }

    #[test]
    fn physical_wall_stall_backs_up_and_rejects_red_door_behind_wall() {
        let (t, cfg) = test_tune_and_cfg();
        let mut ctrl = HuntController::new(t, cfg, 10);
        ctrl.phase = Phase::ReturnToBin;
        ctrl.bins.seed_prior(Point::new(1.60, 0.0));
        ctrl.bins.cands[0].observations = 2;
        ctrl.bins.cands[0].confirmed = true;
        let door_blob = BucketResult {
            area_ratio: 0.09,
            x: 275,
            y: 60,
            w: 90,
            h: 180,
            cx: 320,
            cy: 150,
        };
        let mut now_us = 100_000u64;
        // Advance 6 cm forward first so travel >= 4 cm.
        for _ in 0..4 {
            now_us += 50_000;
            let f = SensorFrame {
                stamp_us: now_us - 30_000,
                now_us,
                w: 640,
                h: 360,
                balls: &[],
                red_regions: &[door_blob],
                encoder_valid: true,
                pose: Pose {
                    p: Point::new(0.20, 0.0),
                    yaw: 0.0,
                },
                speed: 0.25,
                omega: 0.0,
                stopped: false,
                step_ds: 0.016,
                step_dyaw: 0.0,
            };
            let _ = ctrl.step(&f);
        }
        // Now simulate hitting the physical wall while staring at the distant red door.
        let mut reversed = false;
        for _ in 0..22 {
            now_us += 50_000;
            let f = SensorFrame {
                stamp_us: now_us - 30_000,
                now_us,
                w: 640,
                h: 360,
                balls: &[],
                red_regions: &[door_blob],
                encoder_valid: true,
                pose: Pose {
                    p: Point::new(0.20, 0.0),
                    yaw: 0.0,
                },
                speed: 0.0,
                omega: 0.0,
                stopped: true,
                step_ds: 0.0,
                step_dyaw: 0.0,
            };
            if let HuntAction::Drive(l, r) = ctrl.step(&f) {
                if l < 0 && r < 0 {
                    reversed = true;
                    break;
                }
            }
        }
        assert!(reversed, "sustained physical stall should trigger short backup");
        assert!(
            ctrl.bins.cands[0].rejected,
            "slamming into wall while staring at <25% unanchored red door should blacklist it"
        );
    }

    #[test]
    fn random_ten_ball_universal_single_bucket_arbitrary_starts_complete_cleanly() {
        // 48 randomized 10-ball arenas (100% map-free Round 1!) covering:
        // 1. Standard bottom-edge start + left-corner bucket + red door behind far wall
        // 2. Standard bottom-edge start + right-corner bucket + red door behind far wall
        // 3. Bottom-edge start + FAR-RIGHT corner bucket (on far wall!) + ±15% fx & slip
        // 4. Left-corner start facing into arena + RIGHT-SIDE middle bucket + mid-run ball shift
        // 5. Arena-CENTER start (facing sideways) + behind-robot bucket + 10% dropout
        // 6. 45° DIAGONAL corner start + opposite-corner bucket + slip & dropout
        let scenarios = [
            (
                "edge_left_bin",
                Pose { p: Point::new(1.20, 0.22), yaw: std::f64::consts::FRAC_PI_2 },
                Point::new(0.16, 0.16),
                Some(Point::new(1.20, 3.40)),
                0.00,
                584.0,
                0.00,
                false,
            ),
            (
                "edge_right_bin",
                Pose { p: Point::new(1.20, 0.22), yaw: std::f64::consts::FRAC_PI_2 },
                Point::new(2.24, 0.16),
                Some(Point::new(0.40, 3.40)),
                0.04,
                640.0,
                0.05,
                false,
            ),
            (
                "edge_far_corner_bin",
                Pose { p: Point::new(1.20, 0.22), yaw: std::f64::consts::FRAC_PI_2 },
                Point::new(2.20, 2.20),
                Some(Point::new(0.30, 3.55)),
                -0.05,
                520.0,
                0.08,
                true,
            ),
            (
                "corner_start_side_bin",
                Pose { p: Point::new(0.24, 0.24), yaw: std::f64::consts::FRAC_PI_2 },
                Point::new(2.22, 1.20),
                Some(Point::new(1.20, 3.50)),
                0.05,
                660.0,
                0.08,
                true,
            ),
            (
                "center_start_behind_bin",
                Pose { p: Point::new(1.20, 1.20), yaw: 0.0 },
                Point::new(0.18, 1.20),
                None,
                0.03,
                600.0,
                0.10,
                false,
            ),
            (
                "diag45_start_far_bin",
                Pose { p: Point::new(0.26, 0.26), yaw: std::f64::consts::FRAC_PI_4 },
                Point::new(2.20, 2.20),
                Some(Point::new(-0.90, 1.20)),
                -0.04,
                560.0,
                0.06,
                false,
            ),
        ];
        let mut completed = 0;
        let mut total_deposited = 0;
        let mut times = Vec::new();
        for (i, (name, start_pose, bin, door, slip, fx, drop_p, displace)) in
            scenarios.iter().enumerate()
        {
            for trial in 0..8 {
                let seed = 4000 + (i as u64) * 97 + trial;
                let (dep, secs, diag) = run_sim_episode(
                    seed,
                    *start_pose,
                    *bin,
                    *door,
                    *slip,
                    *fx,
                    *drop_p,
                    *displace,
                    None,
                );
                total_deposited += dep;
                if dep == 10 {
                    completed += 1;
                    times.push(secs);
                }
                assert!(
                    dep >= 9,
                    "scenario={name} seed={seed} bin={bin:?} only deposited {dep}/10 in {secs:.1}s ({diag})"
                );
            }
        }
        times.sort_by(f64::total_cmp);
        let median = times.get(times.len() / 2).copied().unwrap_or(0.0);
        println!(
            "SINGLE_UNIVERSAL_STRESS completed={completed}/48 deposited={total_deposited}/480 median_s={median:.1}"
        );
        assert!(
            completed >= 46,
            "expected >=46/48 universal completions, got {completed}/48"
        );
    }
}
