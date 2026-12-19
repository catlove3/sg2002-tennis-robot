//! Map-free 10-ball visual + dual-Kalman controller.
//!
//! Architecture:
//!   1. `EncoderOdom` — integrates differential-drive pose `(x, y, yaw)` and
//!      smoothed velocity `(v, omega)` from cumulative `GET_ENCODER` counts.
//!   2. `BallMap` — world-frame multi-target 2D Kalman filter (Joseph-form)
//!      fusing monocular ball projections across all frames, with Mahalanobis
//!      association, duplicate merging, and FOV negative-observation pruning.
//!   3. `BinFilter` — independently locate the right red bucket and left
//!      carton. Select one landmark per successful pick.
//!   4. `BallTracker` (image-space 3-axis Kalman) — closed-loop visual servoing
//!      on `(cx, cy, 1/sqrt(area))` with latency lead compensation so pickup
//!      accuracy does not depend on exact camera intrinsic calibration.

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
const BALL_CLEARANCE_M: f64 = 0.29;
const DROP_REACH_M: f64 = 0.300;
const ARENA_SIZE_M: f64 = 2.40;
const MAX_TRACKS: usize = 24;

/// Conservative 2.4 m x 2.4 m arena wall fence tracked in the robot's
/// start-pose frame (`+x` into the arena from the starting edge).
/// Auto-slides smoothly whenever confirmed balls/bucket or robot poses lie near
/// an edge, so no map table or exact start coordinates are required.
#[derive(Clone, Copy, Debug)]
pub(super) struct ArenaBounds {
    pub x_min: f64,
    pub x_max: f64,
    pub y_min: f64,
    pub y_max: f64,
}

impl Default for ArenaBounds {
    fn default() -> Self {
        Self {
            x_min: -0.18,
            x_max: ARENA_SIZE_M - 0.18,
            y_min: -0.5 * ARENA_SIZE_M,
            y_max: 0.5 * ARENA_SIZE_M,
        }
    }
}

impl ArenaBounds {
    pub(super) fn observe_interior(&mut self, p: Point, margin: f64) {
        if !p.x.is_finite() || !p.y.is_finite() {
            return;
        }
        if p.x - margin < self.x_min {
            self.x_min = p.x - margin;
            self.x_max = self.x_min + ARENA_SIZE_M;
        } else if p.x + margin > self.x_max {
            self.x_max = p.x + margin;
            self.x_min = self.x_max - ARENA_SIZE_M;
        }
        if p.y - margin < self.y_min {
            self.y_min = p.y - margin;
            self.y_max = self.y_min + ARENA_SIZE_M;
        } else if p.y + margin > self.y_max {
            self.y_max = p.y + margin;
            self.y_min = self.y_max - ARENA_SIZE_M;
        }
    }

    pub(super) fn wall_margin(&self, p: Point) -> f64 {
        (p.x - self.x_min)
            .min(self.x_max - p.x)
            .min(p.y - self.y_min)
            .min(self.y_max - p.y)
    }

    pub(super) fn center(&self) -> Point {
        Point::new(
            0.5 * (self.x_min + self.x_max),
            0.5 * (self.y_min + self.y_max),
        )
    }

    pub(super) fn clamp_safe(&self, p: Point, margin: f64) -> Point {
        Point::new(
            p.x.clamp(self.x_min + margin, self.x_max - margin),
            p.y.clamp(self.y_min + margin, self.y_max - margin),
        )
    }

    pub(super) fn explore_waypoint(&self, idx: u32) -> Point {
        const GRID: [(f64, f64); 5] = [
            (0.50, 0.50),
            (0.32, 0.30),
            (0.68, 0.30),
            (0.68, 0.70),
            (0.32, 0.70),
        ];
        let (fx, fy) = GRID[(idx as usize) % GRID.len()];
        Point::new(
            self.x_min + fx * ARENA_SIZE_M,
            self.y_min + fy * ARENA_SIZE_M,
        )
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

        // K = P * S^{-1}
        let k00 = self.p00 * inv00 + self.p01 * inv01;
        let k01 = self.p00 * inv01 + self.p01 * inv11;
        let k10 = self.p01 * inv00 + self.p11 * inv01;
        let k11 = self.p01 * inv01 + self.p11 * inv11;

        let ix = z.x - x.x;
        let iy = z.y - x.y;
        let nx = Point::new(x.x + k00 * ix + k01 * iy, x.y + k10 * ix + k11 * iy);

        // Joseph form: A = I - K, P' = A P A^T + K R K^T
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

    /// Update pose and smoothed velocity from a fresh shaft count reading.
    /// Returns `(ds, dyaw)` integrated in this step.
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

        // A delayed frame can span more than one wheel revolution.
        let ds = 0.5 * (dl + dr);
        let dyaw = (dr - dl) / self.track;
        self.pose = self.pose.arc(ds, dyaw);
        if dt_us >= 1_000 {
            let dt = dt_us as f64 * 1e-6;
            let v_inst = (ds / dt).clamp(-1.0, 1.0);
            let w_inst = (dyaw / dt).clamp(-6.0, 6.0);
            self.speed = 0.55 * self.speed + 0.45 * v_inst;
            self.omega = 0.55 * self.omega + 0.45 * w_inst;
        }
        (ds, dyaw)
    }

    /// Sync counts after a blocking stationary arm maneuver without velocity spikes.
    pub(super) fn sync_stationary(&mut self, at_us: u64, counts: [i32; 2]) {
        let _ = self.observe(at_us, counts);
        self.speed = 0.0;
        self.omega = 0.0;
    }

    pub(super) fn stopped(&self) -> bool {
        self.speed.abs() <= 0.015 && self.omega.abs() <= 0.08
    }

    /// Softly shift world position when re-anchored at the known target bucket.
    pub(super) fn correct_position(&mut self, shift: Point) {
        if shift.x.is_finite() && shift.y.is_finite() && shift.norm() <= 0.35 {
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
    fx_640: f64,
) -> Option<(Point, Cov2, f64, f64)> {
    if img_w <= 0 || r.area_ratio < 0.02 {
        return None;
    }
    let w = img_w as f64;
    let fx = fx_640 * (w / 640.0);
    let bearing = ((0.5 * w - f64::from(r.cx)) / fx).atan();
    let unclipped_h = r.x > 6 && r.x + r.w < img_w - 6 && r.w >= 16;
    let range_width = if unclipped_h {
        Some((fx * BIN_DIAMETER_M) / (f64::from(r.w) * bearing.cos().max(0.35)) + CAM_FORWARD_M)
    } else {
        None
    };
    let range_area = 0.28 / f64::from(r.area_ratio.clamp(0.015, 1.0)).sqrt();
    let range = match range_width {
        Some(rw) if (0.22..=3.2).contains(&rw) => 0.65 * rw + 0.35 * range_area,
        _ => range_area,
    }
    .clamp(0.24, 3.20);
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

#[derive(Clone, Copy, Debug)]
pub(super) struct BallTrack {
    pub pos: Point,
    pub cov: Cov2,
    pub hits: u32,
    pub misses: u32,
    pub last_seen_us: u64,
    pub active: bool,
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
        }
    }
}

/// World-frame multi-ball 2D Kalman map.
#[derive(Clone, Debug)]
pub(super) struct BallMap {
    tracks: [BallTrack; MAX_TRACKS],
    last_us: u64,
}

impl Default for BallMap {
    fn default() -> Self {
        Self {
            tracks: [BallTrack::default(); MAX_TRACKS],
            last_us: 0,
        }
    }
}

impl BallMap {
    pub(super) fn active_count(&self) -> usize {
        self.tracks.iter().filter(|t| t.active).count()
    }

    pub(super) fn confirmed_count(&self) -> usize {
        self.tracks
            .iter()
            .filter(|t| t.active && t.hits >= 2)
            .count()
    }

    /// Diffuse uncertainty slightly over time so displaced balls or mild
    /// odometry drift remain associable.
    fn diffuse(&mut self, now_us: u64) {
        if self.last_us == 0 || now_us <= self.last_us {
            self.last_us = now_us;
            return;
        }
        let dt = ((now_us - self.last_us) as f64 * 1e-6).min(1.0);
        self.last_us = now_us;
        let q = 2.0e-4 * dt; // slow random-walk growth
        for t in &mut self.tracks {
            if !t.active {
                continue;
            }
            t.cov.p00 = (t.cov.p00 + q).min(0.25);
            t.cov.p11 = (t.cov.p11 + q).min(0.25);
            if t.hits == 1 && now_us.saturating_sub(t.last_seen_us) > 10_000_000 {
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
        bin_pos: Option<Point>,
        allow_negative: bool,
    ) {
        self.diffuse(now_us);
        let mut matched = [false; MAX_TRACKS];

        for d in detections {
            let Some((z, r, _range, _bearing)) = project_ball(pose, d, img_w, img_h, fx_640) else {
                continue;
            };
            // Ignore balls already lying inside the confirmed red bucket.
            if bin_pos.is_some_and(|b| (z - b).norm() < 0.19) {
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
                if (d2 < 16.0 && dist < 0.45) || dist < 0.20 {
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
                };
                matched[slot] = true;
            }
        }

        // Negative observation: clear tracks that should be clearly visible in
        // central FOV but were not seen while turning slowly.
        if allow_negative && omega.abs() < 0.70 {
            for (i, t) in self.tracks.iter_mut().enumerate() {
                if !t.active || matched[i] {
                    continue;
                }
                let rel = pose.predict(t.pos);
                if (0.32..=1.85).contains(&rel.range) && rel.bearing.abs() <= 0.34 {
                    t.misses = t.misses.saturating_add(1);
                    if (t.hits <= 1 && t.misses >= 2) || t.misses >= 4 {
                        t.active = false;
                    }
                }
            }
        }

        // Merge duplicate tracks that converged within 11 cm.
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
                    self.tracks[keep].pos = nx;
                    self.tracks[keep].cov = np;
                    self.tracks[keep].hits = self.tracks[keep].hits.saturating_add(other.hits);
                    self.tracks[keep].last_seen_us =
                        self.tracks[keep].last_seen_us.max(other.last_seen_us);
                    self.tracks[drop].active = false;
                }
            }
        }
    }

    fn alloc_slot(&self) -> Option<usize> {
        if let Some(i) = self.tracks.iter().position(|t| !t.active) {
            return Some(i);
        }
        // Evict weakest/oldest 1-hit track if full.
        self.tracks
            .iter()
            .enumerate()
            .min_by_key(|(_, t)| (t.hits, t.last_seen_us))
            .map(|(i, _)| i)
    }

    /// Remove any tracked balls within `radius_m` of `center`.
    pub(super) fn clear_near(&mut self, center: Point, radius_m: f64) {
        for t in &mut self.tracks {
            if t.active && (t.pos - center).norm() <= radius_m {
                t.active = false;
            }
        }
    }

    /// Check if any tracked ball lies in the robot's rear backup cone.
    pub(super) fn ball_behind(&self, pose: Pose, max_back: f64) -> bool {
        for t in &self.tracks {
            if !t.active {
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

    /// Find the closest tracked ball within `max_range` in front of the robot.
    pub(super) fn close_front_ball(&self, pose: Pose, max_range: f64) -> Option<(Point, f64, f64)> {
        let mut best: Option<(Point, f64, f64, f64)> = None;
        for t in &self.tracks {
            if !t.active {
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

    /// Count how many OTHER tracked balls obstruct the straight corridor from `pose` to `target`.
    pub(super) fn corridor_blockers(&self, pose: Pose, target: Point, clear_r: f64) -> u32 {
        let dist = (target - pose.p).norm();
        if dist < 0.25 {
            return 0;
        }
        let mut count = 0u32;
        for t in &self.tracks {
            if !t.active || (t.pos - target).norm() < 0.16 {
                continue;
            }
            let (s, perp) = seg_proj_perp(pose.p, target, t.pos);
            if s > -0.02 && s < dist - 0.14 && perp < clear_r {
                count += 1;
            }
        }
        count
    }

    /// Compute a clearance-checked 2D waypoint from `pose.p` toward `goal`,
    /// routing around any blocking balls in `BallMap` (and optionally the bucket)
    /// while staying strictly inside `bounds`.
    pub(super) fn plan_waypoint(
        &self,
        now_us: u64,
        pose: Pose,
        goal: Point,
        ignore_ball: Option<Point>,
        avoid_bin: Option<Point>,
        bounds: ArenaBounds,
    ) -> Point {
        const R_BALL: f64 = BALL_CLEARANCE_M;
        const R_BIN: f64 = 0.34;
        const OBSTACLE_MAX_AGE_US: u64 = 18_000_000;
        let ab = goal - pose.p;
        let len = ab.norm();
        if len < 0.18 {
            return goal;
        }

        // Find the nearest blocking obstacle along segment pose.p -> goal.
        // Only treat recently observed tracks as hard collision obstacles so
        // displaced/drifted ghost tracks never create permanent invisible walls.
        let mut blocker: Option<(Point, f64, f64)> = None;
        for t in &self.tracks {
            if !t.active || now_us.saturating_sub(t.last_seen_us) > OBSTACLE_MAX_AGE_US {
                continue;
            }
            if ignore_ball.is_some_and(|ig| (t.pos - ig).norm() < 0.18) {
                continue;
            }
            let (s, perp) = seg_proj_perp(pose.p, goal, t.pos);
            if s > -0.04 && s < len - 0.14 && perp < R_BALL {
                if blocker.is_none_or(|(_, _, bs)| s < bs) {
                    blocker = Some((t.pos, R_BALL, s));
                }
            }
        }
        if let Some(bp) = avoid_bin {
            if (bp - goal).norm() >= 0.22 {
                let (s, perp) = seg_proj_perp(pose.p, goal, bp);
                if s > -0.04 && s < len - 0.14 && perp < R_BIN {
                    if blocker.is_none_or(|(_, _, bs)| s < bs) {
                        blocker = Some((bp, R_BIN, s));
                    }
                }
            }
        }

        let Some((obs, obs_r, _)) = blocker else {
            return goal;
        };

        let u = Point::new(ab.x / len, ab.y / len);
        let n = Point::new(-u.y, u.x);
        let off1 = obs_r + 0.12;
        let off2 = obs_r + 0.17;
        let cands = [
            obs + n * off1,
            obs - n * off1,
            obs + n * off2 - u * 0.08,
            obs - n * off2 - u * 0.08,
        ];

        let mut best_pt = cands[0];
        let mut best_cost = f64::INFINITY;
        for c in cands {
            let mut cost = (c - pose.p).norm() + (goal - c).norm();
            let wm = bounds.wall_margin(c);
            if wm < 0.23 {
                cost += 12.0 + 45.0 * (0.23 - wm);
            }
            let mid = Point::new(0.5 * (pose.p.x + c.x), 0.5 * (pose.p.y + c.y));
            let wm_mid = bounds.wall_margin(mid);
            if wm_mid < 0.20 {
                cost += 8.0 + 30.0 * (0.20 - wm_mid);
            }
            let seg_len = (c - pose.p).norm();
            for t in &self.tracks {
                if !t.active
                    || now_us.saturating_sub(t.last_seen_us) > OBSTACLE_MAX_AGE_US
                    || ignore_ball.is_some_and(|ig| (t.pos - ig).norm() < 0.18)
                {
                    continue;
                }
                if (c - t.pos).norm() < R_BALL {
                    cost += 6.0;
                }
                let (s, perp) = seg_proj_perp(pose.p, c, t.pos);
                if s > 0.02 && s < seg_len - 0.04 && perp < R_BALL - 0.02 {
                    cost += 4.5;
                }
            }
            if let Some(bp) = avoid_bin {
                if (c - bp).norm() < R_BIN {
                    cost += 8.0;
                }
                let (s, perp) = seg_proj_perp(pose.p, c, bp);
                if s > 0.02 && s < seg_len - 0.04 && perp < R_BIN - 0.02 {
                    cost += 6.0;
                }
            }
            if cost < best_cost {
                best_cost = cost;
                best_pt = c;
            }
        }
        bounds.clamp_safe(best_pt, 0.22)
    }

    /// Pick the best remembered ball to visit next, preferring confirmed tracks
    /// (`hits >= 2`), unobstructed corridors, close distance, and small turn angle;
    /// skips spots near the bin.
    pub(super) fn best_target(&self, pose: Pose, bin_pos: Option<Point>) -> Option<Point> {
        let has_confirmed = self
            .tracks
            .iter()
            .any(|t| t.active && t.hits >= 2 && bin_pos.is_none_or(|b| (t.pos - b).norm() >= 0.22));
        let min_hits = if has_confirmed { 2 } else { 1 };
        self.tracks
            .iter()
            .filter(|t| {
                t.active && t.hits >= min_hits && bin_pos.is_none_or(|b| (t.pos - b).norm() >= 0.22)
            })
            .min_by(|a, b| {
                let score = |pt: Point| {
                    let p = pose.predict(pt);
                    let blocks = self.corridor_blockers(pose, pt, 0.24) as f64;
                    p.range + 0.25 * p.bearing.abs() + 0.85 * blocks
                };
                score(a.pos).total_cmp(&score(b.pos))
            })
            .map(|t| t.pos)
    }
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub(super) enum Target {
    Red,
    Carton,
}

/// One stationary landmark in the start frame.
#[derive(Clone, Copy, Debug)]
pub(super) struct BinFilter {
    pub kind: Target,
    pub pos: Point,
    cov: Cov2,
    observations: i32,
    pub confirmed: bool,
    pub visible: Option<BucketResult>,
}

impl BinFilter {
    fn new() -> Self {
        Self {
            kind: Target::Red,
            pos: Point::default(),
            cov: Cov2::iso(1.0),
            observations: 0,
            confirmed: false,
            visible: None,
        }
    }

    pub(super) fn confirmed_pos(&self) -> Option<Point> {
        self.confirmed.then_some(self.pos)
    }

    // The start frame has +x forward and +y left. The corner only guides
    // search and association. The first observation supplies the range.
    fn start_right() -> Point {
        let field = ArenaBounds::default();
        Point::new(field.x_min, field.y_min)
    }

    fn goal(&self, opposite: Option<Point>) -> Point {
        self.confirmed_pos().unwrap_or_else(|| {
            if let Some(p) = opposite {
                return Point::new(p.x, -p.y);
            }
            let p = Self::start_right();
            if self.kind == Target::Carton {
                Point::new(p.x, -p.y)
            } else {
                p
            }
        })
    }

    fn observe(
        &mut self,
        frame: &mut SensorFrame<'_>,
        fx: f64,
        confirm_frames: i32,
        target: Point,
    ) {
        let regions = match self.kind {
            Target::Red => frame.red_regions,
            Target::Carton => frame.carton_regions,
        };
        let best = regions
            .iter()
            .copied()
            .filter_map(|mut r| {
                let (z, noise, _, _) = match self.kind {
                    Target::Red => project_bin(frame.pose, r, frame.w, fx)?,
                    Target::Carton => {
                        // The carton can fill the width well before the jaw reaches
                        // its rim. Use its floor edge, independent of box width.
                        // Ball centers at 1 m and 0.21 m give cy ≈ 188 + 3.25/depth.
                        let bottom = r.y + r.h - frame.h / 2 - 8;
                        if bottom <= 0 {
                            return None;
                        }
                        let focal = fx * f64::from(frame.w) / 640.0;
                        let depth = (3.25 + FX_640 * BALL_DIAMETER_M * 0.5) / f64::from(bottom);
                        let bearing = (f64::from(frame.w / 2 - r.cx) / focal).atan();
                        let range = CAM_FORWARD_M + depth / bearing.cos() + BIN_DIAMETER_M * 0.5;
                        // Express the measured range on the same scale used by dock control.
                        r.area_ratio = (0.28 / range).powi(2) as f32;
                        let z = frame.pose.p + Point::polar(range, frame.pose.yaw + bearing);
                        (z, Cov2::iso((0.08 + range * 0.16).powi(2)), range, bearing)
                    }
                };
                let error = (z - target).norm();
                // After a long blind return the bearings can disagree even
                // with the axle at the landmark. Match on its own side only.
                let on_approach =
                    (frame.pose.p - target).norm() < 2.0 * DROP_REACH_M && z.y * target.y > 0.0;
                let radius = if on_approach {
                    ARENA_SIZE_M * 0.5
                } else {
                    ARENA_SIZE_M * 0.25
                };
                (error <= radius).then_some((error, r, z, noise))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0));

        self.visible = best.and_then(|(_, r, z, noise)| {
            if self.confirmed {
                // The landmark stays fixed. Apply the bearing and position
                // residuals to the axle estimate in the start frame.
                const GAIN: f64 = 0.12;
                let predicted = self.pos - frame.pose.p;
                let observed = z - frame.pose.p;
                let dyaw = GAIN * angle(predicted.arg() - observed.arg());
                frame.pose.yaw = angle(frame.pose.yaw + dyaw);
                frame.pose.p = frame.pose.p + (predicted - observed.rotated(dyaw)) * GAIN;
            } else {
                if self.observations == 0 {
                    self.pos = z;
                    self.cov = noise;
                    self.observations = 1;
                } else {
                    (self.pos, self.cov) = self.cov.kalman_update(self.pos, z, noise);
                    self.observations += 1;
                }
                self.confirmed = self.observations >= confirm_frames;
            }
            self.confirmed.then_some(r)
        });
    }

    /// At release the arm measures our position relative to the fixed bin.
    fn drop_correction(&self, pose: Pose) -> Point {
        let drop = pose.p + Point::polar(DROP_REACH_M, pose.yaw);
        (self.pos - drop) * 0.5
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub(super) enum HuntAction {
    Brake,
    Drive(i32, i32),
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
    pub carton_regions: &'a [BucketResult],
    pub encoder_valid: bool,
    pub pose: Pose,
    pub speed: f64,
    pub omega: f64,
    pub step_ds: f64,
    pub step_dyaw: f64,
}

/// A continuous forward run must first advance, then stop on both wheels.
#[derive(Default)]
struct Contact {
    last_us: u64,
    travel: f64,
    quiet_us: u64,
    reverse_until: u64,
}

impl Contact {
    fn blocked(&mut self, v: &SensorFrame<'_>, action: HuntAction, track_mm: i32) -> bool {
        if !v.encoder_valid || !matches!(action, HuntAction::Drive(l,r) if l > 0 && r > 0) {
            *self = Self::default();
            return false;
        }
        let dt = v.now_us.saturating_sub(self.last_us);
        self.last_us = v.now_us;
        if dt > 200_000 {
            self.travel = 0.0;
            self.quiet_us = 0;
            return false;
        }
        let wheel = v.step_ds.abs() + v.step_dyaw.abs() * f64::from(track_mm) * 0.0005;
        if wheel > 0.006 * dt as f64 * 1e-6 {
            self.travel += v.step_ds;
            self.quiet_us = 0;
        } else if self.travel >= 0.04 {
            self.quiet_us += dt;
        }
        self.quiet_us >= 900_000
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
    pub bin: BinFilter,
    pub other: Option<BinFilter>,
    contact: Contact,
    pub bounds: ArenaBounds,
    tracker: BallTracker,
    focus: Option<Point>,
    pub estimate: Option<Estimate>,
    pub via: Option<Point>,
    scan_turned: f64,
    phase_dist: f64,
    phase_start_us: u64,
    chase_misses: u32,
    backup_frames: u32,
    align_stall_frames: u32,
    align_last_sign: i32,
    align_flip_count: u32,
    last_fine_pivot: bool,
    pub fx_est: f64,
    prev_flow: Option<(f64, u64, bool)>,
    explore_count: u32,
    backoff_goal_m: f64,
    turn_goal_rad: f64,
    turn_dir: i32,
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
            bin: BinFilter::new(),
            other: None,
            contact: Contact::default(),
            bounds: ArenaBounds::default(),
            tracker: BallTracker::default(),
            focus: None,
            estimate: None,
            via: None,
            scan_turned: 0.0,
            phase_dist: 0.0,
            phase_start_us: 0,
            chase_misses: 0,
            backup_frames: 0,
            align_stall_frames: 0,
            align_last_sign: 0,
            align_flip_count: 0,
            last_fine_pivot: false,
            fx_est: FX_640,
            prev_flow: None,
            explore_count: 0,
            backoff_goal_m: 0.14,
            turn_goal_rad: 0.0,
            turn_dir: 1,
            preview: 0.0,
        }
    }

    pub(super) fn with_carton(mut self) -> Self {
        self.other = Some(BinFilter {
            kind: Target::Carton,
            ..BinFilter::new()
        });
        self
    }

    pub(super) fn destination(&self) -> Point {
        self.bin.goal(self.other.and_then(|b| b.confirmed_pos()))
    }

    /// True when the vision pipeline can skip YOLO to maximize docking rate.
    pub(super) fn skip_yolo_for_close_bin(&self) -> bool {
        self.phase == Phase::ReturnToBin && self.bin.visible.is_some_and(|r| r.area_ratio >= 0.35)
    }

    pub(super) fn on_camera_braked(&mut self) {
        self.contact = Contact::default();
        self.tracker.reset();
        self.estimate = None;
        self.focus = None;
        self.preview = 0.0;
        self.last_fine_pivot = false;
    }

    /// Called right after the arm completes a pick cycle.
    pub(super) fn after_pick(&mut self, pose: Pose, now_us: u64, held: bool) {
        self.via = None;
        self.contact = Contact::default();
        self.phase = if held {
            if let Some(other) = &mut self.other {
                let current = self.bin.goal(other.confirmed_pos());
                let alternative = other.goal(self.bin.confirmed_pos());
                if (alternative - pose.p).norm() < (current - pose.p).norm() {
                    std::mem::swap(&mut self.bin, other);
                }
            }
            let grab_pt = pose.p + Point::polar(GRAB_REACH_M, pose.yaw);
            self.balls.clear_near(grab_pt, 0.22);
            Phase::ReturnToBin
        } else {
            Phase::SeekBall
        };
        self.tracker.reset();
        self.estimate = None;
        self.focus = None;
        self.preview = 0.0;
        self.chase_misses = 0;
        self.backup_frames = 0;
        self.scan_turned = 0.0;
        self.align_stall_frames = 0;
        self.align_last_sign = 0;
        self.align_flip_count = 0;
        self.last_fine_pivot = false;
        self.bin.visible = None;
        self.phase_start_us = now_us;
        self.phase_dist = 0.0;
    }

    /// Called right after the arm opens over the bucket. Returns an optional
    /// soft odometry correction derived from the anchored bucket position.
    pub(super) fn after_release(&mut self, pose: Pose, now_us: u64) -> Point {
        self.deposited = self.deposited.saturating_add(1);
        let shift = self.bin.drop_correction(pose);
        let corrected_pose = Pose {
            p: pose.p + shift,
            yaw: pose.yaw,
        };
        self.bounds.observe_interior(self.bin.pos, 0.13);
        // Only sightings on this return leg share the latest bucket fix.
        for track in &mut self.balls.tracks {
            track.active &= track.last_seen_us >= self.phase_start_us;
        }
        self.balls.clear_near(self.bin.pos, 0.20);
        self.tracker.reset();
        self.estimate = None;
        self.focus = None;
        self.preview = 0.0;
        self.backup_frames = 0;
        self.scan_turned = 0.0;
        self.align_stall_frames = 0;
        self.align_last_sign = 0;
        self.align_flip_count = 0;
        self.last_fine_pivot = false;
        self.phase_dist = 0.0;
        self.phase_start_us = now_us;
        self.bin.visible = None;
        if self.deposited >= self.target_balls {
            self.phase = Phase::Complete;
            return shift;
        }
        // Back straight away from the bucket rim (~16 cm) while the arm stays
        // raised at the lift pose so folding to ready or pivoting never clips
        // or knocks over the bucket.
        let p_back_check = corrected_pose.p - Point::polar(0.16, corrected_pose.yaw);
        let wall_tight = self.bounds.wall_margin(p_back_check) < 0.17;
        self.backoff_goal_m = if wall_tight { 0.08 } else { 0.16 };

        // Plan post-drop turn away from the bucket toward the best remembered ball.
        if let Some(next_ball) = self
            .balls
            .best_target(corrected_pose, self.bin.confirmed_pos())
        {
            let bearing = corrected_pose.predict(next_ball).bearing;
            let mag = bearing.abs().max(1.25);
            self.turn_dir = if bearing >= 0.0 { -1 } else { 1 };
            self.turn_goal_rad = mag;
        } else {
            // Turn toward the arena center (guaranteed away from a corner bucket).
            let to_center = corrected_pose.predict(self.bounds.center()).bearing;
            self.turn_dir = if to_center >= 0.0 { -1 } else { 1 };
            self.turn_goal_rad = to_center.abs().max(2.10);
        }
        self.phase = Phase::PostDropBackoff;
        shift
    }

    /// Keep the calibrated scale except on a direct, sighted approach.
    /// Fade the extra speed out before the original bucket braking zone.
    pub(super) fn drive_scale(&self, left: i32, right: i32) -> i32 {
        let base = self.cfg.motor.speed_scale;
        match (self.phase, self.via, self.bin.visible) {
            (Phase::ReturnToBin, None, Some(red)) => {
                let straight = ((left.min(right) - 70) as f32 / 30.0).clamp(0.0, 1.0);
                let far = (2.0 - 4.0 * red.area_ratio / self.cfg.bucket.area_brake).clamp(0.0, 1.0);
                base + ((100 - base) as f32 * straight * far).round() as i32
            }
            _ => base,
        }
    }

    fn steer(&self, speed: i32, right: i32) -> HuntAction {
        let bias = if self.cfg.chassis.turn_reverse {
            -right
        } else {
            right
        };
        // Leave room for both wheels to apply the full steering differential.
        let speed = speed.min(100 - bias.abs());
        HuntAction::Drive(speed + bias, speed - bias)
    }

    /// Tap-and-settle fine in-place alignment: prevents motor-inertia ping-pong
    /// over tight dead zones while stepping up torque automatically if static
    /// friction stalls a low-PWM tap.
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
        let x_pred = err_px as f64 + v.omega * (ahead + 0.095) * fx;

        // If rotational momentum is already carrying the target into or past
        // center, or if we are in the fine zone and still coasting, brake now
        // to let the chassis settle before deciding whether another tap is needed.
        if x_pred.abs() <= f64::from(dead_px)
            || (err_px as f64) * x_pred < 0.0
            || (abs_err < 95 && v.omega.abs() > 0.30)
        {
            self.last_fine_pivot = false;
            return HuntAction::Brake;
        }

        let base_spd = if abs_err < 85 {
            self.t.search.min(12)
        } else if abs_err < 140 {
            self.t.search.min(20)
        } else {
            self.t.search
        };
        let damped = (base_spd >> self.align_flip_count).max(1);
        let turn_spd = if self.align_stall_frames >= 4 {
            self.t.search
        } else if self.align_stall_frames >= 2 {
            (damped + 10).min(self.t.search)
        } else {
            damped
        };
        self.align_last_sign = sign;
        self.last_fine_pivot = true;
        self.steer(0, sign * turn_spd)
    }

    fn reset_align(&mut self) {
        self.last_fine_pivot = false;
        self.align_stall_frames = 0;
        self.align_last_sign = 0;
        self.align_flip_count = 0;
    }

    /// Self-calibrate effective horizontal focal length (`fx` at 640 px width)
    /// from pure rotational optical flow `dcx / dyaw = fx / cos^2(bearing)`.
    /// Starts at real-car calibrated `FX_640 = 584` and automatically adapts to
    /// any camera lens/FOV without hardcoding simulator constants.
    fn calibrate_fx(&mut self, v: &SensorFrame<'_>, playable: &[Detection]) {
        if v.w <= 0 {
            return;
        }
        let scale_640 = 640.0 / v.w as f64;
        let obs: Option<(f64, bool)> = if playable.len() == 1 {
            let cx = f64::from(playable[0].bbox.x) * scale_640;
            ((90.0..=550.0).contains(&cx)).then_some((cx, false))
        } else if let Some(r) = self.bin.visible {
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

    fn drive_to_point(&mut self, v: &SensorFrame<'_>, target: Point, max_speed: i32) -> HuntAction {
        self.last_fine_pivot = false;
        self.align_stall_frames = 0;
        // The bucket is a stationary landmark. Only axle waypoints are
        // constrained by the moving estimate of the court boundaries.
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
        let max_bias = self.cfg.chassis.turn_pulse_speed_diff.max(14);
        let bias = ((-err * 42.0) as i32).clamp(-max_bias, max_bias);
        let spd = if rel.range < 0.30 {
            max_speed.min(self.t.near)
        } else {
            max_speed
        };
        self.steer(spd, bias)
    }

    fn filter_playable_balls(&self, v: &SensorFrame<'_>) -> Vec<Detection> {
        let bin_world = self.bin.confirmed_pos();
        v.balls
            .iter()
            .copied()
            .filter(|d| {
                if !valid_box(d, v.w, v.h) {
                    return false;
                }
                // Exclude balls in either receptacle, including the inactive one.
                for r in self
                    .bin
                    .visible
                    .into_iter()
                    .chain(self.other.and_then(|b| b.visible))
                {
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
                // Ignore detections projecting inside the confirmed world bucket.
                for bp in bin_world
                    .into_iter()
                    .chain(self.other.and_then(|b| b.confirmed_pos()))
                {
                    if let Some((wp, _, _, _)) = project_ball(v.pose, d, v.w, v.h, self.fx_est) {
                        if (wp - bp).norm() < 0.19 {
                            return false;
                        }
                    }
                }
                true
            })
            .collect()
    }

    pub(super) fn step(&mut self, v: &mut SensorFrame<'_>) -> HuntAction {
        if self.phase == Phase::Complete || self.deposited >= self.target_balls {
            self.phase = Phase::Complete;
            return HuntAction::Done;
        }
        if self.phase_start_us == 0 {
            self.phase_start_us = v.now_us;
        }
        let goal = self.destination();
        self.bin
            .observe(v, self.fx_est, self.cfg.bucket.confirm_frames, goal);
        if let Some(other) = &mut self.other {
            let goal = other.goal(self.bin.confirmed_pos());
            other.observe(v, self.fx_est, self.cfg.bucket.confirm_frames, goal);
        }
        if self.contact.reverse_until != 0 {
            if v.now_us < self.contact.reverse_until {
                return self.steer(-self.cfg.chassis.backward_speed, 0);
            }
            self.contact = Contact::default();
            return HuntAction::Brake;
        }
        self.bounds.observe_interior(v.pose.p, 0.15);
        let playable = self.filter_playable_balls(v);
        self.calibrate_fx(v, &playable);

        // Update the multi-ball 2D Kalman map.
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
                self.bin.confirmed_pos(),
                allow_negative,
            );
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
        if self.contact.blocked(v, action, self.t.track_mm) {
            self.contact.reverse_until = v.now_us + 900_000;
            self.via = None;
            self.focus = None;
            self.tracker.reset();
            println!(
                "TEN_BLOCKED {} {:?} target={:?}",
                v.now_us, self.phase, self.bin.kind
            );
            return self.steer(-self.cfg.chassis.backward_speed, 0);
        }
        action
    }

    // Only compare simultaneous sightings. A point from the previous frame
    // identifies the tracked ball, but cannot block a path on its own.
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
        let clearance = f64::from(self.t.track_mm) * 0.0005 + BALL_DIAMETER_M * 0.5;
        let clear_lane = |ball: &LiveBall| {
            !live.iter().any(|peer| {
                if peer.range + BALL_DIAMETER_M * 0.75 >= ball.range {
                    return false;
                }
                let (along, side) = seg_proj_perp(v.pose.p, ball.pos, peer.pos);
                along > 0.0 && side < clearance
            })
        };
        // Keep the same side of a group through box reordering, score changes
        // and changes in apparent diameter. A nearer ball in the lane wins.
        if let Some(focus) = self.focus {
            let dist = |b: &LiveBall| (b.pos - focus).norm();
            if let Some(b) = live.iter().min_by(|a, b| dist(a).total_cmp(&dist(b))) {
                if dist(b) < BALL_DIAMETER_M + 0.12 * b.range && clear_lane(b) {
                    return Some(*b);
                }
            }
        }
        let cost = |b: &LiveBall| {
            let neighbors = live
                .iter()
                .filter(|p| p.index != b.index && (p.pos - b.pos).norm() < 1.5 * BALL_DIAMETER_M)
                .count();
            // Prefer exposed edges to lowering the jaw between two balls.
            b.range + BALL_DIAMETER_M * neighbors as f64 + GRAB_REACH_M * b.bearing.abs()
        };
        live.iter().copied().filter(clear_lane).min_by(|a, b| {
            cost(a)
                .total_cmp(&cost(b))
                .then(a.bearing.total_cmp(&b.bearing))
        })
    }

    fn enter_chase(
        &mut self,
        v: &SensorFrame<'_>,
        playable: &[Detection],
        ball: LiveBall,
    ) -> HuntAction {
        self.tracker.reset();
        self.focus = Some(ball.pos);
        self.estimate = self.tracker.observe(
            Duration::from_micros(v.stamp_us),
            v.w,
            v.h,
            std::slice::from_ref(&playable[ball.index]),
        );
        self.phase = Phase::ChaseBall;
        self.phase_start_us = v.now_us;
        self.chase_misses = 0;
        self.backup_frames = 0;
        self.scan_turned = 0.0;
        self.reset_align();
        let ahead =
            v.now_us.saturating_sub(v.stamp_us) as f64 * 1e-6 + self.t.lead_ms as f64 * 0.001;
        self.chase_from_estimate(v, &playable[ball.index], ahead as f32)
    }

    fn step_seek(&mut self, v: &SensorFrame<'_>, playable: &[Detection]) -> HuntAction {
        self.last_fine_pivot = false;
        // Let the camera choose before consulting the map.
        if let Some(best) = self.pick_best_visible(v, playable) {
            return self.enter_chase(v, playable, best);
        }

        // 2. Otherwise consult the world-frame 2D Kalman ball map and route safely.
        if let Some(mem_pt) = self.balls.best_target(v.pose, self.bin.confirmed_pos()) {
            let rel = v.pose.predict(mem_pt);
            if rel.range < 0.24 {
                // We arrived at the remembered spot and saw no ball: clear it.
                self.balls.clear_near(mem_pt, 0.28);
            } else {
                let wp = self.balls.plan_waypoint(
                    v.now_us,
                    v.pose,
                    mem_pt,
                    Some(mem_pt),
                    self.bin.confirmed_pos(),
                    self.bounds,
                );
                return self.drive_to_point(v, self.bounds.clamp_safe(wp, 0.18), self.t.mid);
            }
        }

        // Change viewpoint when neither the camera nor the map has a ball.
        self.phase = Phase::Explore;
        self.phase_start_us = v.now_us;
        self.step_explore(v, playable)
    }

    fn step_chase(
        &mut self,
        v: &SensorFrame<'_>,
        playable: &[Detection],
        ahead: f32,
    ) -> HuntAction {
        self.preview = 0.0;
        if let Some(ball) = self.pick_best_visible(v, playable) {
            let target = &playable[ball.index];
            let stamp = Duration::from_micros(v.stamp_us);
            self.estimate = self
                .tracker
                .observe(stamp, v.w, v.h, std::slice::from_ref(target));
            if self.estimate.is_none() {
                return self.enter_chase(v, playable, ball);
            }
            self.focus = Some(ball.pos);
            self.chase_misses = 0;
            return self.chase_from_estimate(v, target, ahead);
        }
        self.estimate = None;
        self.chase_misses = self.chase_misses.saturating_add(1);
        if let Some((_bp, dx, dy)) = self.balls.close_front_ball(v.pose, 0.36) {
            if dx < 0.24 && self.backup_frames < 10 {
                let p_back = v.pose.p - Point::polar(0.10, v.pose.yaw);
                if self.bounds.wall_margin(p_back) >= 0.18 && !self.balls.ball_behind(v.pose, 0.30)
                {
                    self.backup_frames = self.backup_frames.saturating_add(1);
                    return self.steer(-self.cfg.chassis.backward_speed, 0);
                }
            }
            if self.chase_misses <= 10 {
                let turn_right = if dy >= 0.0 { -1 } else { 1 };
                return self.steer(0, turn_right * self.t.search.min(26));
            }
        }

        if self.chase_misses <= 3 {
            return HuntAction::Brake;
        }
        // Resume from the map after the target leaves the image.
        self.tracker.reset();
        self.estimate = None;
        self.focus = None;
        self.phase = Phase::SeekBall;
        self.phase_start_us = v.now_us;
        self.scan_turned = 0.0;
        self.step_seek(v, playable)
    }

    fn chase_from_estimate(
        &mut self,
        v: &SensorFrame<'_>,
        target: &Detection,
        ahead: f32,
    ) -> HuntAction {
        let Some(e) = self.estimate else {
            return HuntAction::Brake;
        };
        let b = target.bbox;
        let clipped = ball_bottom_clipped(target, v.h);
        let frame_area = (v.w * v.h).max(1) as f32;
        // When the lower frame edge clips the ball, b.h shrinks while b.w still
        // tracks the full horizontal diameter of the sphere.
        let area = if clipped {
            (b.w * b.w) / frame_area
        } else {
            (b.w * b.h) / frame_area
        };
        let aim = v.w / 2 + self.t.aim_px;
        let raw = b.x.round() as i32 - aim;
        let fx = self.fx_est * (v.w as f64 / 640.0);
        let eff_center = if self.align_flip_count >= 2 {
            (self.t.center_px + 20).min((0.085 * fx) as i32)
        } else {
            self.t.center_px
        };
        // One tenth of a ball diameter is about 7 mm at the jaw. The
        // centering window widens with the box only on the final approach.
        let eff_center = eff_center.max((b.w * 0.10) as i32);
        let centered = raw.abs() <= eff_center;
        let close = self.cfg.grab.grab_area;
        let c = self.cfg.chassis;

        // Depth is proportional to 1/sqrt(area). Trial 38 advanced 11 mm
        // at 0.12 m/s after issuing Pick. Schedule the brake for the
        // calibrated contact distance, using this frame and wheel speed.
        let depth_at_grab = fx * BALL_DIAMETER_M / f64::from(frame_area * close).sqrt();
        let coast_m = v.speed.max(0.0) * 0.085;
        let brake_area = close / (1.0 + coast_m / depth_at_grab).powi(2) as f32;
        if centered && area >= brake_area {
            return HuntAction::Pick;
        }

        // Turn before rolling into a close ball off the chassis centerline.
        let need_inplace = raw.abs() > 135
            || (!centered && area >= 0.15)
            || (!centered && area >= c.turn_inplace_area.min(close));
        if need_inplace {
            return self.fine_pivot(v, raw, eff_center, fx, f64::from(ahead));
        }

        self.reset_align();

        self.preview = e.approach_area(Duration::from_secs_f32(ahead));
        let size = area.max(self.preview);
        let speed = if size < c.chase_far_area {
            self.t.far
        } else if size < c.chase_mid_area {
            // Blend into the final crawl over the last half of the mid band.
            let span = (c.chase_mid_area - c.chase_far_area) * 0.5;
            let fraction = ((c.chase_mid_area - size) / span).min(1.0);
            self.t.near + ((self.t.mid - self.t.near) as f32 * fraction).round() as i32
        } else {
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

    /// Project only the balls in this frame onto the route to the drop point.
    fn carry_waypoint(
        &self,
        v: &SensorFrame<'_>,
        balls: &[Detection],
        goal: Point,
    ) -> Option<Point> {
        let delta = goal - v.pose.p;
        let forward = Point::polar(1.0, delta.arg());
        let left = Point::new(-forward.y, forward.x);
        let clearance = BALL_CLEARANCE_M;
        balls
            .iter()
            .filter_map(|d| {
                let (ball, _, _, _) = project_ball(v.pose, d, v.w, v.h, self.fx_est)?;
                let rel = ball - v.pose.p;
                let along = rel.x * forward.x + rel.y * forward.y;
                let side = rel.x * left.x + rel.y * left.y;
                (along > 0.0 && along < delta.norm() - DROP_REACH_M && side.abs() < clearance)
                    .then_some((along, side, ball))
            })
            .min_by(|a, b| a.0.total_cmp(&b.0))
            .map(|(_, side, ball)| {
                let offset = if side > 0.0 { -clearance } else { clearance };
                self.bounds.clamp_safe(ball + left * offset, GRAB_REACH_M)
            })
    }

    fn step_return(
        &mut self,
        v: &SensorFrame<'_>,
        playable: &[Detection],
        ahead: f64,
    ) -> HuntAction {
        let cfg = self.cfg.bucket;
        let goal = if self.other.is_some() {
            self.destination()
        } else {
            self.bin
                .confirmed_pos()
                .unwrap_or_else(|| self.bounds.clamp_safe(BinFilter::start_right(), 0.18))
        };
        // Commit to one passing side until the axle reaches the waypoint.
        if self
            .bin
            .visible
            .is_none_or(|r| r.area_ratio < cfg.area_brake)
        {
            if self.via.is_none() {
                self.via = self.carry_waypoint(v, playable, goal);
            }
            if let Some(wp) = self.via {
                if (wp - v.pose.p).norm() > 0.10 {
                    return self.drive_to_point(v, wp, self.t.mid.min(self.t.carry));
                }
            }
        }
        self.via = None;

        if let Some(r) = self.bin.visible {
            self.scan_turned = 0.0;
            let fx = self.fx_est * (v.w as f64 / 640.0);
            let x = r.cx - v.w / 2 - self.t.bin_aim_px;
            let base_dead = cfg.center_dead_zone.clamp(32, 52);
            let dead = if self.align_flip_count >= 2 {
                (base_dead + 22).min((0.105 * fx) as i32)
            } else {
                base_dead
            };
            let centered = x.abs() <= dead;
            let near = r.area_ratio >= cfg.area_brake;
            let at_bin = r.area_ratio >= cfg.area_deposit;

            // execute_release brakes and opens the jaw on this frame.
            if centered && at_bin {
                return HuntAction::Release;
            }

            if x.abs() > 155 || ((near || at_bin) && !centered) {
                return self.fine_pivot(v, x, dead, fx, ahead);
            }

            self.reset_align();
            let next = x as f64 + v.omega * ahead * fx;
            let max_b = cfg.max_bias.max(20);
            let bias = if x.abs() <= 14 {
                0
            } else {
                ((next / 5.0) as i32).clamp(-max_b, max_b)
            };
            return self.steer(if near { self.t.creep } else { self.t.carry }, bias);
        }

        // Once within reach, acquire the selected color by turning. The axle
        // must not chase a bearing that flips as it passes the estimated center.
        let rel = v.pose.predict(goal);
        let remaining = rel.range - DROP_REACH_M;
        if remaining <= 0.0 {
            return self.steer(0, self.t.search * self.turn_dir);
        }
        self.turn_dir = if rel.bearing >= 0.0 { -1 } else { 1 };
        let speed = if remaining > DROP_REACH_M {
            self.t.carry
        } else {
            self.t.creep
        };
        self.drive_to_point(v, goal, speed)
    }

    fn step_post_drop_backoff(&mut self, v: &SensorFrame<'_>) -> HuntAction {
        self.last_fine_pivot = false;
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
        self.last_fine_pivot = false;
        self.scan_turned += v.step_dyaw.abs();
        let elapsed_us = v.now_us.saturating_sub(self.phase_start_us);
        if let Some(best) = self.pick_best_visible(v, playable) {
            return self.enter_chase(v, playable, best);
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
        self.last_fine_pivot = false;
        if let Some(best) = self.pick_best_visible(v, playable) {
            return self.enter_chase(v, playable, best);
        }
        let goal = self.bounds.explore_waypoint(self.explore_count);
        let elapsed_us = v.now_us.saturating_sub(self.phase_start_us);
        let stalled = elapsed_us >= 550_000 && v.speed.abs() < 0.03 && v.omega.abs() < 0.15;
        if stalled || (goal - v.pose.p).norm() < 0.24 || elapsed_us >= 3_200_000 {
            self.phase = Phase::SeekBall;
            self.phase_start_us = v.now_us;
            self.scan_turned = 0.0;
            self.explore_count = self.explore_count.wrapping_add(1);
            return HuntAction::Brake;
        }
        let wp = self.balls.plan_waypoint(
            v.now_us,
            v.pose,
            goal,
            None,
            self.bin.confirmed_pos(),
            self.bounds,
        );
        self.drive_to_point(v, self.bounds.clamp_safe(wp, 0.18), self.t.mid)
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::detector::Box2d;

    fn test_tune_and_cfg(bin_fwd_mm: i32, bin_left_mm: i32) -> (Tune, Config) {
        let toml = format!(
            "model = 7
score_milli = 500
far = 48
mid = 36
near = 32
aim_px = 0
center_px = 42
grab_milli = 260
max_milli = 520
lead_ms = 45
turn_ms = 250
gap_ms = 100
down_ms = 600
close_ms = 600
lift_ms = 600
open_ms = 600
pad_ms = 100
bin_left_mm = {bin_left_mm}
bin_forward_mm = {bin_fwd_mm}
wheel_mm = 62
track_mm = 175
yaw_percent = 100
return_turn = 42
search = 35
carry = 44
creep = 32
bin_aim_px = 0
bin_brake_milli = 500
deposit_milli = 850
"
        );
        let t = Tune::parse(&toml).unwrap();
        let cfg = t.apply(Config::default());
        (t, cfg)
    }

    struct SimWorld {
        pose: Pose,
        balls: Vec<(Point, bool)>,
        bin: Point,
        holding: Option<usize>,
        deposited: u32,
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

        fn new_random(
            seed: u64,
            n_balls: usize,
            bin: Point,
            odo_slip: f64,
            fx_true: f64,
            dropout_prob: f64,
        ) -> Self {
            let mut s = Self {
                pose: Pose {
                    p: Point::new(1.20, 0.25),
                    yaw: std::f64::consts::FRAC_PI_2,
                },
                balls: Vec::new(),
                bin,
                holding: None,
                deposited: 0,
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
            while s.balls.len() < n_balls && tries < 5000 {
                tries += 1;
                let p = Point::new(0.28 + s.next_f64() * 1.84, 0.35 + s.next_f64() * 1.75);
                if (p - s.bin).norm() < 0.42 || (p - s.pose.p).norm() < 0.38 {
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
                if (clamped - self.bin).norm() >= 0.40 {
                    self.balls[i].0 = clamped;
                    moved += 1;
                }
            }
        }

        fn render(&mut self) -> (Vec<Detection>, Option<BucketResult>) {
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
                // Matches Dec 17 real-car calibration: w=39px, y=190 at 1.0m; w=257px, y=209 at 0.21m.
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
            let rel_bin = self.pose.predict(self.bin);
            let red =
                if rel_bin.range >= 0.16 && rel_bin.range <= 3.2 && rel_bin.bearing.abs() <= 0.56 {
                    let cx = (0.5 * w - fx * rel_bin.bearing.tan() + self.gauss() * 2.0)
                        .clamp(0.0, w - 1.0);
                    let bw = ((fx * BIN_DIAMETER_M)
                        / ((rel_bin.range - CAM_FORWARD_M).max(0.10)
                            * rel_bin.bearing.cos().max(0.4)))
                    .clamp(12.0, w);
                    let left = (cx - 0.5 * bw).max(0.0);
                    let right = (cx + 0.5 * bw).min(w);
                    let area = ((0.28 / rel_bin.range).powi(2) * (1.0 + self.gauss() * 0.02))
                        .clamp(0.02, 0.98) as f32;
                    Some(BucketResult {
                        area_ratio: area,
                        x: left.round() as i32,
                        y: 40,
                        w: (right - left).round().max(1.0) as i32,
                        h: 260,
                        cx: ((left + right) * 0.5).round() as i32,
                        cy: 170,
                    })
                } else {
                    None
                };
            (dets, red)
        }

        fn step_physics(&mut self, left_cmd: i32, right_cmd: i32, dt_s: f64) {
            let to_mps = |cmd: i32| -> f64 {
                if cmd == 0 {
                    0.0
                } else {
                    (cmd as f64 / 100.0) * 0.42
                }
            };
            let vl = to_mps(left_cmd);
            let vr = to_mps(right_cmd);
            let dl = vl * dt_s;
            let dr = vr * dt_s;
            let ds = 0.5 * (dl + dr);
            let dyaw = (dr - dl) / self.track;
            let mut next = self.pose.arc(ds, dyaw);
            // Keep chassis inside 2.4 m x 2.4 m arena walls.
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
            self.now_us += 700_000;
            if self.holding.take().is_some() && (drop_pt - self.bin).norm() <= 0.24 {
                self.deposited += 1;
                return true;
            }
            false
        }
    }

    fn run_sim_episode(
        seed: u64,
        bin: Point,
        bin_prior_mm: (i32, i32),
        odo_slip: f64,
        fx_true: f64,
        dropout_prob: f64,
        displace_midrun: bool,
    ) -> (u32, f64, String) {
        let (t, cfg) = test_tune_and_cfg(bin_prior_mm.0, bin_prior_mm.1);
        let mut world = SimWorld::new_random(seed, 10, bin, odo_slip, fx_true, dropout_prob);
        let mut odom = EncoderOdom::new(t, cfg.motor.ppr);
        odom.observe(0, world.ticks);
        let mut ctrl = HuntController::new(t, cfg, 10);
        let mut cmd = (0, 0);
        let mut picks = 0u32;
        let mut drops = 0u32;

        for _ in 0..6000 {
            world.step_physics(cmd.0, cmd.1, 0.050);
            let (ds, dyaw) = odom.observe(world.now_us, world.ticks);
            let (balls, red) = world.render();
            let mut frame = SensorFrame {
                stamp_us: world.now_us.saturating_sub(30_000),
                now_us: world.now_us,
                w: 640,
                h: 360,
                balls: &balls,
                red_regions: red.as_slice(),
                carton_regions: &[],
                encoder_valid: true,
                pose: odom.pose,
                speed: odom.speed,
                omega: odom.omega,
                step_ds: ds,
                step_dyaw: dyaw,
            };
            let action = ctrl.step(&mut frame);
            odom.pose = frame.pose;
            match action {
                HuntAction::Brake => cmd = (0, 0),
                HuntAction::Drive(l, r) => cmd = (l, r),
                HuntAction::Pick => {
                    cmd = (0, 0);
                    let held = world.try_pick();
                    if held {
                        picks += 1;
                    }
                    odom.sync_stationary(world.now_us, world.ticks);
                    ctrl.after_pick(odom.pose, world.now_us, held);
                }
                HuntAction::Release => {
                    cmd = (0, 0);
                    if world.try_release() {
                        drops += 1;
                    }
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
            "phase={:?} picks={picks} drops={drops} hold={:?} pose=({:.2},{:.2},{:.2}) odom=({:.2},{:.2},{:.2}) bin_est=({:.2},{:.2},conf={}) fx={:.0} red={:.2}",
            ctrl.phase,
            world.holding,
            world.pose.p.x,
            world.pose.p.y,
            world.pose.yaw,
            odom.pose.p.x,
            odom.pose.p.y,
            odom.pose.yaw,
            ctrl.bin.pos.x,
            ctrl.bin.pos.y,
            ctrl.bin.confirmed,
            ctrl.fx_est,
            ctrl.bin.visible.map_or(0.0, |r| r.area_ratio)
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
            map.update(i * 50_000, pose, 0.0, &[det], 640, 360, FX_640, None, true);
        }
        assert_eq!(map.confirmed_count(), 1);
        let p = map.best_target(pose, None).unwrap();
        assert!((p.x - 1.05).abs() < 0.12 && p.y.abs() < 0.05);
        // Looking at the same empty floor clears the vanished ball after 6 misses.
        for i in 5..=12 {
            map.update(i * 50_000, pose, 0.0, &[], 640, 360, FX_640, None, true);
        }
        assert_eq!(map.active_count(), 0);
    }

    fn bin_frame(pose: Pose, regions: &[BucketResult]) -> SensorFrame<'_> {
        SensorFrame {
            stamp_us: 20_130_000,
            now_us: 20_169_565,
            w: 640,
            h: 360,
            balls: &[],
            red_regions: regions,
            carton_regions: &[],
            encoder_valid: true,
            pose,
            speed: 0.0,
            omega: 0.0,
            step_ds: 0.0,
            step_dyaw: 0.0,
        }
    }

    #[test]
    fn empty_jaw_keeps_the_ball_in_play_and_only_a_grip_starts_return() {
        let (t, mut cfg) = test_tune_and_cfg(0, 240);
        cfg.arm.id2_angle_open = 140.0;
        cfg.arm.id2_angle_close = 40.0;
        cfg.arm.grab_close_tolerance_deg = 15.0;
        let mut ctrl = HuntController::new(t, cfg, 10);
        let pose = Pose::default();
        let grasp = Point::new(GRAB_REACH_M, 0.0);
        ctrl.balls.tracks[0].active = true;
        ctrl.balls.tracks[0].hits = 3;
        ctrl.balls.tracks[0].pos = grasp;
        for (pulse, expected) in [
            (Some(800), Phase::SeekBall),
            (None, Phase::SeekBall),
            (Some(1167), Phase::ReturnToBin),
        ] {
            let held = matches!(
                crate::arm::verified_grip(pulse, &cfg.arm),
                crate::arm::GrabVerdict::Held { .. }
            );
            ctrl.after_pick(pose, 1_000_000, held);
            assert_eq!(ctrl.phase, expected);
            assert_eq!(ctrl.balls.tracks[0].active, !held);
            assert_eq!(ctrl.deposited, 0);
        }
    }

    #[test]
    fn centered_ball_enters_pick_even_after_ten_seconds_and_above_the_old_limit() {
        let (mut t, _) = test_tune_and_cfg(0, 240);
        t.center_px = 16;
        t.grab_milli = 340;
        t.max_milli = 375;
        let cfg = t.apply(Config::default());
        for side in [284.0, 310.0] {
            let mut ctrl = HuntController::new(t, cfg, 10);
            let balls = [Detection {
                bbox: Box2d {
                    x: 320.0,
                    y: 180.0,
                    w: side,
                    h: side,
                },
                score: 0.95,
                cls: 0,
                batch_idx: 0,
            }];
            let mut f = bin_frame(Pose::default(), &[]);
            f.balls = &balls;
            ctrl.phase = Phase::ChaseBall;
            ctrl.phase_start_us = 1_000_000;
            assert_eq!(ctrl.step(&mut f), HuntAction::Pick);
        }
    }

    #[test]
    fn trial_33_centered_full_bucket_releases_instead_of_reversing() {
        let (t, mut cfg) = test_tune_and_cfg(0, 240);
        cfg.bucket.area_deposit = 0.90;
        let mut ctrl = HuntController::new(t, cfg, 10);
        let pose = Pose {
            p: Point::new(-0.072, -1.352),
            yaw: 178.4_f64.to_radians(),
        };
        ctrl.bin.pos = Point::new(-0.353, -1.344);
        ctrl.bin.confirmed = true;
        ctrl.after_pick(pose, 70_000_000, true);
        let bucket = [BucketResult {
            x: 0,
            y: 0,
            w: 640,
            h: 360,
            cx: 320,
            cy: 180,
            area_ratio: 0.993,
        }];
        let mut frame = bin_frame(pose, &bucket);
        assert_eq!(ctrl.step(&mut frame), HuntAction::Release);
    }

    #[test]
    fn trial_36_creep_continues_until_the_first_centered_drop_frame() {
        let (t, mut cfg) = test_tune_and_cfg(0, 240);
        cfg.bucket.area_deposit = 0.90;
        let mut ctrl = HuntController::new(t, cfg, 10);
        let pose = Pose {
            p: Point::new(0.14, -0.686),
            yaw: (-105.0_f64).to_radians(),
        };
        ctrl.bin.pos = Point::new(0.083, -0.951);
        ctrl.bin.confirmed = true;
        ctrl.after_pick(pose, 11_652_681, true);
        for (i, area_ratio) in [0.816, 0.848, 0.890, 0.908].into_iter().enumerate() {
            let bucket = [BucketResult {
                x: 0,
                y: 0,
                w: 640,
                h: 360,
                cx: 324,
                cy: 180,
                area_ratio,
            }];
            let mut frame = bin_frame(pose, &bucket);
            frame.speed = 0.05;
            frame.now_us = 21_516_000 + i as u64 * 60_000;
            frame.stamp_us = frame.now_us - 30_000;
            let expected = if i < 3 {
                HuntAction::Drive(t.creep, t.creep)
            } else {
                HuntAction::Release
            };
            assert_eq!(ctrl.step(&mut frame), expected);
        }
    }

    #[test]
    fn only_start_right_locks_even_when_the_left_door_appears_first() {
        let (t, cfg) = test_tune_and_cfg(0, 240);
        let mut ctrl = HuntController::new(t, cfg, 10);
        ctrl.after_pick(Pose::default(), 20_000_000, true);
        for sign in [1.0_f64, -1.0] {
            let pose = Pose {
                p: Point::new(1.0, 0.0),
                yaw: sign * 148_f64.to_radians(),
            };
            let mut mask = vec![0u8; 320 * 360];
            let mut regions = Vec::new();
            let mirror = |cx: i32| (320 + sign as i32 * (cx - 320)) as usize / 2;
            for y in 0..360 {
                let center = 320 * y + mirror(220);
                mask[center - 24..center + 24].fill(1);
                if (148..260).contains(&y) {
                    let center = 320 * y + mirror(460);
                    mask[center - 21..center + 21].fill(1);
                }
            }
            let largest =
                crate::bucket::red_components(&mask, 640, 360, 1000, &mut regions).unwrap();
            assert_eq!(regions.len(), 2);
            assert_eq!(largest.cx, (2 * mirror(220)) as i32);
            for _ in 0..cfg.bucket.confirm_frames {
                ctrl.step(&mut bin_frame(pose, &regions));
            }
            if sign > 0.0 {
                assert!(ctrl.bin.visible.is_none());
                assert_eq!(ctrl.bin.observations, 0);
                continue;
            }
            assert_eq!(ctrl.bin.visible.unwrap().cx, (2 * mirror(460)) as i32);
            let locked = ctrl.bin.confirmed_pos().unwrap();
            assert!(locked.x.abs() < 0.10 && (locked.y * sign - 1.0).abs() < 0.10);
            for _ in 0..10 {
                ctrl.step(&mut bin_frame(pose, &[largest]));
                assert!(ctrl.bin.visible.is_none());
            }
            ctrl.after_release(pose, 22_000_000);
            assert_eq!(ctrl.bin.confirmed_pos(), Some(locked));
        }
    }

    #[test]
    fn trial_38_brakes_for_the_measured_roll_out_before_lowering() {
        let (mut t, _) = test_tune_and_cfg(0, 240);
        t.grab_milli = 340;
        t.center_px = 16;
        t.near = 32;
        let cfg = t.apply(Config::default());
        let action = |cx: f32, area: f32, speed: f64| {
            let mut ctrl = HuntController::new(t, cfg, 10);
            let boxes = [ball(cx, (area * 640.0 * 360.0).sqrt())];
            let mut frame = bin_frame(Pose::default(), &[]);
            frame.speed = speed;
            frame.balls = &boxes;
            ctrl.step(&mut frame)
        };
        assert_eq!(action(315.0, 0.296, 0.14), HuntAction::Pick);
        assert_eq!(action(315.0, 0.296, 0.0), HuntAction::Drive(32, 32));
        assert_ne!(action(250.0, 0.296, 0.14), HuntAction::Pick);
        assert_ne!(action(315.0, 0.25, 0.14), HuntAction::Pick);
    }

    #[test]
    fn trial_38_near_approach_slows_down_before_the_grab() {
        let (mut t, _) = test_tune_and_cfg(0, 240);
        t.mid = 94;
        t.near = 32;
        let mut cfg = t.apply(Config::default());
        cfg.chassis.chase_far_area = 0.03;
        cfg.chassis.chase_mid_area = 0.12;
        let speeds = [0.05, 0.09, 0.11, 0.125].map(|area: f32| {
            let mut ctrl = HuntController::new(t, cfg, 10);
            let boxes = [ball(320.0, (area * 640.0 * 360.0).sqrt())];
            let mut frame = bin_frame(Pose::default(), &[]);
            frame.balls = &boxes;
            let HuntAction::Drive(l, r) = ctrl.step(&mut frame) else {
                unreachable!()
            };
            assert_eq!(l, r);
            l
        });
        assert_eq!(speeds[0], 94);
        assert_eq!(speeds[3], 32);
        assert!(speeds.windows(2).all(|p| p[0] > p[1]));
    }

    #[test]
    fn trial_42_stalled_wheels_back_up_once_after_real_travel() {
        let (t, cfg) = test_tune_and_cfg(0, 240);
        let mut c = HuntController::new(t, cfg, 10).with_carton();
        let mut v = bin_frame(
            Pose {
                p: Point::new(-0.104, -0.555),
                yaw: -80.3_f64.to_radians(),
            },
            &[],
        );
        c.bin.pos = Point::new(-0.017, -1.101);
        c.bin.confirmed = true;
        c.after_pick(v.pose, 1, true);
        let mut step = |ds, valid| {
            v.now_us += 60_000;
            v.stamp_us = v.now_us - 30_000;
            v.step_ds = ds;
            v.encoder_valid = valid;
            c.step(&mut v)
        };
        for _ in 0..22 {
            assert!(matches!(step(0.0,true),HuntAction::Drive(l,r) if l>0 && r>0));
        }
        for _ in 0..6 {
            step(0.012, true);
        }
        for _ in 0..20 {
            assert!(matches!(step(0.0,false),HuntAction::Drive(l,r) if l>0 && r>0));
        }
        for _ in 0..6 {
            step(0.012, true);
        }
        for _ in 0..14 {
            assert!(matches!(step(0.0,true),HuntAction::Drive(l,r) if l>0 && r>0));
        }
        for _ in 0..15 {
            assert!(matches!(step(0.0,true),HuntAction::Drive(l,r) if l<0 && r<0));
        }
        assert_eq!(step(0.0, true), HuntAction::Brake);
        assert_eq!(c.phase, Phase::ReturnToBin);
    }

    #[test]
    fn trial_42_choose_nearer_side_and_release_on_its_color() {
        let (t, cfg) = test_tune_and_cfg(0, 240);
        let mut c = HuntController::new(t, cfg, 10).with_carton();
        c.bin.pos = Point::new(0.0, -1.0);
        c.bin.confirmed = true;
        let left = Pose {
            p: Point::new(0.0, 0.71),
            yaw: std::f64::consts::FRAC_PI_2,
        };
        c.after_pick(left, 1, true);
        assert_eq!(c.bin.kind, Target::Carton);
        assert_eq!(c.destination(), Point::new(0.0, 1.0));
        let mask = [BucketResult {
            x: 0,
            y: 0,
            w: 640,
            h: 354,
            cx: 320,
            cy: 177,
            area_ratio: 0.97,
        }];
        assert_ne!(c.step(&mut bin_frame(left, &mask)), HuntAction::Release);
        let mut v = bin_frame(left, &[]);
        v.carton_regions = &mask;
        for _ in 1..cfg.bucket.confirm_frames {
            assert_ne!(c.step(&mut v), HuntAction::Release);
        }
        assert_eq!(c.step(&mut v), HuntAction::Release);
        c.after_release(v.pose, 21_000_000);
        let right = Pose {
            p: Point::new(0.0, -0.71),
            yaw: -left.yaw,
        };
        c.after_pick(right, 22_000_000, true);
        assert_eq!(c.bin.kind, Target::Red);
        assert_eq!(c.step(&mut bin_frame(right, &mask)), HuntAction::Release);
    }

    #[test]
    fn trial_41_extra_speed_only_on_the_visible_return_straight() {
        let (mut t, mut cfg) = test_tune_and_cfg(0, 240);
        cfg.motor.speed_scale = 50;
        t.carry = 100;
        let mut ctrl = HuntController::new(t, cfg, 10);
        let red = BucketResult {
            x: 220,
            y: 0,
            w: 200,
            h: 120,
            cx: 320,
            cy: 60,
            area_ratio: 0.09,
        };
        ctrl.bin.visible = Some(red);
        for phase in [
            Phase::SeekBall,
            Phase::ChaseBall,
            Phase::Explore,
            Phase::PostDropBackoff,
            Phase::PostDropTurn,
            Phase::Complete,
        ] {
            ctrl.phase = phase;
            assert_eq!(ctrl.drive_scale(100, 100), 50);
        }
        ctrl.after_pick(Pose::default(), 127_149_926, true);
        assert_eq!(ctrl.drive_scale(100, 100), 50);
        ctrl.bin.visible = Some(red);
        ctrl.via = Some(Point::new(0.142, -0.531));
        assert_eq!(ctrl.drive_scale(94, 94), 50);
        ctrl.via = None;
        for (l, r) in [(60, -60), (-35, 35), (60, 100), (-35, -35), (32, 32)] {
            assert_eq!(ctrl.drive_scale(l, r), 50);
        }
        for (area, scale) in [(0.1, 100), (0.1875, 75), (0.25, 50), (0.5, 50)] {
            ctrl.bin.visible = Some(BucketResult {
                area_ratio: area,
                ..red
            });
            let action = ctrl.step_return(&bin_frame(Pose::default(), &[]), &[], 0.08);
            let HuntAction::Drive(l, r) = action else {
                panic!()
            };
            assert_eq!(l, r);
            assert_eq!(l, if area < 0.5 { 100 } else { 32 });
            assert_eq!(ctrl.drive_scale(l, r), scale);
        }
    }

    #[test]
    fn trial_38_return_crosses_the_shifted_boundary_toward_the_fixed_bin() {
        let (mut t, cfg) = test_tune_and_cfg(0, 240);
        t.carry = 100;
        let mut ctrl = HuntController::new(t, cfg, 10);
        let pickup = Pose {
            p: Point::new(0.486, 1.872),
            yaw: 93.7_f64.to_radians(),
        };
        let bucket = Point::new(0.199, -0.866);
        ctrl.deposited = 9;
        ctrl.bin.pos = bucket;
        ctrl.bin.confirmed = true;
        ctrl.after_pick(pickup, 214_347_461, true);
        ctrl.bounds.observe_interior(pickup.p, 0.15);
        let old_target = ctrl.bounds.clamp_safe(bucket, 0.18);
        assert!((old_target.y + 0.198).abs() < 0.001);

        // No red segmentation during the long approach. Cross the old
        // target heading toward the bucket, even just past its clipped y.
        for y in [-0.18, -0.198, -0.211, -0.24, -0.30, -0.40] {
            let pose = Pose {
                p: Point::new(0.199, y),
                yaw: -std::f64::consts::FRAC_PI_2,
            };
            let mut frame = bin_frame(pose, &[]);
            frame.now_us = 225_760_000;
            frame.stamp_us = frame.now_us - 40_000;
            assert!(matches!(ctrl.step(&mut frame), HuntAction::Drive(l,r) if l>0 && l==r));
            assert_eq!(ctrl.bin.confirmed_pos(), Some(bucket));
        }
    }

    #[test]
    fn trial_35_aligned_return_without_a_mask_moves_forward() {
        let (t, cfg) = test_tune_and_cfg(0, 240);
        let mut ctrl = HuntController::new(t, cfg, 10);
        let pose = Pose {
            p: Point::new(0.458, -0.803),
            yaw: (-141.5_f64).to_radians(),
        };
        ctrl.after_pick(pose, 111_625_986, true);
        ctrl.bin.pos = Point::new(-0.207, -1.329);
        ctrl.bin.confirmed = true;
        let mut frame = bin_frame(pose, &[]);
        frame.now_us = 164_000_000;
        frame.stamp_us = frame.now_us - 40_000;
        assert!(matches!(ctrl.step(&mut frame), HuntAction::Drive(l, r) if l>0 && r>0));
    }

    fn ball(cx: f32, diameter: f32) -> Detection {
        Detection {
            bbox: Box2d {
                x: cx,
                y: 180.0,
                w: diameter,
                h: diameter,
            },
            score: 0.95,
            cls: 0,
            batch_idx: 0,
        }
    }

    #[test]
    fn lane_width_includes_balls_that_miss_the_crosshair() {
        let (t, cfg) = test_tune_and_cfg(0, 240);
        let mut ctrl = HuntController::new(t, cfg, 10);
        let mut frame = bin_frame(Pose::default(), &[]);
        // Start chasing a ball at 1 m. A second ball is roughly 9 cm
        // to one side, on the path of the right wheel at half the range.
        let far = ball(320.0, 41.0);
        frame.balls = std::slice::from_ref(&far);
        ctrl.step(&mut frame);
        let nearby = [far, ball(433.0, 88.0)];
        frame.balls = &nearby;
        frame.now_us += 50_000;
        frame.stamp_us += 50_000;
        assert_eq!(ctrl.pick_best_visible(&frame, &nearby).unwrap().index, 1);
        ctrl.step(&mut frame);
        assert!(ctrl.estimate.unwrap().cx > 400.0);
        let outside = [far, ball(560.0, 88.0)];
        ctrl.focus = Some(project_ball(frame.pose, &far, 640, 360, FX_640).unwrap().0);
        assert_eq!(ctrl.pick_best_visible(&frame, &outside).unwrap().index, 0);
    }

    #[test]
    fn clustered_targets_do_not_swap_when_diameters_and_order_change() {
        let (t, cfg) = test_tune_and_cfg(0, 240);
        let mut ctrl = HuntController::new(t, cfg, 10);
        let mut frame = bin_frame(Pose::default(), &[]);
        let left = ball(267.0, 110.0);
        let right = ball(373.0, 110.0);
        frame.balls = std::slice::from_ref(&right);
        ctrl.step(&mut frame);
        for i in 0..20 {
            let mut balls = [left, right];
            balls[i % 2].bbox.w += 5.0;
            if i % 2 == 1 {
                balls.reverse();
            }
            let mut f = bin_frame(frame.pose, &[]);
            f.balls = &balls;
            f.now_us += 50_000 * (1 + i as u64);
            f.stamp_us += 50_000 * (1 + i as u64);
            ctrl.step(&mut f);
            assert!(ctrl.estimate.unwrap().cx > 350.0);
        }
    }

    #[test]
    fn jaws_accept_a_close_edge_ball_with_small_pixel_error() {
        let (mut t, _) = test_tune_and_cfg(0, 240);
        t.grab_milli = 340;
        t.center_px = 16;
        let mut ctrl = HuntController::new(t, t.apply(Config::default()), 10);
        let mut frame = bin_frame(Pose::default(), &[]);
        let balls = [ball(344.0, 284.0), ball(100.0, 195.0)];
        frame.balls = &balls;
        assert_eq!(ctrl.step(&mut frame), HuntAction::Pick);
    }

    #[test]
    fn crowded_first_pick() {
        // Three touching balls. Vary the orientation of the row and the
        // initial heading independently, then reverse the detection order.
        let (mut t, _) = test_tune_and_cfg(0, 240);
        t.far = 100;
        t.mid = 94;
        t.near = 32;
        t.center_px = 16;
        t.grab_milli = 340;
        let cfg = t.apply(Config::default());
        let mut total = 0;
        let mut first = 0;
        let mut close_passes = 0;
        let mut inward = 0;
        let mut turns = 0;
        let mut worst = 0;
        for seed in 1000..1080 {
            let mut world = SimWorld::new_random(seed, 0, Point::new(2.14, 0.18), 0.03, 584.0, 0.0);
            let spread = BALL_DIAMETER_M;
            let center = Point::new(1.2, 0.96);
            let axis = Point::polar(spread, (seed % 16) as f64 * std::f64::consts::PI / 16.0);
            world.pose.yaw += ((seed / 16 % 5) as f64 - 2.0) * 0.075;
            world.balls = vec![(center, true), (center + axis, true), (center - axis, true)];
            let mut odom = EncoderOdom::new(t, cfg.motor.ppr);
            odom.observe(0, world.ticks);
            let mut ctrl = HuntController::new(t, cfg, 10);
            let mut cmd = (0, 0);
            let mut too_close = false;
            let mut turn = 0;
            for step in 0..240 {
                world.step_physics(cmd.0, cmd.1, 0.05);
                let (ds, dyaw) = odom.observe(world.now_us, world.ticks);
                let (mut obs, _) = world.render();
                if step % 2 == 1 {
                    obs.reverse();
                }
                for (p, _) in &world.balls {
                    let r = world.pose.predict(*p);
                    too_close |= r.range < GRAB_REACH_M - BALL_DIAMETER_M * 0.5;
                }
                let mut frame = bin_frame(odom.pose, &[]);
                frame.balls = &obs;
                frame.now_us = world.now_us;
                frame.stamp_us = world.now_us - 30_000;
                frame.omega = odom.omega;
                frame.speed = odom.speed;
                frame.step_ds = ds;
                frame.step_dyaw = dyaw;
                let act = ctrl.step(&mut frame);
                odom.pose = frame.pose;
                match act {
                    HuntAction::Pick => {
                        first += 1;
                        let jaw = world.pose.p + Point::polar(GRAB_REACH_M, world.pose.yaw);
                        let (idx, dist) = world
                            .balls
                            .iter()
                            .enumerate()
                            .map(|(i, (p, _))| (i, (*p - jaw).norm()))
                            .min_by(|a, b| a.1.total_cmp(&b.1))
                            .unwrap();
                        if dist < BALL_DIAMETER_M / 2.0 {
                            total += 1;
                        }
                        if idx == 0 {
                            inward += 1;
                        }
                        worst = worst.max(step + 1);
                        break;
                    }
                    HuntAction::Drive(l, r) => {
                        if l == -r {
                            if turn * l < 0 {
                                turns += 1;
                            }
                            turn = l;
                        }
                        cmd = (l, r);
                    }
                    _ => cmd = (0, 0),
                }
            }
            close_passes += i32::from(too_close);
        }
        assert_eq!(first, 80);
        assert_eq!(total, 80);
        assert_eq!(inward, 0);
        assert_eq!(close_passes, 0);
        println!("CROWDED first={first}/80 aligned={total}/80 too_close={close_passes} middle={inward} reversed={turns} worst_ms={}",worst*50);
    }

    #[test]
    fn trial_36_one_visible_ball_wins_over_an_offset_map_track() {
        let (t, cfg) = test_tune_and_cfg(0, 240);
        let mut ctrl = HuntController::new(t, cfg, 10);
        let pose = Pose {
            p: Point::new(0.763, -0.822),
            yaw: (-13.8_f64).to_radians(),
        };
        ctrl.deposited = 1;
        let balls = [ball(320.0, 48.0)];
        for i in 0..12 {
            let mut frame = bin_frame(pose, &[]);
            frame.now_us = 39_031_783 + i * 50_000;
            frame.stamp_us = frame.now_us - 30_000;
            frame.balls = &balls;
            let side = if i % 2 == 0 { 0.08 } else { -0.08 };
            ctrl.balls.tracks[0] = BallTrack {
                pos: pose.p
                    + Point::polar(0.23, pose.yaw)
                    + Point::polar(side, pose.yaw + std::f64::consts::FRAC_PI_2),
                hits: 5,
                active: true,
                last_seen_us: 35_000_000,
                ..Default::default()
            };
            assert!(matches!(ctrl.step(&mut frame), HuntAction::Drive(l, r) if l == r && l > 0));
        }
    }

    #[test]
    fn full_cruise_keeps_the_requested_wheel_difference() {
        let (t, cfg) = test_tune_and_cfg(0, 240);
        let ctrl = HuntController::new(t, cfg, 10);
        for bias in [-18, 0, 18] {
            let HuntAction::Drive(l, r) = ctrl.steer(100, bias) else {
                unreachable!()
            };
            assert_eq!(l.max(r), 100);
            assert_eq!((l - r).abs(), 2 * bias.abs());
        }
    }

    #[test]
    fn trial_35_return_passes_a_visible_ball_on_one_side() {
        let (t, cfg) = test_tune_and_cfg(0, 240);
        let mut ctrl = HuntController::new(t, cfg, 10);
        let pose = Pose {
            p: Point::new(1.755, 0.278),
            yaw: (-140.7_f64).to_radians(),
        };
        ctrl.after_pick(pose, 111_625_986, true);
        ctrl.bin.pos = Point::new(-0.207, -1.329);
        ctrl.bin.confirmed = true;
        let balls = [ball(320.0, 70.0)];
        let mut frame = bin_frame(pose, &[]);
        frame.now_us = 124_160_000;
        frame.balls = &balls;
        assert!(matches!(ctrl.step(&mut frame), HuntAction::Drive(l,r) if l!=r));
        let wp = ctrl.via.unwrap();
        frame.balls = &[];
        frame.now_us += 50_000;
        ctrl.step(&mut frame);
        assert_eq!(ctrl.via, Some(wp));
    }

    #[test]
    fn trial_35_empty_map_changes_viewpoint_and_a_live_ball_takes_priority() {
        let (t, cfg) = test_tune_and_cfg(0, 240);
        let mut ctrl = HuntController::new(t, cfg, 10);
        let mut frame = bin_frame(Pose::default(), &[]);
        assert!(matches!(ctrl.step(&mut frame), HuntAction::Drive(l,r) if l>0 && r>0));
        assert_eq!(ctrl.phase, Phase::Explore);
        let far = [ball(420.0, 46.0)];
        frame.balls = &far;
        frame.now_us += 50_000;
        frame.stamp_us += 50_000;
        ctrl.step(&mut frame);
        assert_eq!(ctrl.phase, Phase::ChaseBall);
        let both = [far[0], ball(320.0, 290.0)];
        frame.balls = &both;
        frame.now_us += 50_000;
        frame.stamp_us += 50_000;
        assert_eq!(ctrl.step(&mut frame), HuntAction::Pick);
    }

    #[test]
    fn encoder_integrates_a_long_frame_instead_of_discarding_it() {
        let (t, cfg) = test_tune_and_cfg(0, 240);
        let mut odom = EncoderOdom::new(t, cfg.motor.ppr);
        odom.observe(0, [0, 0]);
        let revs = i32::from(cfg.motor.ppr) * 4;
        let (ds, _) = odom.observe(10_570_223, [-revs, revs]);
        assert!((ds - 4.0 * std::f64::consts::PI * 0.062).abs() < 0.0001);
    }

    #[test]
    fn trial_32_centered_door_does_not_drive_the_return() {
        let (mut t, cfg) = test_tune_and_cfg(0, 240);
        t.carry = 84;
        let mut ctrl = HuntController::new(t, cfg, 10);
        let pose = Pose {
            p: Point::new(0.311, 0.475),
            yaw: (-165.4_f64).to_radians(),
        };
        ctrl.after_pick(pose, 20_000_000, true);
        // Trial 32 recorded centroid and area only. Test several possible widths.
        for (cx, area) in [(320, 0.012), (315, 0.100), (327, 0.124), (323, 0.215)] {
            for w in [64, 110, 200, 300] {
                let r = BucketResult {
                    x: cx - w / 2,
                    y: 0,
                    w,
                    h: 360,
                    cx,
                    cy: 180,
                    area_ratio: area,
                };
                for _ in 0..4 {
                    let action = ctrl.step(&mut bin_frame(pose, &[r]));
                    assert!(matches!(action, HuntAction::Drive(l,r) if l == -r));
                    assert!(ctrl.bin.visible.is_none() && !ctrl.bin.confirmed);
                }
            }
        }
    }

    #[test]
    fn random_ten_ball_arenas_complete_without_any_map_table() {
        // Start-right bucket at different distances, irrelevant old
        // priors, focal-length error, encoder slip, dropout and moved balls.
        let scenarios = [
            (Point::new(2.14, 0.18), (0, 0), 0.00, 584.0, 0.00, false),
            (Point::new(2.22, 0.18), (0, 0), 0.05, 680.0, 0.10, true),
            (Point::new(2.20, 0.28), (0, 240), -0.06, 500.0, 0.10, true),
            (
                Point::new(2.10, 0.32),
                (1950, -1020),
                0.04,
                620.0,
                0.05,
                false,
            ),
        ];
        let mut completed = 0;
        let mut total_deposited = 0;
        let mut times = Vec::new();
        for (i, &(bin, prior, slip, fx, drop_p, displace)) in scenarios.iter().enumerate() {
            for trial in 0..10 {
                let seed = 2000 + (i as u64) * 97 + trial;
                let (dep, secs, diag) =
                    run_sim_episode(seed, bin, prior, slip, fx, drop_p, displace);
                total_deposited += dep;
                if dep == 10 {
                    completed += 1;
                    times.push(secs);
                }
                assert!(
                    dep >= 8,
                    "seed={seed} bin={bin:?} prior={prior:?} fx={fx} only deposited {dep}/10 in {secs:.1}s ({diag})"
                );
            }
        }
        times.sort_by(f64::total_cmp);
        let median = times.get(times.len() / 2).copied().unwrap_or(0.0);
        println!(
            "STRESS_SUMMARY completed={completed}/40 deposited={total_deposited}/400 median_s={median:.1}"
        );
        assert!(
            completed >= 38,
            "expected >=38/40 full 10-ball completions, got {completed}/40 ({total_deposited}/400)"
        );
    }
}
