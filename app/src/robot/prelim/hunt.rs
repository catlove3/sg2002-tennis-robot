//! Map-free 10-ball visual + dual-Kalman controller.
//!
//! Architecture:
//!   1. `EncoderOdom` — integrates differential-drive pose `(x, y, yaw)` and
//!      smoothed velocity `(v, omega)` from cumulative `GET_ENCODER` counts.
//!   2. `BallMap` — world-frame multi-target 2D Kalman filter (Joseph-form)
//!      fusing monocular ball projections across all frames, with Mahalanobis
//!      association, duplicate merging, and FOV negative-observation pruning.
//!   3. `BinFilter` — estimate the occupied start-side corner from camera
//!      observations and wheel odometry. Keep that landmark fixed for all drops.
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

        // Guard against impossible single-step counter wrap glitches while never aborting.
        if !dl.is_finite() || !dr.is_finite() || dl.abs() > 0.6 || dr.abs() > 0.6 {
            return (0.0, 0.0);
        }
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
    /// Returns `(waypoint, is_detour, blocker_is_ball, blocker_pos)`.
    pub(super) fn plan_waypoint(
        &self,
        now_us: u64,
        pose: Pose,
        goal: Point,
        ignore_ball: Option<Point>,
        avoid_bin: Option<Point>,
        bounds: ArenaBounds,
        extra_clear: f64,
    ) -> (Point, bool, bool, Option<Point>) {
        const R_BALL: f64 = 0.29;
        const R_BIN: f64 = 0.34;
        const OBSTACLE_MAX_AGE_US: u64 = 18_000_000;
        let ab = goal - pose.p;
        let len = ab.norm();
        if len < 0.18 {
            return (goal, false, false, None);
        }

        // Find the nearest blocking obstacle along segment pose.p -> goal.
        // Only treat recently observed tracks as hard collision obstacles so
        // displaced/drifted ghost tracks never create permanent invisible walls.
        let mut blocker: Option<(Point, f64, f64, bool)> = None;
        for t in &self.tracks {
            if !t.active || now_us.saturating_sub(t.last_seen_us) > OBSTACLE_MAX_AGE_US {
                continue;
            }
            if ignore_ball.is_some_and(|ig| (t.pos - ig).norm() < 0.18) {
                continue;
            }
            let r_req = R_BALL + extra_clear;
            let (s, perp) = seg_proj_perp(pose.p, goal, t.pos);
            if s > -0.04 && s < len - 0.14 && perp < r_req {
                if blocker.is_none_or(|(_, _, bs, _)| s < bs) {
                    blocker = Some((t.pos, R_BALL, s, true));
                }
            }
        }
        if let Some(bp) = avoid_bin {
            if (bp - goal).norm() >= 0.22 {
                let r_req = R_BIN + extra_clear;
                let (s, perp) = seg_proj_perp(pose.p, goal, bp);
                if s > -0.04 && s < len - 0.14 && perp < r_req {
                    if blocker.is_none_or(|(_, _, bs, _)| s < bs) {
                        blocker = Some((bp, R_BIN, s, false));
                    }
                }
            }
        }

        let Some((obs, obs_r, _, is_ball)) = blocker else {
            return (goal, false, false, None);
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
        (bounds.clamp_safe(best_pt, 0.22), true, is_ball, Some(obs))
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

/// One stationary landmark per run. The start edge is behind the initial
/// axle, and both ends of it are possible. No configured range or side.
#[derive(Clone, Copy, Debug)]
pub(super) struct BinFilter {
    pub pos: Point,
    cov: Cov2,
    observations: i32,
    pub confirmed: bool,
    pub visible: Option<BucketResult>,
}

impl BinFilter {
    fn new() -> Self {
        Self {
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

    fn observe(&mut self, frame: &mut SensorFrame<'_>, fx: f64, confirm_frames: i32) {
        // The two corners define where to look, never the measured position.
        // Use the start frame, independent of the moving exploration bounds.
        let field = ArenaBounds::default();
        let best = frame
            .red_regions
            .iter()
            .filter_map(|&r| {
                let (z, noise, _, _) = project_bin(frame.pose, r, frame.w, fx)?;
                let target = self
                    .confirmed_pos()
                    .unwrap_or_else(|| Point::new(field.x_min, field.y_max.copysign(z.y)));
                let error = (z - target).norm();
                (error <= ARENA_SIZE_M / 4.0).then_some((error, r, z, noise))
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
                if self.observations == 0 || z.y.signum() != self.pos.y.signum() {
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
    pub pose: Pose,
    pub speed: f64,
    pub omega: f64,
    pub stopped: bool,
    pub step_ds: f64,
    pub step_dyaw: f64,
}

pub(super) struct HuntController {
    t: Tune,
    cfg: Config,
    pub phase: Phase,
    pub deposited: u32,
    pub target_balls: u32,
    pub balls: BallMap,
    pub bin: BinFilter,
    pub bounds: ArenaBounds,
    tracker: BallTracker,
    pub estimate: Option<Estimate>,
    search_side: i32,
    scan_turned: f64,
    phase_dist: f64,
    phase_start_us: u64,
    chase_misses: u32,
    last_chase_area: f32,
    brake_frames: u32,
    backup_frames: u32,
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
    turn_goal_rad: f64,
    turn_dir: i32,
    scale: f32,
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
            bounds: ArenaBounds::default(),
            tracker: BallTracker::default(),
            estimate: None,
            search_side: -1,
            scan_turned: 0.0,
            phase_dist: 0.0,
            phase_start_us: 0,
            chase_misses: 0,
            last_chase_area: 0.0,
            brake_frames: 0,
            backup_frames: 0,
            active_detour: None,
            align_stall_frames: 0,
            align_last_sign: 0,
            align_flip_count: 0,
            creep_stall_frames: 0,
            last_fine_pivot: false,
            fx_est: FX_640,
            prev_flow: None,
            explore_count: 0,
            backoff_goal_m: 0.14,
            turn_goal_rad: 0.0,
            turn_dir: 1,
            scale: 0.0,
            preview: 0.0,
        }
    }

    /// True when the vision pipeline can skip YOLO to maximize red-bin servo rate.
    pub(super) fn skip_yolo_for_close_bin(&self) -> bool {
        self.phase == Phase::ReturnToBin && self.bin.visible.is_some_and(|r| r.area_ratio >= 0.35)
    }

    pub(super) fn on_camera_braked(&mut self) {
        self.tracker.reset();
        self.estimate = None;
        self.preview = 0.0;
        self.last_fine_pivot = false;
    }

    /// Called right after the arm completes a pick cycle.
    pub(super) fn after_pick(&mut self, pose: Pose, now_us: u64, held: bool) {
        self.phase = if held {
            let grab_pt = pose.p + Point::polar(GRAB_REACH_M, pose.yaw);
            self.balls.clear_near(grab_pt, 0.22);
            Phase::ReturnToBin
        } else {
            Phase::SeekBall
        };
        self.tracker.reset();
        self.estimate = None;
        self.preview = 0.0;
        self.chase_misses = 0;
        self.last_chase_area = 0.0;
        self.brake_frames = 0;
        self.backup_frames = 0;
        self.scan_turned = 0.0;
        self.active_detour = None;
        self.align_stall_frames = 0;
        self.align_last_sign = 0;
        self.align_flip_count = 0;
        self.creep_stall_frames = 0;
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
        self.balls.clear_near(self.bin.pos, 0.20);
        self.tracker.reset();
        self.estimate = None;
        self.preview = 0.0;
        self.brake_frames = 0;
        self.backup_frames = 0;
        self.scan_turned = 0.0;
        self.active_detour = None;
        self.align_stall_frames = 0;
        self.align_last_sign = 0;
        self.align_flip_count = 0;
        self.creep_stall_frames = 0;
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

    fn steer(&self, speed: i32, right: i32) -> HuntAction {
        let bias = if self.cfg.chassis.turn_reverse {
            -right
        } else {
            right
        };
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

    /// Live-camera emergency shield against loose floor balls directly in front
    /// of the bumper when driving forward (immune to focal-length mismatch).
    fn live_ball_shield(
        &mut self,
        v: &SensorFrame<'_>,
        playable: &[Detection],
        min_area: f32,
        max_dx_px: f32,
    ) -> Option<HuntAction> {
        let frame_area = (v.w * v.h).max(1) as f32;
        let cx_mid = v.w as f32 * 0.5;
        let mut worst: Option<(f32, f32)> = None; // (eff_area, dx_px)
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
        // Choose turn direction away from the ball, preferring the wall-safe arena interior.
        let left_pt = v.pose.p + Point::polar(0.36, v.pose.yaw + 0.95);
        let right_pt = v.pose.p + Point::polar(0.36, v.pose.yaw - 0.95);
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
            .clamp_safe(if go_left { left_pt } else { right_pt }, 0.22);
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

    /// Smoothly navigate to a world waypoint while respecting the 2.4 m arena wall fence.
    fn drive_to_point(&mut self, v: &SensorFrame<'_>, target: Point, max_speed: i32) -> HuntAction {
        self.last_fine_pivot = false;
        self.align_stall_frames = 0;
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
        // Wall fence check: never push straight into an arena boundary.
        let p_ahead = v.pose.p + Point::polar(0.16, v.pose.yaw);
        let cur_m = self.bounds.wall_margin(v.pose.p);
        let next_m = self.bounds.wall_margin(p_ahead);
        if next_m < 0.19 && next_m < cur_m {
            self.active_detour = None;
            let to_center = v.pose.predict(self.bounds.center()).bearing;
            let turn_right = if to_center >= 0.0 { -1 } else { 1 };
            return self.steer(0, turn_right * self.t.search);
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
                // Ignore detections lying inside the red bucket's image box.
                if let Some(r) = self.bin.visible {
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
                if let Some(bp) = bin_world {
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
        self.bin
            .observe(v, self.fx_est, self.cfg.bucket.confirm_frames);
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

        match self.phase {
            Phase::SeekBall => self.step_seek(v, &playable),
            Phase::ChaseBall => self.step_chase(v, &playable, ahead as f32),
            Phase::ReturnToBin => self.step_return(v, &playable, ahead),
            Phase::PostDropBackoff => self.step_post_drop_backoff(v),
            Phase::PostDropTurn => self.step_post_drop_turn(v, &playable),
            Phase::Explore => self.step_explore(v, &playable),
            Phase::Complete => HuntAction::Done,
        }
    }

    fn pick_best_visible(&self, v: &SensorFrame<'_>, playable: &[Detection]) -> Option<usize> {
        let aim = (v.w / 2 + self.t.aim_px) as f32;
        let frame_area = (v.w * v.h).max(1) as f32;
        playable
            .iter()
            .enumerate()
            .max_by(|(_, a), (_, b)| {
                let score_one = |d: &Detection| -> f32 {
                    let eff_area = if ball_bottom_clipped(d, v.h) {
                        (d.bbox.w * d.bbox.w) / frame_area
                    } else {
                        (d.bbox.w * d.bbox.h) / frame_area
                    };
                    let mut s = eff_area.sqrt()
                        * (1.0 - 0.18 * (d.bbox.x - aim).abs() / (v.w as f32 * 0.5).max(1.0))
                        * d.score.clamp(0.4, 1.0);
                    if let Some((wp, _, rng, _)) = project_ball(v.pose, d, v.w, v.h, self.fx_est) {
                        if rng > 0.35 {
                            let blockers = self.balls.corridor_blockers(v.pose, wp, 0.24);
                            if blockers > 0 {
                                s *= 0.35_f32.powi(blockers as i32);
                            }
                        }
                    }
                    s
                };
                score_one(a).total_cmp(&score_one(b))
            })
            .map(|(i, _)| i)
    }

    fn enter_chase(
        &mut self,
        v: &SensorFrame<'_>,
        playable: &[Detection],
        idx: usize,
    ) -> HuntAction {
        self.tracker.reset();
        let stamp = Duration::from_micros(v.stamp_us);
        // Seed BallTracker specifically on the chosen closest ball.
        let single = [playable[idx]];
        self.estimate = self.tracker.observe(stamp, v.w, v.h, &single);
        self.phase = Phase::ChaseBall;
        self.phase_start_us = v.now_us;
        self.chase_misses = 0;
        self.last_chase_area = 0.0;
        self.brake_frames = 0;
        self.backup_frames = 0;
        self.scan_turned = 0.0;
        self.align_stall_frames = 0;
        self.last_fine_pivot = false;
        let ahead =
            v.now_us.saturating_sub(v.stamp_us) as f64 * 1e-6 + self.t.lead_ms as f64 * 0.001;
        self.chase_from_estimate(v, &single, ahead as f32)
    }

    fn step_seek(&mut self, v: &SensorFrame<'_>, playable: &[Detection]) -> HuntAction {
        self.last_fine_pivot = false;
        // 1. Live visible ball wins immediately unless a much closer unvisible
        //    BallMap ball sits right in front of our bumper.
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
                let (wp, _, _, _) = self.balls.plan_waypoint(
                    v.now_us,
                    v.pose,
                    mem_pt,
                    Some(mem_pt),
                    self.bin.confirmed_pos(),
                    self.bounds,
                    0.0,
                );
                return self.drive_to_point(v, wp, self.t.mid);
            }
        }

        // 3. No remembered balls: systematic 360° visual scan, then explore.
        self.scan_turned += v.step_dyaw.abs();
        let elapsed_us = v.now_us.saturating_sub(self.phase_start_us);
        if self.scan_turned >= 6.8 || elapsed_us > 9_000_000 {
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
        // Anti-stuck safety: if chasing one ball for > 10s, pivot to explore a new angle.
        if v.now_us.saturating_sub(self.phase_start_us) > 10_000_000 {
            self.tracker.reset();
            self.estimate = None;
            self.reset_align();
            self.phase = Phase::Explore;
            self.phase_dist = 0.0;
            self.phase_start_us = v.now_us;
            self.explore_count = self.explore_count.saturating_add(1);
            return HuntAction::Brake;
        }

        let stamp = Duration::from_micros(v.stamp_us);
        self.preview = 0.0;
        let obs = self.tracker.observe(stamp, v.w, v.h, playable);

        // If a much closer ball sits directly in front of the bumper, switch to it
        // rather than bulldozing through it toward a distant ball.
        if let (Some(e), Some(closest_idx)) = (obs, self.pick_best_visible(v, playable)) {
            let cur = &playable[e.index];
            let cand = &playable[closest_idx];
            let frame_area = (v.w * v.h).max(1) as f32;
            let cur_area = cur.bbox.w * cur.bbox.h / frame_area;
            let cand_area = cand.bbox.w * cand.bbox.h / frame_area;
            let aim = (v.w / 2 + self.t.aim_px) as f32;
            if closest_idx != e.index
                && cand_area >= 0.035
                && cand_area > cur_area * 1.9
                && (cand.bbox.x - aim).abs() < 150.0
            {
                return self.enter_chase(v, playable, closest_idx);
            }
        }

        if obs.is_some() {
            self.estimate = obs;
            self.chase_misses = 0;
            return self.chase_from_estimate(v, playable, ahead);
        }

        // Lost the tracked ball: if we were already close to a ball (it likely
        // clipped the horizontal frame edge!), do NOT blindly jump onto a far
        // ball behind it and drive over the close ball!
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

        if !playable.is_empty() && self.chase_misses >= 2 {
            if let Some(best) = self.pick_best_visible(v, playable) {
                return self.enter_chase(v, playable, best);
            }
        }
        if self.chase_misses <= 3 {
            return HuntAction::Brake;
        }
        // Return cleanly to SeekBall (remembering last seen direction & BallMap).
        self.tracker.reset();
        self.estimate = None;
        self.last_chase_area = 0.0;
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
        // When the lower frame edge clips the ball, b.h shrinks while b.w still
        // tracks the full horizontal diameter of the sphere.
        let area = if clipped {
            (b.w * b.w) / frame_area
        } else {
            (b.w * b.h) / frame_area
        };
        self.last_chase_area = area;
        let aim = v.w / 2 + self.t.aim_px;
        let raw = b.x.round() as i32 - aim;
        if raw != 0 {
            self.search_side = raw.signum();
        }
        let fx = self.fx_est * (v.w as f64 / 640.0);
        let eff_center = if self.align_flip_count >= 2 {
            (self.t.center_px + 20).min((0.085 * fx) as i32)
        } else {
            self.t.center_px
        };
        let centered = raw.abs() <= eff_center;
        let close = self.cfg.grab.grab_area;
        let c = self.cfg.chassis;

        // Overshoot recovery (bounded so we never back up indefinitely).
        // Back up gently if coasting pushed past the optimal 21 cm grip window
        // or dangerously close while uncentered (so pivoting never corner-slaps).
        let too_close = area >= self.cfg.grab.grab_area_max.min(close * 1.33)
            || (!centered && area >= close * 1.15);
        if too_close && self.backup_frames < 18 {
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

        let settle_ok = self.brake_frames >= 2
            && v.speed.abs() <= 0.015
            && v.omega.abs() <= 0.06
            && v.step_ds.abs() <= 0.002
            && v.step_dyaw.abs() <= 0.005;
        if centered && area >= close {
            self.reset_align();
            self.creep_stall_frames = 0;
            self.brake_frames = self.brake_frames.saturating_add(1);
            return if settle_ok || self.brake_frames >= 10 {
                self.brake_frames = 0;
                HuntAction::Pick
            } else {
                HuntAction::Brake
            };
        }
        self.brake_frames = 0;

        // While still far from the target ball, check whether another BallMap
        // ball or the confirmed bucket sits in the direct path and route cleanly
        // around it (preventing off-FOV corner clips like ball_contact).
        if area < 0.11 {
            if let Some((target_wp, _, rng, _)) =
                project_ball(v.pose, target, v.w, v.h, self.fx_est)
            {
                if rng > 0.36 {
                    let (wp, is_detour, _is_ball, _obs) = self.balls.plan_waypoint(
                        v.now_us,
                        v.pose,
                        target_wp,
                        Some(target_wp),
                        self.bin.confirmed_pos(),
                        self.bounds,
                        -0.01,
                    );
                    if is_detour {
                        return self.drive_to_point(v, wp, self.t.mid);
                    }
                }
            }
        }

        // Center early (while still >= 0.26 m away, or whenever strongly off-axis)
        // using tap-and-settle so the final 6 cm approach is dead straight.
        let need_inplace = raw.abs() > 135
            || (!centered && area >= 0.15)
            || (!centered && area >= c.turn_inplace_area.min(close));
        if need_inplace {
            self.creep_stall_frames = 0;
            return self.fine_pivot(v, raw, eff_center, fx, f64::from(ahead));
        }

        self.reset_align();

        if self.scale == 0.0 && e.area > 1e-4 {
            self.scale = e.area.sqrt();
        }
        let coast = if self.scale > 1e-4 {
            (v.speed as f32 / self.scale).max(-e.range_rate)
        } else {
            (-e.range_rate).max(0.0)
        };
        self.preview = (e.area.sqrt().recip() - coast * ahead).max(1.0).powi(-2);
        // Two-stage deceleration: shed approach momentum before the final 4 cm,
        // then brake right ahead of grab_area so coasting stops dead on 0.21 m.
        if area >= close * 0.68 && v.speed > 0.10 {
            self.creep_stall_frames = 0;
            return HuntAction::Brake;
        }
        if centered
            && v.speed > 0.035
            && !v.stopped
            && (area >= close * 0.88 || self.preview >= close)
        {
            self.creep_stall_frames = 0;
            return HuntAction::Brake;
        }
        let size = area.max(self.preview);
        let speed = if size < c.chase_far_area {
            self.creep_stall_frames = 0;
            self.t.far
        } else if size < c.chase_mid_area {
            self.creep_stall_frames = 0;
            self.t.mid
        } else if area >= close * 0.68 {
            if v.speed.abs() < 0.015 {
                self.creep_stall_frames = self.creep_stall_frames.saturating_add(1);
            } else {
                self.creep_stall_frames = 0;
            }
            if self.creep_stall_frames >= 2 {
                self.t.near.min(self.t.creep)
            } else {
                self.t.near.min(22)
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
        let cfg = self.cfg.bucket;
        let near_bin_visual = self
            .bin
            .visible
            .is_some_and(|r| r.area_ratio >= cfg.area_brake);
        let bin_goal = self.bin.confirmed_pos();

        // Wall-safe 2D local path planning around loose floor balls in BallMap
        // runs FIRST (globally scoring all balls + walls), backed by a live-camera
        // close-ball emergency shield only when actively driving forward.
        if near_bin_visual {
            self.active_detour = None;
        } else if let Some(goal) = bin_goal {
            let goal_dist = (goal - v.pose.p).norm();
            if goal_dist > 0.42 {
                // Plan the axle's path to the release pose. The arm spans
                // the remaining distance to the observed bucket.
                let approach = goal - Point::polar(DROP_REACH_M, (goal - v.pose.p).arg());
                if let Some((wp, since_us)) = self.active_detour {
                    let (_, still_blocked, _, _) = self.balls.plan_waypoint(
                        v.now_us,
                        v.pose,
                        approach,
                        None,
                        None,
                        self.bounds,
                        0.02,
                    );
                    if (wp - v.pose.p).norm() < 0.16
                        || v.now_us.saturating_sub(since_us) > 2_600_000
                        || !still_blocked
                    {
                        self.active_detour = None;
                    } else {
                        // Only check emergency shield if we are actually facing `wp`
                        // and driving forward (never interrupt an in-place pivot).
                        if v.pose.predict(wp).bearing.abs() < 0.42 {
                            if let Some(evade) = self.live_ball_shield(v, playable, 0.125, 195.0) {
                                return evade;
                            }
                        }
                        return self.drive_to_point(v, wp, self.t.mid.min(self.t.carry));
                    }
                }
                if self.active_detour.is_none() {
                    let (wp, is_detour, _, _) = self.balls.plan_waypoint(
                        v.now_us,
                        v.pose,
                        approach,
                        None,
                        None,
                        self.bounds,
                        0.0,
                    );
                    if is_detour {
                        self.active_detour = Some((wp, v.now_us));
                        return self.drive_to_point(v, wp, self.t.mid.min(self.t.carry));
                    }
                    if self.bin.visible.is_some() || v.pose.predict(goal).bearing.abs() < 0.48 {
                        if let Some(evade) = self.live_ball_shield(v, playable, 0.095, 225.0) {
                            return evade;
                        }
                    }
                }
            } else {
                self.active_detour = None;
            }
        }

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

            let settle_ok = self.brake_frames >= 2
                && v.speed.abs() <= 0.015
                && v.omega.abs() <= 0.06
                && v.step_ds.abs() <= 0.002
                && v.step_dyaw.abs() <= 0.005;
            if centered && at_bin {
                self.reset_align();
                self.brake_frames = self.brake_frames.saturating_add(1);
                return if settle_ok || self.brake_frames >= 10 {
                    self.brake_frames = 0;
                    HuntAction::Release
                } else {
                    HuntAction::Brake
                };
            }
            self.brake_frames = 0;

            if x.abs() > 155 || ((near || at_bin) && !centered) {
                return self.fine_pivot(v, x, dead, fx, ahead);
            }

            self.reset_align();
            // Early brake just before area_deposit so coasting stops cleanly at 0.305 m.
            if centered && v.speed > 0.04 && !v.stopped && r.area_ratio >= cfg.area_deposit * 0.90 {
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

        // Red bucket not currently in camera FOV.
        self.brake_frames = 0;
        self.last_fine_pivot = false;
        if let Some(goal) = bin_goal {
            let rel = v.pose.predict(goal);
            if rel.range > 0.85 {
                return self.drive_to_point(v, goal, self.t.carry);
            }
            let err = angle(rel.bearing - v.omega * ahead);
            let speed = if err.abs() > 0.65 {
                self.t.return_turn.max(self.t.search)
            } else {
                self.t.search
            };
            return self.steer(0, if err >= 0.0 { -speed } else { speed });
        }

        // 360° visual search for the red bucket.
        self.scan_turned += v.step_dyaw.abs();
        if self.scan_turned >= 6.6 {
            // Full turn without seeing red (e.g. far corner out of range):
            // move safely toward the next interior quadrant then scan again.
            self.phase_dist += v.step_ds.abs();
            let scan_goal = self
                .bounds
                .explore_waypoint(self.explore_count.wrapping_add(1));
            if self.phase_dist < 0.65 && (scan_goal - v.pose.p).norm() > 0.25 {
                let (wp, _, _, _) = self.balls.plan_waypoint(
                    v.now_us,
                    v.pose,
                    scan_goal,
                    None,
                    None,
                    self.bounds,
                    0.0,
                );
                if v.pose.predict(wp).bearing.abs() < 0.42 {
                    if let Some(evade) = self.live_ball_shield(v, playable, 0.11, 200.0) {
                        return evade;
                    }
                }
                return self.drive_to_point(v, wp, self.t.mid);
            }
            self.explore_count = self.explore_count.wrapping_add(1);
            self.phase_dist = 0.0;
            self.scan_turned = 0.0;
        }
        self.steer(0, -self.t.search)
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
        // Once we have turned away from the bucket (>= 45°), lock onto any visible ball right away.
        if self.scan_turned >= 0.80 {
            if let Some(best) = self.pick_best_visible(v, playable) {
                return self.enter_chase(v, playable, best);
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
            self.search_side = -self.search_side;
            return HuntAction::Brake;
        }
        let (wp, _, _, _) = self.balls.plan_waypoint(
            v.now_us,
            v.pose,
            goal,
            None,
            self.bin.confirmed_pos(),
            self.bounds,
            0.0,
        );
        self.drive_to_point(v, wp, self.t.mid)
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
                pose: odom.pose,
                speed: odom.speed,
                omega: odom.omega,
                stopped: odom.stopped(),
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
            "phase={:?} picks={picks} drops={drops} hold={:?} pose=({:.2},{:.2},{:.2}) odom=({:.2},{:.2},{:.2}) bin_est=({:.2},{:.2},conf={}) fx={:.0} detour={:?} red={:.2}",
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
            ctrl.active_detour.map(|(p, _)| (p.x, p.y)),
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
            pose,
            speed: 0.0,
            omega: 0.0,
            stopped: true,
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
        for action in [HuntAction::Brake, HuntAction::Brake, HuntAction::Release] {
            frame.now_us += 60_000;
            frame.stamp_us = frame.now_us;
            assert_eq!(ctrl.step(&mut frame), action);
        }
    }

    #[test]
    fn corner_bin_wins_over_a_larger_red_door_on_either_side() {
        for sign in [-1.0_f64, 1.0] {
            let (t, cfg) = test_tune_and_cfg(0, 240);
            let mut ctrl = HuntController::new(t, cfg, 10);
            let pose = Pose {
                p: Point::new(1.0, 0.0),
                yaw: sign * 148_f64.to_radians(),
            };
            ctrl.after_pick(pose, 20_000_000, true);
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
        // Both ends of the start edge, different offsets, irrelevant old
        // priors, focal-length error, encoder slip, dropout and moved balls.
        let scenarios = [
            (Point::new(0.18, 0.18), (0, 0), 0.00, 584.0, 0.00, false),
            (Point::new(2.22, 0.18), (0, 0), 0.05, 680.0, 0.10, true),
            (Point::new(0.30, 0.28), (0, 240), -0.06, 500.0, 0.10, true),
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
