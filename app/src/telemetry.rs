//! Streaming, versioned CSV. All times are microseconds on ONE monotonic
//! clock. The parent loop measures elapsed wall time independently of stage
//! timers. Missing stages are zero, phase and status determine applicability.

use crate::arm::GrabVerdict;
use crate::bucket::BucketResult;
use crate::detector::Detection;
use crate::motor::{ChassisStatus, Motion};
use crate::robot::{circle::Record, CircleMode, RobotConfig};
use crate::tracking::Estimate;
use std::fs::File;
use std::io::{self, BufWriter, Write};
use std::path::Path;

#[derive(Default, Debug)]
pub(crate) struct Frame<'a> {
    pub id: u64,
    pub phase: &'static str,
    pub status: &'static str,
    pub start_us: u64,
    pub observed_us: u64,
    pub control_at_us: u64,
    pub end_us: u64,
    pub width: i32,
    pub height: i32,
    pub pre_us: u64,
    pub copy_us: u64,
    pub fwd_us: u64,
    pub post_us: u64,
    pub raw: Option<usize>,
    pub selected: Option<usize>,
    pub estimate: Option<Estimate>,
    pub motion: Option<Motion>,
    pub boxes: &'a [Detection],
    pub circle_us: u64,
    pub circles: &'a [Record],
    pub bucket_us: u64,
    pub bucket: Option<BucketResult>,
    pub grip: Option<GrabVerdict>,
    pub wheels: Option<(u64, u64, ChassisStatus)>,
}

#[derive(Debug, Default)]
pub(crate) struct Summary {
    pub attempts: u64,
    pub ok: u64,
    pub elapsed_us: u64,
    pub reason: &'static str,
}

impl Summary {
    pub fn fps(&self) -> f64 {
        if self.elapsed_us == 0 {
            return 0.0;
        }
        self.ok as f64 * 1_000_000.0 / self.elapsed_us as f64
    }
}

pub(crate) struct Trace<W = BufWriter<File>>(W, u8);

pub const COLUMNS: &str = "frame,phase,status,start_us,observed_us,control_at_us,end_us,width,height,capture_us,pre_us,copy_us,fwd_us,post_us,control_us,raw_idx,selected_idx,track_idx,kf_x,kf_area,kf_vx,kf_vz,hits,nis,action,left,right,boxes";
pub const CIRCLE_COLUMNS: &str = ",circle_us,circles";
pub const ROBOT_COLUMNS: &str = ",bucket_us,bucket_area,bucket_cx,bucket_cy,bucket_w,bucket_h,grip,pulse,wheel_begin_us,wheel_end_us,controller,rpm0,rpm1,dist_active,dist_result";

impl Trace {
    pub fn create(path: &Path, options: &RobotConfig, vision_only: bool) -> io::Result<Self> {
        let writer = BufWriter::with_capacity(16 * 1024, File::create_new(path)?);
        Self::new(writer, options, vision_only)
    }
}

impl<W: Write> Trace<W> {
    fn new(mut out: W, options: &RobotConfig, vision_only: bool) -> io::Result<Self> {
        let cfg = crate::config::get();
        let g = cfg.grab;
        let mode = options.tracking;
        let version = if !vision_only || options.bucket_scan {
            3
        } else if options.circle != CircleMode::Off {
            2
        } else {
            1
        };
        write!(out, "#akars,version={version},tracking={mode:?},vision_only={vision_only},brake_lead_ms={},single_ball={},confidence={},iou={}",
            options.brake_lead_ms, options.single_ball, options.inference.confidence_threshold, options.inference.iou_threshold)?;
        match options.circle {
            CircleMode::Profile => write!(out, ",circle=profile")?,
            CircleMode::Scale(v) => write!(out, ",circle=scale={v}")?,
            CircleMode::Off => {}
        }
        if let Some(limit) = options.time_limit {
            write!(out, ",time_limit_ms={}", limit.as_millis())?;
        }
        if let Some(limit) = options.frames {
            write!(out, ",frame_limit={limit}")?;
        }
        write!(out, ",direct_input={}", options.direct_input)?;
        if let Some(plan) = options.brake_test {
            write!(out, ",test_speed={},stop_area={}", plan.speed, plan.area)?;
        }
        if version == 3 {
            let b = cfg.bucket;
            write!(out,",bucket_scan={},wheel_status={},require_grip={},bucket_color={:?},verify_deposit={},area_brake={},area_deposit={},confirm_frames={},center_dead_zone={},brake_ms={}",
                options.bucket_scan,options.wheel_status,options.require_grip,b.bucket_color,b.verify_deposit,
                b.area_brake,b.area_deposit,b.confirm_frames,b.center_dead_zone,b.brake_ms)?;
        }
        if !vision_only {
            write!(
                out,
                ",grab_area={},grab_area_max={},grab_confirm_ms={}",
                g.grab_area, g.grab_area_max, g.grab_confirm_ms
            )?;
            write!(
                out,
                ",min_speed={},speed_scale={},turn_reverse={}",
                cfg.motor.min_speed, cfg.motor.speed_scale, cfg.chassis.turn_reverse
            )?;
        }
        writeln!(out)?;
        writeln!(
            out,
            "{COLUMNS}{}{}",
            if version >= 2 { CIRCLE_COLUMNS } else { "" },
            if version == 3 { ROBOT_COLUMNS } else { "" }
        )?;
        out.flush()?;
        Ok(Self(out, version))
    }

    pub fn frame(&mut self, f: &Frame<'_>) -> io::Result<()> {
        let (action, l, r) = match f.motion {
            Some(Motion::Drive(l, r)) => ("drive", l, r),
            Some(Motion::Brake) => ("brake", 0, 0),
            Some(Motion::Standby) => ("standby", 0, 0),
            None => ("none", 0, 0),
        };
        let index = |v: Option<usize>| v.map_or(-1, |i| i as i64);
        let out = &mut self.0;
        write!(
            out,
            "{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},{},",
            f.id,
            f.phase,
            f.status,
            f.start_us,
            f.observed_us,
            f.control_at_us,
            f.end_us,
            f.width,
            f.height,
            f.observed_us - f.start_us,
            f.pre_us,
            f.copy_us,
            f.fwd_us,
            f.post_us,
            f.end_us - f.control_at_us,
            index(f.raw),
            index(f.selected)
        )?;
        if let Some(e) = f.estimate {
            write!(
                out,
                "{},{},{},{},{},{},{},",
                e.index, e.cx, e.area, e.vx_px_s, e.range_rate, e.hits, e.nis
            )?;
        } else {
            write!(out, "-1,,,,,0,,")?;
        }
        write!(out, "{action},{l},{r},")?;
        for (i, d) in f.boxes.iter().enumerate() {
            if i != 0 {
                write!(out, "|")?;
            }
            let b = d.bbox;
            write!(
                out,
                "{}:{}:{}:{}:{}:{}:{}",
                b.x, b.y, b.w, b.h, d.score, d.cls, d.batch_idx
            )?;
        }
        if self.1 >= 2 {
            write!(out, ",{},", f.circle_us)?;
            for (j, r) in f.circles.iter().enumerate() {
                if j != 0 {
                    write!(out, "|")?;
                }
                let b = r.before.bbox;
                let c = r.circle;
                write!(
                    out,
                    "{}:{}:{}:{}:{}:{}:{}:{}:{}:{}",
                    r.index,
                    b.w,
                    b.h,
                    c.x,
                    c.y,
                    c.radius,
                    c.support,
                    c.rms_px,
                    c.saturated,
                    u8::from(r.applied)
                )?;
            }
        }
        if self.1 == 3 {
            write!(out, ",{}", f.bucket_us)?;
            if let Some(b) = f.bucket {
                write!(out, ",{},{},{},{},{}", b.area_ratio, b.cx, b.cy, b.w, b.h)?;
            } else {
                write!(out, ",,,,,")?;
            }
            match f.grip {
                Some(GrabVerdict::Held { pulse }) => write!(out, ",held,{pulse}")?,
                Some(GrabVerdict::Missed { pulse }) => write!(out, ",missed,{pulse}")?,
                Some(GrabVerdict::Unknown) => write!(out, ",unknown,")?,
                None => write!(out, ",,")?,
            }
            if let Some((start, end, s)) = f.wheels {
                write!(out, ",{start},{end},{},{},{}", s.state, s.rpm[0], s.rpm[1])?;
                if let Some((active, result)) = s.distance {
                    write!(out, ",{},{result}", u8::from(active))?;
                } else {
                    write!(out, ",,")?;
                }
            } else {
                write!(out, ",,,,,,,")?;
            }
        }
        writeln!(out)?;
        if f.id.is_multiple_of(30) {
            out.flush()?;
        }
        Ok(())
    }

    pub fn flush(&mut self) -> io::Result<()> {
        self.0.flush()
    }

    pub fn finish(&mut self, s: &Summary) -> io::Result<()> {
        writeln!(
            self.0,
            "#end,attempts={},ok={},elapsed_us={},reason={}",
            s.attempts, s.ok, s.elapsed_us, s.reason
        )?;
        self.flush()
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::detector::Box2d;

    #[test]
    fn wall_fps_includes_wait_and_failures() {
        let mut s = Summary {
            attempts: 20,
            ok: 15,
            elapsed_us: 2_000_000,
            reason: "limit",
        };
        assert_eq!(s.fps(), 7.5);
        s.elapsed_us = 0;
        assert_eq!(s.fps(), 0.0);
    }

    #[test]
    fn missing_and_multiple_boxes_keep_columns_aligned() {
        let mut trace = Trace::new(
            Vec::new(),
            &RobotConfig {
                tracking: crate::tracking::TrackingMode::Shadow,
                ..Default::default()
            },
            true,
        )
        .unwrap();
        let mut f = Frame {
            id: 1,
            phase: "vision",
            status: "ok",
            ..Default::default()
        };
        trace.frame(&f).unwrap();
        let b = Detection {
            bbox: Box2d {
                x: 100.0,
                y: 120.0,
                w: 10.0,
                h: 13.0,
            },
            score: 0.8,
            ..Default::default()
        };
        let detections = [b, b];
        f.boxes = &detections;
        f.id = 2;
        f.estimate = Some(Estimate {
            index: 1,
            cx: 100.0,
            area: 0.1,
            vx_px_s: 1.0,
            range_rate: 2.0,
            hits: 3,
            nis: 0.1,
        });
        trace.frame(&f).unwrap();
        let text = String::from_utf8(trace.0).unwrap();
        let rows: Vec<_> = text
            .lines()
            .skip(1)
            .map(|l| l.split(',').collect::<Vec<_>>())
            .collect();
        assert_eq!(rows[0].len(), 28);
        for row in &rows[1..] {
            assert_eq!(row.len(), rows[0].len());
            assert_eq!(row[24], "none");
        }
        assert_eq!(rows[1][17], "-1");
        assert_eq!(rows[2][17], "1");
        assert_eq!(rows[2][27].split('|').count(), 2);
    }
}
