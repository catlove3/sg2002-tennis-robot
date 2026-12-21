//! Reprocess current akars CSV detections, never opening hardware.
//! cargo run --release --example replay -- akars.example.toml < trace.csv
//! Optional arguments: lead_ms [logged|raw|scale=RATIO]. Run the stricter
//! scripts/analyze_run.py validator before using a trace as evidence.

use akars::ball_circle::Circle;
use akars::camera::CameraFrame;
use akars::config;
use akars::detector::{Box2d, Detection};
use akars::motor::Motion;
use akars::robot::replay::Approach;
use akars::robot::CircleMode;
use akars::tracking::{valid_box, TrackingMode};
use akars::{CIRCLE_COLUMNS, COLUMNS, ROBOT_COLUMNS};
use std::error::Error;
use std::io::{self, BufRead, Write};
use std::path::Path;
use std::time::Duration;

type Result<T> = std::result::Result<T, Box<dyn Error>>;

fn boxes(text: &str) -> Result<Vec<Detection>> {
    let mut out = vec![];
    if !text.is_empty() {
        for item in text.split('|') {
            let b: Vec<_> = item.split(':').collect();
            if b.len() != 7 {
                return Err("expected x:y:w:h:score:class:batch".into());
            }
            out.push(Detection {
                bbox: Box2d {
                    x: b[0].parse()?,
                    y: b[1].parse()?,
                    w: b[2].parse()?,
                    h: b[3].parse()?,
                },
                score: b[4].parse()?,
                cls: b[5].parse()?,
                batch_idx: b[6].parse()?,
            });
        }
    }
    Ok(out)
}

fn restore(
    geometry: &CameraFrame,
    boxes: &mut [Detection],
    text: &str,
    mode: Option<CircleMode>,
) -> Result<()> {
    let mut seen = [false; 8];
    for entry in text.split('|').filter(|s| !s.is_empty()) {
        let items: Vec<_> = entry.split(':').collect();
        if items.len() != 10 {
            return Err("bad measurement record".into());
        }
        let index = items[0].parse::<usize>()?;
        if index >= boxes.len() || index >= 8 || seen[index] {
            return Err("bad measurement index".into());
        }
        seen[index] = true;
        let mut raw = boxes[index];
        raw.bbox.w = items[1].parse()?;
        raw.bbox.h = items[2].parse()?;
        let circle = Circle {
            x: items[3].parse()?,
            y: items[4].parse()?,
            radius: items[5].parse()?,
            support: items[6].parse()?,
            rms_px: items[7].parse()?,
            saturated: items[8].parse()?,
        };
        if !valid_box(&raw, geometry.width.into(), geometry.height.into())
            || !(24..=32).contains(&circle.support)
            || !circle.radius.is_finite()
            || circle.radius <= 0.
            || circle.saturated > 32
            || !circle.x.is_finite()
            || !circle.y.is_finite()
            || !circle.rms_px.is_finite()
            || !matches!(items[9], "0" | "1")
        {
            return Err("bad circle data".into());
        }
        boxes[index] = match mode {
            Some(CircleMode::Scale(s)) => circle.calibrated(geometry, raw, s).unwrap_or(raw),
            Some(_) => raw,
            None => boxes[index],
        };
    }
    Ok(())
}

fn main() -> Result<()> {
    let path = std::env::args()
        .nth(1)
        .ok_or("usage: replay CALIBRATION.toml [lead_ms [logged|raw|scale=RATIO]]")?;
    if std::env::args().len() > 4 {
        return Err("too many arguments".into());
    }
    config::init(if path == "--defaults" {
        config::Config::default()
    } else {
        config::load_checked(Path::new(&path))?
    });
    let lead_override = std::env::args()
        .nth(2)
        .map(|v| v.parse::<u64>())
        .transpose()?;
    let circle_override = match std::env::args().nth(3).as_deref() {
        None | Some("logged") => None,
        Some("raw") => Some(CircleMode::Off),
        Some(v) if v.starts_with("scale=") => Some(v.parse::<CircleMode>()?),
        Some(_) => return Err("expected logged, raw or scale=RATIO".into()),
    };
    let mut out = io::BufWriter::new(io::stdout().lock());
    writeln!(
        out,
        "run,frame,mode,selected,cx,area,filtered_area,hits,nis,vx,vz,action,left,right,outcome"
    )?;
    let mut controllers = [
        ("off", Approach::new(TrackingMode::Off)),
        ("kalman", Approach::new(TrackingMode::Kalman)),
    ];
    let mut run = 0;
    let mut frame = 0u64;
    let mut open = false;
    let mut header = false;
    let mut last_end = 0;
    let mut ok = 0;
    let mut extended = false;
    let mut layout = COLUMNS;
    let mut n_columns = 0;
    let full_columns = format!("{COLUMNS}{CIRCLE_COLUMNS}");
    let robot_columns = format!("{full_columns}{ROBOT_COLUMNS}");
    for line in io::stdin().lock().lines() {
        let l = line?;
        if l.starts_with("#akars,") && !open {
            let get = |key: &str| l.split(',').find_map(|v| v.strip_prefix(key));
            extended = get("circle=").is_some();
            layout = match get("version=") {
                Some("1") if !extended => COLUMNS,
                Some("2") if extended => &full_columns,
                Some("3") if get("bucket_scan=") == Some("false") => &robot_columns,
                _ => return Err("unsupported trace version".into()),
            };
            n_columns = layout.split(',').count();
            if !extended && matches!(circle_override, Some(CircleMode::Scale(_))) {
                return Err("a circle profile is needed to replay a scale".into());
            }
            let lead_ms = lead_override.unwrap_or(get("brake_lead_ms=").unwrap_or("0").parse()?);
            if lead_ms > 180 {
                return Err("lead must be 0..180 ms".into());
            }
            controllers[1].1 =
                Approach::new(TrackingMode::Kalman).with_brake_lead(Duration::from_millis(lead_ms));
            let g = config::get().grab;
            for (key, value) in [
                ("grab_area=", g.grab_area.to_string()),
                ("grab_area_max=", g.grab_area_max.to_string()),
                ("grab_confirm_ms=", g.grab_confirm_ms.to_string()),
            ] {
                if get(key).is_some_and(|v| v != value) {
                    eprintln!("replay differs from logged setting: {key}{value}");
                }
            }
            open = true;
            header = false;
            run += 1;
            frame = 0;
            last_end = 0;
            ok = 0;
            controllers.iter_mut().for_each(|(_, a)| a.reset());
        } else if open && l.starts_with("#end,") {
            let field = |key: &str| {
                l.split(',')
                    .find_map(|v| v.strip_prefix(key))
                    .and_then(|v| v.parse::<u64>().ok())
            };
            if frame == 0
                || field("attempts=") != Some(frame)
                || field("ok=") != Some(ok)
                || field("elapsed_us=").is_none_or(|x| x < last_end || x == 0)
            {
                return Err("footer count mismatch".into());
            }
            open = false;
        } else if open && !header && l == layout {
            header = true;
        } else if open && header {
            let f: Vec<_> = l.split(',').collect();
            frame += 1;
            if f.len() != n_columns || f[0].parse::<u64>()? != frame {
                return Err("invalid frame or field count".into());
            }
            let start: u64 = f[3].parse()?;
            let observed: u64 = f[4].parse()?;
            let control: u64 = f[5].parse()?;
            let end: u64 = f[6].parse()?;
            if start < last_end || observed < start || control < observed || end < control {
                return Err("reversed timestamps".into());
            }
            last_end = end;
            ok += u64::from(f[2] == "ok");
            if !matches!(f[1], "vision" | "chase") || f[2] != "ok" {
                controllers.iter_mut().for_each(|(_, a)| a.reset());
                continue;
            }
            let (w, h) = (f[7].parse::<i32>()?, f[8].parse::<i32>()?);
            if !(1..=65535).contains(&w) || !(1..=65535).contains(&h) {
                return Err("invalid image shape".into());
            }
            let mut ds = boxes(f[27])?;
            if ds
                .iter()
                .any(|d| !valid_box(d, w, h) || d.cls < 0 || d.batch_idx < 0)
            {
                return Err("invalid detection".into());
            }
            if extended {
                restore(
                    &CameraFrame {
                        width: w as u16,
                        height: h as u16,
                        ..Default::default()
                    },
                    &mut ds,
                    f[29],
                    circle_override,
                )?;
            }
            for (mode, controller) in &mut controllers {
                let d = controller.step(
                    Duration::from_micros(observed),
                    Duration::from_micros(control - observed),
                    w,
                    h,
                    &ds,
                );
                let (action, left, right) = match d.motion {
                    Motion::Brake => ("brake", 0, 0),
                    Motion::Standby => ("standby", 0, 0),
                    Motion::Drive(l, r) => ("drive", l, r),
                };
                let selected = d.selected.map_or(-1, |i| i as i64);
                let (cx, area, hits, nis, vx, vz) = if let Some(e) = d.estimate {
                    (e.cx, e.area, e.hits, e.nis, e.vx_px_s, e.range_rate)
                } else if let Some(index) = d.selected {
                    let b = ds[index].bbox;
                    (b.x, b.w * b.h / (w as f32 * h as f32), 1, 0.0, 0.0, 0.0)
                } else {
                    (0.0, 0.0, 0, 0.0, 0.0, 0.0)
                };
                writeln!(out, "{run},{frame},{mode},{selected},{cx},{area},{},{hits},{nis},{vx},{vz},{action},{left},{right},{:?}",
                    d.filtered_area, d.outcome)?;
            }
        } else {
            return Err("expected version 1, 2 or 3 trace header and footer".into());
        }
    }
    if open || run == 0 {
        return Err("missing trace footer or empty input".into());
    }
    out.flush()?;
    Ok(())
}
