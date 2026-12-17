//! Line-oriented adapter for recorded camera and wheel packets. No I/O
//! other than stdin/stdout. The same driver runs on the host and SG2002.
use court_predict::{
    course::{Course, Rule},
    encoder::Snapshot,
    geom::{Point, Pose},
    sphere::Bounds,
    wheels::RpmIntegrator,
    Baseline, BoxScore, Chassis, Exposure, Fault, Landmark, Lens, Motion, Navigator, World,
};
use std::{
    io::{self, BufRead},
    str::{FromStr, SplitWhitespace},
};

fn take<T: FromStr>(w: &mut SplitWhitespace<'_>) -> Result<T, Fault> {
    w.next()
        .ok_or(Fault::BadFrame)?
        .parse()
        .map_err(|_| Fault::BadFrame)
}
fn point(w: &mut SplitWhitespace<'_>) -> Result<Point, Fault> {
    Ok(Point::new(take(w)?, take(w)?))
}
fn emit(w: &World, lens: Lens, t: u64, m: Option<Motion>, matched: Option<usize>) {
    let pose = w.pose();
    let list = lens.predict(w);
    let visible = list.iter().filter(|b| b.visible).count();
    let sample = matched.map_or(-1, |v| v as i32);
    println!(
        "POSE {t} {:.8} {:.8} {:.8} {visible} {sample}",
        pose.p.x, pose.p.y, pose.yaw
    );
    if let Some(v) = m {
        println!(
            "MOTION {t} {:.6} {:.6} {:.7} {:.7} {:.7} {:.7}",
            v.rpm[0], v.rpm[1], v.v, v.a, v.omega, v.alpha
        );
    }
    for i in 0..w.capacity() {
        if let Some(b) = w.target(Landmark::Ball(i)) {
            println!(
                "BALL {t} {i} {:.7} {:.7} {:.7} {:.7} {:.7} {:.7} {:.7} {}",
                b.p.x,
                b.p.y,
                b.velocity.x,
                b.velocity.y,
                b.relative.range,
                b.relative.bearing,
                b.relative_sigma_m,
                b.last_seen_us.map_or(-1, i128::from)
            );
        }
    }
    for b in list.iter().filter(|q| q.visible) {
        let r = b.bounds;
        println!("SEARCH {t} {} {:.5} {:.5}", b.id, b.search.x, b.search.y);
        println!(
            "BOX {t} {} {:.5} {:.5} {:.5} {:.5} {:.5} {}",
            b.id,
            b.centre.x,
            b.centre.y,
            r.right - r.left,
            r.bottom - r.top,
            b.sigma_px,
            u8::from(b.clipped)
        );
    }
}
#[derive(Default)]
struct Stream {
    lens: Lens,
    cal: Option<Chassis>,
    w: Option<World>,
    nav: Option<Navigator>,
    rpm: Option<RpmIntegrator>,
    last_static: Option<(u64, u64, Option<usize>)>,
}
impl Stream {
    fn command(&mut self, line: &str) -> Result<(), Fault> {
        let mut w = line.split_whitespace();
        let Some(key) = w.next() else {
            return Ok(());
        };
        match key {
            "map" | "field" => {
                let world = if key == "map" {
                    World::placed_course(&Course::example(take(&mut w)?, Rule::Split)?)?
                } else {
                    let f = Baseline::measure([point(&mut w)?, point(&mut w)?])?;
                    let pose = Pose {
                        p: point(&mut w)?,
                        yaw: take(&mut w)?,
                    };
                    let mut priors = vec![];
                    while w.clone().next().is_some() {
                        priors.push(f.centred(point(&mut w)?));
                    }
                    World::new(f, f.to_field(pose), &priors)?
                };
                self.w = Some(world);
                self.nav = None;
                self.rpm = None;
                self.last_static = None;
            }
            "cal" if self.nav.is_none() => {
                let c = Chassis {
                    metres: [take(&mut w)?, take(&mut w)?],
                    track: take(&mut w)?,
                    counts_per_turn: [take(&mut w)?, take(&mut w)?],
                };
                self.cal = Some(c.check()?);
            }
            "lens" => {
                let l = &mut self.lens;
                l.sensor.lens.fx = take(&mut w)?;
                l.sensor.fy = take(&mut w)?;
                l.sensor.lens.cx = take(&mut w)?;
                l.sensor.cy = take(&mut w)?;
                l.sensor.rows = take(&mut w)?;
                l.sensor.height = take(&mut w)?;
                l.sensor.pitch = take(&mut w)?;
                l.mount.forward = take(&mut w)?;
                l.mount.left = take(&mut w)?;
                l.mount.yaw = take(&mut w)?;
                l.pixel_sigma = take(&mut w)?;
                l.sensor.lens.ball_diameter = take(&mut w)?;
                l.sensor.lens.bin_radius = take(&mut w)?;
                l.validate()?;
            }
            "W" | "R" => {
                let time = take(&mut w)?;
                let cal = self.cal.unwrap_or_else(Chassis::stock);
                let next = if key == "R" {
                    if self.nav.is_some() && self.rpm.is_none() {
                        return Err(Fault::BadFrame);
                    }
                    self.rpm
                        .get_or_insert(RpmIntegrator::new(cal)?)
                        .sample(time, [take(&mut w)?, take(&mut w)?])?
                } else {
                    if self.rpm.is_some() {
                        return Err(Fault::BadFrame);
                    }
                    Snapshot {
                        at_us: time,
                        raw: [take(&mut w)?, take(&mut w)?],
                    }
                };
                if let Some(nav) = self.nav.as_mut() {
                    nav.wheel(next)?;
                } else {
                    self.nav = Some(Navigator::new(
                        self.w.take().ok_or(Fault::Course)?,
                        cal,
                        Default::default(),
                        next,
                        300_000,
                    )?);
                }
            }
            "F" | "S" => {
                let at = take(&mut w)?;
                let ready = take(&mut w)?;
                let sigma = take(&mut w)?;
                let mut rays = vec![];
                let mut ids = vec![];
                for i in 0..take::<usize>(&mut w)? {
                    let b = Bounds::from_center(
                        take(&mut w)?,
                        take(&mut w)?,
                        take(&mut w)?,
                        take(&mut w)?,
                    );
                    if let Some(mut z) = self.lens.ball(BoxScore {
                        bounds: b,
                        score: take(&mut w)?,
                    })? {
                        z.source = Some(i);
                        ids.push(i);
                        rays.push(z);
                    }
                }
                while w.clone().next().is_some() {
                    if let Some(z) = self.lens.bin(take(&mut w)?, take(&mut w)?)? {
                        rays.push(z);
                    }
                }
                if key == "F" {
                    self.nav
                        .as_mut()
                        .ok_or(Fault::InvalidState)?
                        .camera(Exposure {
                            at_us: at,
                            ready_us: ready,
                            sigma_s: sigma,
                            rays,
                        })?;
                } else {
                    if ready < at
                        || self
                            .last_static
                            .is_some_and(|(a, r, _)| at <= a || ready < r)
                    {
                        return Err(Fault::BadFrame);
                    }
                    let s = self.w.as_mut().ok_or(Fault::InvalidState)?;
                    let fixes = s.observe(at, &rays, Motion::default(), sigma)?;
                    let chosen = fixes
                        .iter()
                        .find(|x| x.target == Landmark::Ball(0))
                        .map(|f| ids[f.ray]);
                    self.last_static = Some((at, ready, chosen));
                }
            }
            "pick" => {
                let i = take(&mut w)?;
                if let Some(nav) = &mut self.nav {
                    nav.picked(i)?;
                } else {
                    self.w.as_mut().ok_or(Fault::InvalidState)?.remove(i)?;
                }
            }
            "Q" => {
                let at = take(&mut w)?;
                if let Some(nav) = &self.nav {
                    let out = nav.forecast(at)?;
                    let id = out
                        .fixes
                        .iter()
                        .find(|v| v.target == Landmark::Ball(0))
                        .map(|v| v.source);
                    emit(&out.world, self.lens, at, Some(out.motion), id);
                } else {
                    if self.last_static.is_some_and(|(_, r, _)| at < r) {
                        return Err(Fault::BadFrame);
                    }
                    let mut s = self.w.clone().ok_or(Fault::InvalidState)?;
                    s.advance_balls(at)?;
                    emit(
                        &s,
                        self.lens,
                        at,
                        None,
                        self.last_static.and_then(|(_, _, chosen)| chosen),
                    );
                }
            }
            _ => return Err(Fault::BadFrame),
        }
        if w.next().is_some() {
            return Err(Fault::BadFrame);
        }
        Ok(())
    }
}
fn main() {
    let mut stream = Stream::default();
    for (i, line) in io::stdin().lock().lines().enumerate() {
        let result = line
            .map_err(|_| Fault::BadFrame)
            .and_then(|s| stream.command(&s));
        if let Err(e) = result {
            eprintln!("line {} {e:?}", i + 1);
            std::process::exit(2);
        }
    }
}
