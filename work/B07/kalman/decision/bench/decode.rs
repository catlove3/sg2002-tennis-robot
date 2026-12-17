//! Offline analysis of sensor-space boxes. No motion backend. Standard input
//! begins with fx fy cx cy rows height pitch diameter, then cx cy w h per box.
//! An empty line starts a new session. All detector candidates are retained.
use std::io::{self, BufRead};
use tennis_route::{
    sphere::{scale::{Method, WidthFilter}, Bounds, Policy, SphereCamera},
    vision::Camera,
};

fn parse(line: &str) -> Result<Vec<f64>, &'static str> {
    line.split_whitespace().map(|field| {
        field.parse::<f64>().ok().filter(|x| x.is_finite()).ok_or("invalid number")
    }).collect()
}

fn main() -> Result<(), String> {
    let mut lines = io::stdin().lock().lines();
    let lens = parse(&lines.next().ok_or("missing camera")?.map_err(|e|e.to_string())?)?;
    if lens.len()!=8 || lens[4].fract()!=0. { return Err("invalid camera".into()); }
    let camera=SphereCamera {
        lens:Camera{fx:lens[0],cx:lens[2],ball_diameter:lens[7],bin_radius:0.11},
        fy:lens[1],cy:lens[3],rows:lens[4] as u16,height:lens[5],pitch:lens[6],
    }.validate().map_err(|e|format!("{e:?}"))?;
    let methods=[("raw",Method::Raw,0.04),("fit",Method::Reprojection,0.04),
                 ("aspect",Method::Aspect,0.04),("ground",Method::Ground,0.04),
                 ("both",Method::Combined,0.04),("cut",Method::WithCut,0.04),
                 ("bias8",Method::WithCut,0.08)];
    let filters=|| methods.map(|_|WidthFilter::default());
    let mut state=filters();
    let mut session=0;
    let mut frame=0;
    println!("session,frame,method,factor,rays,range_m,bearing_rad");
    for line in lines {
        let line=line.map_err(|e|e.to_string())?;
        if line.trim().is_empty() {
            session+=1;
            state=filters();
            frame=0;
            continue;
        }
        let x=if line.trim()=="-" { Vec::new() } else { parse(&line)? };
        if x.len()%4!=0 || x.len()>40 { return Err("expected up to ten cx cy width height tuples".into()); }
        let boxes:Vec<_>=x.chunks_exact(4).map(|b|Bounds::from_center(b[0],b[1],b[2],b[3])).collect();
        for ((name,method,prior),filter) in methods.into_iter().zip(&mut state) {
            let hits=filter.decode(camera,&boxes,Policy::Cap,method,prior)
                .map_err(|e|format!("session {session}, frame {frame}, {name}: {e:?}"))?;
            let factor=filter.factor(prior);
            let n=hits.points().len();
            if n==0 { println!("{session},{frame},{name},{factor:.6},0,,"); }
            for q in hits.points() {
                println!("{session},{frame},{name},{factor:.6},{n},{:.6},{:.6}",q.range,q.bearing);
            }
        }
        frame+=1;
    }
    Ok(())
}
