//! Offline camera/box comparison. No motion, communication or field layout.
//! The caller alone marks a measured stationary reference with '@'.
//! Each method has an independent history for each capture session.
use std::io::{self,BufRead};
use tennis_route::{
    vision::Mount,
    geom::Polar,
    sphere::{anchor::{Correction,Registration},Bounds,Policy,SphereCamera},
};
fn fields(s:&str)->Result<Vec<f64>,String>{
    s.split_whitespace().map(|w|w.parse::<f64>().ok().filter(|v|v.is_finite())
        .ok_or_else(||format!("invalid number {w}"))).collect()
}
fn main()->Result<(),String>{
    let mut lines=io::stdin().lock().lines();
    let h=fields(&lines.next().ok_or("missing lens")?.map_err(|e|e.to_string())?)?;
    if h.len()!=11 || h[4].fract()!=0. {return Err("expected 8 lens and 3 mount parameters".into());}
    let camera=SphereCamera{
        lens:tennis_route::vision::Camera{fx:h[0],cx:h[2],ball_diameter:h[7],bin_radius:0.11},
        fy:h[1],cy:h[3],rows:h[4] as u16,height:h[5],pitch:h[6],
    }.validate().map_err(|e|format!("{e:?}"))?;
    let mount=Mount{forward:h[8],left:h[9],yaw:h[10]}.validate().map_err(|e|format!("{e:?}"))?;
    let names=["raw","fit","refbox","joint"];
    let blank=||names.map(|_|Registration::default());
    let mut states=blank();
    let mut session=0;
    let mut frame=0;
    println!("session,frame,method,reference,dx,dy,width_factor,height_factor,count,index,optical_m,optical_rad,axle_m,axle_rad");
    for line in lines{
        let l=line.map_err(|e|e.to_string())?;
        let s=l.trim();
        if s.is_empty(){
            states=blank();
            frame=0;
            session+=1;
            continue;
        }
        let mut input=s.split_whitespace();
        let measured=if s.starts_with('@'){
            if input.next()!=Some("@"){return Err("expected @ range_m bearing_rad".into());}
            let z=fields(&input.by_ref().take(2).collect::<Vec<_>>().join(" "))?;
            if z.len()!=2 || z[0]<=0. {return Err("invalid reference".into());}
            Some(Polar{range:z[0],bearing:z[1]})
        }else{None};
        let body=input.collect::<Vec<_>>().join(" ");
        let data=if body=="-" {vec![]} else {fields(&body)?};
        if data.len()%4!=0 || body.is_empty() || data.len()>40 {
            return Err(format!("session {session} frame {frame}: expected cx cy w h tuples or '-'"));
        }
        let boxes:Vec<_>=data.chunks_exact(4).map(|b|Bounds::from_center(b[0],b[1],b[2],b[3])).collect();
        for (i,(name,r)) in names.into_iter().zip(&mut states).enumerate(){
            let err=|e|format!("session {session} frame {frame} {name}: {e:?}");
            if let Some(z)=measured.filter(|_|i>=2) {r.stationary(camera,mount,z,&boxes).map_err(err)?;}
            let hits=match name{
                "raw"=>camera.balls(&boxes,Policy::Cap),
                "fit"=>camera.balls(&boxes,Policy::Fused),
                "refbox"=>r.decode(camera,&boxes,Correction::Box),
                "joint"=>r.decode(camera,&boxes,Correction::Combined),
                _=>unreachable!()
            }.map_err(err)?;
            let [dx,dy,w,h]=r.shifts();
            let prefix=format!("{session},{frame},{name},{},{dx:.6},{dy:.6},{:.6},{:.6},{}",
                u8::from(measured.is_some()),w.exp(),h.exp(),hits.points().len());
            if hits.points().is_empty(){println!("{prefix},,,,,");}
            for (idx,&z) in hits.points().iter().enumerate(){
                let a=mount.from_optical(z).map_err(err)?;
                println!("{prefix},{idx},{:.6},{:.6},{:.6},{:.6}",z.range,z.bearing,a.range,a.bearing);
            }
        }
        frame+=1;
    }
    Ok(())
}
