//! E04. Leave part of a turn for the existing differential-drive segment.
//! The nominal ball and bin coordinates are never changed, even temporarily.
use crate::geom::{Point,Pose};

thread_local! { static ARC:std::cell::Cell<i32> = const {std::cell::Cell::new(0)}; }

pub fn configure(v:i32) {
    assert!((0..=12).contains(&v));
    ARC.set(v);
}

// The rolling solver needs room to remove the residual angle before the
// next view. Save the original direction if the available run is too short.
fn angle_left(a:f64,run:f64,loaded:bool) -> f64 {
    let mode=ARC.get();
    if mode==0 || !a.is_finite() || !run.is_finite() || run<=0.105 || a.abs()<=0.48 {
        return 0.;
    }
    if (mode==5 || mode==7) && loaded || (mode==6 || mode==8) && !loaded {
        return 0.;
    }
    if mode==9 && a.abs()<2.4 || mode==10 && a.abs()>=2.4 {
        return 0.;
    }
    let limit:f64=match mode {
        1=>0.035, 2|5|6=>0.070, 3|7|8|9|10=>0.125, 4=>0.190, 11|12=>0.090,
        _=>return 0.,
    };
    let scale=if mode==12 {1.2} else {0.78};
    let delta=limit.min((run-0.105)*scale).min(0.16*a.abs());
    // The deliberately opposite sign in mode 11 is a negative control.
    if mode==11 && a.abs()+delta>=3.12 {return 0.;}
    a.signum()*delta*if mode==11 {-1.}else{1.}
}

pub fn turn_mark(p:Pose,mark:Point,stand:f64,loaded:bool) -> Point {
    let q=p.predict(mark);
    let delta=angle_left(q.bearing,q.range-stand,loaded);
    if delta==0. {mark} else {p.p+(mark-p.p).rotated(-delta)}
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn mode_zero_and_short_approach_leave_no_residual() {
        configure(0);
        assert_eq!(angle_left(2.,0.7,true),0.);
        configure(4);
        for (a,s) in [(0.4,0.4),(1.,0.09),(1.,-0.2),(1.,f64::NAN)] {
            assert_eq!(angle_left(a,s,false),0.);
        }
        assert!(angle_left(2.6,0.5,false)>0.18);
        assert_eq!(angle_left(2.7,0.35,false),-angle_left(-2.7,0.35,false));
        configure(0);
    }
    #[test]
    fn selective_load_and_reverse_control() {
        configure(7);
        assert_eq!(angle_left(2.5,0.45,true),0.);
        assert!(angle_left(2.5,0.45,false)>0.);
        configure(8);
        assert_eq!(angle_left(2.5,0.45,false),0.);
        assert!(angle_left(2.5,0.45,true)>0.);
        configure(11);
        assert!(angle_left(1.3,0.45,true)<0.);
        assert_eq!(angle_left(3.1,0.45,false),0.);
        configure(0);
    }
}
