//! Estimate post-pivot decay from two encoder replies already on the bus.
//! A fresh instance is installed for each attempt. No hidden case data.
use crate::encoder::Reading;
use std::cell::Cell;

#[derive(Clone, Copy, Default)]
struct Estimate {
    mode: i32,
    pending: Option<Reading>,
    votes: i32,
    weight: f64,
    support: i32,
    class: i32, // 0 unknown, 1 fast decay, 2 slow decay
    since: Option<u64>,
    time_ms: i32,
    attempts: i32,
}
thread_local! { static FIT: Cell<Estimate> = Cell::new(Estimate::default()); }

pub fn reset(mode: i32) {
    FIT.set(Estimate { mode, ..Estimate::default() });
}

pub fn diagnostic() -> [i32; 3] {
    let s = FIT.get();
    [s.class, s.time_ms, s.attempts]
}

pub fn wait(seconds: f64) -> f64 {
    let s = FIT.get();
    if s.mode > 0 && s.class == 0 {
        seconds.max(if s.mode == 6 { 0.071 } else { 0.100 })
    } else {
        seconds
    }
}

fn read_pair(r: Reading) -> Option<[f64; 2]> {
    // Only accept comparable, timely samples. A rejected pair supplies no vote.
    let span = r.latest.at_us.checked_sub(r.previous.at_us)?;
    let lag = r.now_us.checked_sub(r.latest.at_us)?;
    if !(6_000..=20_000).contains(&span) || lag > 22_000 { return None; }
    // The serial adapter measures actual acquisition times. Compare speeds
    // in ticks per 10 ms even when the two replies span different intervals.
    Some(std::array::from_fn(|i| {
        let ticks = r.latest.raw[i].wrapping_sub(r.previous.raw[i]);
        f64::from(ticks) * 10_000. / span as f64
    }))
}

fn vote(pre: Reading, post: Reading) -> Option<i32> {
    let a = read_pair(pre)?;
    let b = read_pair(post)?;
    let gap = post.previous.at_us.checked_sub(pre.now_us)?;
    // Use the midpoint of the wholly post-brake speed interval.
    if !(38_000..=215_000).contains(&gap) { return None; }
    let span = post.latest.at_us - post.previous.at_us;
    let dt = (gap as f64 + 0.5 * span as f64) * 1e-6;
    // In a pivot, the two unnormalised counter increments have the same sign.
    if a[0] * a[1] <= 0. { return None; }
    let mut gain = [0.; 2];
    for i in 0..2 {
        if !(14.0..=125.).contains(&a[i].abs()) || b[i] * a[i] < 0. { return None; }
        gain[i] = b[i] / a[i];
    }
    if (gain[0] - gain[1]).abs() > 0.16 || gain[0].max(gain[1]) > 1.12 {
        return None;
    }
    let ratio = 0.5 * (gain[0] + gain[1]);
    if ratio < (-dt / 0.059).exp() {
        Some(-1)
    } else if ratio > (-dt / 0.074).exp() {
        Some(1)
    } else {
        None
    }
}

// Invoked only when the wheel controller orders both wheels to brake.
pub fn stop_pivot(row: Reading) {
    let mut s = FIT.get();
    if s.mode > 0 && (s.class == 0 ||
        (matches!(s.mode,11 | 12 | 13) && s.support<4 && s.attempts<10)) {
        s.pending = Some(row);
        s.attempts += 1;
        FIT.set(s);
    }
}

pub fn observe(row: Reading) {
    let mut s = FIT.get();
    if s.mode == 0 || (s.class != 0 && s.mode<9) { return; }
    let start = *s.since.get_or_insert(row.now_us);
    if let Some(pre) = s.pending.take() {
        if s.mode >= 9 {
            assimilate(&mut s,pre,row,start);
        } else if let Some(v) = vote(pre, row) {
            s.votes += v;
            let need = if s.mode == 7 { 2 } else { 1 };
            if s.votes.abs() >= need {
                s.class = if v < 0 { 1 } else { 2 };
                s.time_ms = (row.now_us.saturating_sub(start) / 1000) as i32;
            }
        }
    }
    FIT.set(s);
}

pub fn long(default: bool) -> bool {
    let s = FIT.get();
    if s.mode < 3 || s.mode == 9 || s.class == 0 { default } else { s.class == 2 }
}

pub fn response() -> Option<f64> {
    let s = FIT.get();
    if s.mode < 4 || s.mode == 8 || s.class == 0 { return None; }
    if s.mode>=9 {
        return if s.mode==12 { Some(0.0819+0.1333*s.weight) } else { None };
    }
    Some(if s.class == 2 { 0.2152 } else { 0.0819 })
}

pub fn braking(default: f64, refreshed: bool, large_turn: bool, low: f64, high: f64) -> f64 {
    let s = FIT.get();
    if s.mode < 2 || s.mode == 8 || s.class == 0 { return default; }
    if s.mode>=9 {
        if refreshed {
            let lead=if large_turn { low+(high-low)*s.weight } else { 0. };
            return 0.034+0.088*s.weight+lead;
        }
        return 0.0819+0.1333*s.weight;
    }
    let slow = s.class == 2;
    let target = if refreshed {
        let t = if slow { 0.122 } else { 0.034 };
        if large_turn { t + if slow { high } else { low } } else { t }
    } else if slow { 0.2152 } else { 0.0819 };
    if s.mode == 5 { 0.8 * target + 0.2 * default } else { target }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::encoder::Snapshot;
    fn sample(t: u64, diff: i32) -> Reading {
        Reading {
            now_us: t,
            previous: Snapshot { at_us: t - 16_000, raw: [0, 0] },
            latest: Snapshot { at_us: t - 6_000, raw: [diff, diff] },
        }
    }
    #[test]
    fn refuses_stale_and_reversed_reports() {
        let a = sample(100_000, 36);
        let b = sample(200_000, 4);
        assert_eq!(vote(a, b), Some(-1));
        assert_eq!(vote(a, sample(200_000, 17)), Some(1));
        assert_eq!(vote(a, sample(200_000, -3)), None);
        assert_eq!(vote(a, sample(200_000, 10)), None);
        assert_eq!(vote(a, sample(125_000, 4)), None);
        assert_eq!(vote(b, a), None);
        assert_eq!(vote(a, Reading {now_us: 224_000, ..b}), None);
        assert_eq!(vote(sample(100_000, 4), b), None);
    }
    #[test]
    fn serial_intervals_vote_by_speed_and_reject_stale_or_too_short_pairs() {
        let mut a = sample(100_000, 72);
        a.previous.at_us = a.latest.at_us - 20_000;
        let mut b = sample(200_000, 10);
        b.previous.at_us = b.latest.at_us - 6_000;
        assert_eq!(vote(a, b), Some(1));
        b.previous.at_us += 1;
        assert_eq!(vote(a, b), None);
        a.previous.at_us -= 1;
        assert_eq!(vote(a, sample(200_000, 17)), None);
    }
    #[test]
    fn choice_needs_own_brake_and_never_carries_over() {
        reset(4);
        let a = sample(100_000, 36);
        let b = sample(200_000, 17);
        observe(a);
        observe(b);
        assert_eq!(response(), None);
        reset(4);
        observe(sample(20_000, 0));
        stop_pivot(a);
        assert_eq!(response(), None);
        observe(b);
        assert_eq!(response(), Some(0.2152));
        assert_eq!(diagnostic(), [2, 180, 1]);
        assert!(long(false));
        reset(0);
        assert_eq!(diagnostic(), [0; 3]);
        assert_eq!(response(), None);
        assert!(!long(false));
        assert_eq!(wait(0.02), 0.02);
    }
    #[test]
    fn two_confirmations_must_agree() {
        reset(7);
        for i in 1..=4 {
            stop_pivot(sample(i * 200_000, 36));
            observe(sample(i * 200_000 + 100_000, if i == 2 { 4 } else { 17 }));
            assert_eq!(long(false), i == 4);
        }
        reset(0);
    }
}

// Additional estimator for diagnostic variants only. Neither the simulated
// inertia class nor the perturbation strength is visible to Rust.
fn fraction(pre: Reading, post: Reading) -> Option<f64> {
    let a = read_pair(pre)?;
    let b = read_pair(post)?;
    let gap = post.previous.at_us.checked_sub(pre.now_us)?;
    if !(38_000..=215_000).contains(&gap) || a[0] * a[1] <= 0. {
        return None;
    }
    let mut ratios=[0.0;2];
    for j in 0..2 {
        if !(14.0..=125.).contains(&a[j].abs()) || b[j]*a[j] < 0. {
            return None;
        }
        ratios[j]=b[j]/a[j];
    }
    if (ratios[0]-ratios[1]).abs()>0.16 || ratios[0].max(ratios[1])>1.12 {
        return None;
    }
    let ratio = (0.5*(ratios[0]+ratios[1])).clamp(0.0001,0.999);
    let span = post.latest.at_us - post.previous.at_us;
    let dt = (gap as f64 + 0.5 * span as f64) * 1e-6;
    let time = -dt / ratio.ln();
    Some(((time-0.030)/0.085).clamp(0.,1.))
}

fn assimilate(s:&mut Estimate, pre:Reading, post:Reading, start:u64) {
    if let Some(mut value) = fraction(pre,post) {
        if s.mode==13 {
            // Suppress very small excursions close to each nominal endpoint.
            value = ((value-0.11)/0.78).clamp(0.,1.);
        }
        if s.support==0 {
            s.weight=value;
            s.time_ms=(post.now_us.saturating_sub(start)/1000).max(1) as i32;
        } else {
            s.weight+=(value-s.weight)/((s.support+1) as f64);
        }
        s.support+=1;
        s.class=if s.weight>0.5 { 2 } else { 1 };
    }
}

pub fn milli() -> i32 {
    let s=FIT.get();
    if s.support==0 { -1 } else { (s.weight*1000.).round() as i32 }
}

#[cfg(test)]
mod fraction_tests {
    use super::*;
    use crate::encoder::Snapshot;
    fn reading(t:u64, p:[i32;2])->Reading {
        Reading {
            now_us:t,
            previous:Snapshot{at_us:t-16_000,raw:[0,0]},
            latest:Snapshot{at_us:t-6_000,raw:p},
        }
    }
    #[test]
    fn interior_estimate_and_declined_pairs() {
        let pre=reading(100_000,[60,60]);
        let mid=reading(200_000,[16,16]);
        let f=fraction(pre,mid).unwrap();
        assert!((0.40..0.50).contains(&f));
        assert_eq!(fraction(pre,reading(200_000,[2,2])),Some(0.));
        assert_eq!(fraction(pre,reading(200_000,[40,40])),Some(1.));
        for v in [[-1,-1],[0,14],[30,72],[100,100]] {
            assert_eq!(fraction(pre,reading(200_000,v)),None);
        }
        assert_eq!(fraction(mid,pre),None);
        assert_eq!(fraction(reading(100_000,[12,12]),mid),None);
        assert_eq!(fraction(reading(100_000,[60,-60]),mid),None);
    }
    #[test]
    fn refinement_is_bounded_and_cleared() {
        reset(11);
        observe(reading(20_000,[0,0]));
        for j in 1..=6 {
            stop_pivot(reading(200_000*j,[60,60]));
            let v=if j==1 { 2 } else { 40 };
            observe(reading(200_000*j+100_000,[v,v]));
            assert!((0..=1000).contains(&milli()));
        }
        assert_eq!(milli(),750);
        assert_eq!(diagnostic()[2],4);
        assert_eq!(response(),None);
        let b=braking(0.075,true,false,0.,0.);
        assert!((b-0.100).abs()<1e-10);
        reset(12);
        assert_eq!(milli(),-1);
        assert_eq!(diagnostic(),[0;3]);
        assert_eq!(response(),None);
        assert_eq!(braking(0.078,true,true,0.01,0.02),0.078);
    }
}
