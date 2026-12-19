
#[cfg(test)]
#[test]
fn delayed_camera_keeps_real_travel_and_current_velocity() {
    let s = |at_us, n| Snapshot { at_us, raw: [n, n] };
    let config = EncoderConfig { scale: [0.00004; 2], extrapolate: false, update_speeds: true };
    let first = Reading { previous: s(0, 0), latest: s(10_000, 0), now_us: 12_000 };
    let last = Reading { previous: s(85_000, 75), latest: s(105_000, 95), now_us: 107_000 };
    let mut tracker = Tracker::new(config, first).unwrap();
    let mut parts = [0.; 2];
    tracker.at_exposure(last, &[last.previous], 0.050, 0.045, |early, d| {
        parts[usize::from(!early)] += d[0];
    }).unwrap();
    assert!((parts[0] - 0.00208).abs() < 1e-10);
    assert!((parts.iter().sum::<f64>() - 0.0038).abs() < 1e-10);
}
