use super::Config;
use std::path::Path;

/// Hardware control must not quietly fall back to different servo angles or
/// drive polarities on file or syntax errors. Offline tools can still use
/// the individual serde defaults (including the upstream unit tests).
pub fn load_checked(path: &Path) -> Result<Config, String> {
    let text = std::fs::read_to_string(path).map_err(|e| format!("{}: {e}", path.display()))?;
    parse_checked(&text).map_err(|e| format!("{}: {e}", path.display()))
}

fn parse_checked(text: &str) -> Result<Config, String> {
    let table: toml::Table = toml::from_str(text).map_err(|e| e.to_string())?;
    if table
        .get("grab")
        .and_then(|g| g.get("grab_confirm_threshold"))
        .is_some()
    {
        return Err("legacy grab_confirm_threshold counts frames; migrate a copy to grab_confirm_ms (milliseconds) and verify [bucket]".into());
    }
    let cfg: Config = toml::from_str(text).map_err(|e| e.to_string())?;
    cfg.validate()?;
    // The board's 0.1.0 file differs substantially from Rust's defaults.
    // Require explicit geometry, steering and motor calibration when actuating.
    for (section, keys) in [
        ("chassis", &["turn_reverse"][..]),
        (
            "grab",
            &["grab_area", "grab_area_max", "grab_turn_direction"],
        ),
        (
            "arm",
            &[
                "id2_angle_open",
                "id2_angle_close",
                "angle_max",
                "pulse_min",
                "pulse_max",
                "servo0_ready",
                "servo1_ready",
                "servo0_grab",
                "servo1_grab",
                "servo0_lift",
                "servo1_lift",
            ],
        ),
        ("motor", &["speed_scale", "min_speed"]),
        ("bucket", &["chase_bucket", "bucket_color"]),
    ] {
        for key in keys {
            if table.get(section).and_then(|s| s.get(key)).is_none() {
                return Err(format!("missing calibration: [{section}] {key}"));
            }
        }
    }
    Ok(cfg)
}

impl Config {
    fn validate(&self) -> Result<(), String> {
        let (c, g, a, m, b) = (self.chassis, self.grab, self.arm, self.motor, self.bucket);
        let fraction = |v: f32| v > 0.0 && v <= 1.0;
        if !fraction(g.grab_area)
            || !fraction(g.grab_area_max)
            || g.grab_area >= g.grab_area_max
            || !(0.01..=1.0).contains(&g.area_filter_alpha)
            || !(0.0..=0.9).contains(&g.grab_hysteresis_frac)
            || !(1..=32).contains(&g.grab_turn_count)
            || g.lost_grace_frames < 0
        {
            return Err("invalid [grab] area window, filter, turn count or grace period".into());
        }
        if !(1.0..=65535.0).contains(&c.reference_frame_width)
            || c.center_margin <= 0
            || c.lane_break_px <= 0
            || !c.margin_proximity_gain.is_finite()
            || c.margin_proximity_gain < 0.0
            || !c.turn_pulse_gain_ms.is_finite()
            || c.turn_pulse_gain_ms <= 0.0
            || c.turn_pulse_min_ms == 0
            || c.turn_pulse_min_ms > c.turn_pulse_max_ms
            || !c.brake_travel_margin.is_finite()
            || c.brake_travel_margin <= 1.0
            || !(0.0..=1.0).contains(&c.proximity_damp_min)
            || !fraction(c.turn_inplace_area)
            || !fraction(c.chase_far_area)
            || !fraction(c.chase_mid_area)
            || c.chase_far_area >= c.chase_mid_area
        {
            return Err(
                "invalid [chassis] geometry, pulse limits, damping or braking thresholds".into(),
            );
        }
        if !(1..=100).contains(&m.speed_scale)
            || !(0..=100).contains(&m.min_speed)
            || m.ppr == 0
            || m.pwm_freq == 0
            || [
                c.chase_speed_far,
                c.chase_speed_mid,
                c.chase_speed_near,
                c.idle_speed,
                c.backward_speed,
                c.turn_pulse_speed,
                c.turn_pulse_speed_diff,
                g.grab_turn_speed,
                b.search_speed,
                b.approach_speed,
                b.brake_speed,
            ]
            .iter()
            .any(|v| !(0..=100).contains(v))
        {
            return Err("invalid motor parameters or speed outside 0..100".into());
        }
        if !a.angle_max.is_finite()
            || a.angle_max <= 0.0
            || a.pulse_min <= 0
            || a.pulse_min >= a.pulse_max
            || a.pulse_max > 9999
            || a.id2_angle_open == a.id2_angle_close
            || (a.grab_verify
                && a.grab_close_tolerance_deg >= (a.id2_angle_open - a.id2_angle_close).abs())
            || !(1..=9999).contains(&a.grab_move_time_ms)
            || [
                a.id2_angle_open,
                a.id2_angle_close,
                a.servo0_ready,
                a.servo1_ready,
                a.servo0_grab,
                a.servo1_grab,
                a.servo0_lift,
                a.servo1_lift,
                a.grab_close_tolerance_deg,
            ]
            .iter()
            .any(|v| !(0.0..=a.angle_max).contains(v))
        {
            return Err("invalid [arm] angles, pulse limits or movement duration".into());
        }
        if b.min_area_fullres <= 0
            || b.confirm_frames <= 0
            || b.lost_frames < 0
            || !fraction(b.area_brake)
            || !fraction(b.area_deposit)
            || b.area_brake > b.area_deposit
            || !b.k_turn.is_finite()
            || b.k_turn < 0.0
            || !(0..=100).contains(&b.max_bias)
            || b.center_dead_zone < 0
        {
            return Err("invalid [bucket] detection, braking or steering parameters".into());
        }
        if [
            c.turn_pulse_max_ms,
            c.correct_settle_ms,
            g.grab_confirm_ms,
            g.grab_backoff_ms,
            g.grab_turn_ms,
            g.grab_turn_gap_ms,
            g.grab_close_ms,
            g.grab_release_ms,
            g.grab_home_ms,
            a.grab_settle_pre_close_ms,
            a.grab_settle_close_ms,
            a.grab_settle_lift_ms,
            b.brake_ms,
            b.deposit_ms,
            b.home_ms,
            b.deposit_backoff_ms,
        ]
        .iter()
        .any(|&ms| ms > 60_000)
        {
            return Err("individual control interval exceeds 60 seconds; check time units".into());
        }
        Ok(())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    const EXAMPLE: &str = include_str!("../../akars.example.toml");

    #[test]
    fn example_is_complete_but_missing_calibration_is_an_error() {
        parse_checked(EXAMPLE).unwrap();
        assert!(parse_checked("").unwrap_err().contains("calibration"));
        assert!(parse_checked(&EXAMPLE.replace("servo0_ready", "servo0_raedy")).is_err());
        assert!(parse_checked("[grab]\ngrab_confirm_threshold = 5")
            .unwrap_err()
            .contains("milliseconds"));
    }

    #[test]
    fn reject_dangerous_limits_and_nonfinite_values() {
        for bad in [
            "[chassis]\nbrake_travel_margin = 1.0",
            "[chassis]\nturn_pulse_min_ms = 501\nturn_pulse_max_ms = 15",
            "[grab]\ngrab_area = nan",
            "[grab]\ngrab_area = 0.3\ngrab_area_max = 0.29",
            "[grab]\ngrab_turn_count = 2147483647",
            "[arm]\nservo1_grab = -40.0",
            "[arm]\npulse_min = 3000",
            "[motor]\nspeed_scale = 1000",
            "[bucket]\nk_turn = inf",
            "[bucket]\narea_deposit = 0.5\narea_brake = 0.9",
        ] {
            let cfg = toml::from_str::<Config>(bad).unwrap();
            assert!(cfg.validate().is_err(), "accepted {bad}");
        }
    }
}
