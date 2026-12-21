use crate::config::Config;
use std::io;

macro_rules! knobs {
    ($($name:ident : $lo:literal ..= $hi:literal),* $(,)?) => {
        #[derive(serde::Deserialize, Debug, Copy, Clone)]
        pub(super) struct Tune {
            $(pub $name: i32,)*
        }
        impl Tune {
            fn limits(&self) -> io::Result<()> {
                $(if !($lo..=$hi).contains(&self.$name) {
                    return Err(io::Error::other(concat!("out of range: ",stringify!($name))));
                })*
                Ok(())
            }
        }
    }
}

// Units follow the motor API, image coordinates and serial command format.
// Serde ignores retired fields in profiles already on the card.
knobs! {
    model: 0..=7, score_milli: 0..=1000,
    far: 0..=100, mid: 0..=100, near: 0..=100,
    aim_px: -320..=320, center_px: 0..=640,
    grab_milli: 0..=1000, max_milli: 0..=1000,
    lead_ms: 0..=65535, turn_ms: 0..=65535, gap_ms: 0..=65535,
    down_ms: 0..=65535, close_ms: 0..=65535,
    lift_ms: 0..=65535, open_ms: 0..=65535, pad_ms: 0..=65535,
    bin_left_mm: -32768..=32767, bin_forward_mm: -32768..=32767,
    wheel_mm: 1..=65535, track_mm: 1..=65535, yaw_percent: 1..=65535,
    return_turn: 0..=100, search: 0..=100,
    carry: 0..=100, creep: 0..=100, bin_aim_px: -320..=320,
    bin_brake_milli: 0..=1000, deposit_milli: 0..=1000,
}
impl Tune {
    pub fn parse(text: &str) -> io::Result<Self> {
        let p: Self = toml::from_str(text).map_err(io::Error::other)?;
        p.limits()?;
        if !matches!(p.model, 0 | 2 | 4 | 7) {
            return Err(io::Error::other("unknown model"));
        }
        if p.grab_milli >= p.max_milli {
            return Err(io::Error::other("empty pickup window"));
        }
        Ok(p)
    }

    pub fn apply(self, mut cfg: Config) -> Config {
        cfg.grab.grab_area = self.grab_milli as f32 / 1000.;
        cfg.grab.grab_area_max = self.max_milli as f32 / 1000.;
        cfg.grab.grab_turn_ms = self.turn_ms as u64;
        cfg.grab.grab_turn_gap_ms = self.gap_ms as u64;
        cfg.bucket.area_brake = self.bin_brake_milli as f32 / 1000.;
        cfg.bucket.area_deposit = self.deposit_milli as f32 / 1000.;
        cfg
    }

    pub fn file(self) -> &'static str {
        match self.model {
            7 => "/root/p2_07_near_cal.cvimodel",
            4 => "/root/p2_04_near_cal.cvimodel",
            2 => "/root/p2_02_reference.cvimodel",
            _ => "/root/yolov8n_tennis_v4.cvimodel",
        }
    }
}
