//! Simulation inputs for a per-vehicle braking study. No access to devices.
//! Keep the chassis and camera fixed for a rig, use independent observation
//! streams in calibration and closed-loop evaluation. Never expose the ground
//! truth speed, distance or physical coefficients in the training interface.
use super::{config, io, wheel_pwm, Motion, Plant, Rng, Write, H, W};

pub(super) fn rig(p: &mut Plant, key: u64) {
    let reference = Plant::new(&mut Rng(key), "clean");
    p.fx = reference.fx;
    p.gain = reference.gain;
    p.motor_tau = reference.motor_tau;
    p.brake_tau = reference.brake_tau;
    p.sensor = reference.sensor;
    p.turn_eff = reference.turn_eff;
}

pub(super) fn samples(mut out: impl Write, key: u64) -> io::Result<()> {
    let motor = config::get().motor;
    writeln!(out, "episode,frame,observed,command,pwm,measured_q")?;
    // Give different vehicles disjoint calibration streams, also when
    // consecutive rig IDs use exactly the same drive profile.
    let prefix = key
        .checked_mul(32)
        .and_then(|v| v.checked_add(0x74f2_1496_0000_0000))
        .ok_or_else(|| io::Error::other("rig ID out of range"))?;
    for k in 0..18 {
        let mut rng = Rng(prefix + k);
        let mut p = Plant::new(&mut rng, "clean");
        rig(&mut p, key);
        let request = [20, 25, 35][(k % 3) as usize];
        let threshold = [0.18, 0.205, 0.22][(k / 3 % 3) as usize];
        let mut action = Motion::Brake;
        let mut clock = 0.0;
        let mut since = None;
        for i in 0..400 {
            let delay = rng.range(0.009, 0.023);
            let dt = rng.range(0.032, 0.059).max(p.sensor + delay + 0.003);
            let (boxes, _) = p.observation(&mut rng, "noise");
            let [ball] = boxes.as_slice() else {
                return Err(io::Error::other("simulated ball lost in calibration"));
            };
            let b = ball.bbox;
            let area = f64::from(b.w * b.h) / f64::from(W * H);
            if area >= threshold && since.is_none() {
                since = Some(clock);
            }
            let drive = i >= 6 && since.is_none();
            let speed = if drive { request } else { 0 };
            let pwm = wheel_pwm(speed, motor.min_speed, motor.speed_scale);
            let observed = clock + p.sensor;
            let command = observed + delay;
            let q = if b.y + b.h * 0.5 >= (H - 4) as f32 || b.w - b.h > 20.0 {
                f64::NAN
            } else {
                1.0 / area.sqrt()
            };
            writeln!(out, "{k},{i},{observed:.9},{command:.9},{pwm},{q:.9}")?;
            if since.is_some_and(|t| clock - t >= 0.8) {
                break;
            }
            p.advance(action, p.sensor + delay);
            action = if drive {
                Motion::Drive(speed, speed)
            } else {
                Motion::Brake
            };
            p.advance(action, dt - p.sensor - delay);
            clock += dt;
        }
        if since.is_none() {
            return Err(io::Error::other("no stop in simulation"));
        }
    }
    out.flush()
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn rig_replaces_only_vehicle_and_camera_parameters() {
        let mut a = Plant::new(&mut Rng(55), "clutter");
        let mut b = Plant::new(&mut Rng(74), "noise");
        let pose = (a.x, a.z, a.drift);
        rig(&mut a, 4501);
        rig(&mut b, 4501);
        assert_eq!((a.x, a.z, a.drift), pose);
        assert_eq!(a.fx, b.fx);
        assert_eq!(a.gain, b.gain);
        assert_eq!(a.sensor, b.sensor);
        assert_eq!(a.brake_tau, b.brake_tau);
    }
}
