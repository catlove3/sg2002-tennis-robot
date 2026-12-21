//! A one-dimensional steady-speed calibration for the replay backend.
//!
//! The route generator plans with nominal levels 13..=65. The reference board
//! regulates motor speed, so a level must be converted through its measured
//! response. In particular, several high levels may all saturate.
use crate::Fault;

const LOW: u8 = 13;
const TOP: u8 = 65;
#[derive(Debug, Clone)]
pub struct SpeedMap {
    codes: [u8; 66],
}

impl SpeedMap {
    /// Pairs of (board code, steady metres/second divided by reference
    /// metres/second). The input must already be reduced to a monotonic fit.
    pub fn fit(knots: &[(u8, f64)]) -> Result<Self, Fault> {
        if knots.len() < 2
            || knots.len() > 53
            || knots.first().unwrap().0 != LOW
            || knots.last().unwrap().0 != TOP
        {
            return Err(Fault::Calibration);
        }
        let mut curve = [0.; 66];
        for w in knots.windows(2) {
            let (a, x) = w[0];
            let (b, y) = w[1];
            if a < LOW || b > TOP || a >= b || !(x > 0. && x <= y && y < 1.1) {
                return Err(Fault::Calibration);
            }
            for k in a..=b {
                curve[k as usize] = x + (y - x) * f64::from(k - a) / f64::from(b - a);
            }
        }
        let mut codes = [0; 66];
        let mut best = LOW;
        for planned in LOW..TOP {
            let aim = f64::from(planned) / f64::from(TOP);
            // Prefer the lowest code on ties, including flat regions.
            for code in LOW..=TOP {
                if (curve[code as usize] - aim).abs() < (curve[best as usize] - aim).abs() {
                    best = code;
                }
            }
            codes[planned as usize] = best;
        }
        // Leave headroom for small differential corrections at top speed.
        let first = (LOW..=TOP)
            .find(|&i| curve[i as usize] >= 0.99)
            .ok_or(Fault::Calibration)?;
        if first < best {
            return Err(Fault::Calibration);
        }
        codes[TOP as usize] = first;
        Ok(Self { codes })
    }
    /// A zero level stays zero; it is not a substitute for a brake command.
    pub fn code(&self, level: i8) -> Result<i8, Fault> {
        match level.unsigned_abs() {
            0 => Ok(0),
            n @ LOW..=TOP => Ok(self.codes[n as usize] as i8 * level.signum()),
            _ => Err(Fault::InvalidMotion),
        }
    }
    pub fn pair(&self, levels: [i8; 2]) -> Result<[i8; 2], Fault> {
        Ok([self.code(levels[0])?, self.code(levels[1])?])
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn interpolation_headroom_and_signs() {
        let a = SpeedMap::fit(&[(13, 0.2), (39, 0.6), (52, 1.), (65, 1.)]).unwrap();
        assert_eq!(a.code(26), Ok(26));
        assert_eq!(a.code(65), Ok(52));
        assert_eq!(a.pair([-65, 65]), Ok([-52, 52]));
        assert_eq!(a.pair([0, 0]), Ok([0, 0]));
        for w in 13..65 {
            assert!(a.code(w).unwrap() <= a.code(w + 1).unwrap());
        }
        for z in [-128, -66, -12, 1, 66, 127] {
            assert_eq!(a.code(z), Err(Fault::InvalidMotion));
        }
    }
    #[test]
    fn reject_ambiguous_or_incomplete_profiles() {
        for q in [
            vec![],
            vec![(13, 0.2)],
            vec![(13, 0.2), (13, 0.3), (65, 1.)],
            vec![(13, 0.2), (65, 0.93)],
            vec![(13, 0.2), (65, 1.3)],
            vec![(13, 0.2), (65, f64::NAN)],
            vec![(13, 0.3), (14, 0.25), (65, 1.)],
            vec![(13, 0.2), (66, 0.8), (65, 1.)],
            vec![(12, 0.2), (65, 1.)],
        ] {
            assert!(SpeedMap::fit(&q).is_err())
        }
    }
}
