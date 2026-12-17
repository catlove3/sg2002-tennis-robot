//! Diagnostic-only by default. A size correction requires an explicit
//! detector-area / circle-square-area scale from the same camera and pose.
use crate::ball_circle::{measure, Circle};
use crate::camera::CameraFrame;
use crate::detector::Detection;

#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub enum CircleMode {
    #[default]
    Off,
    Profile,
    Scale(f32),
}

impl std::str::FromStr for CircleMode {
    type Err = &'static str;
    fn from_str(value: &str) -> Result<Self, Self::Err> {
        match value {
            "off" => Ok(Self::Off),
            "profile" => Ok(Self::Profile),
            _ => value
                .strip_prefix("scale=")
                .and_then(|s| s.parse::<f32>().ok())
                .filter(|v| (0.8..=1.25).contains(v))
                .map(Self::Scale)
                .ok_or("expected --circle off, profile or scale=AREA_RATIO (0.8..1.25)"),
        }
    }
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct Record {
    pub index: usize,
    pub before: Detection,
    pub circle: Circle,
    pub applied: bool,
}

impl CircleMode {
    pub(crate) fn valid(self, trace: bool, classes: i32) -> bool {
        match self {
            Self::Off => true,
            Self::Profile => trace && classes == 1,
            Self::Scale(s) => classes == 1 && (0.8..=1.25).contains(&s),
        }
    }

    pub(super) fn apply(
        self,
        frame: &CameraFrame,
        detections: &mut [Detection],
        records: &mut Vec<Record>,
    ) {
        if self == Self::Off {
            return;
        }
        // The camera path returns detections in descending confidence order.
        // Bound the extra work on pathological frames. No added detections,
        // no change to the confidence, centre or ordering.
        for (index, d) in detections.iter_mut().take(8).enumerate() {
            let Some(circle) = measure(frame, d) else {
                continue;
            };
            let before = *d;
            let candidate = match self {
                Self::Scale(scale) => circle.calibrated(frame, before, scale),
                _ => None,
            };
            if let Some(corrected) = candidate {
                *d = corrected;
            }
            records.push(Record {
                index,
                before,
                circle,
                applied: candidate.is_some(),
            });
        }
    }
}
