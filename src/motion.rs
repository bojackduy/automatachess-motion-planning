//! Motion-time model. Kept behind a trait so measured data from the real gantry can replace
//! the trapezoidal assumption without touching the simulator or the planners.

use crate::config::Problem;

#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum MoveKind {
    /// Magnet off, gantry moves alone.
    Free,
    /// Magnet on, a piece is dragged along.
    Drag,
}

/// Time of one straight segment that starts and ends at rest.
///
/// Contract relied on by the exact planner (true for the trapezoidal model):
/// `segment_time(k, 0) == 0`, non-decreasing in distance, and subadditive
/// (`t(a + b) <= t(a) + t(b)`), i.e. one long run is never slower than two short ones.
pub trait MotionModel {
    fn segment_time(&self, kind: MoveKind, distance_mm: f64) -> f64;
    fn name(&self) -> &str {
        "custom"
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Limits {
    pub v_max_mm_s: f64,
    pub a_max_mm_s2: f64,
}

/// Rest-to-rest trapezoidal (or triangular) velocity profile, section 4 of the spec.
pub fn trapezoid_time(d: f64, v: f64, a: f64) -> f64 {
    if d <= 0.0 {
        0.0
    } else if d <= v * v / a {
        2.0 * libm::sqrt(d / a)
    } else {
        d / v + v / a
    }
}

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Trapezoidal {
    pub free: Limits,
    pub drag: Limits,
}

impl Trapezoidal {
    pub fn from_problem(p: &Problem) -> Self {
        Trapezoidal {
            free: Limits { v_max_mm_s: p.gantry.free_speed_mm_s, a_max_mm_s2: p.gantry.free_accel_mm_s2 },
            drag: Limits { v_max_mm_s: p.gantry.drag_speed_mm_s, a_max_mm_s2: p.gantry.drag_accel_mm_s2 },
        }
    }
}

impl MotionModel for Trapezoidal {
    fn segment_time(&self, kind: MoveKind, d: f64) -> f64 {
        let l = match kind {
            MoveKind::Free => self.free,
            MoveKind::Drag => self.drag,
        };
        trapezoid_time(d, l.v_max_mm_s, l.a_max_mm_s2)
    }
    fn name(&self) -> &str {
        "trapezoidal"
    }
}
