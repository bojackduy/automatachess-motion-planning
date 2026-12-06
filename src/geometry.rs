//! Board geometry in millimetres and the continuous clearance tests.

use crate::cell::Cell;
use crate::config::Problem;

/// Tolerance for floating-point distance comparisons (mm).
pub const EPS: f64 = 1e-9;

#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Geometry {
    pub rows: i32,
    pub cols: i32,
    pub pitch_mm: f64,
    /// Minimum centre distance between a dragged piece and any other piece:
    /// base diameter (two radii) + collision clearance.
    pub body_separation_mm: f64,
    /// The active magnet must stay at least this far from every other piece centre.
    pub magnet_radius_mm: f64,
}

impl Geometry {
    pub fn new(p: &Problem) -> Self {
        Geometry {
            rows: p.board.rows,
            cols: p.board.cols,
            pitch_mm: p.board.cell_size_mm,
            body_separation_mm: p.piece_physics.base_diameter_mm + p.piece_physics.collision_clearance_mm,
            magnet_radius_mm: p.magnet.disturbance_radius_mm,
        }
    }
    /// Effective separation required along a drag (spec: max(28, 30) = 30 mm).
    pub fn required_separation_mm(&self) -> f64 {
        self.body_separation_mm.max(self.magnet_radius_mm)
    }
    /// Centre of a square: x along columns, y along rows.
    pub fn center(&self, c: Cell) -> (f64, f64) {
        (c.col as f64 * self.pitch_mm, c.row as f64 * self.pitch_mm)
    }
    pub fn contains(&self, c: Cell) -> bool {
        c.row >= 0 && c.col >= 0 && c.row < self.rows && c.col < self.cols
    }
    pub fn ncells(&self) -> usize {
        (self.rows * self.cols) as usize
    }
    pub fn index(&self, c: Cell) -> usize {
        (c.row * self.cols + c.col) as usize
    }
    pub fn cell(&self, i: usize) -> Cell {
        Cell::new(i as i32 / self.cols, i as i32 % self.cols)
    }
    pub fn distance_mm(&self, a: Cell, b: Cell) -> f64 {
        let (ax, ay) = self.center(a);
        let (bx, by) = self.center(b);
        let (dx, dy) = (ax - bx, ay - by);
        libm::sqrt(dx * dx + dy * dy)
    }
    /// Minimum distance from the centre of `p` to the straight segment between the centres of `a` and `b`.
    pub fn segment_distance_mm(&self, p: Cell, a: Cell, b: Cell) -> f64 {
        point_segment_distance(self.center(p), self.center(a), self.center(b))
    }
}

pub fn point_segment_distance(p: (f64, f64), a: (f64, f64), b: (f64, f64)) -> f64 {
    let (dx, dy) = (b.0 - a.0, b.1 - a.1);
    let len2 = dx * dx + dy * dy;
    let t = if len2 == 0.0 { 0.0 } else { (((p.0 - a.0) * dx + (p.1 - a.1) * dy) / len2).clamp(0.0, 1.0) };
    let (qx, qy) = (a.0 + t * dx, a.1 + t * dy);
    let (dx, dy) = (p.0 - qx, p.1 - qy);
    libm::sqrt(dx * dx + dy * dy)
}
