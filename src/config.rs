//! Problem statement, matching the JSON input format of the specification (section 7).
//! Every section except `pieces`, `target_id` and `destination` may be omitted; the
//! defaults are the reference hardware of the specification.

use crate::cell::Cell;
use alloc::collections::BTreeSet;
use alloc::string::{String, ToString};
use alloc::vec::Vec;

#[derive(Debug, Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize), serde(default))]
pub struct Board {
    pub rows: i32,
    pub cols: i32,
    pub cell_size_mm: f64,
    pub thickness_mm: f64,
}
impl Default for Board {
    fn default() -> Self {
        Board { rows: 8, cols: 8, cell_size_mm: 40.0, thickness_mm: 3.0 }
    }
}

#[derive(Debug, Clone, PartialEq)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct PieceSpec {
    pub id: String,
    pub row: i32,
    pub col: i32,
}
impl PieceSpec {
    pub fn cell(&self) -> Cell {
        Cell::new(self.row, self.col)
    }
}

#[derive(Debug, Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize), serde(default))]
pub struct Gantry {
    pub start: Cell,
    pub free_speed_mm_s: f64,
    pub free_accel_mm_s2: f64,
    pub drag_speed_mm_s: f64,
    pub drag_accel_mm_s2: f64,
    pub stop_at_direction_changes: bool,
    pub allowed_directions: Vec<String>,
}
impl Default for Gantry {
    fn default() -> Self {
        Gantry {
            start: Cell::new(0, 0),
            free_speed_mm_s: 250.0,
            free_accel_mm_s2: 800.0,
            drag_speed_mm_s: 100.0,
            drag_accel_mm_s2: 250.0,
            stop_at_direction_changes: true,
            allowed_directions: ["up", "down", "left", "right"].iter().map(|s| s.to_string()).collect(),
        }
    }
}

#[derive(Debug, Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize), serde(default))]
pub struct Magnet {
    pub initial_state: String,
    pub activation_delay_s: f64,
    pub deactivation_delay_s: f64,
    pub settling_delay_s: f64,
    pub disturbance_radius_mm: f64,
}
impl Default for Magnet {
    fn default() -> Self {
        Magnet {
            initial_state: "off".into(),
            activation_delay_s: 0.12,
            deactivation_delay_s: 0.08,
            settling_delay_s: 0.10,
            disturbance_radius_mm: 30.0,
        }
    }
}

#[derive(Debug, Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize), serde(default))]
pub struct PiecePhysics {
    pub base_diameter_mm: f64,
    pub collision_clearance_mm: f64,
}
impl Default for PiecePhysics {
    fn default() -> Self {
        PiecePhysics { base_diameter_mm: 26.0, collision_clearance_mm: 2.0 }
    }
}

#[derive(Debug, Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize), serde(default))]
pub struct Constraints {
    pub max_pieces: usize,
    pub restore_all_other_pieces: bool,
    pub release_at_cell_centers_only: bool,
    pub allow_piece_lifting: bool,
}
impl Default for Constraints {
    fn default() -> Self {
        Constraints {
            max_pieces: 32,
            restore_all_other_pieces: true,
            release_at_cell_centers_only: true,
            allow_piece_lifting: false,
        }
    }
}

#[derive(Debug, Clone)]
#[cfg_attr(feature = "serde", derive(serde::Serialize, serde::Deserialize))]
pub struct Problem {
    #[cfg_attr(feature = "serde", serde(default))]
    pub board: Board,
    pub pieces: Vec<PieceSpec>,
    pub target_id: String,
    pub destination: Cell,
    #[cfg_attr(feature = "serde", serde(default))]
    pub gantry: Gantry,
    #[cfg_attr(feature = "serde", serde(default))]
    pub magnet: Magnet,
    #[cfg_attr(feature = "serde", serde(default))]
    pub piece_physics: PiecePhysics,
    #[cfg_attr(feature = "serde", serde(default))]
    pub constraints: Constraints,
}

/// Largest board the bitboard planner supports (`u128` occupancy).
pub const MAX_CELLS: i32 = 128;

impl Problem {
    /// Problem on the reference hardware with the given pieces.
    pub fn new(pieces: &[(&str, i32, i32)], target_id: &str, destination: Cell) -> Self {
        Problem {
            board: Board::default(),
            pieces: pieces.iter().map(|&(id, row, col)| PieceSpec { id: id.into(), row, col }).collect(),
            target_id: target_id.into(),
            destination,
            gantry: Gantry::default(),
            magnet: Magnet::default(),
            piece_physics: PiecePhysics::default(),
            constraints: Constraints::default(),
        }
    }

    #[cfg(feature = "std")]
    pub fn from_json(s: &str) -> Result<Self, String> {
        let p: Problem = serde_json::from_str(s).map_err(|e| format!("invalid problem JSON: {e}"))?;
        p.validate()?;
        Ok(p)
    }

    #[cfg(feature = "std")]
    pub fn load(path: &str) -> Result<Self, String> {
        let s = std::fs::read_to_string(path).map_err(|e| format!("cannot read {path}: {e}"))?;
        Self::from_json(&s)
    }

    pub fn contains(&self, c: Cell) -> bool {
        c.row >= 0 && c.col >= 0 && c.row < self.board.rows && c.col < self.board.cols
    }

    pub fn piece_index(&self, id: &str) -> Option<usize> {
        self.pieces.iter().position(|p| p.id == id)
    }

    pub fn target_index(&self) -> usize {
        self.piece_index(&self.target_id).expect("validated problem has its target")
    }

    /// Checks everything the simulator and planners rely on.
    pub fn validate(&self) -> Result<(), String> {
        let b = &self.board;
        if b.rows < 1 || b.cols < 1 {
            return Err("board must have at least one row and column".into());
        }
        let cells = i64::from(b.rows) * i64::from(b.cols);
        if cells > i64::from(MAX_CELLS) {
            return Err(format!("board has {cells} cells, at most {MAX_CELLS} supported"));
        }
        if !(b.cell_size_mm > 0.0) {
            return Err("cell_size_mm must be > 0".into());
        }
        let g = &self.gantry;
        for (name, v) in [
            ("free_speed_mm_s", g.free_speed_mm_s),
            ("free_accel_mm_s2", g.free_accel_mm_s2),
            ("drag_speed_mm_s", g.drag_speed_mm_s),
            ("drag_accel_mm_s2", g.drag_accel_mm_s2),
        ] {
            if !(v > 0.0) || !v.is_finite() {
                return Err(format!("gantry.{name} must be a positive number"));
            }
        }
        if !g.stop_at_direction_changes {
            return Err("only stop_at_direction_changes = true is modelled".into());
        }
        let dirs: BTreeSet<&str> = g.allowed_directions.iter().map(|s| s.as_str()).collect();
        let four: BTreeSet<&str> = ["up", "down", "left", "right"].into_iter().collect();
        if dirs != four {
            return Err("allowed_directions must be exactly up, down, left, right".into());
        }
        let m = &self.magnet;
        if m.initial_state != "off" {
            return Err("magnet.initial_state must be \"off\"".into());
        }
        for (name, v) in [
            ("activation_delay_s", m.activation_delay_s),
            ("deactivation_delay_s", m.deactivation_delay_s),
            ("settling_delay_s", m.settling_delay_s),
            ("disturbance_radius_mm", m.disturbance_radius_mm),
        ] {
            if !(v >= 0.0) || !v.is_finite() {
                return Err(format!("magnet.{name} must be >= 0"));
            }
        }
        let pp = &self.piece_physics;
        if !(pp.base_diameter_mm >= 0.0) || !(pp.collision_clearance_mm >= 0.0) {
            return Err("piece_physics values must be >= 0".into());
        }
        if self.constraints.allow_piece_lifting {
            return Err("allow_piece_lifting = true is not modelled".into());
        }
        let n = self.pieces.len();
        if n == 0 || n > self.constraints.max_pieces {
            return Err(format!("need 1..={} pieces, got {n}", self.constraints.max_pieces));
        }
        let mut ids = BTreeSet::new();
        let mut cells = BTreeSet::new();
        for p in &self.pieces {
            if p.id.is_empty() || !ids.insert(p.id.as_str()) {
                return Err(format!("piece id {:?} is empty or duplicated", p.id));
            }
            if !self.contains(p.cell()) {
                return Err(format!("piece {} at {} is off the board", p.id, p.cell()));
            }
            if !cells.insert(p.cell()) {
                return Err(format!("two pieces share square {}", p.cell()));
            }
        }
        if self.piece_index(&self.target_id).is_none() {
            return Err(format!("target_id {:?} is not a piece", self.target_id));
        }
        if !self.contains(self.destination) {
            return Err(format!("destination {} is off the board", self.destination));
        }
        if cells.contains(&self.destination) {
            return Err(format!("destination {} is not initially empty", self.destination));
        }
        if !self.contains(g.start) {
            return Err(format!("gantry start {} is off the board", g.start));
        }
        Ok(())
    }
}
