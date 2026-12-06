//! Planner interface and bundled algorithms.
//!
//! A planner receives an [`Env`] (board snapshot and motion model) and returns [`Op`]s.
//! To add an algorithm, implement [`Planner`].

mod astar;
mod clear_path;
mod direct;
mod env;

pub use astar::AStar;
pub use clear_path::ClearPath;
pub use direct::Direct;
pub use env::{DragTree, Env, Macro, MacroState};

use crate::plan::Op;
use alloc::string::String;
use alloc::vec::Vec;

#[derive(Debug, Clone, Default)]
#[cfg_attr(feature = "serde", derive(serde::Serialize))]
pub struct PlanStats {
    /// Plan proved optimal, or (with no ops) proved that no plan exists.
    pub proved_optimal: bool,
    /// Proven lower bound on the optimum when the search stopped early.
    pub lower_bound_s: Option<f64>,
    /// The planner's own time estimate; the simulator's number is authoritative.
    pub predicted_s: Option<f64>,
    pub expansions: u64,
    pub generated: u64,
    /// Planning time in milliseconds when built with `std`; zero otherwise.
    pub elapsed_ms: f64,
    pub note: String,
}

#[derive(Debug, Clone, Default)]
pub struct PlanOutcome {
    /// `None` = the planner found no plan.
    pub ops: Option<Vec<Op>>,
    pub stats: PlanStats,
}

pub trait Planner {
    fn name(&self) -> &str;
    fn plan(&mut self, env: &Env) -> PlanOutcome;
}
