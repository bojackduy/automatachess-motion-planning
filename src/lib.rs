//! Hardware-independent motion planning for an under-board magnetic XY gantry.
//!
//! Use [`plan()`] to turn a board snapshot into a sequence of [`Op`]s.
//! The default build needs an allocator, but no operating system or clock.

#![no_std]
#![allow(clippy::neg_cmp_op_on_partial_ord, clippy::needless_range_loop)]

#[macro_use]
extern crate alloc;
#[cfg(feature = "std")]
extern crate std;

pub mod cell;
pub mod config;
pub mod geometry;
pub mod motion;
mod plan;
pub mod planner;
mod util;

use alloc::string::String;

pub use cell::Cell;
pub use config::Problem;
pub use motion::{MotionModel, MoveKind, Trapezoidal};
pub use plan::Op;
pub use planner::{Env, PlanOutcome, Planner};

/// Validate the board snapshot and plan with the configured motion limits.
/// Inspect [`PlanOutcome::ops`] before dispatching any commands.
pub fn plan(problem: &Problem, planner: &mut dyn Planner) -> Result<PlanOutcome, String> {
    let motion = Trapezoidal::from_problem(problem);
    let env = Env::new(problem, &motion)?;
    Ok(planner.plan(&env))
}
