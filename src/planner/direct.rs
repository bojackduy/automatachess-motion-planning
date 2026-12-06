//! Baseline: one engagement, target dragged straight to its destination along the fastest
//! free path. Fails whenever the target is blocked.

use super::{Env, Macro, MacroState, PlanOutcome, PlanStats, Planner};
#[cfg(feature = "std")]
use std::time::Instant;

pub struct Direct;

impl Planner for Direct {
    fn name(&self) -> &str {
        "direct"
    }
    fn plan(&mut self, env: &Env) -> PlanOutcome {
        #[cfg(feature = "std")]
        let t0 = Instant::now();
        let st = MacroState::new(env);
        let mut stats = PlanStats { expansions: 1, ..Default::default() };
        let ops = st
            .tree_for(env, env.target)
            .filter(|t| t.reachable(env.dest))
            .and_then(|_| env.expand(&[Macro { piece: env.target as u8, to: env.dest }]).ok())
            .map(|(ops, cost)| {
                stats.predicted_s = Some(cost);
                ops
            });
        if ops.is_none() {
            stats.note = "target cannot reach the destination without moving other pieces".into();
        }
        #[cfg(feature = "std")]
        {
            stats.elapsed_ms = t0.elapsed().as_secs_f64() * 1e3;
        }
        PlanOutcome { ops, stats }
    }
}
