//! Constructive heuristic: pick a target route that trades drag time against the number of
//! pieces in the way, park those blockers off the route, drag the target, then restore the
//! blockers. Fast and usually decent; used as the incumbent upper bound for A*.

use super::env::bit;
use super::{Env, Macro, MacroState, PlanOutcome, PlanStats, Planner};
use crate::util::OrdF;
use alloc::collections::BinaryHeap;
use alloc::vec::Vec;
use core::cmp::Reverse;
#[cfg(feature = "std")]
use std::time::Instant;

pub struct ClearPath {
    /// Penalty per blocking piece, as multiples of a rough "move one piece away and back" cost.
    pub blocker_weights: Vec<f64>,
}

impl Default for ClearPath {
    fn default() -> Self {
        ClearPath { blocker_weights: vec![0.0, 0.25, 0.5, 1.0, 2.0, 4.0] }
    }
}

impl ClearPath {
    /// Best plan over all weights, as macros and predicted time.
    pub fn solve_macros(&self, env: &Env) -> Option<(Vec<Macro>, f64)> {
        let mut best: Option<(Vec<Macro>, f64)> = None;
        for &w in &self.blocker_weights {
            for park_order in [false, true] {
                if let Some(st) = attempt(env, w, park_order) {
                    if best.as_ref().is_none_or(|b| st.cost < b.1 - 1e-12) {
                        best = Some((st.macros, st.cost));
                    }
                }
            }
        }
        best
    }
}

impl Planner for ClearPath {
    fn name(&self) -> &str {
        "clearpath"
    }
    fn plan(&mut self, env: &Env) -> PlanOutcome {
        #[cfg(feature = "std")]
        let t0 = Instant::now();
        let mut stats = PlanStats::default();
        let ops = self.solve_macros(env).and_then(|(m, _)| env.expand(&m).ok()).map(|(ops, cost)| {
            stats.predicted_s = Some(cost);
            ops
        });
        if ops.is_none() {
            stats.note = "heuristic found no plan (not a proof of infeasibility)".into();
        }
        #[cfg(feature = "std")]
        {
            stats.elapsed_ms = t0.elapsed().as_secs_f64() * 1e3;
        }
        PlanOutcome { ops, stats }
    }
}

/// Route for the target ignoring other pieces, penalising runs that hit them.
/// Returns the union of squares that must be empty along the route.
fn target_route(env: &Env, st: &MacroState, weight_s: f64) -> Option<u128> {
    let nc = env.ncells();
    let src = st.pos[env.target];
    let occ_o = st.occ() & !bit(src);
    let mut cost = vec![f64::INFINITY; nc];
    let mut parent: Vec<(u8, usize, usize)> = vec![(u8::MAX, 0, 0); nc];
    let mut heap = BinaryHeap::new();
    cost[src as usize] = 0.0;
    heap.push(Reverse((OrdF(0.0), src)));
    while let Some(Reverse((OrdF(c), u))) = heap.pop() {
        if c > cost[u as usize] {
            continue;
        }
        for d in 0..4 {
            let (mut cur, mut k, mut hit) = (u, 0usize, 0u128);
            while let Some((next, mask)) = env.step(cur, d) {
                hit |= mask & occ_o;
                cur = next;
                k += 1;
                let nc2 = c + env.run_time(k) + weight_s * hit.count_ones() as f64;
                if nc2 < cost[cur as usize] - 1e-12 {
                    cost[cur as usize] = nc2;
                    parent[cur as usize] = (u, d, k);
                    heap.push(Reverse((OrdF(nc2), cur)));
                }
            }
        }
    }
    if !cost[env.dest as usize].is_finite() {
        return None;
    }
    let mut region = 0u128;
    let mut x = env.dest;
    while x != src {
        let (u, d, k) = parent[x as usize];
        let mut cur = u;
        for _ in 0..k {
            let (next, mask) = env.step(cur, d).expect("route step on board");
            region |= mask;
            cur = next;
        }
        x = u;
    }
    Some(region)
}

fn attempt(env: &Env, weight: f64, nearest_first: bool) -> Option<MacroState> {
    let mut st = MacroState::new(env);
    let unit = 2.0 * (env.engage_overhead_s + env.run_time(1)) + env.free_time(0, 1.min(env.ncells() as u8 - 1));
    let region = target_route(env, &st, weight * unit)?;
    let homes: u128 = env.home.iter().fold(0, |m, &c| m | bit(c));

    // 1. park every piece standing in the route's swept region
    let mut blockers: Vec<usize> =
        (0..env.n).filter(|&p| p != env.target && region & bit(st.pos[p]) != 0).collect();
    let mut moved = Vec::new();
    while !blockers.is_empty() {
        let mut best: Option<(f64, usize, u8)> = None;
        for (i, &b) in blockers.iter().enumerate() {
            let Some(tree) = st.tree_for(env, b) else { continue };
            for c in 0..env.ncells() as u8 {
                if c == tree.src || !tree.reachable(c) || region & bit(c) != 0 || c == env.dest || homes & bit(c) != 0 {
                    continue;
                }
                let back = if env.restore_others { env.drag_lb(c, env.home[b]) } else { 0.0 };
                let score = st.macro_cost(env, &tree, c) + if nearest_first { 0.0 } else { back };
                if best.is_none_or(|(s, _, _)| score < s) {
                    best = Some((score, i, c));
                }
            }
        }
        let (_, i, c) = best?;
        let b = blockers.remove(i);
        let tree = st.tree_for(env, b)?;
        st.apply(env, b, c, &tree);
        moved.push(b);
    }

    // 2. target to destination
    let tree = st.tree_for(env, env.target)?;
    if !tree.reachable(env.dest) {
        return None;
    }
    st.apply(env, env.target, env.dest, &tree);

    // 3. restore parked pieces, latest first, retrying whichever can go home
    if env.restore_others {
        moved.reverse();
        while !moved.is_empty() {
            let i = moved.iter().position(|&b| {
                st.tree_for(env, b).is_some_and(|t| t.reachable(env.home[b]))
            })?;
            let b = moved.remove(i);
            let tree = st.tree_for(env, b)?;
            st.apply(env, b, env.home[b], &tree);
        }
    }
    Some(st)
}
