//! Planning environment: problem data indexed for speed, plus the building blocks every
//! planner needs (drag reachability, travel cost, lower bounds, macro → op expansion).
//!
//! # Macro decomposition
//! Any plan is a sequence of *engagements*: travel to a piece, magnet on, drag it along
//! straight runs, settle, magnet off. With every other piece fixed during an engagement:
//! * the fastest free travel between two squares is an L (two runs; the model is subadditive,
//!   so splitting a run never helps and a single turn is unavoidable when both axes change);
//! * the fastest drag between two squares is a shortest path whose edges are whole straight
//!   runs (Dijkstra in [`Env::drag_tree`]), legality tested with the same continuous
//!   clearance rule as the simulator, precomputed per unit step as a bitmask.
//!
//! Hence a plan is fully described by the list of `(piece, release square)` macros, and
//! searching over macros loses no optimality relative to the specification's model.

use crate::cell::Cell;
use crate::config::Problem;
use crate::geometry::{Geometry, EPS};
use crate::motion::{MotionModel, MoveKind};
use crate::plan::Op;
use crate::util::OrdF;
use alloc::collections::BinaryHeap;
use alloc::string::String;
use alloc::vec::Vec;
use core::cmp::Reverse;

pub const DIRS: [(i32, i32); 4] = [(1, 0), (-1, 0), (0, 1), (0, -1)];
pub const NO_CELL: u8 = u8::MAX;

/// One engagement: move `piece` (index) to square index `to` and release it there.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash)]
pub struct Macro {
    pub piece: u8,
    pub to: u8,
}

/// Single-source fastest drag times for one piece with all other pieces fixed.
#[derive(Debug, Clone)]
pub struct DragTree {
    pub src: u8,
    pub cost: Vec<f64>,
    /// Previous turning point on the fastest path (`NO_CELL` if unreachable or the source).
    pub parent: Vec<u8>,
}

impl DragTree {
    pub fn reachable(&self, c: u8) -> bool {
        self.cost[c as usize].is_finite()
    }
    /// Turning points from the source to `c`, both included.
    pub fn path(&self, c: u8) -> Vec<u8> {
        let mut v = vec![c];
        let mut x = c;
        while x != self.src {
            x = self.parent[x as usize];
            v.push(x);
        }
        v.reverse();
        v
    }
}

#[derive(Clone, Copy)]
struct Step {
    next: u8,
    /// Squares whose piece would be hit (collision or magnet radius) by this unit step.
    mask: u128,
}

pub struct Env<'a> {
    pub problem: &'a Problem,
    pub motion: &'a dyn MotionModel,
    pub geo: Geometry,
    pub n: usize,
    pub ids: Vec<String>,
    /// Initial square index of every piece.
    pub home: Vec<u8>,
    pub target: usize,
    pub dest: u8,
    pub start: u8,
    pub restore_others: bool,
    /// activation + settling + deactivation delay: fixed cost of one engagement.
    pub engage_overhead_s: f64,
    ncells: usize,
    steps: Vec<[Option<Step>; 4]>,
    engage_mask: Vec<u128>,
    drag_runs: Vec<f64>,
    free_runs: Vec<f64>,
    free_not_slower: bool,
    /// Lower bound on the travel preceding any engagement but the first (gantry must leave the square of the piece it just released).
    min_hop_s: f64,
}

#[inline]
pub fn bit(c: u8) -> u128 {
    1u128 << c
}

impl<'a> Env<'a> {
    pub fn new(problem: &'a Problem, motion: &'a dyn MotionModel) -> Result<Self, String> {
        problem.validate()?;
        let geo = Geometry::new(problem);
        let nc = geo.ncells();
        let idx = |c: Cell| geo.index(c) as u8;
        let req = geo.required_separation_mm();

        let mut steps = vec![[None; 4]; nc];
        let mut engage_mask = vec![0u128; nc];
        for u in 0..nc {
            let cu = geo.cell(u);
            for (d, &(dr, dc)) in DIRS.iter().enumerate() {
                let cv = Cell::new(cu.row + dr, cu.col + dc);
                if !geo.contains(cv) {
                    continue;
                }
                let mut mask = 0u128;
                for w in 0..nc {
                    if geo.segment_distance_mm(geo.cell(w), cu, cv) < req - EPS {
                        mask |= 1u128 << w;
                    }
                }
                steps[u][d] = Some(Step { next: idx(cv), mask });
            }
            for w in 0..nc {
                if w != u && geo.distance_mm(geo.cell(w), cu) < geo.magnet_radius_mm - EPS {
                    engage_mask[u] |= 1u128 << w;
                }
            }
        }

        let max_run = (geo.rows.max(geo.cols) - 1).max(1) as usize;
        let times = |kind| {
            (0..=max_run)
                .map(|k| motion.segment_time(kind, k as f64 * geo.pitch_mm))
                .collect::<Vec<_>>()
        };
        let drag_runs = times(MoveKind::Drag);
        let free_runs = times(MoveKind::Free);
        // Lower bounds on gantry motion are admissible only if free motion is never slower than drag.
        let free_not_slower = (1..=max_run).all(|k| free_runs[k] <= drag_runs[k] + 1e-12);
        let min_hop_s = if free_not_slower { free_runs[1] } else { 0.0 };

        let target = problem.target_index();
        let m = &problem.magnet;
        Ok(Env {
            problem,
            motion,
            geo,
            n: problem.pieces.len(),
            ids: problem.pieces.iter().map(|p| p.id.clone()).collect(),
            home: problem.pieces.iter().map(|p| idx(p.cell())).collect(),
            target,
            dest: idx(problem.destination),
            start: idx(problem.gantry.start),
            restore_others: problem.constraints.restore_all_other_pieces,
            engage_overhead_s: m.activation_delay_s + m.settling_delay_s + m.deactivation_delay_s,
            ncells: nc,
            steps,
            engage_mask,
            drag_runs,
            free_runs,
            free_not_slower,
            min_hop_s,
        })
    }

    pub fn ncells(&self) -> usize {
        self.ncells
    }
    pub fn cell(&self, i: u8) -> Cell {
        self.geo.cell(i as usize)
    }
    pub fn occupancy(pos: &[u8]) -> u128 {
        pos.iter().fold(0, |m, &c| m | bit(c))
    }
    /// Fastest free travel between two squares (an L, or a single run when aligned).
    pub fn free_time(&self, a: u8, b: u8) -> f64 {
        self.unobstructed_time(a, b, &self.free_runs)
    }
    /// Drag time of a straight run of `k` squares.
    pub fn run_time(&self, k: usize) -> f64 {
        self.drag_runs[k]
    }
    /// Lower bound on any drag of one piece from `a` to `b` (obstacles ignored).
    pub fn drag_lb(&self, a: u8, b: u8) -> f64 {
        self.unobstructed_time(a, b, &self.drag_runs)
    }
    fn unobstructed_time(&self, a: u8, b: u8, runs: &[f64]) -> f64 {
        let (a, b) = (self.cell(a), self.cell(b));
        runs[a.row.abs_diff(b.row) as usize] + runs[a.col.abs_diff(b.col) as usize]
    }
    /// Squares within the magnet radius of `c` (a piece there forbids engaging at `c`).
    pub fn engage_blockers(&self, c: u8) -> u128 {
        self.engage_mask[c as usize]
    }
    /// Squares hit by the unit step from `c` in direction `d`; `None` if it leaves the board.
    pub fn step(&self, c: u8, d: usize) -> Option<(u8, u128)> {
        self.steps[c as usize][d].map(|s| (s.next, s.mask))
    }

    /// Goal square of piece `p`, or `None` if it may end anywhere.
    pub fn goal_of(&self, p: usize) -> Option<u8> {
        if p == self.target {
            Some(self.dest)
        } else if self.restore_others {
            Some(self.home[p])
        } else {
            None
        }
    }

    pub fn is_goal(&self, pos: &[u8]) -> bool {
        (0..self.n).all(|p| self.goal_of(p).is_none_or(|g| pos[p] == g))
    }

    /// Admissible lower bound on the remaining time from `(pos, gantry)`:
    /// * every misplaced piece needs at least one engagement plus an unobstructed drag to its
    ///   goal (an engagement moves one piece, so these add up);
    /// * the gantry must first reach some misplaced piece (`reach`);
    /// * each further misplaced piece needs its own engagement, preceded by at least a
    ///   one-square hop because the gantry sits under the piece it just released.
    pub fn heuristic(&self, pos: &[u8], gantry: u8) -> f64 {
        let (sum, reach, m) = self.heuristic_parts(pos, gantry);
        if m == 0 {
            0.0
        } else {
            sum + reach + (m - 1) as f64 * self.min_hop_s
        }
    }

    /// (sum of per-piece engagement + drag bounds, reach to the nearest misplaced piece, count).
    fn heuristic_parts(&self, pos: &[u8], gantry: u8) -> (f64, f64, usize) {
        let mut sum = 0.0;
        let mut reach = f64::INFINITY;
        let mut m = 0;
        for p in 0..self.n {
            if let Some(g) = self.goal_of(p) {
                let c = pos[p];
                if c != g {
                    m += 1;
                    sum += self.engage_overhead_s + self.drag_lb(c, g);
                    reach = reach.min(if self.free_not_slower { self.free_time(gantry, c) } else { 0.0 });
                }
            }
        }
        (sum, if m == 0 { 0.0 } else { reach }, m)
    }

    /// Extra admissible bound, too costly to evaluate on every generated node.
    ///
    /// Pieces that sit untouched on their home square stay put until engaged. If they wall a
    /// misplaced piece off from its goal (or stop it from being engaged), at least one of them
    /// must be engaged and, when pieces are restored, engaged again to go home. Those pieces
    /// contribute nothing to [`Env::heuristic`], so this adds without double counting.
    ///
    /// The returned value is what may be added to [`Env::heuristic`]. The wall-breaking
    /// engagements may happen before the gantry first reaches a misplaced piece (inside the
    /// `reach` term) or after it, so the smallest total over those cases is used.
    pub fn barrier_bound(&self, pos: &[u8], gantry: u8) -> f64 {
        let one_move = self.engage_overhead_s + self.run_time(1);
        let (_, reach, m) = self.heuristic_parts(pos, gantry);
        if m == 0 {
            return 0.0;
        }
        let hop = self.min_hop_s;
        let extra = |k: usize| -> f64 {
            // cheapest placement of k wall-breaking engagements relative to the reach period
            (0..=k)
                .map(|inside| {
                    let r_in = if inside == 0 { 0.0 } else { inside as f64 * one_move + (inside - 1) as f64 * hop };
                    let out = (k - inside) as f64 * (one_move + hop);
                    reach.max(r_in) + out
                })
                .fold(f64::INFINITY, f64::min)
                - reach
        };
        let (walls, moves) = if self.restore_others {
            let w = (0..self.n)
                .filter(|&p| p != self.target && pos[p] == self.home[p])
                .fold(0u128, |m, p| m | bit(pos[p]));
            (w, 2)
        } else {
            let w = (0..self.n).filter(|&p| p != self.target).fold(0u128, |m, p| m | bit(pos[p]));
            (w, 1)
        };
        for p in 0..self.n {
            let Some(g) = self.goal_of(p) else { continue };
            let s = pos[p];
            if s == g {
                continue;
            }
            let others = walls & !bit(s);
            if self.engage_mask[s as usize] & others != 0 || !self.drag_tree(s, others).reachable(g) {
                return extra(moves);
            }
        }
        0.0
    }

    /// Dijkstra over squares; an edge is one straight run, legal while every unit step's
    /// mask misses `occ_others` (occupancy without the moving piece).
    pub fn drag_tree(&self, src: u8, occ_others: u128) -> DragTree {
        let mut cost = vec![f64::INFINITY; self.ncells];
        let mut parent = vec![NO_CELL; self.ncells];
        let mut heap = BinaryHeap::new();
        cost[src as usize] = 0.0;
        heap.push(Reverse((OrdF(0.0), src)));
        while let Some(Reverse((OrdF(c), u))) = heap.pop() {
            if c > cost[u as usize] {
                continue;
            }
            for d in 0..4 {
                let mut cur = u;
                let mut k = 0;
                while let Some(s) = self.steps[cur as usize][d] {
                    if s.mask & occ_others != 0 {
                        break;
                    }
                    cur = s.next;
                    k += 1;
                    let nc = c + self.run_time(k);
                    if nc < cost[cur as usize] - 1e-12 {
                        cost[cur as usize] = nc;
                        parent[cur as usize] = u;
                        heap.push(Reverse((OrdF(nc), cur)));
                    }
                }
            }
        }
        DragTree { src, cost, parent }
    }

    /// Free travel as ops: along the row first (column changes), then along the column.
    pub fn travel_ops(&self, a: u8, b: u8, out: &mut Vec<Op>) {
        let (ca, cb) = (self.cell(a), self.cell(b));
        let corner = Cell::new(ca.row, cb.col);
        if ca.col != cb.col {
            out.push(Op::Travel { from: ca, to: corner });
        }
        if ca.row != cb.row {
            out.push(Op::Travel { from: corner, to: cb });
        }
    }

    /// Replays macros from the initial state and expands them into ops.
    /// Returns the ops and the predicted time.
    pub fn expand(&self, macros: &[Macro]) -> Result<(Vec<Op>, f64), String> {
        let mut st = MacroState::new(self);
        let mut ops = Vec::new();
        for m in macros {
            let p = m.piece as usize;
            let tree = st
                .tree_for(self, p)
                .ok_or_else(|| format!("cannot engage {} at {}", self.ids[p], self.cell(st.pos[p])))?;
            if !tree.reachable(m.to) || m.to == tree.src {
                return Err(format!("{} cannot be dragged to {}", self.ids[p], self.cell(m.to)));
            }
            self.travel_ops(st.gantry, tree.src, &mut ops);
            let id = self.ids[p].clone();
            ops.push(Op::MagnetOn { piece_id: id.clone() });
            for w in tree.path(m.to).windows(2) {
                ops.push(Op::Drag { piece_id: id.clone(), from: self.cell(w[0]), to: self.cell(w[1]) });
            }
            ops.push(Op::Settle {});
            ops.push(Op::MagnetOff {});
            st.apply(self, p, m.to, &tree);
        }
        Ok((ops, st.cost))
    }
}

/// Mutable macro-level world used by constructive planners.
#[derive(Debug, Clone)]
pub struct MacroState {
    pub pos: Vec<u8>,
    pub gantry: u8,
    pub macros: Vec<Macro>,
    pub cost: f64,
}

impl MacroState {
    pub fn new(env: &Env) -> Self {
        MacroState { pos: env.home.clone(), gantry: env.start, macros: vec![], cost: 0.0 }
    }
    pub fn occ(&self) -> u128 {
        Env::occupancy(&self.pos)
    }
    /// Drag tree for piece `p`, or `None` if the magnet cannot be switched on under it.
    pub fn tree_for(&self, env: &Env, p: usize) -> Option<DragTree> {
        let s = self.pos[p];
        let occ_o = self.occ() & !bit(s);
        if env.engage_blockers(s) & occ_o != 0 {
            return None;
        }
        Some(env.drag_tree(s, occ_o))
    }
    /// Cost of the macro `p -> to` given its tree.
    pub fn macro_cost(&self, env: &Env, tree: &DragTree, to: u8) -> f64 {
        env.free_time(self.gantry, tree.src) + env.engage_overhead_s + tree.cost[to as usize]
    }
    pub fn apply(&mut self, env: &Env, p: usize, to: u8, tree: &DragTree) {
        self.cost += self.macro_cost(env, tree, to);
        self.pos[p] = to;
        self.gantry = to;
        self.macros.push(Macro { piece: p as u8, to });
    }
}
