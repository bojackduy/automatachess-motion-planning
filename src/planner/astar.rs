//! Exact optimizer: A* / branch-and-bound over engagement macros.
//!
//! * State: square of every piece + gantry square (the magnet is always off between macros).
//! * Successor: engage any piece, drag it along its fastest path to any reachable square, release.
//!   Edge cost = L-shaped free travel + engagement overhead + Dijkstra drag time.
//! * Heuristic: [`Env::heuristic`], admissible, so the first goal popped is optimal.
//!   Closed states are reopened when a cheaper path appears, so consistency is not required.
//! * Pruning: never engage the piece that was just released (merging the two engagements into one
//!   is always strictly faster), and drop any node whose f-value reaches the incumbent.
//! * Incumbent: the [`super::ClearPath`] plan, improved whenever a cheaper goal is generated.
//!
//! With `park_radius = None` the search is exhaustive over the specification's model: the result is
//! optimal (or proved infeasible) unless the expansion or time limit stops it first, in which case
//! the best plan found is returned with a proven lower bound.

use super::env::bit;
use super::{ClearPath, Env, Macro, PlanOutcome, PlanStats, Planner};
use alloc::boxed::Box;
use alloc::collections::{BTreeMap, BinaryHeap};
use alloc::vec::Vec;
use core::cmp::Ordering;
#[cfg(feature = "std")]
use std::time::Instant;

#[derive(Debug, Clone)]
pub struct AStar {
    pub max_expansions: u64,
    /// Wall-clock limit for the A* loop, available with `std`.
    #[cfg(feature = "std")]
    pub time_limit_s: f64,
    /// Use the admissible heuristic (false = uniform-cost search, for cross-checking).
    pub use_heuristic: bool,
    /// Skip re-engaging the piece that was just released.
    pub prune_repeats: bool,
    /// Lazily add [`Env::barrier_bound`] when a node is first popped.
    pub barrier_bound: bool,
    /// Seed the search with the clear-path plan as upper bound.
    pub seed_incumbent: bool,
    /// Optional speed-up: only park pieces within this Manhattan distance of where they stand
    /// (goal squares always allowed). Breaks the optimality guarantee if set.
    pub park_radius: Option<i32>,
}

impl Default for AStar {
    fn default() -> Self {
        AStar {
            max_expansions: 2_000_000,
            #[cfg(feature = "std")]
            time_limit_s: 30.0,
            use_heuristic: true,
            prune_repeats: true,
            barrier_bound: true,
            seed_incumbent: true,
            park_radius: None,
        }
    }
}

const NO_PIECE: u8 = u8::MAX;

#[derive(Clone, Copy)]
struct Node {
    g: f64,
    parent: u32,
    mv: Macro,
    checked: bool,
    extra_h: f64,
}

#[derive(PartialEq)]
struct Item {
    f: f64,
    g: f64,
    id: u32,
}
impl Eq for Item {}
impl Ord for Item {
    fn cmp(&self, o: &Self) -> Ordering {
        // min-heap on f, ties broken towards deeper nodes (larger g)
        o.f.total_cmp(&self.f).then(self.g.total_cmp(&o.g))
    }
}
impl PartialOrd for Item {
    fn partial_cmp(&self, o: &Self) -> Option<Ordering> {
        Some(self.cmp(o))
    }
}

enum Incumbent {
    None,
    Seed(Vec<Macro>),
    Node(u32),
}

impl Planner for AStar {
    fn name(&self) -> &str {
        "astar"
    }

    fn plan(&mut self, env: &Env) -> PlanOutcome {
        #[cfg(feature = "std")]
        let t0 = Instant::now();
        #[cfg(feature = "std")]
        let outcome = self.plan_with_cancel(env, || t0.elapsed().as_secs_f64() > self.time_limit_s);
        #[cfg(feature = "std")]
        return PlanOutcome {
            stats: PlanStats { elapsed_ms: t0.elapsed().as_secs_f64() * 1e3, ..outcome.stats },
            ..outcome
        };
        #[cfg(not(feature = "std"))]
        self.plan_with_cancel(env, || false)
    }
}

impl AStar {
    /// Plan with a caller-supplied cancellation check. Returning `true` stops the search.
    /// The check runs between A* expansions, not during environment setup or the first-pass seed.
    pub fn plan_with_cancel(&self, env: &Env, mut cancelled: impl FnMut() -> bool) -> PlanOutcome {
        let n = env.n;
        let h = |key: &[u8]| if self.use_heuristic { env.heuristic(&key[..n], key[n]) } else { 0.0 };

        let mut stats = PlanStats::default();
        let (mut incumbent, mut ub) = match self.seed_incumbent.then(|| ClearPath::default().solve_macros(env)).flatten() {
            Some((m, c)) => (Incumbent::Seed(m), c),
            None => (Incumbent::None, f64::INFINITY),
        };

        let mut root = env.home.clone();
        root.push(env.start);
        let mut keys: Vec<Box<[u8]>> = vec![root.clone().into_boxed_slice()];
        let mut nodes = vec![Node { g: 0.0, parent: u32::MAX, mv: Macro { piece: NO_PIECE, to: 0 }, checked: false, extra_h: 0.0 }];
        let mut index: BTreeMap<Box<[u8]>, u32> = BTreeMap::new();
        index.insert(root.clone().into_boxed_slice(), 0);
        let mut open = BinaryHeap::new();
        if env.is_goal(&root[..n]) {
            incumbent = Incumbent::Node(0);
            ub = 0.0;
        }
        open.push(Item { f: h(&root), g: 0.0, id: 0 });

        let mut proved = true;
        let mut lower_bound = None;
        let mut buf = vec![0u8; n + 1];
        while let Some(it) = open.pop() {
            let node = nodes[it.id as usize];
            if it.g > node.g + 1e-12 {
                continue; // stale entry
            }
            if self.use_heuristic && self.barrier_bound && !node.checked {
                // lazy evaluation of the expensive bound: re-queue if it raises f
                nodes[it.id as usize].checked = true;
                let k = &keys[it.id as usize];
                let extra = env.barrier_bound(&k[..n], k[n]);
                nodes[it.id as usize].extra_h = extra;
                if extra > 0.0 {
                    open.push(Item { f: it.f + extra, g: it.g, id: it.id });
                    continue;
                }
            }
            if it.f >= ub - 1e-9 {
                break; // nothing left can beat the incumbent
            }
            if stats.expansions >= self.max_expansions || cancelled() {
                proved = false;
                lower_bound = self.park_radius.is_none().then_some(it.f);
                let result = if matches!(incumbent, Incumbent::None) {
                    "no plan found"
                } else {
                    "best plan returned without an optimality proof"
                };
                stats.note = format!(
                    "search limit reached after {} expansions; {result}",
                    stats.expansions
                );
                break;
            }
            stats.expansions += 1;

            let key = keys[it.id as usize].clone();
            let pos = &key[..n];
            let gantry = key[n];
            let occ = Env::occupancy(pos);
            for p in 0..n {
                if self.prune_repeats && node.mv.piece == p as u8 {
                    continue;
                }
                let s = pos[p];
                let occ_o = occ & !bit(s);
                if env.engage_blockers(s) & occ_o != 0 {
                    continue;
                }
                let tree = env.drag_tree(s, occ_o);
                let base = node.g + env.free_time(gantry, s) + env.engage_overhead_s;
                let goal_sq = env.goal_of(p);
                for c in 0..env.ncells() as u8 {
                    if c == s || !tree.reachable(c) {
                        continue;
                    }
                    if let Some(r) = self.park_radius {
                        let near = env.cell(s).manhattan(env.cell(c)) <= r;
                        if !near && Some(c) != goal_sq {
                            continue;
                        }
                    }
                    let g2 = base + tree.cost[c as usize];
                    buf.copy_from_slice(&key);
                    buf[p] = c;
                    buf[n] = c;
                    let f2 = g2 + h(&buf);
                    if f2 >= ub - 1e-9 {
                        continue;
                    }
                    stats.generated += 1;
                    let mv = Macro { piece: p as u8, to: c };
                    let (id, f2) = match index.get(&buf[..]) {
                        Some(&id) => {
                            let old = &mut nodes[id as usize];
                            if g2 >= old.g - 1e-12 || f2 + old.extra_h >= ub - 1e-9 {
                                continue;
                            }
                            old.g = g2;
                            old.parent = it.id;
                            old.mv = mv;
                            (id, f2 + old.extra_h)
                        }
                        None => {
                            let id = nodes.len() as u32;
                            nodes.push(Node { g: g2, parent: it.id, mv, checked: false, extra_h: 0.0 });
                            keys.push(buf.clone().into_boxed_slice());
                            index.insert(buf.clone().into_boxed_slice(), id);
                            (id, f2)
                        }
                    };
                    if env.is_goal(&buf[..n]) {
                        // h = 0 at a goal, so f2 = g2 < ub here
                        ub = g2;
                        incumbent = Incumbent::Node(id);
                    }
                    open.push(Item { f: f2, g: g2, id });
                }
            }
        }

        let macros = match incumbent {
            Incumbent::None => None,
            Incumbent::Seed(m) => Some(m),
            Incumbent::Node(mut id) => {
                let mut v = Vec::new();
                while nodes[id as usize].parent != u32::MAX {
                    v.push(nodes[id as usize].mv);
                    id = nodes[id as usize].parent;
                }
                v.reverse();
                Some(v)
            }
        };
        if self.park_radius.is_some() && proved {
            proved = false;
            stats.note = "park_radius restricts the search: optimal only within that neighbourhood".into();
        }
        stats.proved_optimal = proved;
        stats.lower_bound_s = lower_bound;
        let ops = macros.map(|m| {
            let (ops, cost) = env.expand(&m).expect("A* macros replay");
            stats.predicted_s = Some(cost);
            ops
        });
        if ops.is_none() && proved {
            stats.note = "search exhausted: no valid plan exists".into();
        }
        PlanOutcome { ops, stats }
    }
}
