use gantry_core::planner::{AStar, Direct};
use gantry_core::{plan, Cell, Op, Problem};

fn board_with_blocker() -> Problem {
    let mut board = Problem::new(
        &[("target", 0, 0), ("blocker", 0, 1), ("left", 1, 0), ("right", 1, 2)],
        "target",
        Cell::new(0, 2),
    );
    board.board.rows = 2;
    board.board.cols = 3;
    board
}

#[test]
fn standalone_planner_moves_and_restores_blocker() {
    let board = board_with_blocker();
    assert!(plan(&board, &mut Direct).unwrap().ops.is_none());

    let result = plan(&board, &mut AStar::default()).unwrap();
    assert!(result.stats.proved_optimal);
    let ops = result.ops.unwrap();
    let drags: Vec<_> = ops
        .iter()
        .filter_map(|op| match op {
            Op::Drag { piece_id, from, to } => Some((piece_id.as_str(), *from, *to)),
            _ => None,
        })
        .collect();
    assert_eq!(drags, [
        ("blocker", Cell::new(0, 1), Cell::new(1, 1)),
        ("target", Cell::new(0, 0), Cell::new(0, 2)),
        ("blocker", Cell::new(1, 1), Cell::new(0, 1)),
    ]);
    assert_eq!(ops.last(), Some(&Op::MagnetOff {}));
}

#[test]
fn expansion_limit_without_plan_does_not_prove_infeasibility() {
    let mut planner = AStar {
        max_expansions: 0,
        seed_incumbent: false,
        ..AStar::default()
    };
    let result = plan(&board_with_blocker(), &mut planner).unwrap();
    assert!(result.ops.is_none());
    assert!(!result.stats.proved_optimal);
    assert!(result.stats.lower_bound_s.is_some());
}
