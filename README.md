# AutomataChess motion planning

`gantry_core` is a standalone Rust library for an under-board magnetic chess robot. Give it the current piece positions, a target piece, an empty destination, and your gantry settings. It returns commands that move the target and, by default, return any blockers to their original squares.

## Use it in firmware

Add this to your firmware project's `Cargo.toml`:

```toml
[dependencies]
gantry_core = { git = "https://github.com/bojackduy/automatachess-motion-planning" }
```

Build a `Problem` from your board snapshot. Square coordinates are zero-based `(row, col)`.

```rust
use gantry_core::{plan, planner::ClearPath, Cell, Problem};

let mut board = Problem::new(&[("A", 1, 1), ("B", 1, 2)], "A", Cell::new(1, 3));
board.gantry.start = Cell::new(0, 0);
// Set board pitch, motion limits, magnet delays, and clearances for your machine.

let result = plan(&board, &mut ClearPath::default()).expect("valid board snapshot");
if let Some(commands) = result.ops {
    for command in commands {
        // Pass `command` to your motion controller here.
        let _ = command;
    }
}
```

Your firmware maps square centers to motor coordinates. Execute `Travel` with the magnet off and `Drag` with it on. Each segment starts and ends at rest. Apply the configured waits after `MagnetOn`, during `Settle`, and after `MagnetOff`. Firmware owns homing, position feedback, and hardware fault handling.

The default build is `no_std` and requires a global allocator. Use `Direct` if you only need to try moving the target. Use `ClearPath` to try moving blockers with less memory than A*. Use `AStar` to search for a time-optimal plan. A* can consume substantial RAM on dense boards. `max_expansions` bounds search work, not heap use. Measure peak RAM on your device, or run A* on a gateway and send the commands to the controller. `AStar::plan_with_cancel` accepts a callback for a device timer; it checks between search expansions. Optional `serde` support lets you serialize commands for transport.

`plan` returns an error for invalid input. `result.ops == None` means no plan was found. Only `result.stats.proved_optimal` distinguishes a proved infeasible search from an inconclusive one when no plan was found.

## How it works

1. **Pick up, drag, release.** Travel under a piece, engage the magnet, drag the piece, let it settle, then release it. The next move starts with the gantry under the release square.
2. **Find a safe drag with Dijkstra.** Each graph edge is a straight run between square centers. Reject runs that cross another piece or pass too close to one. Weight runs by acceleration, travel, and braking time.
3. **Pick the moves with A*.** Each state records all piece positions and the gantry position. A* tries reachable release squares for any piece it can pick up. It ranks states by time spent plus a lower bound on the time left. A fast first pass tries to park the blockers, move the target, and put the blockers back. If no state can beat the best complete plan, A* proves optimality under the motion model.

## Build and verify

```sh
cargo test --locked
rustup target add thumbv7em-none-eabihf
cargo build --locked --release --target thumbv7em-none-eabihf
```
