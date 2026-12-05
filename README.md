# AutomataChess motion planning

An under-board robot uses a magnet to slide a chess piece to a target square. It can move blockers out of the way, then return them to their original squares. The goal is to minimize the robot's total motion and waiting time.

## 1. Pick a piece and a drop square

The planner treats each pickup and release as one move:

1. Travel beneath the piece with the magnet off. Go straight if aligned, or take an L-shaped route.
2. Turn the magnet on only if no other piece is within its exclusion radius.
3. Drag the piece along straight horizontal or vertical runs. Stop before changing direction.
4. Let the piece settle, then turn the magnet off.

After the release, the robot is under the drop square. That position determines how long it takes to reach the next piece.

## 2. Find the fastest safe drag with Dijkstra

With one piece engaged, all other pieces stay still. Each edge in the drag graph is a straight run between two square centers. The planner rejects any run that risks a collision or brings the magnet too close to another piece. It checks clearance along the entire run, including between squares.

Each edge costs the time to accelerate, travel, and brake. One long run can be faster than several short runs with stops. Dijkstra's algorithm finds the fastest legal drag from the pickup square to every reachable drop square.

## 3. Choose the sequence of moves with A*

A* searches states that record every piece's square and the robot's square. For each state, it tries moving any piece it can pick up to any reachable drop square. It ranks states by time already spent plus a lower bound on the time left.

The lower bound counts a pickup and release for each misplaced piece, plus its drag time in an empty board. It can also count unavoidable robot travel. If pieces at home block every route to a piece's goal, at least one must move away and later return.

A quick first pass tries to park blockers, move the target piece, and restore the blockers. If it succeeds, A* uses that plan's time as the time to beat. This lets it compare, for example, a longer drag around a blocker with the cost of moving that blocker twice.

The goal requires the target piece at its destination and every other piece back home. A* proves optimality under the motion model when no remaining state can beat the best complete plan. If a search limit interrupts it first, any plan found comes without that proof.

## 4. Verify the result

The simulator replays the robot commands and checks clearance, magnet timing, and final piece positions. The reported execution time comes from this replay.
