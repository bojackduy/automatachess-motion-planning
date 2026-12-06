# How the chess robot moves a piece

**Input:** Every piece's starting square, the robot's starting square, the piece to move, and an empty destination. Use the robot's speed, acceleration, magnet delays, and clearance to decide which moves are possible and how long they take.

**Output:** If a plan exists, an ordered list of robot commands. The target piece ends at its destination, and every other piece ends where it started.

The robot moves under the board. With the magnet off, it can pass beneath pieces without moving them. With the magnet on, it drags one piece. The robot moves horizontally or vertically and stops at every turn.

## 1. Find safe routes for one piece

```text
FIND_DRAG_ROUTES(board, piece)
    Keep every other piece fixed
    If the magnet would disturb a nearby piece at pickup:
        Return no routes

    Treat the moving piece's starting square as empty when checking routes
    Treat each square center as a point on a map
    Connect pairs of points with straight horizontal or vertical runs
    Keep a run only if it ends on an empty square and clears all other pieces
        along the entire path, including the magnet's reach
    Give each run a cost: time to accelerate, travel, and stop

    Set the pickup square's time to zero and all other times to unknown
    While there is an unvisited square with a known time:
        Visit the one with the smallest time
        For each safe run from that square:
            Candidate time = current square's time + run's time
            If the next square has no known time or the candidate is faster:
                Save the candidate time and route for the next square

    Return the routes and times for all reachable squares except the pickup square
```

This is Dijkstra's algorithm. A long straight run can beat a shorter zigzag because every turn costs a stop.

## 2. Choose which pieces to move, and in what order

A *state* records every piece's square and the robot's square. The magnet is off between moves. A* ranks states by **time spent + a lower bound on time left**. A lower bound never overestimates the time left. For each piece still out of place, count one pickup, the fastest drag on an empty board, and one release.

```text
PLAN_MOVE(start, target, destination)
    Set the target's goal to destination and all other goals to their starting squares
    Try a quick plan: park blockers, move the target, then restore the blockers
    Keep that plan as best_plan if it works; otherwise start with no best_plan
    Record the starting state with zero time and an empty plan
    Add it to the list of states to explore

    While the list is not empty:
        Take the state with the lowest (time spent + lower bound on time left)
        If best_plan exists and this score cannot beat its time:
            Return best_plan as the fastest plan

        If every piece is at its goal:
            Save this state's plan as best_plan
            Continue

        For each piece, try every drop square returned by FIND_DRAG_ROUTES(state, piece):
            Build one move:
                Travel under the piece with the magnet off, using at most one turn
                Turn the magnet on and wait for it to engage
                Drag along the route, stopping at each turn
                Let the piece settle, then turn the magnet off and wait for release

            Record the piece and robot at the drop square in a new state
            New time spent = previous time spent + travel, drag, and waiting times
            If the new state is unseen or this route reaches it sooner:
                Save its time and plan, then put it on the list to explore

    Return best_plan if one exists; otherwise report no possible plan
```

If a time or work limit stops the search early, return the best plan found so far without claiming it's fastest. If the search found nothing before the limit, it hasn't proved the move impossible.

## Example: move A to the marked square

Assume the piece and magnet clear pieces one square away.

```text
A  B  *      * = destination
C  .  D      . = empty square
```

1. Move `B` down into the empty middle square.
2. Slide `A` right in one straight run to `*`.
3. Move `B` back up to its original square.

The robot moves `A` once and `B` twice. `C` and `D` stay put.
