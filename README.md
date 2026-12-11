# Warehouse Robot Planner (Idea 2 - Group B2)

## Team
| Name | ID |
|------|----|
| ...  | ...|
| ...  | ...|
| ...  | ...|
| ...  | ...|

## How to run
Python 3 only (Tkinter comes with Python, nothing to install).

```
python main.py
```

## Files
| File | What it has |
|------|-------------|
| `main.py`    | The GUI (Tkinter): grid, buttons, animation, results |
| `search.py`  | BFS, DFS, UCS, A* (written by us) |
| `planner.py` | Distance table + Hill Climbing for the pickup order |
| `game.py`    | Two robots game: Minimax with Alpha-Beta Pruning |

## How to use
- **Left click** a cell: add / remove a shelf (obstacle).
- **Right click** a cell: add / remove an order.
- **Start**: plan the route with the chosen algorithm and animate the robot.
- **Compare all algorithms**: table of cost, expanded nodes, time, optimal.
- **Two Robots Game**: the two robots compete with Minimax (choose the depth).

## Problem modelling
- **State**: robot cell (row, col). **Initial state**: start cell. **Goal test**: cell == goal.
- **Actions**: Up, Down, Left, Right into a free cell. **Path cost**: 1 per step.

## Heuristic (A*)
Manhattan distance `|r1-r2| + |c1-c2|`. It is **admissible**: the robot moves only in 4
directions with cost 1, so it needs at least that many steps; shelves can only make the
path longer, never shorter. So A* finds the optimal path.

## Local search (Hill Climbing)
State = an order of the pickup points; neighbour = swap two points; value = total
distance (station -> orders -> station). We move to the best neighbour until none is
better. It can stop at a local optimum. We compare it with the listed order.

## Minimax with Alpha-Beta
- The robot that walked fewer steps moves next; it picks one remaining order.
- Robot 1 = MAX, Robot 2 = MIN. Depth limit chosen by the user.
- **Evaluation** = `(orders1 - orders2) * 1000 + (steps2 - steps1)`:
  more orders matters most; walking less is a small bonus (the robot is free sooner).
- Alpha-Beta stops checking a branch when `alpha >= beta`, because it cannot change the result.

## References
No code was copied; algorithms written from the course lectures.
