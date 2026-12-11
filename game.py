"""
Advanced part: two robots compete for the same orders.
Minimax with Alpha-Beta Pruning.

Game state = (positions, times, scores, remaining_orders)
    times[i] = how many steps robot i has walked so far.
Who moves?  The robot with the smaller time (it is free first).
A move   :  the robot picks one remaining order and walks to it (A* distance).
Robot 1 (index 0) is MAX, Robot 2 (index 1) is MIN.
The game ends when no orders are left. More orders = winner.
"""
INF = float("inf")
visited = 0  # number of game states visited (to show the effect of pruning)


def next_robot(times):
    return 0 if times[0] <= times[1] else 1


def evaluate(state):
    """Evaluation function (from Robot 1's point of view):
    - each order more than the opponent  = +1000
    - each step less walked than opponent = +1  (less busy = can take more later)
    """
    positions, times, scores, remaining = state
    return (scores[0] - scores[1]) * 1000 + (times[1] - times[0])


def play(state, order, table):
    """Return the new state after the robot whose turn it is takes 'order'."""
    positions, times, scores, remaining = state
    r = next_robot(times)
    positions, times, scores = list(positions), list(times), list(scores)
    times[r] += table[(positions[r], order)]
    positions[r] = order
    scores[r] += 1
    remaining = tuple(o for o in remaining if o != order)
    return tuple(positions), tuple(times), tuple(scores), remaining


def minimax(state, depth, alpha, beta, table):
    """Returns (value, best_order)."""
    global visited
    visited += 1
    remaining = state[3]
    if depth == 0 or not remaining:                 # depth limit or game over
        return evaluate(state), None

    best_move = None
    if next_robot(state[1]) == 0:                   # MAX player (Robot 1)
        best = -INF
        for order in remaining:
            value, _ = minimax(play(state, order, table), depth - 1, alpha, beta, table)
            if value > best:
                best, best_move = value, order
            alpha = max(alpha, best)
            if alpha >= beta:                       # prune the rest
                break
    else:                                           # MIN player (Robot 2)
        best = INF
        for order in remaining:
            value, _ = minimax(play(state, order, table), depth - 1, alpha, beta, table)
            if value < best:
                best, best_move = value, order
            beta = min(beta, best)
            if alpha >= beta:
                break
    return best, best_move


def play_game(start1, start2, orders, table, depth):
    """Play the whole game. Returns (moves, final_scores, visited_states).
    moves = list of (robot_index, order)."""
    global visited
    visited = 0
    state = ((start1, start2), (0, 0), (0, 0), tuple(orders))
    moves = []
    while state[3]:
        robot = next_robot(state[1])
        _, order = minimax(state, depth, -INF, INF, table)
        moves.append((robot, order))
        state = play(state, order, table)
    return moves, state[2], visited
