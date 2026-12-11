"""
Search algorithms on the warehouse grid (written by the team, no libraries).

Problem modelling:
    State        : the robot cell (row, col)
    Initial state: the start cell
    Goal test    : cell == goal
    Actions      : move Up / Down / Left / Right into a free cell (not a shelf)
    Path cost    : 1 for every step

Every function returns (path, expanded_nodes).
path is a list of cells from start to goal, or None if there is no path.
"""
import heapq
from collections import deque

SIZE = 15  # the grid is 15 x 15


def neighbors(cell, walls):
    """Cells we can move to from this cell (inside the grid and not a shelf)."""
    r, c = cell
    result = []
    for nr, nc in [(r - 1, c), (r + 1, c), (r, c - 1), (r, c + 1)]:
        if 0 <= nr < SIZE and 0 <= nc < SIZE and (nr, nc) not in walls:
            result.append((nr, nc))
    return result


def make_path(parent, goal):
    """Follow the parent links back from the goal to the start."""
    path = [goal]
    while parent[path[-1]] is not None:
        path.append(parent[path[-1]])
    return path[::-1]


def manhattan(a, b):
    """Heuristic for A*: |row difference| + |column difference|."""
    return abs(a[0] - b[0]) + abs(a[1] - b[1])


def bfs(start, goal, walls):
    """Breadth-First Search: uses a queue (FIFO)."""
    frontier = deque([start])
    parent = {start: None}
    expanded = 0
    while frontier:
        cell = frontier.popleft()
        expanded += 1
        if cell == goal:
            return make_path(parent, goal), expanded
        for nxt in neighbors(cell, walls):
            if nxt not in parent:
                parent[nxt] = cell
                frontier.append(nxt)
    return None, expanded


def dfs(start, goal, walls):
    """Depth-First Search: same as BFS but uses a stack (LIFO)."""
    frontier = [start]
    parent = {start: None}
    expanded = 0
    while frontier:
        cell = frontier.pop()
        expanded += 1
        if cell == goal:
            return make_path(parent, goal), expanded
        for nxt in neighbors(cell, walls):
            if nxt not in parent:
                parent[nxt] = cell
                frontier.append(nxt)
    return None, expanded


def ucs(start, goal, walls):
    """Uniform Cost Search: always expands the cell with the smallest cost g."""
    frontier = [(0, start)]          # (g, cell)
    parent = {start: None}
    cost = {start: 0}
    expanded = 0
    while frontier:
        g, cell = heapq.heappop(frontier)
        if g > cost[cell]:           # old entry, a cheaper one was found
            continue
        expanded += 1
        if cell == goal:
            return make_path(parent, goal), expanded
        for nxt in neighbors(cell, walls):
            new_g = g + 1
            if nxt not in cost or new_g < cost[nxt]:
                cost[nxt] = new_g
                parent[nxt] = cell
                heapq.heappush(frontier, (new_g, nxt))
    return None, expanded


def astar(start, goal, walls):
    """A*: expands the cell with the smallest f = g + h (h = Manhattan)."""
    frontier = [(manhattan(start, goal), 0, start)]   # (f, g, cell)
    parent = {start: None}
    cost = {start: 0}
    expanded = 0
    while frontier:
        f, g, cell = heapq.heappop(frontier)
        if g > cost[cell]:
            continue
        expanded += 1
        if cell == goal:
            return make_path(parent, goal), expanded
        for nxt in neighbors(cell, walls):
            new_g = g + 1
            if nxt not in cost or new_g < cost[nxt]:
                cost[nxt] = new_g
                parent[nxt] = cell
                heapq.heappush(frontier, (new_g + manhattan(nxt, goal), new_g, nxt))
    return None, expanded
