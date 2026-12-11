"""
Choosing the order of visiting the pickup points (local search).

State     : an order (list) of the pickup points
Neighbour : the same order with two points swapped
Value     : total distance  station -> p1 -> p2 -> ... -> station  (smaller is better)
"""
from search import astar


def distance_table(points, walls):
    """A* distance between every pair of points (inf if no path)."""
    table = {}
    for a in points:
        for b in points:
            path, _ = astar(a, b, walls)
            table[(a, b)] = len(path) - 1 if path else float("inf")
    return table


def tour_length(order, station, table):
    """Total distance: start at the station, visit all points, come back."""
    total = 0
    current = station
    for point in order + [station]:
        total += table[(current, point)]
        current = point
    return total


def hill_climbing(orders, station, table):
    """Steepest-ascent Hill Climbing: move to the best neighbour until no
    neighbour is better (it may stop at a local optimum)."""
    current = list(orders)                       # start from the listed order
    current_len = tour_length(current, station, table)
    while True:
        best, best_len = None, current_len
        for i in range(len(current)):
            for j in range(i + 1, len(current)):
                neighbour = current[:]
                neighbour[i], neighbour[j] = neighbour[j], neighbour[i]
                length = tour_length(neighbour, station, table)
                if length < best_len:
                    best, best_len = neighbour, length
        if best is None:                          # no better neighbour -> stop
            return current, current_len
        current, current_len = best, best_len
