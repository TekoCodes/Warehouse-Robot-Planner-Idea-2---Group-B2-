"""
Warehouse Robot Planner - Group B2
Run:  python main.py

Left click on a cell  : add / remove a shelf (obstacle)
Right click on a cell : add / remove an order (pickup point)
"""
import time
import tkinter as tk
from tkinter import ttk

from search import SIZE, bfs, dfs, ucs, astar
from planner import distance_table, tour_length, hill_climbing
from game import play_game

CELL = 38                       # cell size in pixels
ALGORITHMS = {"BFS": bfs, "DFS": dfs, "UCS": ucs, "A*": astar}
STATION = (14, 0)               # packing station (Robot 1 starts here)
STATION2 = (0, 14)              # Robot 2 start (only used in the game)
DEFAULT_ORDERS = [(3, 4), (11, 9), (5, 12), (10, 1), (2, 8), (8, 5), (12, 13)]


def default_walls():
    """Shelves like a real warehouse: 3 double rows of shelves with aisles
    between them and one cross aisle in the middle (row 7)."""
    walls = set()
    for r in range(2, 13):
        if r == 7:
            continue
        for c in (2, 3, 6, 7, 10, 11):
            walls.add((r, c))
    return walls


class App:
    def __init__(self, root):
        self.root = root
        self.walls = default_walls()
        self.orders = list(DEFAULT_ORDERS)
        self.job = None                         # running animation

        root.title("Warehouse Robot Planner - B2")
        self.canvas = tk.Canvas(root, width=SIZE * CELL, height=SIZE * CELL, bg="white")
        self.canvas.grid(row=0, column=0, padx=10, pady=10)
        self.canvas.bind("<Button-1>", self.toggle_wall)
        self.canvas.bind("<Button-3>", self.toggle_order)

        panel = tk.Frame(root)
        panel.grid(row=0, column=1, sticky="n", pady=10)

        tk.Label(panel, text="Search algorithm:").pack(anchor="w")
        self.algo = ttk.Combobox(panel, values=list(ALGORITHMS), state="readonly")
        self.algo.set("A*")
        self.algo.pack(fill="x")

        tk.Label(panel, text="Order of pickups:").pack(anchor="w")
        self.mode = ttk.Combobox(panel, values=["Listed order", "Hill Climbing"], state="readonly")
        self.mode.set("Hill Climbing")
        self.mode.pack(fill="x")

        tk.Button(panel, text="Start", command=self.start).pack(fill="x", pady=2)
        tk.Button(panel, text="Compare all algorithms", command=self.compare).pack(fill="x", pady=2)

        tk.Label(panel, text="Minimax depth:").pack(anchor="w")
        self.depth = tk.Spinbox(panel, from_=1, to=7, width=5)
        self.depth.delete(0, "end")
        self.depth.insert(0, "3")
        self.depth.pack(anchor="w")
        tk.Button(panel, text="Two Robots Game", command=self.game).pack(fill="x", pady=2)
        tk.Button(panel, text="Reset grid", command=self.reset).pack(fill="x", pady=2)

        tk.Label(panel, text="Left click: shelf   |   Right click: order").pack(anchor="w")
        self.output = tk.Text(panel, width=50, height=22, font=("Consolas", 9))
        self.output.pack()
        self.draw()

    # ---------------- drawing ----------------
    def center(self, cell):
        r, c = cell
        return c * CELL + CELL / 2, r * CELL + CELL / 2

    def draw(self, routes=()):
        """Draw the grid, and the routes: list of (path, color)."""
        self.canvas.delete("all")
        for r in range(SIZE):
            for c in range(SIZE):
                color = "white"
                if (r, c) in self.walls:
                    color = "saddlebrown"
                elif (r, c) == STATION:
                    color = "lightgreen"
                elif (r, c) == STATION2:
                    color = "pink"
                elif (r, c) in self.orders:
                    color = "gold"
                self.canvas.create_rectangle(c * CELL, r * CELL, (c + 1) * CELL, (r + 1) * CELL,
                                             fill=color, outline="gray80")
        for i, order in enumerate(self.orders):
            self.canvas.create_text(*self.center(order), text=str(i + 1), font=("Arial", 11, "bold"))
        self.canvas.create_text(*self.center(STATION), text="P")
        self.canvas.create_text(*self.center(STATION2), text="R2")
        for path, color in routes:
            if len(path) > 1:
                points = [xy for cell in path for xy in self.center(cell)]
                self.canvas.create_line(*points, fill=color, width=3)

    def animate(self, routes, step=0):
        """Move every robot one cell per tick along its path."""
        if step == 0:
            if self.job:
                self.root.after_cancel(self.job)
            self.draw(routes)
        self.canvas.delete("robot")
        for path, color in routes:
            x, y = self.center(path[min(step, len(path) - 1)])
            self.canvas.create_oval(x - 12, y - 12, x + 12, y + 12, fill=color, tags="robot")
        if step < max(len(path) for path, _ in routes) - 1:
            self.job = self.root.after(80, self.animate, routes, step + 1)

    def show(self, text):
        self.output.delete("1.0", "end")
        self.output.insert("end", text)

    def names(self, order):
        """Order numbers as the user sees them on the grid."""
        return " -> ".join(str(self.orders.index(o) + 1) for o in order)

    # ---------------- editing the grid ----------------
    def clicked_cell(self, event):
        return event.y // CELL, event.x // CELL

    def toggle_wall(self, event):
        cell = self.clicked_cell(event)
        if cell in (STATION, STATION2) or cell in self.orders:
            return
        if cell in self.walls:
            self.walls.remove(cell)
        else:
            self.walls.add(cell)
        self.draw()

    def toggle_order(self, event):
        cell = self.clicked_cell(event)
        if cell in (STATION, STATION2) or cell in self.walls:
            return
        if cell in self.orders:
            self.orders.remove(cell)
        else:
            self.orders.append(cell)
        self.draw()

    def reset(self):
        self.walls = default_walls()
        self.orders = list(DEFAULT_ORDERS)
        self.draw()
        self.show("")

    # ---------------- planning ----------------
    def route(self, points, algorithm):
        """Join the paths point[0] -> point[1] -> ... Returns (path, expanded)."""
        path, expanded = [points[0]], 0
        for a, b in zip(points, points[1:]):
            leg, n = algorithm(a, b, self.walls)
            expanded += n
            if leg is None:
                return None, expanded
            path += leg[1:]
        return path, expanded

    def make_table(self, starts):
        """A* distance table; returns None (with a message) if an order is blocked."""
        if not self.orders:
            self.show("Add some orders first (right click).")
            return None
        table = distance_table(starts + self.orders, self.walls)
        if float("inf") in table.values():
            self.show("Some order cannot be reached! Remove some shelves.")
            return None
        return table

    def start(self):
        table = self.make_table([STATION])
        if table is None:
            return
        listed_len = tour_length(self.orders, STATION, table)
        best_order, best_len = hill_climbing(self.orders, STATION, table)
        order = best_order if self.mode.get() == "Hill Climbing" else self.orders

        t = time.perf_counter()
        path, expanded = self.route([STATION] + order + [STATION], ALGORITHMS[self.algo.get()])
        ms = (time.perf_counter() - t) * 1000

        self.show(f"Algorithm      : {self.algo.get()}\n"
                  f"Visiting order : {self.names(order)}\n"
                  f"Total distance : {len(path) - 1}\n"
                  f"Expanded nodes : {expanded}\n"
                  f"Run time       : {ms:.2f} ms\n\n"
                  f"Listed order distance       : {listed_len}\n"
                  f"Hill Climbing order distance: {best_len}\n")
        self.animate([(path, "blue")])

    def compare(self):
        """Run all algorithms on the same grid and the same order."""
        table = self.make_table([STATION])
        if table is None:
            return
        listed_len = tour_length(self.orders, STATION, table)
        order, best_len = hill_climbing(self.orders, STATION, table)
        points = [STATION] + order + [STATION]

        results = []
        for name, algorithm in ALGORITHMS.items():
            t = time.perf_counter()
            path, expanded = self.route(points, algorithm)
            ms = (time.perf_counter() - t) * 1000
            results.append((name, len(path) - 1, expanded, ms))
        best_cost = min(cost for _, cost, _, _ in results)

        text = "Same grid, same order (Hill Climbing)\n\n"
        text += f"{'Algo':<5}{'Cost':>6}{'Expanded':>10}{'Time ms':>9}{'Optimal':>9}\n"
        for name, cost, expanded, ms in results:
            optimal = "Yes" if cost == best_cost else "No"
            text += f"{name:<5}{cost:>6}{expanded:>10}{ms:>9.2f}{optimal:>9}\n"
        text += (f"\nPickup order comparison:\n"
                 f"Listed order : {self.names(self.orders)}  = {listed_len}\n"
                 f"Hill Climbing: {self.names(order)}  = {best_len}\n")
        self.show(text)

    def game(self):
        table = self.make_table([STATION, STATION2])
        if table is None:
            return
        depth = int(self.depth.get())
        t = time.perf_counter()
        moves, scores, visited = play_game(STATION, STATION2, self.orders, table, depth)
        ms = (time.perf_counter() - t) * 1000

        targets = [[STATION], [STATION2]]
        text = f"Minimax + Alpha-Beta, depth = {depth}\n\n"
        for robot, order in moves:
            targets[robot].append(order)
            text += f"Robot {robot + 1} takes order {self.orders.index(order) + 1}\n"
        if scores[0] > scores[1]:
            winner = "Robot 1 (blue) wins!"
        elif scores[1] > scores[0]:
            winner = "Robot 2 (red) wins!"
        else:
            winner = "Draw!"
        text += (f"\nScore: Robot 1 = {scores[0]}, Robot 2 = {scores[1]}\n{winner}\n"
                 f"States visited: {visited}   Time: {ms:.1f} ms\n")
        self.show(text)

        path1, _ = self.route(targets[0], astar)
        path2, _ = self.route(targets[1], astar)
        self.animate([(path1, "blue"), (path2, "red")])


if __name__ == "__main__":
    root = tk.Tk()
    App(root)
    root.mainloop()
