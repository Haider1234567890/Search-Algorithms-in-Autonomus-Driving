import tkinter as tk
import time

CELL = 50
DELAY = 20  # milliseconds between each animation frames

# ------------------------------------------------------------
#  Grid map (1 = road, 0 = obstacle)
# ------------------------------------------------------------

grid = [
[1,1,1,0,1,1,1,0,1,1,1,0,1,1,1,0,1,1,1,0,1,1,1,1,1],
[1,0,1,0,1,0,1,0,1,0,1,0,1,0,1,0,1,0,1,0,1,0,1,0,1],
[1,1,1,0,1,1,1,0,1,1,1,0,1,1,1,0,1,1,1,0,1,1,1,0,1],
[0,0,1,0,0,0,1,0,0,0,1,0,0,0,1,0,0,0,1,0,0,0,1,0,0],
[1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1],
[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1,0,0,0,1],
[1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1],
[0,0,1,0,0,0,1,0,0,0,1,0,0,0,1,0,0,0,1,0,0,0,1,0,0],
[1,1,1,0,1,1,1,0,1,1,1,0,1,1,1,0,1,1,1,0,1,1,1,0,1],
[1,0,1,0,1,0,1,0,1,0,1,0,1,0,1,0,1,0,1,0,1,0,1,0,1],
[1,1,1,0,1,1,1,0,1,1,1,0,1,1,1,0,1,1,1,0,1,1,1,0,1],
[0,0,1,0,0,0,1,0,0,0,1,0,0,0,1,0,0,0,1,0,0,0,1,0,0],
[1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1],
[1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1,0,0,0,0,1,0,0,0,1],
[1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1]
]

ROWS = len(grid)
COLS = len(grid[0])

# ------------------------------------------------------------
# Convert grid map into adjacency list graph for DFS
# ------------------------------------------------------------

def grid_to_graph(grid):
    graph = {}
    for r in range(ROWS):
        for c in range(COLS):
            if grid[r][c] == 1:
                graph[(r, c)] = []

                # 4-way movement
                for dr, dc in [(1,0), (-1,0), (0,1), (0,-1)]:
                    nr, nc = r + dr, c + dc
                    if 0 <= nr < ROWS and 0 <= nc < COLS and grid[nr][nc] == 1:
                        graph[(r, c)].append((nr, nc))
    return graph


graph = grid_to_graph(grid)

# ------------------------------------------------------------
# Tkinter Visualisation Manager
# ------------------------------------------------------------

class Visualizer:
    def __init__(self, grid):
        self.root = tk.Tk()
        self.root.title("DFS Autonomous Driving Visualisation")

        self.canvas = tk.Canvas(self.root, width = COLS * CELL, height = ROWS * CELL, bg = "gray20")
        self.canvas.pack()

        self.draw_grid()

        # Items to track so they can be recoloured
        self.squares = {}

    def draw_grid(self):
        for r in range(ROWS):
            for c in range(COLS):
                color = "grey40" if grid[r][c] == 1 else "blue4"
                self.canvas.create_rectangle(
                    c * CELL, r * CELL, c * CELL + CELL, r * CELL + CELL,
                    fill = color, outline = "black", width = 1
                )

    # Colour a specific square
    def color_square(self, node, color):
        r, c = node
        self.canvas.create_rectangle(
            c * CELL, r * CELL, c * CELL + CELL, r * CELL + CELL,
            fill = color, outline = "black", width = 1
        )

    def update(self):
        self.root.update()
        time.sleep(DELAY / 1000.0)


vis = Visualizer(grid)

# ------------------------------------------------------------
# DFS With Animation
# ------------------------------------------------------------

def dfs_graph(graph, start, goal, limit, callback=None):
    frontier = [start]      # list of node tuples
    paths = [[start]]       # list of paths (parallel to frontier)
    explored = []           # only for visualisation

    while frontier:
        # Pop from frontier (LIFO)
        current = frontier.pop(0)
        path = paths.pop(0)

        # animation callback (matchs animate signature)
        if callback:
            callback(current, path, frontier, explored)

        if len(path) >= limit:
            continue

        explored.append(current)

        # Expand children from adjacency list
        for nxt in graph[current]:
            if nxt not in explored and nxt not in frontier:
                new_path = path + [nxt]
                frontier.insert(0, nxt)
                paths.insert(0, new_path)

                # If goal found, animate final path then return
                if nxt == goal:
                    if callback:
                        callback(nxt, new_path, frontier, explored, final=True)
                    return new_path

    # not found
    return None

def dfs_tree(graph, start, goal, limit=500, callback=None):
    frontier = [start]
    paths    = [[start]]
    explored = []

    while frontier:
        current = frontier.pop(0)
        path = paths.pop(0)

        # frontier_nodes msut be list of plain node tuples for animate()
        frontier_nodes = list(frontier)

        # animation callback (matchs animate signature)
        if callback:
            callback(current, path, frontier_nodes, explored)

        # depth limit guard
        if len(path) >= limit:
            continue

        # record explored for visualisation only
        explored.append(current)

        # Expand children from adjacency list (graph[current] should be neighbors as tuples)
        for nxt in graph.get(current, []):
            # Ensure node is tuple
            if not isinstance(nxt, tuple):
                nxt = tuple(nxt)

            # do not block by explored (so it can revisit in different paths),
            # but avoid trivial cycles by checking current path and frontier
            if nxt in path or nxt in frontier:
                continue

            new_path = path + [nxt]

            # push onto frontier as LIFO for DFS tree-search behaviour
            frontier.insert(0, nxt)
            paths.insert(0, new_path)

            # If goal found, animate final path then return
            if nxt == goal:
                if callback:
                    callback(nxt, new_path, frontier_nodes, explored, final=True)
                return new_path

    # not found
    return None

# ------------------------------------------------------------
# Run search function with metrics collection
# ------------------------------------------------------------

def run_with_metrics(search_fn, *args, **kwargs):
    stats = {
        "max_frontier_size": 0,
        "max_explored_size": 0
    }

    user_callback = kwargs.get("callback", None)
    def metrics_callback(current, path, frontier, explored, final=False):
        # Update metrics
        stats["max_frontier_size"] = max(stats["max_frontier_size"], len(frontier))
        stats["max_explored_size"] = max(stats["max_explored_size"], len(explored))

        # Call user callback if provided
        if user_callback:
            user_callback(current, path, frontier, explored, final)
    kwargs["callback"] = metrics_callback
    start_time = time.time()
    path = search_fn(*args, **kwargs)
    end_time = time.time()

    if path is None:
        return{
            "path": None,
            "time": end_time - start_time,
            "path_length": 0,
            "path_cost": 0,
            "storage": stats["max_frontier_size"] + stats["max_explored_size"]
        }
    path_length = len(path)
    path_cost = path_length  # uniform cost assumed as 1 per step

    return {
        "path": path,
        "time": end_time - start_time,
        "path_length": path_length,
        "path_cost": path_cost,
        "storage": stats["max_frontier_size"] + stats["max_explored_size"]
    }

# ------------------------------------------------------------
# Callback to animate DFS search
# ------------------------------------------------------------

def animate(current, path, frontier, explored, final=False):
    # Draw explored nodes (blue)
    for node in explored:
        vis.color_square(node, "dodgerblue3")

    # Draw frontier (yellow)
    for node in frontier:
        vis.color_square(node, "gold")

    # Draw current node (green)
    vis.color_square(current, "lime green")

    # If final path found, color it cyan
    if final:
        for node in path:
            vis.color_square(node, "cyan")

    vis.update()

# ------------------------------------------------------------
# Run DFS & Tkinter Animation
# ------------------------------------------------------------

start = (0, 0)
goal  = (14, 24)
limit = 500   # DFS depth limit; bigger grid means bigger limit

path = dfs_graph(graph, start, goal, limit, callback=animate)
#path = dfs_tree(graph, start, goal, limit=500, callback=animate)

# Output metrics, change between dfs_graph and dfs_tree here
metrics = run_with_metrics(dfs_graph, graph, start, goal, limit, callback=animate)
print("Metrics:", metrics)

print("Path found:", path)

vis.root.mainloop()