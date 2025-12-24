import tkinter as tk
import time

CELL = 50
DELAY = 20 # milliseconds between each animation frames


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
# Convert grid map into adjacency list graph for UCS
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
        self.root.title("UCS-Limited Autonomous Driving Visualisation")

        self.canvas = tk.Canvas(self.root, width=COLS * CELL, height=ROWS * CELL, bg="gray20")
        self.canvas.pack()

        # Save the passed grid, avoid coupling with global grid
        self.grid = grid

        # Items to track so they can be recolored
        self.squares = {}

        self.draw_grid()
        

    def draw_grid(self):
        for r in range(ROWS):
            for c in range(COLS):
                color = "grey40" if self.grid[r][c] == 1 else "blue4"
                rect_id = self.canvas.create_rectangle(
                    c * CELL, r * CELL, c * CELL + CELL, r * CELL + CELL,
                    fill=color, outline="black", width=1
                )
                self.squares[(r, c)] = rect_id

    def color_square(self, node, color):
        r, c = node
        rect_id = self.squares.get((r, c))
        if rect_id:
            self.canvas.itemconfig(rect_id, fill=color)
        else:
            # If not found (should not happen), fallback to create
            rect_id = self.canvas.create_rectangle(
                c * CELL, r * CELL, c * CELL + CELL, r * CELL + CELL,
                fill=color, outline="black", width=1
            )
            self.squares[(r, c)] = rect_id

    def reset_grid(self):
        """Reset all grid cells to initial colors"""
        for r in range(ROWS):
            for c in range(COLS):
                color = "grey40" if self.grid[r][c] == 1 else "blue4"
                rect_id = self.squares.get((r, c))
                if rect_id:
                    self.canvas.itemconfig(rect_id, fill=color)
        self.root.update()

    def update(self):
        self.root.update()
        time.sleep(DELAY / 1000.0)


vis = Visualizer(grid)


#            
def treeucs(graph, start, goal, limit=None, callback=None):
    import heapq
    
    frontier = []  # Each item: (cost, node, path)
    heapq.heappush(frontier, (0, start, [start]))
    explored = set()
    max_frontier = 1
    max_explored = 0

    while frontier:
        max_frontier = max(max_frontier, len(frontier))
        max_explored = max(max_explored, len(explored))
        cost, current, path = heapq.heappop(frontier)

        #if current in explored:
           # continue
        #explored.add(current)

        if callback:
            frontier_nodes_snapshot = [item[1] for item in frontier]
            callback(current, path, frontier_nodes_snapshot, list(explored))

        if current == goal:
            if callback:
                frontier_nodes_snapshot = [item[1] for item in frontier]
                callback(current, path, frontier_nodes_snapshot, list(explored), final=True)
            return path, max_frontier + max_explored

        if limit is not None and len(path) >= limit:
            continue

        # Expand neighboring nodes
        for nxt in graph[current]:
            new_cost = cost + 1  # Edge cost 1, can be replaced with different weights as needed
            heapq.heappush(frontier, (new_cost, nxt, path + [nxt]))

    return None, max_frontier + max_explored

# ------------------------------------------------------------
# Official Uniform Cost Search (UCS) implementation
# ------------------------------------------------------------
def mapucs(graph, start, goal, limit=None, callback=None):
  
    import heapq

    frontier = []  # Each item: (cost, node, path)
    heapq.heappush(frontier, (0, start, [start]))
    best_cost = {start: 0}
    explored = set()
    max_frontier = 1
    max_explored = 0

    while frontier:
        max_frontier = max(max_frontier, len(frontier))
        max_explored = max(max_explored, len(explored))
        cost, current, path = heapq.heappop(frontier)

     
        if current in explored:
            continue
        explored.add(current)

      
        if callback:
            frontier_nodes_snapshot = [item[1] for item in frontier]
            callback(current, path, frontier_nodes_snapshot, list(explored))
     
        if current == goal:
            if callback:
                frontier_nodes_snapshot = [item[1] for item in frontier]
                callback(current, path, frontier_nodes_snapshot, list(explored), final=True)
            return path, max_frontier + max_explored

      
        if limit is not None and len(path) >= limit:
            continue

        # Expand neighboring nodes
        for nxt in graph[current]:
            new_cost = cost + 1  
            if nxt not in best_cost or new_cost < best_cost[nxt]:
                best_cost[nxt] = new_cost
                heapq.heappush(frontier, (new_cost, nxt, path + [nxt]))

    return None, max_frontier + max_explored


# ------------------------------------------------------------
# Callback to animate UCS search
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
# Run UCS & Tkinter Animation
# ------------------------------------------------------------
start = (0, 0)
goal  = (14, 24)
limit = 500   # Optional depth limit

# First run: Graph-based UCS
print("Running Graph-based UCS...")
start_time1 = time.time()
path1, storage1 = mapucs(graph, start, goal, limit=limit, callback=animate)
end_time1 = time.time()
print(f"Path found (Graph UCS): {path1}")
print(f"Execution time: {end_time1 - start_time1:.4f} seconds")
print(f"Path length: {len(path1) if path1 else 0} nodes")
print(f"Storage (frontier+explored peak): {storage1}")

# Wait then reset
time.sleep(2)
vis.reset_grid()
time.sleep(0.5)

# Second run: Tree-based UCS
print("\nRunning Tree-based UCS...")
start_time2 = time.time()
path2, storage2 = treeucs(graph, start, goal, limit=limit, callback=animate)
end_time2 = time.time()
print(f"Path found (Tree UCS): {path2}")
print(f"Execution time: {end_time2 - start_time2:.4f} seconds")
print(f"Path length: {len(path2) if path2 else 0} nodes")
print(f"Storage (frontier+explored peak): {storage2}")

# Compare results
print(f"\n=== Performance Comparison ===")
print(f"Graph UCS time: {end_time1 - start_time1:.4f}s")
print(f"Tree UCS time:  {end_time2 - start_time2:.4f}s")
print(f"Speedup: {(end_time2 - start_time2) / (end_time1 - start_time1):.2f}x")
print(f"Graph UCS storage: {storage1}")
print(f"Tree UCS storage: {storage2}")

vis.root.mainloop()