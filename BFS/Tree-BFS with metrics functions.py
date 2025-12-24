import tkinter as tk
import time

CELL = 50
DELAY = 20 # milliseconds between each animation frames

# ------------------------------------------------------------
# Grid map (1 = road, 0 = obstacle)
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
# Convert grid map into adjacency list graph for BFS
# ------------------------------------------------------------

def grid_to_graph(grid):
    graph = {}
    for r in range(ROWS):
        for c in range(COLS):
            if grid[r][c] == 1:
                graph[(r,c)] = []
                for dr,dc in [(1,0),(-1,0),(0,1),(0,-1)]:
                    nr,nc = r+dr, c+dc
                    if 0<=nr<ROWS and 0<=nc<COLS and grid[nr][nc]==1:
                        graph[(r,c)].append((nr,nc))
    return graph

graph = grid_to_graph(grid)

# ------------------------------------------------------------
# Tkinter Visualisation
# ------------------------------------------------------------

class Visualizer:
    def __init__(self, grid):
        self.root = tk.Tk()
        self.root.title("BFS Tree Search Visualisation")
        self.canvas = tk.Canvas(self.root, width=COLS*CELL, height=ROWS*CELL, bg="gray20")
        self.canvas.pack()
        self.draw_grid()

    def draw_grid(self):
        for r in range(ROWS):
            for c in range(COLS):
                color = "grey40" if grid[r][c]==1 else "blue4"
                self.canvas.create_rectangle(c*CELL, r*CELL, c*CELL+CELL, r*CELL+CELL, fill=color, outline="black")

    def color_square(self,node,color):
        r,c = node
        self.canvas.create_rectangle(c*CELL,r*CELL,c*CELL+CELL,r*CELL+CELL, fill=color, outline="black")

    def update(self):
        self.root.update()
        time.sleep(DELAY/1000)

vis = Visualizer(grid)

# ------------------------------------------------------------
# BFS Tree Search With Animation Hook
# ------------------------------------------------------------

from collections import deque

def bfstreesearch(graph,start,goal,limit,callback=None):
    frontier = deque([start])
    paths = deque([[start]])

    while frontier:
        current = frontier.popleft()
        path = paths.popleft()

        if callback:
            callback(current,path,frontier,[])

        if len(path)>=limit:
            continue

        for nxt in graph[current]:
            new_path = path+[nxt]
            frontier.append(nxt)
            paths.append(new_path)

            if nxt==goal:
                if callback:
                    callback(nxt,new_path,frontier,[],final=True)
                return new_path
    return None

# ------------------------------------------------------------
# Animation callback
# ------------------------------------------------------------

def animate(current,path,frontier,explored,final=False):
    for node in frontier:
        vis.color_square(node,"gold")
    vis.color_square(current,"lime green")
    if final:
        for node in path:
            vis.color_square(node,"cyan")
    vis.update()

# ------------------------------------------------------------
# BFS Tree Run
# ------------------------------------------------------------

start=(0,0)
goal=(14,24)
limit=500

path = bfstreesearch(graph,start,goal,limit,callback=animate)
print("Tree BFS Path found:", path)

# ------------------------------------------------------------
# BFS Tree Statistics
# ------------------------------------------------------------

def bfstree_stats(graph,start,goal,limit):
    frontier = deque([start])
    paths = deque([[start]])
    max_storage = 1
    t0 = time.time()

    while frontier:
        current = frontier.popleft()
        path = paths.popleft()

        if len(path)>=limit:
            continue

        for nxt in graph[current]:
            new_path = path+[nxt]
            frontier.append(nxt)
            paths.append(new_path)
            max_storage = max(max_storage, len(frontier))

            if nxt==goal:
                t1 = time.time()
                return {
                    "time": round(t1-t0,6),
                    "path": new_path,
                    "path_length": len(new_path),
                    "cost": len(new_path)-1,
                    "storage": max_storage
                }
    return None

# ------------------------------------------------------------
# Stats Printout
# ------------------------------------------------------------

results = bfstree_stats(graph,start,goal,limit)
print("\n=== TREE BFS Comparison ===")
print(f"Time (s): {results['time']}")
print(f"Path length: {results['path_length']}")
print(f"Cost: {results['cost']}")
print(f"Storage: {results['storage']}")
print(f"Path: {results['path']}")

vis.root.mainloop()
