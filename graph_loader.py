import networkx as nx
import numpy as np 
import matplotlib.pyplot as plt

class graphLoader:
    def __init__(self, filename="grid.txt", allow_diagonal=True):
        self.grid = self.load_grid(filename)
        self.allow_diagonal = allow_diagonal
  
        self.graph = self.grid_to_graph()
        self.pos = self.offset_graph()
  

    def load_grid(self, filename="grid.txt"):
        with open(filename) as f:
            grid = [list(map(int, line.split())) for line in f]
            return grid

    def grid_to_graph(self):
        rows, cols = len(self.grid), len(self.grid[0])
        G = nx.Graph()

        directions = [
            (-1, 0), (1, 0), (0, -1), (0, 1)
        ]

        if self.allow_diagonal:
            directions += [(-1, -1), (-1, 1), (1, -1), (1, 1)]

        for r in range(rows):
            for c in range(cols):

                # 1 = blocked, 0 = free
                if self.grid[r][c] == 1:
                    continue

                for dr, dc in directions:
                    nr, nc = r + dr, c + dc

                    if not (0 <= nr < rows and 0 <= nc < cols):
                        continue

                    if self.grid[nr][nc] == 1:
                        continue

                    # prevent diagonal corner cutting
                    if dr != 0 and dc != 0:
                        if self.grid[r][nc] == 1 or self.grid[nr][c] == 1:
                            continue

                    # geometric cost (consistent + no second pass needed)
                    cost = np.sqrt(dr * dr + dc * dc)
                    G.add_edge((r, c), (nr, nc), weight=cost)

        return G
        
    """
    Slightly offset the grid to get the classic nuketown shape. Done by doing an abs(x) function centered around x=25
    """
    def offset_graph(self):
        pos = {}
        rows = len(self.grid)

        center = len(self.grid[0]) / 2

        for (r, c) in self.graph.nodes:
            x = c
            y = rows - r

            # Nuketown-style warp
            y_offset = (1 / 6) * abs(c - center)

            pos[(r, c)] = (x, y + y_offset)

        return pos


    


    def heuristic(self, a, b, pos):
        x1, y1 = pos[a]
        x2, y2 = pos[b]
        return ((x1 - x2)**2 + (y1 - y2)**2)**0.5

    def draw_graph(self):

        plt.figure(figsize=(10, 10))

        # draw grid background
        rows, cols = len(self.grid), len(self.grid[0])
  
        for r in range(rows):
            for c in range(cols):
                center = cols / 2
                y = rows - r
                y_offset = (1/6) * abs(c - center)

                if self.grid[r][c] == 1:
                    color = "black"       # blocked
                else:
                    color = "lightgrey"   # free
                    
                plt.scatter(c, y + y_offset, c=color, s=25)

        # draw edges
        nx.draw_networkx_edges(self.graph, self.pos, alpha=0.25, width=0.5)

        # draw nodes
        nx.draw_networkx_nodes(self.graph, self.pos, node_size=5, node_color="black", alpha=.3)

        plt.axis("equal")
        plt.axis("off")
        plt.show()
    

    
if __name__ == "__main__":
    graph_loader = graphLoader()

    graph_loader.draw_graph()