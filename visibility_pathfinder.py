import networkx as nx 
from graph_loader import graphLoader
import matplotlib.pyplot as plt

class VisibilityPathfinder:
	def __init__(self, graph_loader, start, goal, visibility_radius=3):
		# Define setup for graphloader and graph
		self.graph_loader = graph_loader
		self.graph = graph_loader.graph
		self.pos = graph_loader.pos
		self.grid = graph_loader.grid
		
		# Define route metrics: start, goal, and visibility radius
		self.start = start 
		self.goal = goal
		self.visibility_radius = visibility_radius
		
		# Set up starting point and path array
		self.current = start 
		self.known_nodes = set()
		self.known_cells = set() # Includes obstacles and free space
		self.path_taken = [start]
		self.spline_path = None
  
	def set_spline_path(self, spline_path):
		self.spline_path = spline_path
		
	# Visibility function - iterate over the graph and add the known cells and known nodes
	def update_visibility(self):
		curr_row, curr_col = self.current
		rows = len(self.grid)
		cols = len(self.grid[0])

		for r in range(rows):
			for c in range(cols):
				if (r - curr_row)**2 + (c - curr_col)**2 <= self.visibility_radius**2:
					self.known_cells.add((r, c))

					# Only add to traversable nodes if it's free
					if self.grid[r][c] == 0:
						self.known_nodes.add((r, c))
	
	# Update frontier nodes, which are known nodes with at least one unknown neighbor
	def get_frontier_nodes(self):
		frontiers = []

		directions = [
			(-1, 0), (1, 0), (0, -1), (0, 1),
			(-1, -1), (-1, 1), (1, -1), (1, 1)
		]

		rows = len(self.graph_loader.grid)
		cols = len(self.graph_loader.grid[0])

		for (r, c) in self.known_nodes:

			for dr, dc in directions:
				nr, nc = r + dr, c + dc

				if not (0 <= nr < rows and 0 <= nc < cols):
					continue

				if (nr, nc) not in self.known_nodes:
					frontiers.append((r, c))
					break
		frontiers = [f for f in frontiers if f != self.current]
		return frontiers


	# Filter frontiers by reachability
	def get_reachable_frontiers(self):
		known_graph = self.get_known_graph()
		frontiers = self.get_frontier_nodes()

		reachable = []

		for f in frontiers:
			if nx.has_path(known_graph, self.current, f):
				reachable.append(f)

		return reachable

	# Choose a frontier closest to goal
	def choose_frontier(self, frontiers):
		return min(
			frontiers,
			key=lambda n: self.graph_loader.heuristic(n, self.goal, self.pos)
		)
				
	# Get the known subgraph 
	def get_known_graph(self):
		self.known_nodes.add(self.current)
		return self.graph.subgraph(self.known_nodes)
	
	# A* on the known subgraph 
	def replan(self, method):
		known_graph = self.get_known_graph()

		# If the target is visible, we set the target at that
		if self.goal in known_graph:
			target = self.goal 
		# Otherwise we get the frontier node closest to the goal and explore there
		else:
			frontiers = self.get_frontier_nodes()
			reachable_frontiers = self.get_reachable_frontiers()

			if not reachable_frontiers:
				print("No frontier reachable or available. Printing debugging.")
				print(f"frontiers: {frontiers}")
				print(f"Reachable frontiers: {reachable_frontiers}")
				return None

			target = self.choose_frontier(reachable_frontiers)
		try:
			if method == "astar":
				# Use the built in astar from networkx
				path = nx.astar_path(
					known_graph,
					self.current,
					target,
					heuristic=lambda a, b: self.graph_loader.heuristic(a, b, self.pos),
					weight='weight'
				)
			elif method == "dijkstra":
				# Use the built in astar from networkx
				path = nx.dijkstra_path(
					known_graph,
					self.current,
					target,
					weight='weight'
				)
			return path 
		except nx.NetworkXNoPath:
			print("No path found. A* failed")
			return None
		
	# Dijkstra on the known subgraph
	def replan_dijkstra(self):
		pass
		
	def run_pathfinder(self, method='astar', max_steps=1000):
		self.method = method
		steps = 0
		while self.current != self.goal and steps < max_steps:
			self.update_visibility()
			path = self.replan(method)
			
			if path is None or len(path) < 2:
				print("No path found with current knowledge. Printing path and visibility.")
				print(f"Current predicted path: {path}")
				print(f"Overall path: {self.path_taken}")
				print(f"Visibility: {self.known_nodes}")

				print("Current in known:", self.current in self.get_known_graph())
				print("Neighbors:", list(self.graph.neighbors(self.current)))
				print("Known neighbors:", [n for n in self.graph.neighbors(self.current) if n in self.known_nodes])
				break
			
			# move one step. Could implement softmax (probability) here if desired
			self.current = path[1]
			self.path_taken.append(self.current)
			
			steps += 1
			
		return self.path_taken
	
	def visualize_path(self):
		plt.figure(figsize=(10, 10))

		# draw grid background
		rows, cols = len(self.grid), len(self.grid[0])
		for r in range(rows):
			for c in range(cols):
				center = cols / 2
				y = rows - r
				y_offset = (1/6) * abs(c - center)

				if self.grid[r][c] == 1:
					color = "white"       # blocked
				else:
					color = "black"   # free
					
				plt.scatter(c, y + y_offset, c=color, s=20)

		# draw edges and nodes
		nx.draw_networkx_edges(self.graph, self.pos, alpha=1.0, width=1.0)
		nx.draw_networkx_nodes(self.graph, self.pos, node_size=10, node_color="black", alpha=0.4)

		# Draw path as red dots 
		# if self.path_taken:
		# 	xs = []
		# 	ys = []

		# 	for node in self.path_taken:
		# 		x, y = self.pos[node]
		# 		xs.append(x)
		# 		ys.append(y)

		# 	plt.scatter(xs, ys, color="red", s=25, label="Path")
		
		# Draw start as a green dot and goal as blue dot
		# start_x, start_y = self.pos[self.start]
		# plt.scatter(start_x, start_y, color="green", s=100, label="Start", zorder=5)
		# goal_x, goal_y = self.pos[self.goal]
		# plt.scatter(goal_x, goal_y, color="blue", s=100, label="Goal", zorder=5)
  

		plt.legend()
		plt.axis("equal")
		plt.axis("off")
		plt.show()
		
if __name__ == "__main__":
	# Setup
	start = (14, 1)
	goal = (14, 47)
	graph_loader = graphLoader()
	pathfinder = VisibilityPathfinder(graph_loader=graph_loader, start=start, goal=goal)
	# Run simulation 
	pathfinder.run_pathfinder()
	print(f"Pathfinder finished.\n\t Path: {pathfinder.path_taken}")
	
	# Visualize
	pathfinder.visualize_path()
	