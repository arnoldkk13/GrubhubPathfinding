import numpy as np 
from graph_loader import graphLoader
from visibility_pathfinder import VisibilityPathfinder
import matplotlib.pyplot as plt
import networkx as nx

from scipy.interpolate import splprep, splev

"""
Given a set of data points in the form x, y,
fit a cubic splines curve through points with a curvature constraint.

This curvature constraint must obey the following:
1) This must not have a sharpness value too great as the pathfinding robot 
   cannot follow in this case.
2) This must not intersect the map at any point when following the curve. This
   is the more technically challenging aspect of this fitting
"""

class CubicBSpline():
	"""
	B-splines provide smooth curves through control points without passing through them,
	except end points. This is done using Cubic polynomials.
	"""
		
	"""
	The Cubic B-Splines function allows for C^2 continuity and local control around
	points. This is very stable for vehicle routing and is a generalization of Bezier 
	curves. This is the primary algorithm used in this project
	"""
	@staticmethod
	def compute_spline(pos, path, smoothing=3.0, num_points=100):
		if len(path) < 3:
			return None

		# Convert nodes to world coordinates
		pts = np.array([pos[n] for n in path])
		x = pts[:, 0]
		y = pts[:, 1]

		# Fit parametric spline
		tck, u = splprep([x, y], s=smoothing, k=min(3, len(path)-1))

		u_fine = np.linspace(0, 1, num_points)
		x_f, y_f = splev(u_fine, tck)

		return np.vstack((x_f, y_f)).T

	@staticmethod 
	# Calculates the total distance of the spline curve
	def calculate_spline_distance(spline_path):
		if spline_path is None or len(spline_path) < 2:
			return 0.0
		
		diffs = np.diff(spline_path, axis=0)
		distances = np.sqrt(np.sum(diffs**2, axis=1))
		return np.sum(distances)
 
	@staticmethod
	def visualize_path(pathfinder):
		plt.figure(figsize=(10, 10))

		rows, cols = len(pathfinder.grid), len(pathfinder.grid[0])

		
		for r in range(rows):
			for c in range(cols):
				center = cols / 2
				y = rows - r
				y_offset = (1/6) * abs(c - center)

				color = "black" if pathfinder.grid[r][c] == 1 else "lightgrey"
				plt.scatter(c, y + y_offset, c=color, s=20)

		
		nx.draw_networkx_nodes(pathfinder.graph, pathfinder.pos,
							node_size=10,
							node_color="darkgrey",
							alpha=.5)

		
		if pathfinder.path_taken:
			xs = [pathfinder.pos[n][0] for n in pathfinder.path_taken]
			ys = [pathfinder.pos[n][1] for n in pathfinder.path_taken]

			plt.scatter(xs, ys, color="red", s=25, label="Discrete Path")

		
		if hasattr(pathfinder, "spline_path") and pathfinder.spline_path is not None:
			sx = pathfinder.spline_path[:, 0]
			sy = pathfinder.spline_path[:, 1]

			plt.plot(sx, sy, color="blue", linewidth=2, label="Spline Path")

		
		sx, sy = pathfinder.pos[pathfinder.start]
		gx, gy = pathfinder.pos[pathfinder.goal]

		plt.scatter(sx, sy, color="green", s=100, label="Start", zorder=5)
		plt.scatter(gx, gy, color="blue", s=100, label="Goal", zorder=5)

		plt.title(f"Spline Pathfinder with visibility {pathfinder.visibility_radius} using {pathfinder.method}")
		plt.legend()
		plt.axis("equal")
		plt.axis("off")
		plt.savefig(f"SplinePathfinder_{pathfinder.visibility_radius}_{pathfinder.method}.png", bbox_inches='tight')
		plt.show()
		plt.close('all')
  
	@staticmethod
	def get_known_grid_from_graph(known_nodes, rows, cols):
		grid = [[0 for _ in range(cols)] for _ in range(rows)]

		for (r, c) in known_nodes:
			grid[r][c] = 1
		return grid
  
	@staticmethod
	def visualize_known_graph(pathfinder):
		plt.figure(figsize=(10, 10))

		rows, cols = len(pathfinder.grid), len(pathfinder.grid[0])
		# draw grid with what the nodes see
		for r in range(rows):
			for c in range(cols):
				center = cols / 2
				y = rows - r
				y_offset = (1/6) * abs(c - center)

				node = (r, c)

				# unknown
				if node not in pathfinder.known_cells:
					color = "firebrick"
				# known
				else:
					if pathfinder.grid[r][c] == 1:
						color = "black"  # obstacle
					else:
						color = "lightgrey"    # free

				plt.scatter(c, y + y_offset, c=color, s=20)
		# Add labels for obstacles
		unknown_handle = plt.scatter([], [], c="lightgrey", s=20, label="Known Free Space")
		free_handle = plt.scatter([], [], c="black", s=20, label="Known Obstacle")
		obstacle_handle = plt.scatter([], [], c="firebrick", s=20, label="Unknown")

		plt.legend(handles=[unknown_handle, free_handle, obstacle_handle])

		# # Draw network known nodes
		# nx.draw_networkx_nodes(pathfinder.graph, pathfinder.pos,
		# 					node_size=10,
		# 					nodelist=list(pathfinder.known_nodes),
		# 					node_color="darkgrey",
		# 					alpha=.5)

		# draw discrete path through the node grid
		# if pathfinder.path_taken:
		# 	xs = [pathfinder.pos[n][0] for n in pathfinder.path_taken]
		# 	ys = [pathfinder.pos[n][1] for n in pathfinder.path_taken]

		# 	plt.scatter(xs, ys, color="red", s=25, label="Discrete Path")

		# draw spline
		if hasattr(pathfinder, "spline_path") and pathfinder.spline_path is not None:
			sx = pathfinder.spline_path[:, 0]
			sy = pathfinder.spline_path[:, 1]

			plt.plot(sx, sy, color="blue", linewidth=2, label="Spline Path")

		# draw start and end goal
		sx, sy = pathfinder.pos[pathfinder.start]
		gx, gy = pathfinder.pos[pathfinder.goal]

		plt.scatter(sx, sy, color="green", s=100, label="Start", zorder=5)
		plt.scatter(gx, gy, color="blue", s=100, label="Goal", zorder=5)

		plt.title(f"Visible path to robot (radius {pathfinder.visibility_radius}) using {pathfinder.method}")
		plt.legend()
		plt.axis("equal")
		plt.axis("off")
		plt.savefig(f"RobotVisiblePath_{pathfinder.method}.png", bbox_inches='tight')
		plt.show()
		plt.close('all')
 
	
 
if __name__ == "__main__":
	start = (14, 1)
	goal = (14, 47)
	graph_loader = graphLoader()
	pathfinder = VisibilityPathfinder(graph_loader=graph_loader, start=start, goal=goal, visibility_radius=2)
	# Run simulation 
	pathfinder.run_pathfinder()
	print(f"Pathfinder finished.\n\t Path: {pathfinder.path_taken}")

	spline_path = CubicBSpline.compute_spline(pathfinder.pos, pathfinder.path_taken)
	distance = CubicBSpline.calculate_spline_distance(spline_path)
	print(f"Spline path distance: {distance}")
	pathfinder.set_spline_path(spline_path)	
 
	print(f"Visualizing spline...")

	CubicBSpline.visualize_path(pathfinder)
	
	print(f"Visualizing grid seen by robot...")
	CubicBSpline.visualize_known_graph(pathfinder)
 
 
	