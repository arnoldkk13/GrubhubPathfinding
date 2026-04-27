from abc import ABC, abstractmethod

"""
This describes the base class for our pathfinding algorithms, which 
implement the search function differently. 
"""
class Pathfinder(ABC):
    
	def __init__(self):
		pass

	def is_destination(self):
		pass
    
	def is_source(self):
		pass

	def trace_path(cells):
		pass

	@abstractmethod
	def search(grid, source, destination):
		pass