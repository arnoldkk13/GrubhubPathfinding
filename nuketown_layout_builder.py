import pygame 
import networkx as nx 
import math 
import matplotlib.pyplot as plt 


ROWS, COLS = 20, 50
CELL_SIZE = 15

WIDTH = COLS * CELL_SIZE
HEIGHT = ROWS * CELL_SIZE

WHITE = (255, 255, 255)
BLACK = (0, 0, 0)
GRAY  = (200, 200, 200)

pygame.init()
screen = pygame.display.set_mode((WIDTH, HEIGHT))
pygame.display.set_caption("Grid Editor")

grid = [[0 for _ in range(COLS)] for _ in range(ROWS)]

# Draw obstacles by clicking using this function 
def draw():
	screen.fill(WHITE)

	for y in range(ROWS):
		for x in range(COLS):
			rect = pygame.Rect(x*CELL_SIZE, y*CELL_SIZE, CELL_SIZE, CELL_SIZE)

			if grid[y][x] == 1:
				pygame.draw.rect(screen, BLACK, rect)

			pygame.draw.rect(screen, GRAY, rect, 1)

	pygame.display.flip()

running = True
while running:
	draw()

	for event in pygame.event.get():
		if event.type == pygame.QUIT:
			running = False
		
		# Save grid
		if event.type == pygame.KEYDOWN:
			if event.key == pygame.K_s:
				with open("grid.txt", "w") as f:
					for row in grid:
						f.write(" ".join(map(str, row)) + "\n")
						print("Saved Layout!")
		
			elif event.key == pygame.K_l:
				with open("grid.txt") as f:
					grid = [list(map(int, line.split())) for line in f]
					print("Loaded Layout!")
	if event.type == pygame.MOUSEBUTTONDOWN:
		mx, my = event.pos
		x, y = mx // CELL_SIZE, my // CELL_SIZE

		if 0 <= x < COLS and 0 <= y < ROWS:
			if event.button == 1:  # left
				grid[y][x] = 1
			elif event.button == 3:  # right
				grid[y][x] = 0
			elif event.button == 2:  # middle
				grid[y][x] = 1 - grid[y][x]

pygame.quit()