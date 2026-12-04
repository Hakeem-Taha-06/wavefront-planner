"""Shared contract. Change only if the whole team agrees.

Map / value_map : list of equal-length lists of int (0 free, 1 obstacle, 2 goal).
Cells in code   : tuples (row, col), 0-based.
trajectory      : list of [row, column], 1-based, start to goal, both included.
"""

FREE = 0
OBSTACLE = 1
GOAL = 2

# (row change, column change), in the priority order given by the project.
DIRECTIONS = [
    (-1, 0), (0, 1), (1, 0), (0, -1),    # up, right, down, left
    (-1, 1), (1, 1), (1, -1), (-1, -1),  # up-right, down-right, down-left, up-left
]
