"""Wavefront planner with 8-point connectivity. Owner: Person 2."""
from cell_queue import CellQueue
from common import DIRECTIONS, FREE, GOAL, OBSTACLE
from maps import EXAMPLE_MAP, EXAMPLE_START

def planner(map, start_row, start_column):
    """Plan a path from the start cell to the goal.

    Args:
        map: grid in the format in common.py. Must not be modified.
        start_row, start_column: 1-based start cell.

    Returns:
        value_map: new grid holding the wave values; unreachable free cells stay 0.
        trajectory: list of [row, column], 1-based, start to goal inclusive.
            Empty if the start is invalid (outside or on an obstacle) or no
            path exists. With no goal, value_map is a copy of map.
    """
    value_map = [[int(cell) for cell in row] for row in map]

    # an empty trajectory represents an invalid start or no path exists
    trajectory = []

    # 1-based to 0-based indexes 
    s_row, s_col = start_row - 1, start_column - 1 

    # validate the start, it should be inside the grid
    if not (0 <= s_row < len(value_map) and 0 <= s_col < len(value_map[0])):
        return value_map, trajectory
    # and it shouldn't be an obstacle
    if value_map[s_row][s_col] == OBSTACLE: 
        return value_map, trajectory
    
    frontier = CellQueue()

    # find the goal and add it to the queue
    for r_idx, row in enumerate(value_map):
        for c_idx, c in enumerate(row):
            if c == GOAL:
                frontier.enqueue((r_idx, c_idx))
                

    # if there is no goal, we also return early
    if frontier.is_empty(): return value_map, trajectory

    # dequeue the front as long as there are still nodes in the frontier
    while not frontier.is_empty():
        row, col = frontier.dequeue()
        # for each of the neighbours: 
        for n_row, n_col in _neighbours(map, row, col):
            # if we haven't visited it before 
            if value_map[n_row][n_col] == FREE:
                # then we assign the value of the current node + 1
                value_map[n_row][n_col] = value_map[row][col] + 1
                # we add the neighbour to the frontier
                frontier.enqueue((n_row, n_col))

    # after filling the value map, if the starting cell is FREE,
    # that means the goal is unreachable from it, 
    # so we return an empty trajectory
    if value_map[s_row][s_col] == FREE:
        return value_map, trajectory

    # walk back, starting from the start node
    # this also handles the case if the start is already on top of the goal
    # where we only append the starting node to the trajectory
    # this is how we chose to differentiate between an unreachable goal and this case
    trajectory.append([start_row, start_column])
    row, col = s_row, s_col
    # as long as we haven't reached the goal
    while not value_map[row][col] == GOAL:
        # we look at each neighbour, in priority order
        for n_row, n_col in _neighbours(map, row, col):
            # if its value is less than the current value by 1
            if value_map[n_row][n_col] == value_map[row][col] - 1:
                # we set the current node to that neighbour
                row, col = n_row, n_col
                # then add that node to the trajectory (1-based index)
                trajectory.append([row+1, col+1])
                # and stop looking at neighbours
                break
        # if the loop finishes without updating row and col, then it got stuck
        # this should never happen on a correctly filled map
        else:
            raise RuntimeError(f"stuck at {row},{col}, value {value_map[row][col]}")
    
    return value_map, trajectory

# iterator to find the neighbours of a given cell in the order of priority
def _neighbours(map, row, col):
    for r_dir, c_dir in DIRECTIONS:
        r, c = row + r_dir, col + c_dir
        if 0 <= r < len(map) and 0 <= c < len(map[0]):
            yield r, c

# so that i can test quickly by running this file directly
if __name__ == "__main__":
    value_map, trajectory = planner(EXAMPLE_MAP, EXAMPLE_START[0], EXAMPLE_START[1])
    
    # visualization
    print("Value Map:")
    for row in value_map:
        for n in row:
            print(f"{n:2}-", end="")
        print("")

    print("Trajectory: ")
    for pair in trajectory:
        print(f"({pair[0]},{pair[1]})")

    
# ---------------------------------------------------------------------------
# STRESS TEST (kept as a comment, as the assignment allows).
# The full version, with all test cases, is in tests.py.
# It compares every cell of value_map with a simple BFS on 200 random maps
# and checks that each trajectory is valid, optimal and follows the
# neighbour priority. Result: 200/200 maps matched.
#
# import copy, random
#
# PRIORITY = [(-1, 0), (0, 1), (1, 0), (0, -1),
#             (-1, 1), (1, 1), (1, -1), (-1, -1)]
#
# def reference_bfs(grid):
#     rows, cols = len(grid), len(grid[0])
#     values = [list(row) for row in grid]
#     queue = [(r, c) for r in range(rows) for c in range(cols) if grid[r][c] == 2]
#     head = 0
#     while head < len(queue):
#         r, c = queue[head]
#         head += 1
#         for dr, dc in PRIORITY:
#             nr, nc = r + dr, c + dc
#             if 0 <= nr < rows and 0 <= nc < cols and values[nr][nc] == 0:
#                 values[nr][nc] = values[r][c] + 1
#                 queue.append((nr, nc))
#     return values
#
# def stress_test(count=200, seed=2026):
#     rng = random.Random(seed)
#     for i in range(count):
#         rows, cols = rng.randint(1, 25), rng.randint(1, 25)
#         density = rng.choice([0.0, 0.1, 0.25, 0.4, 0.6])
#         grid = [[1 if rng.random() < density else 0 for _ in range(cols)]
#                 for _ in range(rows)]
#         for _ in range(rng.choice([0, 1, 1, 1, 1, 2, 3])):
#             grid[rng.randrange(rows)][rng.randrange(cols)] = 2
#         start = (rng.randint(0, rows + 1), rng.randint(0, cols + 1))
#         before = copy.deepcopy(grid)
#         value_map, trajectory = planner(grid, *start)
#         assert grid == before, f"map {i}: input changed"
#         inside = 1 <= start[0] <= rows and 1 <= start[1] <= cols
#         has_goal = any(2 in row for row in grid)
#         if not inside or grid[start[0] - 1][start[1] - 1] == 1 or not has_goal:
#             assert value_map == grid and trajectory == [], f"map {i}: invalid input"
#             continue
#         expected = reference_bfs(grid)
#         assert value_map == expected, f"map {i}: value_map differs from BFS"
#         if expected[start[0] - 1][start[1] - 1] == 0:
#             assert trajectory == [], f"map {i}: unreachable goal needs []"
#             continue
#         assert trajectory[0] == list(start), f"map {i}: wrong first node"
#         assert grid[trajectory[-1][0] - 1][trajectory[-1][1] - 1] == 2
#         assert len(trajectory) == value_map[start[0] - 1][start[1] - 1] - 1
#         for (r, c), (nr, nc) in zip(trajectory, trajectory[1:]):
#             assert (nr - r, nc - c) in PRIORITY, f"map {i}: not a neighbour"
#             assert value_map[nr - 1][nc - 1] == value_map[r - 1][c - 1] - 1
#             first = next((r + dr, c + dc) for dr, dc in PRIORITY
#                          if 1 <= r + dr <= rows and 1 <= c + dc <= cols
#                          and value_map[r + dr - 1][c + dc - 1]
#                              == value_map[r - 1][c - 1] - 1)
#             assert [nr, nc] == list(first), f"map {i}: priority not followed"
#     print(f"stress test: {count}/{count} random maps passed")
#
# stress_test()
