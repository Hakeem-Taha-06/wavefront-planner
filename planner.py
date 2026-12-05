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
    value_map = [list(row) for row in map]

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

    