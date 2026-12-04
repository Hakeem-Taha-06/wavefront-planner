"""Wavefront planner with 8-point connectivity. Owner: Person 2."""
from cell_queue import CellQueue
from common import DIRECTIONS, FREE, GOAL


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
    trajectory = []
    # TODO: validate the start, spread the wave from the goal, follow it back.
    return value_map, trajectory
