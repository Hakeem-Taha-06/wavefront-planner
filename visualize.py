"""Plotting and printing. Owner: Person 3 (Mahmoud Mazen)."""
import os

import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap

from common import FREE, GOAL, OBSTACLE

# Display code per cell: 0 free, 1 obstacle, 2 goal, 3 path, 4 start.
# Same colours as tests/plot_results.py, so both scripts draw the same maps.
COLOURS = ListedColormap(["white", "#000080", "#80ff80", "#800000", "#0080ff"])

# Wave values are printed inside the cells only on maps this small.
SMALL_MAP_LIMIT = 25


def _finish_plot(fig, save_path):
    """Save the figure and close it, or show it when no path is given."""
    if save_path:
        directory = os.path.dirname(save_path)
        if directory:
            os.makedirs(directory, exist_ok=True)
        fig.savefig(save_path, dpi=200, bbox_inches="tight")
        plt.close(fig)
    else:
        plt.show()


def plot_result(map, trajectory, title="Trajectory Map", save_path=None,
                value_map=None, start=None):
    """Plot obstacles, free cells, start, goal and path.

    Args:
        map: grid in the format in common.py (0 free, 1 obstacle, 2 goal).
        trajectory: list of [row, column], 1-based, start to goal inclusive.
            May be empty (invalid start or no path); the map is still drawn.
        title: figure title.
        save_path: when given, save the figure there and close it;
            otherwise show the figure.
        value_map: optional wave values to print inside the cells.
            Only shown on small maps, where they stay readable.
        start: optional [row, column], 1-based. When the trajectory is
            empty, the start cell is still marked with this coordinates.
    """
    rows = len(map)
    cols = len(map[0]) if rows else 0

    if not rows or not cols:
        fig, ax = plt.subplots()
        ax.set_title(title, fontsize=14, fontweight="bold", pad=10)
        ax.axis("off")
        _finish_plot(fig, save_path)
        return

    # Build the display grid: free / obstacle / goal, then overlay the path.
    # The goal keeps its own colour, the first trajectory point is the start.
    # With an empty trajectory, fall back to the optional start coordinates.
    picture = [[OBSTACLE if cell == OBSTACLE else (GOAL if cell == GOAL else FREE)
                for cell in row] for row in map]
    points = list(trajectory or [])
    if not points and start is not None:
        points = [start]
    for index, point in enumerate(points):
        r_idx, c_idx = point[0] - 1, point[1] - 1  # 1-based to 0-based
        if 0 <= r_idx < rows and 0 <= c_idx < cols and picture[r_idx][c_idx] != GOAL:
            picture[r_idx][c_idx] = 4 if index == 0 else 3

    # One size that works for both maps: about 0.45 inch per cell on small
    # maps, and a fixed overall size on large ones (e.g. the 242x242 maze).
    longest = max(rows, cols)
    cell_size = 0.45 if longest <= SMALL_MAP_LIMIT else 12.0 / longest
    fig, ax = plt.subplots(figsize=(cols * cell_size, rows * cell_size + 0.6))
    ax.imshow(picture, cmap=COLOURS, vmin=0, vmax=4, interpolation="nearest")

    if rows <= SMALL_MAP_LIMIT and cols <= SMALL_MAP_LIMIT:
        ax.set_xticks([x - 0.5 for x in range(1, cols)], minor=True)
        ax.set_yticks([y - 0.5 for y in range(1, rows)], minor=True)
        ax.grid(which="minor", color="black", linestyle="-", linewidth=0.5)
        if value_map is not None:
            for r_idx, row in enumerate(value_map):
                for c_idx, value in enumerate(row):
                    if r_idx < rows and c_idx < cols:
                        text_color = "white" if picture[r_idx][c_idx] in (1, 3, 4) else "black"
                        ax.text(c_idx, r_idx, str(value), ha="center", va="center",
                                color=text_color, fontsize=8)
    else:
        # On a large map one cell is invisible, so mark start and goal
        # with a dot that stays visible at any size.
        start_point = None
        if trajectory:
            start_point = trajectory[0]
        elif start is not None:
            start_point = start
        if start_point is not None:
            r_idx, c_idx = start_point[0] - 1, start_point[1] - 1
            if 0 <= r_idx < rows and 0 <= c_idx < cols:
                ax.scatter([c_idx], [r_idx], s=110, c="#0080ff",
                           edgecolors="black", linewidths=0.8, zorder=6)
        for r_idx, row in enumerate(map):
            for c_idx, cell in enumerate(row):
                if cell == GOAL:
                    ax.scatter([c_idx], [r_idx], s=110, c="#80ff80",
                               edgecolors="black", linewidths=0.8, zorder=6)

    ax.set_xticks([])
    ax.set_yticks([])
    ax.tick_params(length=0)
    ax.set_title(title, fontsize=14, fontweight="bold", pad=10)

    plt.tight_layout()
    _finish_plot(fig, save_path)


def print_result(value_map, trajectory):
    """Print both results in the layout shown in the project PDF."""
    print("value_map =")
    values = [value for row in value_map for value in row]
    width = max([3] + [len(str(value)) for value in values])
    for row in value_map:
        print(" ".join(f"{value:>{width}}" for value in row))

    print("\ntrajectory =")
    if not trajectory:
        print("[]")
    else:
        for step in trajectory:
            print(f"{step[0]:>3} {step[1]:>3}")
