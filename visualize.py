"""Plotting and printing: trajectory map, value heatmap, wave animation."""
import os

import matplotlib.pyplot as plt
import numpy as np
from matplotlib import colormaps
from matplotlib.animation import FuncAnimation, PillowWriter
from matplotlib.colors import ListedColormap
from matplotlib.lines import Line2D
from matplotlib.patches import Patch, Rectangle
from matplotlib.ticker import MaxNLocator

from common import FREE, GOAL, OBSTACLE

# Display code per cell: 0 free, 1 obstacle, 2 goal, 3 path, 4 start.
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


# ------------------------------------------------------------- heatmap
# Wave values use one warm scale, light (near the goal) to dark red (far).
# The lightest 15% of YlOrRd is cut off, so the cells next to the goal do not
# look like the white "never reached" cells.
HEAT_COLOURS = ListedColormap(colormaps["YlOrRd"](np.linspace(0.15, 1.0, 256)))
WALL_COLOUR = "#4a4a4a"      # neutral grey: walls are not values
UNREACHED_COLOUR = "white"   # free cells the wave never reached (value 0)
PATH_COLOUR = "#1757ac"      # blue line, stands out on yellow and on red
START_COLOUR = "#0080ff"
GOAL_COLOUR = "#80ff80"


def _wave_layers(value_map):
    """Split value_map into a background layer and a value layer.

    background: 0 for free cells, 1 for walls (drawn grey).
    values: the wave value of each reached cell, NaN elsewhere, so only
    reached cells get a colour from the heat scale.
    """
    grid = np.array(value_map, dtype=float)
    background = (grid == OBSTACLE).astype(float)
    values = np.where(grid >= GOAL, grid, np.nan)
    return background, values


def _draw_markers(ax, trajectory, goals, big_map, path=True, start=None):
    """Draw the path, then the start and goal markers on top.

    The start is the first trajectory point. When the trajectory is empty,
    the optional start ([row, column], 1-based) is marked instead.

    Big map: the path is a line through the cells and the markers sit on
    the cells. Small map: the numbers inside the cells must stay readable,
    so the path cells get a blue outline and the markers sit in the
    top-left corner of their cell.
    """
    if trajectory and path:
        if big_map:
            cols = [point[1] - 1 for point in trajectory]
            rows = [point[0] - 1 for point in trajectory]
            ax.plot(cols, rows, color="white", linewidth=3,
                    solid_capstyle="round", zorder=4)
            ax.plot(cols, rows, color=PATH_COLOUR, linewidth=1.6,
                    solid_capstyle="round", zorder=5)
        else:
            for point in trajectory:
                ax.add_patch(Rectangle((point[1] - 1.42, point[0] - 1.42), 0.84, 0.84,
                                       fill=False, edgecolor=PATH_COLOUR,
                                       linewidth=2.5, zorder=5))
    shift = 0 if big_map else -0.27      # small map: top-left corner of the cell
    marker = 110 if big_map else 45
    start_point = trajectory[0] if trajectory else start
    rows_count, cols_count = ax.images[0].get_array().shape
    if start_point is not None and (0 < start_point[0] <= rows_count
                                    and 0 < start_point[1] <= cols_count):
        ax.scatter([start_point[1] - 1 + shift], [start_point[0] - 1 + shift],
                   s=marker, c=START_COLOUR, edgecolors="black", linewidths=0.8,
                   zorder=6)
    if goals:
        ax.scatter([c + shift for _, c in goals], [r + shift for r, _ in goals],
                   s=marker, c=GOAL_COLOUR, edgecolors="black", linewidths=0.8,
                   zorder=6)


def _heat_legend(ax, big_map):
    """Legend under the plot, so no meaning depends on colour alone."""
    path_handle = (Line2D([], [], color=PATH_COLOUR, linewidth=2) if big_map else
                   Patch(facecolor="none", edgecolor=PATH_COLOUR, linewidth=2))
    handles = [
        Line2D([], [], marker="o", linestyle="none", markersize=8,
               markerfacecolor=START_COLOUR, markeredgecolor="black"),
        Line2D([], [], marker="o", linestyle="none", markersize=8,
               markerfacecolor=GOAL_COLOUR, markeredgecolor="black"),
        path_handle,
        Patch(facecolor=WALL_COLOUR),
        Patch(facecolor=UNREACHED_COLOUR, edgecolor="#9e9e9e"),
    ]
    labels = ["start", "goal", "trajectory", "obstacle", "not reached"]
    ax.legend(handles, labels, loc="upper center", bbox_to_anchor=(0.5, -0.01),
              ncol=5, frameon=False, fontsize=9)


def plot_heatmap(value_map, trajectory, title="Wave Value Heatmap", save_path=None,
                 start=None):
    """Colour every reached cell by its wave value, with the path on top.

    Light yellow = close to the goal, dark red = far from it. Walls are
    grey and cells the wave never reached stay white. On small maps the value
    is also written inside each cell.

    Args:
        value_map: grid returned by planner (1 wall, 2 goal, 0 unreached).
        trajectory: list of [row, column], 1-based. May be empty.
        title: figure title.
        save_path: when given, save the figure there; otherwise show it.
        start: optional [row, column], 1-based. Marks the start even when
            the trajectory is empty (invalid start or goal unreachable).
    """
    rows = len(value_map)
    cols = len(value_map[0]) if rows else 0
    if not rows or not cols:
        return
    background, values = _wave_layers(value_map)
    goals = [(r, c) for r in range(rows) for c in range(cols) if value_map[r][c] == GOAL]
    big_map = max(rows, cols) > SMALL_MAP_LIMIT

    longest = max(rows, cols)
    cell_size = 0.45 if not big_map else 12.0 / longest
    fig, ax = plt.subplots(figsize=(cols * cell_size + 1.6, rows * cell_size + 0.6))
    ax.imshow(background, cmap=ListedColormap([UNREACHED_COLOUR, WALL_COLOUR]),
              vmin=0, vmax=1, interpolation="nearest")
    image = ax.imshow(values, cmap=HEAT_COLOURS, interpolation="nearest")

    reached = not np.isnan(values).all()  # False when the map has no goal
    if not big_map:
        # thin white gaps between cells, and the value inside each one
        ax.set_xticks([x - 0.5 for x in range(1, cols)], minor=True)
        ax.set_yticks([y - 0.5 for y in range(1, rows)], minor=True)
        ax.grid(which="minor", color="white", linewidth=1.2)
        low, high = (np.nanmin(values), np.nanmax(values)) if reached else (0, 0)
        for r_idx in range(rows):
            for c_idx in range(cols):
                value = value_map[r_idx][c_idx]
                if value >= GOAL:
                    share = (value - low) / (high - low) if high > low else 0
                    ax.text(c_idx, r_idx, str(value), ha="center", va="center",
                            fontsize=8, color="white" if share > 0.55 else "black")

    _draw_markers(ax, trajectory, goals, big_map, start=start)
    _heat_legend(ax, big_map)

    bar = fig.colorbar(image, ax=ax, fraction=0.035, pad=0.02)
    bar.ax.yaxis.set_major_locator(MaxNLocator(integer=True))  # values are whole numbers
    bar.set_label("wave value (2 = goal, +1 per step away)")
    ax.set_xticks([])
    ax.set_yticks([])
    ax.tick_params(length=0, which="both")
    ax.set_title(title, fontsize=14, fontweight="bold", pad=10)
    plt.tight_layout()
    _finish_plot(fig, save_path)


# ----------------------------------------------------------- animation
def animate_wavefront(value_map, trajectory, title, save_path, max_frames=90, fps=12):
    """Save a GIF of the wave spreading out from the goal, then the path.

    Frame k colours every cell whose value is at most k, so the wave grows
    one ring at a time. Large maps skip rings to stay under max_frames.
    The last frames draw the trajectory from the start to the goal.
    """
    rows = len(value_map)
    cols = len(value_map[0]) if rows else 0
    if not rows or not cols:
        return
    background, values = _wave_layers(value_map)
    if np.isnan(values).all():  # no goal, so the wave never started
        return
    goals = [(r, c) for r in range(rows) for c in range(cols) if value_map[r][c] == GOAL]
    big_map = max(rows, cols) > SMALL_MAP_LIMIT
    low, high = int(np.nanmin(values)), int(np.nanmax(values))

    stride = max(1, -(-(high - low + 1) // max_frames))   # ceiling division
    levels = list(range(low, high + 1, stride))
    if levels[-1] != high:
        levels.append(high)
    path_frames = 12 if trajectory else 0
    hold_frames = fps * 2                                   # pause on the result

    longest = max(rows, cols)
    cell_size = 0.32 if not big_map else 6.0 / longest
    fig, ax = plt.subplots(figsize=(cols * cell_size, rows * cell_size + 0.5))
    ax.imshow(background, cmap=ListedColormap([UNREACHED_COLOUR, WALL_COLOUR]),
              vmin=0, vmax=1, interpolation="nearest")
    image = ax.imshow(np.full_like(values, np.nan), cmap=HEAT_COLOURS,
                      vmin=low, vmax=high, interpolation="nearest")
    # no numbers in the animation, so the markers can sit in the cell centre
    _draw_markers(ax, trajectory, goals, big_map=True, path=False)
    cols_path = [point[1] - 1 for point in trajectory]
    rows_path = [point[0] - 1 for point in trajectory]
    halo, = ax.plot([], [], color="white", linewidth=3, zorder=4)
    line, = ax.plot([], [], color=PATH_COLOUR, linewidth=1.8, zorder=5)
    ax.set_xticks([])
    ax.set_yticks([])
    # two-line title from the start, so tight_layout leaves room for it
    heading = ax.set_title(f"{title}\nwave value {low}", fontsize=11, fontweight="bold")
    plt.tight_layout()

    def draw(frame):
        if frame < len(levels):
            level = levels[frame]
            image.set_data(np.where(values <= level, values, np.nan))
            heading.set_text(f"{title}\nwave value {level}")
        elif frame < len(levels) + path_frames:
            image.set_data(values)
            shown = len(trajectory) * (frame - len(levels) + 1) // path_frames
            halo.set_data(cols_path[:shown], rows_path[:shown])
            line.set_data(cols_path[:shown], rows_path[:shown])
            heading.set_text(f"{title}\ntrajectory: {len(trajectory)} points")
        return image, halo, line, heading

    frames = len(levels) + path_frames + hold_frames
    animation = FuncAnimation(fig, draw, frames=frames, blit=False)
    directory = os.path.dirname(save_path)
    if directory:
        os.makedirs(directory, exist_ok=True)
    animation.save(save_path, writer=PillowWriter(fps=fps), dpi=100)
    plt.close(fig)
