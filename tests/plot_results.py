"""Save trajectory plots for the testing report. Owner: Yomna Sabry.

Run from the project folder:

    python tests/plot_results.py

Writes report/trajectory_pdf_map.png and report/trajectory_big_maze.png.
Uses the PDF map typed into tests/test_planner.py, not maps.py
(maps.py has typos, see report/testing.md).
"""
import os
import sys

import matplotlib
matplotlib.use("Agg")  # write files only, no window
import matplotlib.pyplot as plt
from matplotlib.colors import ListedColormap

TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_DIR = os.path.dirname(TESTS_DIR)
sys.path.insert(0, PROJECT_DIR)
sys.path.insert(0, TESTS_DIR)

from maze_loader import load_maze  # noqa: E402
from planner import planner  # noqa: E402
from test_planner import MAZE_PATH, MAZE_START, PDF_MAP, PDF_START  # noqa: E402

# colour index per cell: 0 free, 1 obstacle, 2 goal, 3 path, 4 start
COLOURS = ListedColormap(["white", "#000080", "#80ff80", "#800000", "#0080ff"])


def save_plot(grid, start, title, path, cell_size):
    value_map, trajectory = planner(grid, *start)
    picture = [[2 if v == 2 else (1 if v == 1 else 0) for v in row] for row in grid]
    for row, col in trajectory[1:-1]:
        picture[row - 1][col - 1] = 3
    picture[start[0] - 1][start[1] - 1] = 4

    rows, cols = len(grid), len(grid[0])
    fig, ax = plt.subplots(figsize=(cols * cell_size, rows * cell_size + 0.6))
    ax.imshow(picture, cmap=COLOURS, vmin=0, vmax=4, interpolation="nearest")
    ax.set_title(f"{title}\nstart {list(start)}, {len(trajectory)} nodes", fontweight="bold")
    ax.set_xticks([])
    ax.set_yticks([])
    fig.tight_layout()
    fig.savefig(path, dpi=150)
    plt.close(fig)
    print("saved", os.path.relpath(path, PROJECT_DIR), "-", len(trajectory), "nodes")


def main():
    report_dir = os.path.join(PROJECT_DIR, "report")
    save_plot(PDF_MAP, PDF_START, "Trajectory Map: PDF example",
              os.path.join(report_dir, "trajectory_pdf_map.png"), cell_size=0.3)
    save_plot(load_maze(MAZE_PATH), MAZE_START, "Trajectory Map: big maze",
              os.path.join(report_dir, "trajectory_big_maze.png"), cell_size=0.04)


if __name__ == "__main__":
    main()
