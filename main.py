"""Run both required cases: the PDF example and the big maze.

    python main.py          print the results and show the plots in windows
    python main.py --save   print the results and save every figure to report/
                            (trajectory maps, heatmaps and wave animations)

A normal run writes no files, so it never changes the committed report images.
"""
import os
import sys

from maps import EXAMPLE_MAP, EXAMPLE_START, MAZE_START
from maze_loader import load_maze
from planner import planner
from visualize import (SMALL_MAP_LIMIT, animate_wavefront, plot_heatmap,
                       plot_result, print_result)

HERE = os.path.dirname(os.path.abspath(__file__))
REPORT_DIR = os.path.join(HERE, "report")


def run(grid, start, title, name, save):
    """Plan one map, print the result, then show or save its figures.

    name is the file name stem used in report/, e.g. "pdf_map".
    """
    value_map, trajectory = planner(grid, *start)
    rows = len(grid)
    cols = len(grid[0]) if rows else 0
    # Print the full value_map only where it fits on screen (the small
    # PDF example); for the big maze the numbers would flood the terminal.
    if rows <= SMALL_MAP_LIMIT and cols <= SMALL_MAP_LIMIT:
        print_result(value_map, trajectory)
    else:
        print(f"{title}: {rows}x{cols} map, trajectory has {len(trajectory)} points")

    def path_for(kind, extension="png"):
        return os.path.join(REPORT_DIR, f"{kind}_{name}.{extension}") if save else None

    # start is passed too, so it is still marked when the trajectory is empty
    subtitle = f"start {list(start)}, {len(trajectory)} points"
    figures = [
        (plot_result, (grid, trajectory, f"Trajectory Map: {title}\n{subtitle}"),
         {"value_map": value_map, "start": list(start)}, path_for("trajectory")),
        (plot_heatmap, (value_map, trajectory, f"Wave Value Heatmap: {title}\n{subtitle}"),
         {"start": list(start)}, path_for("heatmap")),
    ]
    for draw, args, options, save_path in figures:
        draw(*args, save_path=save_path, **options)
        if save_path:
            print("saved", os.path.relpath(save_path, HERE))

    if save:  # animations are only written to files, never shown
        gif_path = path_for("wavefront", "gif")
        animate_wavefront(value_map, trajectory, f"Wavefront: {title}", gif_path)
        print("saved", os.path.relpath(gif_path, HERE))


def main():
    save = "--save" in sys.argv
    run(EXAMPLE_MAP, EXAMPLE_START, "PDF example", "pdf_map", save)
    try:
        maze = load_maze(os.path.join(HERE, "maze.mat"))
    except (NotImplementedError, FileNotFoundError) as error:
        print("Skipping maze:", error)
        return
    print()
    run(maze, MAZE_START, "big maze", "big_maze", save)
    if not save:
        print("\nTip: run 'python main.py --save' to write all figures to report/.")


if __name__ == "__main__":
    main()
