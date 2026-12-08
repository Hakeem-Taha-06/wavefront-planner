"""Run both required cases. Owner: Person 3 (Mahmoud Mazen)."""
import os

from maps import EXAMPLE_MAP, EXAMPLE_START, MAZE_START
from maze_loader import load_maze
from planner import planner
from visualize import SMALL_MAP_LIMIT, plot_result, print_result

HERE = os.path.dirname(os.path.abspath(__file__))
REPORT_DIR = os.path.join(HERE, "report")


def run(grid, start, title, save_path=None):
    value_map, trajectory = planner(grid, *start)
    rows = len(grid)
    cols = len(grid[0]) if rows else 0
    # Print the full value_map only where it fits on screen (the small
    # PDF example); for the big maze the numbers would flood the terminal.
    if rows <= SMALL_MAP_LIMIT and cols <= SMALL_MAP_LIMIT:
        print_result(value_map, trajectory)
    else:
        print(f"trajectory length: {len(trajectory)} steps")
    full_title = f"{title}\nstart {list(start)}, {len(trajectory)} nodes"
    plot_result(grid, trajectory, full_title,
                save_path=save_path, value_map=value_map, start=list(start))


def main():
    run(EXAMPLE_MAP, EXAMPLE_START, "Trajectory Map: PDF example",
        save_path=os.path.join(REPORT_DIR, "trajectory_pdf_map.png"))
    try:
        maze = load_maze(os.path.join(HERE, "maze.mat"))
    except (NotImplementedError, FileNotFoundError) as error:
        print("Skipping maze:", error)
        return
    run(maze, MAZE_START, "Trajectory Map: big maze",
        save_path=os.path.join(REPORT_DIR, "trajectory_big_maze.png"))


if __name__ == "__main__":
    main()
