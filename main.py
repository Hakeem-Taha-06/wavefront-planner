"""Run both required cases. Owner: Person 3."""
from maps import EXAMPLE_MAP, EXAMPLE_START, MAZE_START
from maze_loader import load_maze
from planner import planner
from visualize import plot_result, print_result


def run(grid, start, title):
    value_map, trajectory = planner(grid, *start)
    print_result(value_map, trajectory)
    plot_result(grid, trajectory, title)


def main():
    run(EXAMPLE_MAP, EXAMPLE_START, "Example map")
    try:
        maze = load_maze("maze.mat")
    except (NotImplementedError, FileNotFoundError) as error:
        print("Skipping maze:", error)
        return
    run(maze, MAZE_START, "Big maze")


if __name__ == "__main__":
    main()
