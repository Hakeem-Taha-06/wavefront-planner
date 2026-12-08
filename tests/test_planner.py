"""Tests for planner.py. Owner: Yomna Sabry.

Plain Python, no pytest. Run from the project folder:

    python tests/test_planner.py            # all cases + stress test + timing
    python tests/test_planner.py --quick    # all cases + stress test, no timing

Conventions checked (taken from planner.py and common.py):
    - start_row, start_column are 1-based.
    - trajectory is a list of [row, column], 1-based, start to goal inclusive.
    - invalid start (outside the map or on an obstacle) or no goal:
      value_map is an unfilled copy of the map, trajectory is [].
    - goal unreachable: value_map is filled, the start cell stays 0,
      trajectory is [].

Every reference value in this file is computed independently of the
planner code (own neighbour order, own BFS, own map transcription).
"""
import copy
import os
import random
import sys
import time

# Make the project folder importable when running "python tests/test_planner.py".
PROJECT_DIR = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, PROJECT_DIR)

from planner import planner  # noqa: E402

FREE, OBSTACLE, GOAL = 0, 1, 2

# Priority order from the project PDF:
# up, right, down, left, up-right, down-right, down-left, up-left.
# Written here again on purpose, so the test does not trust common.py.
PRIORITY = [(-1, 0), (0, 1), (1, 0), (0, -1),
            (-1, 1), (1, 1), (1, -1), (-1, -1)]


# ---------------------------------------------------------------------------
# Reference data typed in from the project PDF (page 1 and page 2).
# ---------------------------------------------------------------------------

PDF_MAP_TEXT = """
1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1
1 0 0 0 0 0 1 1 0 0 0 0 0 0 1 1 0 0 0 1
1 0 0 0 0 0 1 1 0 0 0 0 0 0 1 1 0 2 0 1
1 0 0 0 0 0 0 0 0 0 0 0 0 0 1 1 0 0 0 1
1 0 0 0 0 0 0 0 0 0 0 0 0 0 1 1 0 0 0 1
1 0 0 0 0 0 0 0 0 0 0 0 0 0 1 1 0 0 0 1
1 0 0 0 1 1 1 1 1 0 0 0 0 0 1 1 0 0 0 1
1 0 0 0 1 1 1 1 1 0 0 0 0 0 0 0 0 0 0 1
1 0 0 0 0 0 0 1 1 0 0 0 0 0 0 0 0 0 0 1
1 0 0 0 0 0 0 1 1 0 0 0 0 0 0 0 0 0 0 1
1 0 0 0 0 0 0 0 0 0 0 0 0 0 1 0 0 0 0 1
1 0 0 0 0 0 0 0 0 0 0 0 0 1 1 0 0 0 0 1
1 0 0 0 0 0 0 0 0 0 0 0 1 1 1 0 0 0 0 1
1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1 1
"""

PDF_VALUE_MAP_TEXT = """
1  1  1  1  1  1  1  1  1  1  1  1  1  1  1  1  1  1  1  1
1 21 20 19 18 18  1  1 14 14 14 14 14 14  1  1  3  3  3  1
1 21 20 19 18 17  1  1 14 13 13 13 13 13  1  1  3  2  3  1
1 21 20 19 18 17 16 15 14 13 12 12 12 12  1  1  3  3  3  1
1 21 20 19 18 17 16 15 14 13 12 11 11 11  1  1  4  4  4  1
1 21 20 19 18 17 16 15 14 13 12 11 10 10  1  1  5  5  5  1
1 21 20 19  1  1  1  1  1 13 12 11 10  9  1  1  6  6  6  1
1 21 20 19  1  1  1  1  1 13 12 11 10  9  8  7  7  7  7  1
1 21 20 19 18 17 17  1  1 13 12 11 10  9  8  8  8  8  8  1
1 21 20 19 18 17 16  1  1 13 12 11 10  9  9  9  9  9  9  1
1 21 20 19 18 17 16 15 14 13 12 11 10 10  1 10 10 10 10  1
1 21 20 19 18 17 16 15 14 13 12 11 11  1  1 11 11 11 11  1
1 21 20 19 18 17 16 15 14 13 12 12  1  1  1 12 12 12 12  1
1  1  1  1  1  1  1  1  1  1  1  1  1  1  1  1  1  1  1  1
"""

# The example trajectory printed in the PDF (one of several optimal ones).
PDF_TRAJECTORY = [
    [13, 2], [13, 3], [13, 4], [13, 5], [13, 6], [13, 7], [13, 8], [13, 9],
    [13, 10], [13, 11], [12, 12], [11, 13], [10, 14], [9, 15], [8, 16],
    [7, 17], [6, 17], [5, 17], [4, 17], [3, 18],
]


def parse_grid(text):
    """Turn a block of space-separated numbers into a list of rows."""
    return [[int(v) for v in line.split()] for line in text.strip().splitlines()]


PDF_MAP = parse_grid(PDF_MAP_TEXT)
PDF_VALUE_MAP = parse_grid(PDF_VALUE_MAP_TEXT)
PDF_START = (13, 2)

MAZE_PATH = os.path.join(PROJECT_DIR, "maze.mat")
MAZE_START = (45, 4)


# ---------------------------------------------------------------------------
# Independent helpers
# ---------------------------------------------------------------------------

def reference_bfs(grid):
    """Simple multi-source BFS from every goal cell, 8-connectivity.

    Same output format as the planner: goal = 2, each step adds 1,
    obstacles stay 1, unreachable free cells stay 0.
    Uses a Python list plus a read index as the queue (no deque).
    """
    rows, cols = len(grid), len(grid[0])
    values = [list(row) for row in grid]
    queue = [(r, c) for r in range(rows) for c in range(cols) if grid[r][c] == GOAL]
    head = 0
    while head < len(queue):
        r, c = queue[head]
        head += 1
        for dr, dc in PRIORITY:
            nr, nc = r + dr, c + dc
            if 0 <= nr < rows and 0 <= nc < cols and values[nr][nc] == FREE:
                values[nr][nc] = values[r][c] + 1
                queue.append((nr, nc))
    return values


def first_diff(a, b):
    """Return a short text naming the first cell where two grids differ."""
    if len(a) != len(b):
        return f"row count {len(a)} != {len(b)}"
    for r in range(len(a)):
        if len(a[r]) != len(b[r]):
            return f"row {r + 1} length {len(a[r])} != {len(b[r])}"
        for c in range(len(a[r])):
            if a[r][c] != b[r][c]:
                return f"cell ({r + 1},{c + 1}) got {a[r][c]}, expected {b[r][c]}"
    return None


def trajectory_problems(grid, value_map, trajectory, start_row, start_col):
    """Check every rule a non-empty trajectory must follow.

    Returns a list of problem strings; an empty list means the trajectory is
    valid, optimal and follows the tie-breaking priority.
    """
    problems = []
    rows, cols = len(grid), len(grid[0])

    def val(cell):
        return value_map[cell[0] - 1][cell[1] - 1]

    # format: list of [row, column] pairs
    for step in trajectory:
        if not (isinstance(step, list) and len(step) == 2):
            return [f"bad step format {step!r} (expected [row, column])"]
        if not (1 <= step[0] <= rows and 1 <= step[1] <= cols):
            return [f"step {step} is outside the map"]

    if trajectory[0] != [start_row, start_col]:
        problems.append(f"starts at {trajectory[0]}, not at start [{start_row}, {start_col}]")
    if grid[trajectory[-1][0] - 1][trajectory[-1][1] - 1] != GOAL:
        problems.append(f"ends at {trajectory[-1]}, which is not a goal cell")

    for cell in trajectory:
        if grid[cell[0] - 1][cell[1] - 1] == OBSTACLE:
            problems.append(f"step {cell} is on an obstacle")

    for a, b in zip(trajectory, trajectory[1:]):
        dr, dc = b[0] - a[0], b[1] - a[1]
        if (dr, dc) not in PRIORITY:
            problems.append(f"{a} -> {b} is not one of the 8 neighbours")
            continue
        if val(b) != val(a) - 1:
            problems.append(f"{a} -> {b}: value {val(a)} -> {val(b)}, not a decrease of 1")
        # tie-breaking: b must be the FIRST neighbour, in priority order,
        # whose value is val(a) - 1
        expected = None
        for pr, pc in PRIORITY:
            nr, nc = a[0] + pr, a[1] + pc
            if 1 <= nr <= rows and 1 <= nc <= cols and value_map[nr - 1][nc - 1] == val(a) - 1:
                expected = [nr, nc]
                break
        if expected != b:
            problems.append(f"at {a} chose {b}, priority order says {expected}")

    expected_len = value_map[start_row - 1][start_col - 1] - 1
    if len(trajectory) != expected_len:
        problems.append(f"length {len(trajectory)} != value_map[start] - 1 = {expected_len} (not optimal)")
    return problems


# ---------------------------------------------------------------------------
# Tiny test runner
# ---------------------------------------------------------------------------

RESULTS = []  # (name, passed, detail)


def record(name, problems, actual):
    passed = not problems
    RESULTS.append((name, passed, actual if passed else "; ".join(problems)))
    status = "PASS" if passed else "FAIL"
    print(f"[{status}] {name}")
    print(f"        actual: {actual}")
    for p in problems:
        print(f"        problem: {p}")


def run_case(name, grid, start, expect):
    """Call planner and check the result.

    expect is one of:
        "path"        filled value map (== reference BFS), valid trajectory
        "unreachable" filled value map, start cell 0, empty trajectory
        "unfilled"    value map == input map, empty trajectory
    Returns (value_map, trajectory, problems) so a case can add extra checks.
    """
    before = copy.deepcopy(grid)
    value_map, trajectory = planner(grid, start[0], start[1])
    problems = []

    if grid != before:
        problems.append("planner modified the input map")
    if value_map is grid:
        problems.append("value_map is the same object as the input map")

    if expect == "unfilled":
        diff = first_diff(value_map, before)
        if diff:
            problems.append(f"value_map was changed: {diff}")
        if trajectory != []:
            problems.append(f"trajectory should be empty, got {len(trajectory)} nodes")
    else:
        diff = first_diff(value_map, reference_bfs(before))
        if diff:
            problems.append(f"value_map differs from reference BFS: {diff}")
        if expect == "unreachable":
            if value_map[start[0] - 1][start[1] - 1] != FREE:
                problems.append("start cell should stay 0")
            if trajectory != []:
                problems.append(f"trajectory should be empty, got {len(trajectory)} nodes")
        elif expect == "path":
            if not trajectory:
                problems.append("trajectory is empty")
            else:
                problems += trajectory_problems(before, value_map, trajectory, *start)
    return value_map, trajectory, problems


def describe(value_map, trajectory, grid):
    filled = "unfilled" if value_map == grid else "filled"
    if not trajectory:
        return f"value_map {filled}, trajectory empty"
    return (f"value_map {filled}, trajectory {len(trajectory)} nodes "
            f"{trajectory[0]} -> {trajectory[-1]}")


# ---------------------------------------------------------------------------
# Test cases
# ---------------------------------------------------------------------------

def case_01_pdf_example():
    name = "Case 1  PDF map, start (13,2)"
    vm, traj, problems = run_case(name, PDF_MAP, PDF_START, "path")
    diff = first_diff(vm, PDF_VALUE_MAP)
    if diff:
        problems.append(f"value_map != PDF value map: {diff}")
    same = "same as" if traj == PDF_TRAJECTORY else "different from (still optimal)"
    record(name, problems, describe(vm, traj, PDF_MAP) + f"; trajectory {same} PDF example")
    print("        trajectory:", traj)


def case_01b_maps_py_matches_pdf():
    """maps.py is what main.py feeds the planner, so it must equal the PDF."""
    name = "Case 1b maps.py EXAMPLE_MAP equals PDF map"
    from maps import EXAMPLE_MAP, EXAMPLE_START
    problems = []
    diff_rows = [r + 1 for r in range(len(PDF_MAP)) if EXAMPLE_MAP[r] != PDF_MAP[r]]
    if diff_rows:
        problems.append(f"rows {diff_rows} differ from the PDF matrix")
    if tuple(EXAMPLE_START) != PDF_START:
        problems.append(f"EXAMPLE_START {EXAMPLE_START} != {PDF_START}")
    record(name, problems, "rows differ: " + str(diff_rows) if diff_rows else "identical")


def case_02_start_on_goal():
    name = "Case 2  start on goal"
    vm, traj, problems = run_case(name, PDF_MAP, (3, 18), "path")
    if len(traj) != 1:
        problems.append(f"expected exactly 1 node, got {len(traj)}")
    record(name, problems, describe(vm, traj, PDF_MAP) + f" {traj}")


def case_03_unreachable():
    name = "Case 3  goal unreachable (start walled in)"
    grid = [
        [1, 1, 1, 1, 1, 1, 1],
        [1, 0, 0, 0, 0, 0, 1],
        [1, 1, 1, 1, 0, 0, 1],
        [1, 0, 0, 1, 0, 2, 1],
        [1, 0, 0, 1, 0, 0, 1],
        [1, 1, 1, 1, 1, 1, 1],
    ]
    # start (4,2) sits in a 2x2 room with no exit, even diagonally
    vm, traj, problems = run_case(name, grid, (4, 2), "unreachable")
    record(name, problems, describe(vm, traj, grid) + f", start cell = {vm[3][1]}")


def case_04_invalid_start():
    starts = [
        ("a", "on obstacle (1,1)", (1, 1)),
        ("a", "on obstacle (7,5)", (7, 5)),
        ("b", "outside: row 0", (0, 2)),
        ("b", "outside: row 15", (15, 2)),
        ("b", "outside: column 21", (13, 21)),
        ("b", "outside: (-1,-1)", (-1, -1)),
    ]
    for part, label, start in starts:
        name = f"Case 4{part} invalid start {label}"
        vm, traj, problems = run_case(name, PDF_MAP, start, "unfilled")
        record(name, problems, describe(vm, traj, PDF_MAP))


def case_05_no_goal():
    name = "Case 5  no goal in map"
    grid = [[1] * 6] + [[1, 0, 0, 0, 0, 1] for _ in range(3)] + [[1] * 6]
    vm, traj, problems = run_case(name, grid, (2, 2), "unfilled")
    record(name, problems, describe(vm, traj, grid))


def case_06_big_maze():
    name = "Case 6  big maze (maze.mat), start (45,4)"
    try:
        from maze_loader import load_maze
        maze = load_maze(MAZE_PATH)
    except Exception as error:  # report, do not hide, a loader failure
        record(name, [f"could not load maze.mat: {error!r}"], "no result")
        return
    vm, traj, problems = run_case(name, maze, MAZE_START, "path")
    record(name, problems,
           f"{len(maze)}x{len(maze[0])} maze, " + describe(vm, traj, maze))


def case_07_input_not_modified():
    name = "Case 7  input map not modified"
    problems = []
    grids = {
        "valid": (PDF_MAP, PDF_START),
        "start on goal": (PDF_MAP, (3, 18)),
        "invalid start": (PDF_MAP, (1, 1)),
        "outside": (PDF_MAP, (99, 99)),
        "no goal": ([[0, 0], [0, 0]], (1, 1)),
    }
    for label, (grid, start) in grids.items():
        before = copy.deepcopy(grid)
        vm, _ = planner(grid, *start)
        if grid != before:
            problems.append(f"{label}: map changed by the call")
        # editing the result must not leak back into the input
        vm[0][0] = 99
        if grid != before:
            problems.append(f"{label}: value_map shares rows with the input map")
    record(name, problems, f"{len(grids)} calls, input unchanged" if not problems else "changed")


def case_08_tiny_map():
    name = "Case 8  tiny 3x3 map, start next to goal"
    grid = [[0, 0, 0],
            [0, 2, 0],
            [0, 0, 0]]
    vm, traj, problems = run_case(name, grid, (1, 2), "path")
    if traj != [[1, 2], [2, 2]]:
        problems.append(f"expected [[1, 2], [2, 2]], got {traj}")
    record(name, problems, describe(vm, traj, grid) + f" {traj}")


def case_09_diagonal():
    name = "Case 9  start diagonal to goal"
    grid = [[0, 0, 0],
            [0, 2, 0],
            [0, 0, 0]]
    vm, traj, problems = run_case(name, grid, (1, 1), "path")
    if traj != [[1, 1], [2, 2]]:
        problems.append(f"expected one diagonal step [[1, 1], [2, 2]], got {traj}")
    record(name, problems, describe(vm, traj, grid) + f" {traj}")


def case_10_open_map():
    name = "Case 10 open map, no inner obstacles"
    rows, cols, goal = 10, 12, (4, 8)  # goal 0-based
    grid = [[1] * cols] + [[1] + [0] * (cols - 2) + [1] for _ in range(rows - 2)] + [[1] * cols]
    grid[goal[0]][goal[1]] = GOAL
    # with 8-connectivity and no inner walls the value is 2 + Chebyshev distance
    expected = [row[:] for row in grid]
    for r in range(1, rows - 1):
        for c in range(1, cols - 1):
            expected[r][c] = 2 + max(abs(r - goal[0]), abs(c - goal[1]))
    vm, traj, problems = run_case(name, grid, (9, 2), "path")
    diff = first_diff(vm, expected)
    if diff:
        problems.append(f"value_map != 2 + Chebyshev distance: {diff}")
    record(name, problems, describe(vm, traj, grid))


# ---------------------------------------------------------------------------
# Stress test: random maps against the reference BFS
# ---------------------------------------------------------------------------

def random_map(rng):
    rows, cols = rng.randint(1, 25), rng.randint(1, 25)
    density = rng.choice([0.0, 0.1, 0.25, 0.4, 0.6])
    grid = [[OBSTACLE if rng.random() < density else FREE for _ in range(cols)]
            for _ in range(rows)]
    if rng.random() < 0.5:  # half the maps get a closed border like the PDF
        for r in range(rows):
            grid[r][0] = grid[r][cols - 1] = OBSTACLE
        for c in range(cols):
            grid[0][c] = grid[rows - 1][c] = OBSTACLE
    goal_count = rng.choice([0, 1, 1, 1, 1, 2, 3])  # sometimes none or several
    for _ in range(goal_count):
        grid[rng.randrange(rows)][rng.randrange(cols)] = GOAL
    return grid


def stress_test(count=200, seed=2026):
    rng = random.Random(seed)
    tally = {"path": 0, "unreachable": 0, "invalid start": 0, "no goal": 0}
    failures = []
    for i in range(count):
        grid = random_map(rng)
        rows, cols = len(grid), len(grid[0])
        # 80%: a random non-obstacle cell; 20%: any cell, or one just outside the map
        open_cells = [(r + 1, c + 1) for r in range(rows) for c in range(cols)
                      if grid[r][c] != OBSTACLE]
        if open_cells and rng.random() < 0.8:
            start = rng.choice(open_cells)
        else:
            start = (rng.randint(0, rows + 1), rng.randint(0, cols + 1))
        inside = 1 <= start[0] <= rows and 1 <= start[1] <= cols
        has_goal = any(GOAL in row for row in grid)
        if not inside or grid[start[0] - 1][start[1] - 1] == OBSTACLE:
            kind = "invalid start"
        elif not has_goal:
            kind = "no goal"
        elif reference_bfs(grid)[start[0] - 1][start[1] - 1] == FREE:
            kind = "unreachable"
        else:
            kind = "path"
        tally[kind] += 1
        expect = "unfilled" if kind in ("invalid start", "no goal") else kind
        try:
            _, _, problems = run_case(f"random #{i}", grid, start, expect)
        except Exception as error:
            problems = [f"raised {error!r}"]
        if problems:
            failures.append((i, rows, cols, start, problems[0]))

    name = f"Stress   {count} random maps vs reference BFS (seed {seed})"
    detail = ", ".join(f"{k}: {v}" for k, v in tally.items())
    problems = [f"map #{i} ({r}x{c}, start {s}): {p}" for i, r, c, s, p in failures[:5]]
    if len(failures) > 5:
        problems.append(f"... and {len(failures) - 5} more")
    record(name, problems, f"{count - len(failures)}/{count} matched; {detail}")


# ---------------------------------------------------------------------------
# Timing test: supports Big-O = O(rows x cols)
# ---------------------------------------------------------------------------

def timing_test(sizes=(50, 100, 200, 400, 800), repeats=3):
    """Open n x n map, goal in the top-right corner, start bottom-left.

    Every free cell is visited, so this is the full work of the algorithm.
    If time grows linearly with rows x cols, time per cell stays about flat
    and the ratio column is about 4 each time n doubles.
    """
    print("\nTiming (best of %d runs)" % repeats)
    print(f"{'n x n':>11} {'cells':>9} {'time (s)':>10} {'us / cell':>10} {'ratio':>7}")
    rows_out = []
    previous = None
    for n in sizes:
        grid = [[FREE] * n for _ in range(n)]
        grid[0][n - 1] = GOAL
        best = float("inf")
        for _ in range(repeats):
            t0 = time.perf_counter()
            planner(grid, n, 1)
            best = min(best, time.perf_counter() - t0)
        cells = n * n
        ratio = f"{best / previous:.2f}" if previous else "-"
        print(f"{n:>5} x {n:<5}{cells:>9} {best:>10.4f} {best / cells * 1e6:>10.3f} {ratio:>7}")
        rows_out.append((n, cells, best))
        previous = best
    return rows_out


# ---------------------------------------------------------------------------

def main():
    quick = "--quick" in sys.argv
    print("=" * 70)
    print("Wavefront planner tests")
    print("=" * 70)
    case_01_pdf_example()
    case_01b_maps_py_matches_pdf()
    case_02_start_on_goal()
    case_03_unreachable()
    case_04_invalid_start()
    case_05_no_goal()
    case_06_big_maze()
    case_07_input_not_modified()
    case_08_tiny_map()
    case_09_diagonal()
    case_10_open_map()
    stress_test()
    if not quick:
        timing_test()

    failed = [name for name, passed, _ in RESULTS if not passed]
    print("\n" + "=" * 70)
    print(f"{len(RESULTS) - len(failed)}/{len(RESULTS)} checks passed")
    for name in failed:
        print("  FAILED:", name)
    return 1 if failed else 0


if __name__ == "__main__":
    sys.exit(main())
