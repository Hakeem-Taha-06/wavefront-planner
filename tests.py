"""Tests for the wavefront planner.

Run with:   python -m unittest tests -v
Timing:     python tests.py --timing

What is tested
--------------
1. CellQueue: first in first out, error when empty, reuse after emptying.
2. The PDF example: value_map and trajectory must match the PDF exactly,
   maps.py must hold the PDF map, and common.DIRECTIONS must follow the
   PDF priority order.
3. The five agreed cases:
     Case 1 valid start        -> value_map filled,     trajectory not empty
     Case 2 start on goal      -> value_map filled,     trajectory has 1 node
     Case 3 goal unreachable   -> value_map filled,     trajectory empty
     Case 4 invalid start      -> value_map not filled, trajectory empty
     Case 5 no goal            -> value_map not filled, trajectory empty
4. Edge cases: map without a border, single row, single column, narrow
   corridor, diagonal gap, large open map, input map not modified.
5. The big maze from maze.mat (skipped if maze.mat or scipy is missing).
6. Input types: numpy arrays (uint8, int64, float64) and the raw maze.mat
   array, as a grader might pass them (skipped if numpy or scipy is missing).
7. Stress tests: random maps compared cell by cell with a reference BFS.
   One set has a border and one goal. The other set has no fixed shape:
   with or without a border, 0 to 3 goals, starts that may be outside.

Figures for the report: python main.py --save

Every non-empty trajectory is checked by check_trajectory(): it starts at the
start, ends at the goal, moves to one of the 8 neighbours each step, never
touches an obstacle, goes down by exactly 1 each step, has the optimal length,
and follows the neighbour priority when there is a choice.
"""
import os
import random
import sys
import time
import unittest

from cell_queue import CellQueue
from common import DIRECTIONS, FREE, GOAL, OBSTACLE
from maps import EXAMPLE_MAP, EXAMPLE_START, MAZE_START
from planner import planner

try:  # optional: only the input-type and big-maze tests need these
    import numpy
except ImportError:
    numpy = None
try:
    import scipy.io
except ImportError:
    scipy = None

HERE = os.path.dirname(os.path.abspath(__file__))
MAZE_PATH = os.path.join(HERE, "maze.mat")

# Expected value_map, typed from page 2 of the project PDF.
PDF_VALUE_MAP = [
    [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1],
    [1, 21, 20, 19, 18, 18, 1, 1, 14, 14, 14, 14, 14, 14, 1, 1, 3, 3, 3, 1],
    [1, 21, 20, 19, 18, 17, 1, 1, 14, 13, 13, 13, 13, 13, 1, 1, 3, 2, 3, 1],
    [1, 21, 20, 19, 18, 17, 16, 15, 14, 13, 12, 12, 12, 12, 1, 1, 3, 3, 3, 1],
    [1, 21, 20, 19, 18, 17, 16, 15, 14, 13, 12, 11, 11, 11, 1, 1, 4, 4, 4, 1],
    [1, 21, 20, 19, 18, 17, 16, 15, 14, 13, 12, 11, 10, 10, 1, 1, 5, 5, 5, 1],
    [1, 21, 20, 19, 1, 1, 1, 1, 1, 13, 12, 11, 10, 9, 1, 1, 6, 6, 6, 1],
    [1, 21, 20, 19, 1, 1, 1, 1, 1, 13, 12, 11, 10, 9, 8, 7, 7, 7, 7, 1],
    [1, 21, 20, 19, 18, 17, 17, 1, 1, 13, 12, 11, 10, 9, 8, 8, 8, 8, 8, 1],
    [1, 21, 20, 19, 18, 17, 16, 1, 1, 13, 12, 11, 10, 9, 9, 9, 9, 9, 9, 1],
    [1, 21, 20, 19, 18, 17, 16, 15, 14, 13, 12, 11, 10, 10, 1, 10, 10, 10, 10, 1],
    [1, 21, 20, 19, 18, 17, 16, 15, 14, 13, 12, 11, 11, 1, 1, 11, 11, 11, 11, 1],
    [1, 21, 20, 19, 18, 17, 16, 15, 14, 13, 12, 12, 1, 1, 1, 12, 12, 12, 12, 1],
    [1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1, 1],
]

# Expected trajectory, typed from page 3 of the project PDF (1-based).
PDF_TRAJECTORY = [
    [13, 2], [13, 3], [13, 4], [13, 5], [13, 6], [13, 7], [13, 8], [13, 9],
    [13, 10], [13, 11], [12, 12], [11, 13], [10, 14], [9, 15], [8, 16],
    [7, 17], [6, 17], [5, 17], [4, 17], [3, 18],
]


# ----------------------------------------------------------------- helpers
def grid(*rows):
    """Build a map from strings, e.g. grid("111", "102", "111")."""
    return [[int(ch) for ch in row] for row in rows]


def copy_grid(g):
    return [list(row) for row in g]


def reference_bfs(map_):
    """Independent wave fill used to check the planner (simple list queue).

    Returns the expected value_map: goal = 2, each reachable free cell =
    neighbour + 1 (8-connected), obstacles stay 1, unreachable cells stay 0.
    """
    rows, cols = len(map_), len(map_[0])
    values = copy_grid(map_)
    queue = [(r, c) for r in range(rows) for c in range(cols) if map_[r][c] == GOAL]
    head = 0
    while head < len(queue):
        r, c = queue[head]
        head += 1
        for dr in (-1, 0, 1):
            for dc in (-1, 0, 1):
                nr, nc = r + dr, c + dc
                if (dr or dc) and 0 <= nr < rows and 0 <= nc < cols and values[nr][nc] == FREE:
                    values[nr][nc] = values[r][c] + 1
                    queue.append((nr, nc))
    return values


def random_map(rows, cols, obstacle_chance, rng):
    """Random map with a border, one goal and some obstacles."""
    g = [[OBSTACLE if rng.random() < obstacle_chance else FREE for _ in range(cols)]
         for _ in range(rows)]
    for c in range(cols):
        g[0][c] = g[rows - 1][c] = OBSTACLE
    for r in range(rows):
        g[r][0] = g[r][cols - 1] = OBSTACLE
    g[rng.randrange(1, rows - 1)][rng.randrange(1, cols - 1)] = GOAL
    return g


class PlannerTestCase(unittest.TestCase):
    """Shared checks for the planner results."""

    def assert_filled(self, map_, value_map):
        """value_map is 'filled': it equals the reference BFS wave."""
        self.assertEqual(value_map, reference_bfs(map_))

    def assert_not_filled(self, map_, value_map):
        """value_map is 'not filled': it is an unchanged copy of the map."""
        self.assertEqual(value_map, map_)
        self.assertIsNot(value_map, map_, "value_map must be a new grid, not the input")
        for value_row, map_row in zip(value_map, map_):
            self.assertIsNot(value_row, map_row, "value_map must not share rows with the input")

    def check_trajectory(self, map_, value_map, trajectory, start):
        """All the rules a correct, optimal trajectory must follow."""
        rows, cols = len(map_), len(map_[0])
        self.assertTrue(trajectory, "trajectory should not be empty")
        for point in trajectory:
            self.assertEqual(len(point), 2)
            self.assertIsInstance(point, list, "each point must be [row, column]")

        # starts at the start, ends at the goal (1-based)
        self.assertEqual(trajectory[0], [start[0], start[1]])
        last_r, last_c = trajectory[-1][0] - 1, trajectory[-1][1] - 1
        self.assertEqual(map_[last_r][last_c], GOAL)

        # optimal length: start value 21 means 20 points (21 - 2 + 1)
        start_value = value_map[start[0] - 1][start[1] - 1]
        self.assertEqual(len(trajectory), start_value - 1)

        for i in range(len(trajectory) - 1):
            r, c = trajectory[i][0] - 1, trajectory[i][1] - 1
            nr, nc = trajectory[i + 1][0] - 1, trajectory[i + 1][1] - 1
            step = (nr - r, nc - c)
            self.assertIn(step, DIRECTIONS, f"step {i} is not to an 8-neighbour")
            self.assertTrue(0 <= nr < rows and 0 <= nc < cols)
            self.assertNotEqual(map_[nr][nc], OBSTACLE, f"step {i} hits an obstacle")
            self.assertEqual(value_map[nr][nc], value_map[r][c] - 1,
                             f"value must go down by 1 at step {i}")
            # priority: no neighbour earlier in DIRECTIONS was also a valid move
            for dr, dc in DIRECTIONS[:DIRECTIONS.index(step)]:
                pr, pc = r + dr, c + dc
                if 0 <= pr < rows and 0 <= pc < cols:
                    self.assertNotEqual(value_map[pr][pc], value_map[r][c] - 1,
                                        f"step {i} ignores the neighbour priority")


# ------------------------------------------------------------------ queue
class QueueTests(unittest.TestCase):
    def test_first_in_first_out(self):
        queue = CellQueue()
        queue.enqueue((0, 0))
        queue.enqueue((0, 1))
        self.assertEqual(queue.dequeue(), (0, 0))
        self.assertEqual(queue.dequeue(), (0, 1))
        self.assertTrue(queue.is_empty())

    def test_empty_dequeue_raises(self):
        with self.assertRaises(IndexError):
            CellQueue().dequeue()

    def test_new_queue_is_empty(self):
        self.assertTrue(CellQueue().is_empty())

    def test_reuse_after_emptying(self):
        queue = CellQueue()
        queue.enqueue((1, 1))
        queue.dequeue()
        queue.enqueue((2, 2))
        queue.enqueue((3, 3))
        self.assertEqual(queue.dequeue(), (2, 2))
        self.assertEqual(queue.dequeue(), (3, 3))
        self.assertTrue(queue.is_empty())

    def test_many_items_keep_order(self):
        queue = CellQueue()
        for i in range(1000):
            queue.enqueue((i, i))
        for i in range(1000):
            self.assertEqual(queue.dequeue(), (i, i))
        self.assertTrue(queue.is_empty())


# ------------------------------------------------------------ PDF example
class PdfExampleTests(PlannerTestCase):
    def test_example_map_matches_pdf(self):
        """maps.py must hold the PDF map. Rebuild the map from the PDF's
        value map (1 = obstacle, 2 = goal, any other number = free) and
        compare row by row, so a typo points to the exact row."""
        pdf_map = [[v if v in (OBSTACLE, GOAL) else FREE for v in row]
                   for row in PDF_VALUE_MAP]
        for r, (got, expected) in enumerate(zip(EXAMPLE_MAP, pdf_map)):
            self.assertEqual(got, expected, f"maps.py row {r + 1} differs from the PDF")
        self.assertEqual(len(EXAMPLE_MAP), len(pdf_map))

    def test_directions_follow_pdf_priority(self):
        """check_trajectory trusts common.DIRECTIONS for the priority, so
        DIRECTIONS itself is checked against the order written in the PDF."""
        up, down, left, right = (-1, 0), (1, 0), (0, -1), (0, 1)
        self.assertEqual(DIRECTIONS, [
            up, right, down, left,
            (-1, 1), (1, 1), (1, -1), (-1, -1),  # up-right, down-right, down-left, up-left
        ])

    def test_pdf_value_map_exact(self):
        value_map, _ = planner(EXAMPLE_MAP, *EXAMPLE_START)
        self.assertEqual(value_map, PDF_VALUE_MAP)

    def test_pdf_trajectory_exact(self):
        _, trajectory = planner(EXAMPLE_MAP, *EXAMPLE_START)
        self.assertEqual(trajectory, PDF_TRAJECTORY)

    def test_pdf_trajectory_rules(self):
        value_map, trajectory = planner(EXAMPLE_MAP, *EXAMPLE_START)
        self.check_trajectory(EXAMPLE_MAP, value_map, trajectory, EXAMPLE_START)


# ------------------------------------------------------- the five cases
class AgreedCaseTests(PlannerTestCase):
    def test_case1_valid(self):
        """Case 1: value_map filled, trajectory not empty."""
        m = grid("11111",
                 "10001",
                 "10021",
                 "11111")
        value_map, trajectory = planner(m, 2, 2)
        self.assert_filled(m, value_map)
        self.check_trajectory(m, value_map, trajectory, (2, 2))

    def test_case2_start_on_goal(self):
        """Case 2: value_map filled, trajectory has exactly 1 node."""
        m = grid("11111",
                 "10001",
                 "10021",
                 "11111")
        value_map, trajectory = planner(m, 3, 4)
        self.assert_filled(m, value_map)
        self.assertEqual(trajectory, [[3, 4]])

    def test_case2_start_on_goal_pdf_map(self):
        value_map, trajectory = planner(EXAMPLE_MAP, 3, 18)
        self.assertEqual(value_map, PDF_VALUE_MAP)
        self.assertEqual(trajectory, [[3, 18]])

    def test_case3_goal_unreachable(self):
        """Case 3: value_map filled, trajectory empty, start cell stays 0."""
        m = grid("1111111",
                 "1001001",
                 "1001021",
                 "1111111")
        value_map, trajectory = planner(m, 2, 2)
        self.assert_filled(m, value_map)
        self.assertEqual(value_map[1][1], FREE)
        self.assertEqual(trajectory, [])

    def test_case3_start_boxed_in(self):
        """Start completely surrounded by obstacles, including diagonals."""
        m = grid("1111111",
                 "1111001",
                 "1101021",
                 "1111001",
                 "1111111")
        value_map, trajectory = planner(m, 3, 3)
        self.assert_filled(m, value_map)
        self.assertEqual(trajectory, [])

    def test_case4_start_on_obstacle(self):
        """Case 4a: value_map not filled, trajectory empty."""
        value_map, trajectory = planner(EXAMPLE_MAP, 1, 1)
        self.assert_not_filled(EXAMPLE_MAP, value_map)
        self.assertEqual(trajectory, [])

    def test_case4_start_on_inner_obstacle(self):
        value_map, trajectory = planner(EXAMPLE_MAP, 7, 6)
        self.assert_not_filled(EXAMPLE_MAP, value_map)
        self.assertEqual(trajectory, [])

    def test_case4_start_outside_map(self):
        """Case 4b: every kind of out-of-range start."""
        rows, cols = len(EXAMPLE_MAP), len(EXAMPLE_MAP[0])
        for start in [(0, 2), (2, 0), (rows + 1, 2), (2, cols + 1), (-1, 2), (2, -5)]:
            with self.subTest(start=start):
                value_map, trajectory = planner(EXAMPLE_MAP, *start)
                self.assert_not_filled(EXAMPLE_MAP, value_map)
                self.assertEqual(trajectory, [])

    def test_case5_no_goal(self):
        """Case 5: value_map not filled, trajectory empty."""
        m = grid("11111",
                 "10001",
                 "10001",
                 "11111")
        value_map, trajectory = planner(m, 2, 2)
        self.assert_not_filled(m, value_map)
        self.assertEqual(trajectory, [])


# ------------------------------------------------------------ edge cases
class EdgeCaseTests(PlannerTestCase):
    def test_input_map_not_modified(self):
        before = copy_grid(EXAMPLE_MAP)
        planner(EXAMPLE_MAP, *EXAMPLE_START)
        self.assertEqual(EXAMPLE_MAP, before)

    def test_value_map_is_new_object(self):
        value_map, _ = planner(EXAMPLE_MAP, *EXAMPLE_START)
        self.assertIsNot(value_map, EXAMPLE_MAP)
        for a, b in zip(value_map, EXAMPLE_MAP):
            self.assertIsNot(a, b)

    def test_start_next_to_goal(self):
        m = grid("111", "121", "101", "111")
        value_map, trajectory = planner(m, 3, 2)
        self.assertEqual(trajectory, [[3, 2], [2, 2]])

    def test_start_diagonal_to_goal(self):
        m = grid("1111", "1021", "1001", "1111")
        value_map, trajectory = planner(m, 3, 2)
        # only the goal has value 2, so the path is 1 diagonal step
        self.assertEqual(trajectory, [[3, 2], [2, 3]])

    def test_diagonal_gap_between_obstacles(self):
        """8-connectivity: the wave squeezes through a diagonal gap."""
        m = grid("11111",
                 "10101",
                 "11021",
                 "11111")
        # (2,2) touches the goal side only diagonally through (3,3)
        value_map, trajectory = planner(m, 2, 2)
        self.assert_filled(m, value_map)
        self.check_trajectory(m, value_map, trajectory, (2, 2))
        self.assertEqual(trajectory, [[2, 2], [3, 3], [3, 4]])

    def test_no_border(self):
        """Map without an outer wall: neighbours must stay inside the grid."""
        m = grid("000",
                 "020",
                 "000")
        value_map, trajectory = planner(m, 1, 1)
        self.assertEqual(value_map, [[3, 3, 3], [3, 2, 3], [3, 3, 3]])
        self.assertEqual(trajectory, [[1, 1], [2, 2]])

    def test_goal_in_corner_no_border(self):
        m = grid("2000")
        value_map, trajectory = planner(m, 1, 4)
        self.assertEqual(value_map, [[2, 3, 4, 5]])
        self.assertEqual(trajectory, [[1, 4], [1, 3], [1, 2], [1, 1]])

    def test_single_row(self):
        m = grid("1000021")
        value_map, trajectory = planner(m, 1, 2)
        self.assertEqual(value_map, [[1, 6, 5, 4, 3, 2, 1]])
        self.check_trajectory(m, value_map, trajectory, (1, 2))

    def test_single_column(self):
        m = grid("1", "0", "0", "2", "1")
        value_map, trajectory = planner(m, 2, 1)
        self.assertEqual(value_map, [[1], [4], [3], [2], [1]])
        self.assertEqual(trajectory, [[2, 1], [3, 1], [4, 1]])

    def test_single_cell_goal(self):
        value_map, trajectory = planner([[2]], 1, 1)
        self.assertEqual(value_map, [[2]])
        self.assertEqual(trajectory, [[1, 1]])

    def test_narrow_winding_corridor(self):
        m = grid("1111111",
                 "1000001",
                 "1111101",
                 "1000001",
                 "1011111",
                 "1000021",
                 "1111111")
        value_map, trajectory = planner(m, 2, 2)
        self.assert_filled(m, value_map)
        self.check_trajectory(m, value_map, trajectory, (2, 2))

    def test_large_open_map(self):
        rows, cols = 60, 80
        m = [[FREE] * cols for _ in range(rows)]
        m[0][0] = GOAL
        value_map, trajectory = planner(m, rows, cols)
        # with 8 moves, distance = max(row difference, column difference)
        for r in range(rows):
            for c in range(cols):
                self.assertEqual(value_map[r][c], 2 + max(r, c))
        self.check_trajectory(m, value_map, trajectory, (rows, cols))

    def test_two_goals_uses_nearest(self):
        m = grid("1111111111",
                 "1200000021",
                 "1111111111")
        value_map, trajectory = planner(m, 2, 8)
        self.assert_filled(m, value_map)
        self.assertEqual(trajectory, [[2, 8], [2, 9]])

    def test_same_result_when_called_twice(self):
        first = planner(EXAMPLE_MAP, *EXAMPLE_START)
        second = planner(EXAMPLE_MAP, *EXAMPLE_START)
        self.assertEqual(first, second)


# ------------------------------------------------------------ input types
@unittest.skipIf(numpy is None, "numpy not installed")
class InputTypeTests(PlannerTestCase):
    """A grader may pass numpy arrays instead of lists of lists. scipy loads
    maze.mat as uint8, which only holds 0 to 255, so the planner must not
    keep that type for the wave values (the big maze goes up to 2286)."""

    def test_numpy_arrays_of_any_type(self):
        for dtype in (numpy.uint8, numpy.int64, numpy.float64):
            with self.subTest(dtype=dtype.__name__):
                value_map, trajectory = planner(numpy.array(EXAMPLE_MAP, dtype=dtype),
                                                *EXAMPLE_START)
                self.assertEqual(value_map, PDF_VALUE_MAP)
                self.assertEqual(trajectory, PDF_TRAJECTORY)
                # plain Python ints, so they print as 21 and not 21.0
                self.assertIs(type(value_map[1][1]), int)

    @unittest.skipUnless(scipy is not None and os.path.exists(MAZE_PATH),
                         "scipy or maze.mat missing")
    def test_raw_maze_from_loadmat(self):
        """Pass the uint8 array from scipy.io.loadmat directly, without
        maze_loader. Before the int() fix, values wrapped from 255 back to 0
        and the trajectory had 190 points instead of 2234."""
        raw = scipy.io.loadmat(MAZE_PATH)["map"]
        self.assertEqual(raw.dtype, numpy.uint8)
        value_map, trajectory = planner(raw, *MAZE_START)
        self.assertEqual(max(max(row) for row in value_map), 2286)
        self.assertEqual(len(trajectory), 2234)
        expected = reference_bfs([[int(v) for v in row] for row in raw])
        self.assertEqual(value_map, expected)


# --------------------------------------------------------------- big maze
@unittest.skipUnless(os.path.exists(MAZE_PATH), "maze.mat not found")
@unittest.skipIf(scipy is None, "scipy not installed (needed to read maze.mat)")
class BigMazeTests(PlannerTestCase):
    @classmethod
    def setUpClass(cls):
        from maze_loader import load_maze
        cls.maze = load_maze(MAZE_PATH)

    def test_maze_loads_as_list_of_rows(self):
        self.assertIsInstance(self.maze, list)
        widths = {len(row) for row in self.maze}
        self.assertEqual(len(widths), 1, "all rows must have the same length")
        for row in self.maze:
            for value in row:
                self.assertIn(value, (FREE, OBSTACLE, GOAL))
        goals = sum(row.count(GOAL) for row in self.maze)
        self.assertEqual(goals, 1)

    def test_maze_start_is_free(self):
        r, c = MAZE_START
        self.assertEqual(self.maze[r - 1][c - 1], FREE)

    def test_maze_value_map(self):
        value_map, _ = planner(self.maze, *MAZE_START)
        self.assert_filled(self.maze, value_map)

    def test_maze_trajectory(self):
        value_map, trajectory = planner(self.maze, *MAZE_START)
        self.check_trajectory(self.maze, value_map, trajectory, MAZE_START)


# ------------------------------------------------------------ stress test
class StressTests(PlannerTestCase):
    def test_random_maps_against_bfs(self):
        """300 random maps: the value_map must match the reference BFS and
        every trajectory must pass all the checks."""
        rng = random.Random(207)  # fixed seed, so failures can be repeated
        for trial in range(300):
            rows, cols = rng.randint(3, 25), rng.randint(3, 25)
            m = random_map(rows, cols, rng.choice([0.0, 0.2, 0.35, 0.5]), rng)
            start = (rng.randint(1, rows), rng.randint(1, cols))
            with self.subTest(trial=trial, start=start):
                value_map, trajectory = planner(m, *start)
                cell = m[start[0] - 1][start[1] - 1]
                if cell == OBSTACLE:
                    self.assert_not_filled(m, value_map)
                    self.assertEqual(trajectory, [])
                    continue
                self.assert_filled(m, value_map)
                if value_map[start[0] - 1][start[1] - 1] == FREE:
                    self.assertEqual(trajectory, [])       # unreachable
                else:
                    self.check_trajectory(m, value_map, trajectory, start)

    def test_random_maps_any_shape(self):
        """200 random maps with no fixed shape: 1 to 25 rows and columns,
        border or no border, 0 to 3 goals, and a start that may be outside
        the map. Covers what the first stress test cannot reach: no goal,
        several goals, edges without a wall, and out-of-range starts."""
        rng = random.Random(2026)
        for trial in range(200):
            rows, cols = rng.randint(1, 25), rng.randint(1, 25)
            chance = rng.choice([0.0, 0.1, 0.25, 0.4, 0.6])
            m = [[OBSTACLE if rng.random() < chance else FREE for _ in range(cols)]
                 for _ in range(rows)]
            if rng.random() < 0.5:  # half the maps get a closed border
                for c in range(cols):
                    m[0][c] = m[rows - 1][c] = OBSTACLE
                for r in range(rows):
                    m[r][0] = m[r][cols - 1] = OBSTACLE
            for _ in range(rng.choice([0, 1, 1, 1, 1, 2, 3])):
                m[rng.randrange(rows)][rng.randrange(cols)] = GOAL
            # 80%: a random cell that is not an obstacle; 20%: any cell or
            # one just outside the map
            open_cells = [(r + 1, c + 1) for r in range(rows) for c in range(cols)
                          if m[r][c] != OBSTACLE]
            if open_cells and rng.random() < 0.8:
                start = rng.choice(open_cells)
            else:
                start = (rng.randint(0, rows + 1), rng.randint(0, cols + 1))

            with self.subTest(trial=trial, start=start):
                before = copy_grid(m)
                value_map, trajectory = planner(m, *start)
                self.assertEqual(m, before, "planner modified the input map")
                inside = 1 <= start[0] <= rows and 1 <= start[1] <= cols
                has_goal = any(GOAL in row for row in m)
                if not inside or m[start[0] - 1][start[1] - 1] == OBSTACLE or not has_goal:
                    self.assert_not_filled(m, value_map)
                    self.assertEqual(trajectory, [])
                    continue
                self.assert_filled(m, value_map)
                if value_map[start[0] - 1][start[1] - 1] == FREE:
                    self.assertEqual(trajectory, [])       # unreachable
                else:
                    self.check_trajectory(m, value_map, trajectory, start)


# ----------------------------------------------------------------- timing
def run_timing():
    """Time the planner on open square maps of growing size (Big-O check).
    If planner is O(rows x cols), time / cells should stay about constant."""
    print(f"{'size':>9} {'cells':>8} {'time (s)':>9} {'us / cell':>10}")
    for n in (50, 100, 200, 400, 800):
        m = [[FREE] * n for _ in range(n)]
        m[0][0] = GOAL
        best = None
        for _ in range(3):
            t0 = time.perf_counter()
            planner(m, n, n)
            elapsed = time.perf_counter() - t0
            best = elapsed if best is None else min(best, elapsed)
        print(f"{n:>4}x{n:<4} {n * n:>8} {best:>9.4f} {best / (n * n) * 1e6:>10.2f}")


if __name__ == "__main__":
    if "--timing" in sys.argv:
        run_timing()
    else:
        unittest.main()
