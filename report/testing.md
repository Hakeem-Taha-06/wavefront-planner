# Testing

## How to run

From the project folder:

    python -m unittest tests -v      # all 41 tests
    python tests.py --timing         # timing table for the Big-O section
    python main.py --save            # saves all figures (plots, heatmaps, animations) in report/

Install everything with `pip install -r requirements.txt`. The tests use only
Python's built-in `unittest`. The big-maze tests need `scipy` and the
input-type tests need `numpy`. If one of them, or `maze.mat`, is missing,
those tests are skipped instead of failing. The plots need `matplotlib`.

**Result: 41 tests run, 41 pass (about 3.5 s).** Without scipy: 36 pass and
5 are skipped. Without scipy and numpy: 35 pass and 6 are skipped.

## What the planner returns

- `start_row` and `start_column` are **1-based**, like in the PDF. The
  trajectory is also 1-based: a list of `[row, column]` from the start to the
  goal, with both ends included.
- **Valid start, goal reachable:** value_map filled, trajectory not empty.
- **Start on the goal:** value_map filled, trajectory has 1 point.
- **Goal unreachable:** value_map filled, the start cell stays 0, trajectory `[]`.
- **Invalid start** (outside the map or on an obstacle): value_map not filled, trajectory `[]`.
- **No goal in the map:** value_map not filled, trajectory `[]`.

## What "filled" and "not filled" mean

- **Filled**: `value_map` equals the result of a separate breadth-first search
  written inside `tests.py` (`reference_bfs`). The goal is 2. Each reachable
  free cell is one more than its nearest neighbour (8 directions). Obstacles stay 1.
  Unreachable free cells stay 0.
- **Not filled**: `value_map` is an unchanged copy of the input map. It is a new
  list, and none of its rows are shared with the input.

## Trajectory checks

Every non-empty trajectory is checked against all of these rules (`check_trajectory`):

1. The first point is the start, and the last point is the goal (1-based `[row, column]`).
2. Each step moves to one of the 8 neighbours and stays inside the map.
3. No step lands on an obstacle.
4. The value goes down by exactly 1 at every step.
5. The length is `value_map[start] - 1`, so the path is optimal.
6. When several neighbours qualify, the planner picks the first one in the
   project's priority order: up, right, down, left, up-right, down-right,
   down-left, up-left.

We check rules instead of comparing to one fixed path because the PDF says
there can be several optimal paths. For the PDF example we also compare the path exactly.

Rule 6 uses the order in `common.DIRECTIONS`. A separate test checks that
`DIRECTIONS` itself matches the PDF order, so a mistake there cannot hide.

## Test cases and results

### The five agreed cases

| # | Case | Input | Expected | Result |
|---|---|---|---|---|
| 1 | Valid start | small 4x5 map, start (2,2) | value_map filled, trajectory not empty and passes all checks | Pass |
| 2 | Start on goal | small map, start = goal (3,4); PDF map, start (3,18) | value_map filled, trajectory = `[[3,4]]` / `[[3,18]]` | Pass |
| 3 | Goal unreachable | start behind a wall; start boxed in on all 8 sides | value_map filled, start cell stays 0, trajectory `[]` | Pass |
| 4 | Invalid start | on the border (1,1); on an inner obstacle (7,6); outside the map: (0,2), (2,0), (15,2), (2,21), (-1,2), (2,-5) | value_map not filled, trajectory `[]` | Pass |
| 5 | No goal | map with no `2` | value_map not filled, trajectory `[]` | Pass |

### PDF example (`planner(map, 13, 2)`)

| Test | Expected | Result |
|---|---|---|
| `maps.py` holds the PDF map | every row equals the map on page 1 of the PDF | Pass |
| Neighbour order | `common.DIRECTIONS` = up, right, down, left, up-right, down-right, down-left, up-left | Pass |
| value_map | identical to the value map on page 2 of the PDF | Pass |
| trajectory | identical to the trajectory on page 3 of the PDF (20 points, (13,2) to (3,18)) | Pass |
| trajectory rules | all 6 rules above | Pass |

### Edge cases

| Case | Why it matters | Result |
|---|---|---|
| Input map not changed | the function must not modify `map` | Pass |
| value_map is a new grid | changing it must not change the input | Pass |
| Start next to the goal | shortest possible path (2 points) | Pass |
| Start diagonal to the goal | one diagonal step | Pass |
| Diagonal gap between two obstacles | 8-connectivity lets the wave pass corners | Pass |
| Map with no outer wall | neighbours at the edges must not go out of the grid | Pass |
| Goal in a corner, no wall | values 2,3,4,5 along one row | Pass |
| Single row / single column | maps of height or width 1 | Pass |
| 1x1 map that is the goal | smallest possible map | Pass |
| Narrow winding corridor | path has to turn several times | Pass |
| Large open 60x80 map | every value equals 2 + max(row, col) distance | Pass |
| Two goals | the path goes to the nearest one | Pass |
| Calling twice gives the same result | no hidden state between calls | Pass |

### Queue (`CellQueue`)

| Test | Result |
|---|---|
| First in, first out | Pass |
| Dequeue on empty raises `IndexError` | Pass |
| New queue is empty | Pass |
| Reuse after emptying | Pass |
| 1000 items keep their order | Pass |

### Big maze (`maze.mat`, start (45, 4))

| Test | Result |
|---|---|
| Loads as a list of equal-length rows, only values 0/1/2, exactly one goal | Pass |
| Start cell (45, 4) is free | Pass |
| value_map matches the reference BFS | Pass |
| Trajectory passes all 6 rules | Pass |

Facts: the maze is 242 x 242 and the goal is at (5, 150). The start's value is
2235, so the optimal trajectory has 2234 points.

### Input types (`InputTypeTests`)

The grader may call `planner` with her own maps, which may not be Python lists.

| Test | Expected | Result |
|---|---|---|
| PDF map as a numpy array of `uint8`, `int64` and `float64` | value map and trajectory equal the PDF; every value is a plain Python `int` (prints `21`, not `21.0`) | Pass |
| Raw `maze.mat` array straight from `scipy.io.loadmat` (`uint8`), without `maze_loader.py` | highest value 2286, trajectory 2234 points, value map equals the reference BFS | Pass |

### Stress tests

Both stress tests use a fixed seed, so any failure can be repeated.

**1. Maps with a border (300 maps, seed 207).** 3 to 25 rows and columns,
0% to 50% obstacles, one goal, random start inside the map.

**2. Maps of any shape (200 maps, seed 2026).** 1 to 25 rows and columns,
0% to 60% obstacles. Half the maps have a border and half do not. Each map has
0, 1, 2 or 3 goals. 80% of the starts are on a cell that is not an obstacle.
The other 20% are on any cell, or just outside the map. This test reaches
cases the first one cannot: no goal, several goals, edges without a wall, and
starts outside the map.

For every map:

- invalid start or no goal: value_map not filled and trajectory empty;
- otherwise: value_map equals the reference BFS cell by cell, and the
  trajectory is either empty (start unreachable) or passes all 6 rules;
- the input map is not changed (stress test 2).

**Result: all 500 maps pass.**

## Plots

All figures come from `python main.py --save`. A normal `python main.py`
shows them in windows and writes no files.

**Trajectory maps.** Dark blue cells are obstacles, white cells are free,
light blue is the start, green is the goal, and dark red is the trajectory.
On the PDF map, each cell also shows its wave value.

PDF example, start (13, 2), 20 points:

![PDF map trajectory](trajectory_pdf_map.png)

Big maze, start (45, 4), 2234 points:

![Big maze trajectory](trajectory_big_maze.png)

Both trajectories have the same shape as the figures in the project PDF.

**Heatmaps.** Each reached cell is coloured by its wave value: light yellow
next to the goal, dark red far from it. Grey cells are obstacles. The colour
bar gives the scale. They show what the tests check: the values grow by
exactly 1 per ring around the goal, and the trajectory always moves from a
darker cell to a lighter one.

![PDF map heatmap](heatmap_pdf_map.png)

![Big maze heatmap](heatmap_big_maze.png)

## Timing and Big-O

Open square maps with the goal in one corner and the start in the opposite
corner, best of 3 runs (`python tests.py --timing`, Python 3.11 on a Windows 11 laptop):

| Map size | Cells | Time (s) | Microseconds per cell |
|---|---|---|---|
| 50 x 50 | 2,500 | 0.0127 | 5.06 |
| 100 x 100 | 10,000 | 0.0489 | 4.89 |
| 200 x 200 | 40,000 | 0.1982 | 4.96 |
| 400 x 400 | 160,000 | 1.0411 | 6.51 |
| 800 x 800 | 640,000 | 4.6671 | 7.29 |

Each time the number of cells is multiplied by 4, the time is also multiplied
by about 4, so the time per cell stays almost constant. That is what
**O(R x C)** predicts, where R is rows and C is columns:

- Copying the map and finding the goal looks at every cell once: O(R x C).
- The wave puts each free cell in the queue at most once and checks its 8
  neighbours: O(8 x R x C) = O(R x C).
- The walk back takes one step per point of the path. The path is at most
  R x C long, and each step checks at most 8 neighbours: O(R x C).
- Memory: the value_map copy and the queue: O(R x C).

(The rise from 400 x 400 comes from memory and garbage-collector cost in
Python, because the queue creates one node object per cell. It is not extra
work done by the algorithm.)

## Bugs found by testing

### 1. The example map did not match the PDF

**The example map in `maps.py` did not match the PDF.** Rows 7, 8, 9, 10 and
13 were typed one column off. For example, row 7 was `10011111000000110001`,
but the PDF has `10001111100000110001`. The planner was correct, but it ran on
the wrong map. As a result, `test_pdf_value_map_exact` and
`test_case2_start_on_goal_pdf_map` failed. We found the bug by turning every
cell with value 1 in the PDF's value map back into a map and comparing it with
`maps.py`. That comparison is now a test of its own
(`test_example_map_matches_pdf`), and it names the wrong row if this happens
again. After the five rows were corrected, all tests pass.

The trajectory test passed even with the wrong map, because the path does
not pass through any of the mistyped cells. This shows why it matters to check the whole value_map
and not only the path.

### 2. Wrong results when the map comes straight from maze.mat

`scipy.io.loadmat` reads `maze.mat` as `uint8`, a numpy type that only holds
whole numbers from 0 to 255. The planner copied the map with
`[list(row) for row in map]`, which kept that type for the wave values. In the
big maze the values go up to 2286, so after 255 they wrapped back to 0. A cell
with 0 looks unvisited, so the wave went wrong: the highest value was 255 and
the trajectory had 190 points instead of 2234. Python also printed
`RuntimeWarning: overflow encountered in scalar add`.

Our own `main.py` did not show this, because `maze_loader.py` turns every cell
into a Python `int`. A grader who loads `maze.mat` herself would have seen it.
Maps stored as decimals had a smaller version of the same problem: values
printed as `21.0`.

**Fix (in `planner.py`):** copy every cell as a Python `int`:
`value_map = [[int(cell) for cell in row] for row in map]`. The algorithm and
the results on list maps did not change. `InputTypeTests` now guards this.

## How we know the tests can catch bugs

A test that never fails proves nothing, so we broke the code on purpose
(only in memory, without saving) and checked that the tests fail:

- With the old `maps.py`, `test_example_map_matches_pdf` fails and names row 7.
- With the neighbour order reversed, `test_directions_follow_pdf_priority`
  fails, and the trajectory rules report the wrong step choice.
- With the old map copy (`[list(row) for row in map]`), both input-type tests
  fail: the values stay numpy types, and the raw maze gives the wrong path.
