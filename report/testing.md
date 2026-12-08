# Testing

Owner: Yomna Sabry. Covers `planner.py` (wavefront planner, 8-point connectivity).

## How to run

From the project folder:

    python tests/test_planner.py            # all cases + stress test + timing (about 30 s)
    python tests/test_planner.py --quick    # same, without the timing test
    python tests/plot_results.py            # writes the two PNGs in report/

The tests are plain Python, with no pytest. Each check prints `PASS` or `FAIL` with the actual result. The script exits with code 1 if any check fails. The big maze case needs `scipy`, because `maze_loader.py` uses it. The plots need `matplotlib`.

## What the planner returns (the contract we test)

- `start_row` and `start_column` are **1-based**, as in the PDF. The trajectory is also 1-based: a list of `[row, column]` from start to goal, both included.
- **Invalid start** (outside the map, or on an obstacle): `value_map` is an unfilled copy of the map, and `trajectory` is `[]`.
- **No goal in the map**: same as an invalid start.
- **Goal unreachable**: `value_map` is filled, the start cell stays `0`, and `trajectory` is `[]`.
- **Start on the goal**: `value_map` is filled, and `trajectory` is `[[start_row, start_column]]` (1 node).

## How every path is checked

Each non-empty trajectory is checked against these rules:

1. It starts at the start cell and ends on a goal cell.
2. Each step moves to one of the 8 neighbours.
3. The value drops by exactly 1 on each step.
4. No step is on an obstacle.
5. `len(trajectory) == value_map[start] - 1`. This proves the path is optimal: the value at the start is the BFS distance + 2, so no shorter path exists.
6. Tie-breaking: at each step, the chosen cell is the **first** neighbour with value − 1 in the order Up, Right, Down, Left, Up-Right, Down-Right, Down-Left, Up-Left.

Every filled `value_map` is also compared cell by cell with a separate BFS written inside the test file. The test file defines its own neighbour order and BFS. It does not import them from `common.py` or `planner.py`, so a bug there cannot hide itself.

To check that the tests can fail, we reversed the neighbour order in memory and reran them. Case 1 then failed with "at [13, 2] chose [12, 3], priority order says [13, 3]".

## Results

| Case | Input | Expected | Actual | Result |
| --- | --- | --- | --- | --- |
| 1 | PDF map, start (13,2) | value_map equals the PDF value map exactly; valid optimal path | Exact match; 20 nodes (13,2) → (3,18), the same trajectory as printed in the PDF | PASS |
| 1b | `maps.py` `EXAMPLE_MAP` | Equals the PDF matrix | Rows 7, 8, 9, 10, 13 differ | **FAIL** (data bug, see below) |
| 2 | PDF map, start on goal (3,18) | value_map filled, 1 node | Filled, `[[3, 18]]` | PASS |
| 3 | 6x7 map, start (4,2) in a closed 2x2 room | value_map filled, start cell 0, trajectory empty | Filled (matches BFS), start = 0, empty | PASS |
| 4a | PDF map, start on obstacle (1,1) and (7,5) | value_map not filled, trajectory empty | Unfilled copy, empty | PASS |
| 4b | PDF map, start outside: (0,2), (15,2), (13,21), (−1,−1) | value_map not filled, trajectory empty | Unfilled copy, empty | PASS |
| 5 | 5x6 map with no goal | value_map not filled, trajectory empty | Unfilled copy, empty | PASS |
| 6 | `maze.mat` (242x242), start (45,4) | Path reaches the goal | 2234 nodes (45,4) → (5,150); all path rules hold; value_map matches BFS | PASS |
| 7 | 5 calls (valid, on goal, obstacle, outside, no goal) | Input map unchanged; value_map shares no rows with it | Unchanged | PASS |
| 8 | 3x3, goal in centre, start (1,2) | 2 nodes | `[[1, 2], [2, 2]]` | PASS |
| 9 | 3x3, goal in centre, start (1,1) | 1 diagonal step | `[[1, 1], [2, 2]]` | PASS |
| 10 | 10x12 open map, goal (5,9), start (9,2) | Each free cell = 2 + max(\|Δrow\|, \|Δcol\|) | All cells correct; 8 nodes | PASS |
| Stress | 200 random maps (seed 2026) | value_map equals BFS in every cell; correct empty or valid trajectory | 200/200 matched | PASS |

Total: 16 of 17 checks pass. The one failure is in `maps.py`, not in the planner.

## Plots

Dark blue cells are obstacles, white cells are free, light blue is the start, green is the goal, and dark red is the trajectory.

PDF example, start (13,2):

![PDF map trajectory](trajectory_pdf_map.png)

Big maze, start (45,4):

![Big maze trajectory](trajectory_big_maze.png)

Both trajectories have the same shape as the figures in the project PDF.

## Bugs found

**1. `maps.py` does not match the PDF map (data bug, not fixed yet).**
In rows 7, 8, 9 and 10, the obstacles are one column too far left. In row 13, the obstacles are also one column too far left.

    row 7   PDF  10001111100000110001    maps.py  10011111000000110001
    row 8   PDF  10001111100000000001    maps.py  10011111000000000001
    row 9   PDF  10000001100000000001    maps.py  10000011000000000001
    row 10  PDF  10000001100000000001    maps.py  10000011000000000001
    row 13  PDF  10000000000011100001    maps.py  10000000000111000001

Effect: `main.py` and `python planner.py` run on the wrong map, so their output will not match the PDF value map. The planner itself gives the exact PDF result when it gets the correct map (Case 1). The fix is to retype these five rows in `maps.py`. The tests do not use `maps.py` for Case 1: they carry their own copy of the map, typed in from the PDF.

**2. No bugs found in `planner.py`.** All 10 cases, the stress test, and the empty-map inputs `[]` and `[[]]` gave the expected results with no crash.

Minor notes, not bugs:
- The docstring of `cell_queue.py` still says "TEMPORARY: the deque version". The class is now a real linked-list queue, so the docstring is out of date.
- `maze_loader.py` uses `scipy.io.loadmat`. The team should confirm that the "no built-in functions" rule allows a library for reading the file.

## Stress test

The stress test makes 200 random maps with a fixed seed, so every run is the same. Each map is 1 to 25 rows by 1 to 25 columns, with an obstacle density of 0 to 60%. Half the maps have a closed border, and half do not, which tests the edge checks. A map has 0, 1, 2 or 3 goals. 80% of starts are on a random open cell. The rest are on any cell, or just outside the map.

Result: **200/200 matched** the separate BFS in every cell. The mix of cases was: path found 128, goal unreachable 25, invalid start 22, no goal 25.

A copy of the stress test is also stored as a comment at the end of `planner.py`, as the assignment allows.

## Timing

Open n x n map with no obstacles, the goal in the top-right corner, and the start in the bottom-left corner. The wave visits every cell, so this is the full work. Times are the best of 3 runs (Python 3.11, Windows laptop).

| n x n | cells | time (s) | µs per cell | ratio to previous |
| --- | ---: | ---: | ---: | ---: |
| 50 x 50 | 2 500 | 0.012 | 4.9 | – |
| 100 x 100 | 10 000 | 0.049 | 4.9 | 4.06 |
| 200 x 200 | 40 000 | 0.200 | 5.0 | 4.05 |
| 400 x 400 | 160 000 | 1.167 | 7.3 | 5.85 |
| 800 x 800 | 640 000 | 4.585 | 7.2 | 3.93 |

Each time n doubles, the number of cells grows 4 times, and the time also grows about 4 times. The time per cell stays about flat. The step at 400 x 400 is probably memory and garbage-collector cost from about 160 000 queue nodes, not extra algorithm work. The time per cell is flat again from 400 to 800.

## Big-O in simple words

Let R be the number of rows and C the number of columns, so the map has R × C cells.

- **Copying the map and finding the goal:** each cell is looked at once, so O(R × C).
- **The wave:** a cell enters the queue only while it is still 0, and gets a value at that moment. So each cell enters the queue at most once. Each time a cell leaves the queue, we look at its 8 neighbours. Total work: 8 × R × C, which is O(R × C).
- **The walk back:** the path visits each cell at most once, and each step looks at up to 8 neighbours. That is at most O(R × C), and usually much less.

**Total time: O(R × C).** Memory is also O(R × C), for the value map and the queue. The timing table supports this: 4 times the cells takes about 4 times the time.
