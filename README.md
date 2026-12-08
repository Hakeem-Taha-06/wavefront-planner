<div align="center">

# 🌊 Wavefront Planner

**Shortest paths on a grid, found by letting a wave spread out from the goal.**

Wavefront path planning with 8-point connectivity, written from scratch in Python.<br>
SBEG 207 Introduction to Algorithms, Project 1, Cairo University, Faculty of Engineering.

![Python](https://img.shields.io/badge/python-3.9%2B-3776AB?logo=python&logoColor=white)
![Tests](https://img.shields.io/badge/tests-41%20passing-2ea44f)
![Complexity](https://img.shields.io/badge/time-O(rows%20%C3%97%20cols)-orange)
![License](https://img.shields.io/badge/license-MIT-blue)

<img src="report/wavefront_big_maze.gif" alt="The wave spreads through the 242 x 242 maze from the goal, then the shortest path is drawn" width="520">

*The wave leaves the goal (green) and fills the 242 × 242 maze one ring at a time. Then the shortest path (blue) is traced from the start.*

</div>

---

## 📑 Contents

- [What it does](#-what-it-does)
- [Quick start](#-quick-start)
- [How the algorithm works](#-how-the-algorithm-works)
- [Results](#-results)
- [Using `planner` in your own code](#-using-planner-in-your-own-code)
- [Project structure](#-project-structure)
- [Testing](#-testing)
- [Complexity](#-complexity)
- [Problems we solved](#-problems-we-solved)
- [Contributors](#-contributors)

---

## 🎯 What it does

You give it a map and a start cell:

| Cell value | Meaning |
| :---: | --- |
| `0` | free space |
| `1` | obstacle |
| `2` | goal |

It gives back two things:

- **`value_map`**: every free cell labelled with its distance to the goal. The goal is 2, its neighbours are 3, their neighbours are 4, and so on.
- **`trajectory`**: one shortest path from the start to the goal, as a list of `[row, column]` points (1-based, like the project PDF).

The robot may move to any of its **8 neighbours**, so diagonal steps count as one move. When several next cells are equally good, the planner follows a fixed priority order, so the same input always gives the same path.

---

## 🚀 Quick start

```bash
git clone https://github.com/Hakeem-Taha-06/wavefront-planner.git
cd wavefront-planner
pip install -r requirements.txt      # scipy (reads maze.mat) + matplotlib (plots)
```

| Command | What happens |
| --- | --- |
| `python main.py` | Prints the PDF example's `value_map` and `trajectory`, then shows the trajectory map and heatmap for both maps in windows. Writes no files. |
| `python main.py --save` | Same printout, but saves every figure to `report/`: trajectory maps, heatmaps and the two wave animations. |
| `python -m unittest tests -v` | Runs all 41 tests (about 4 s). |
| `python tests.py --timing` | Prints the timing table used for the Big-O section. |

---

## 🧠 How the algorithm works

```mermaid
flowchart TD
    A([planner map, start_row, start_column]) --> B{Start inside the map<br/>and not an obstacle?}
    B -- no --> X1[/"return unfilled copy, []"/]
    B -- yes --> C{Map has a goal?}
    C -- no --> X2[/"return unfilled copy, []"/]
    C -- yes --> D["Put every goal cell (value 2) in a FIFO queue"]
    D --> E["Take the next cell from the queue.<br/>Each free neighbour gets cell value + 1<br/>and joins the queue"]
    E --> F{Queue empty?}
    F -- no --> E
    F -- yes --> G{Did the wave<br/>reach the start?}
    G -- no --> X3[/"return filled value_map, []"/]
    G -- yes --> H["From the start, step to the first neighbour<br/>whose value is exactly 1 lower"]
    H --> I{On the goal?}
    I -- no --> H
    I -- yes --> X4[/"return value_map, trajectory"/]
```

**1. The wave (breadth-first search from the goal).** The goal starts at 2. Every free neighbour of a cell with value *k* gets *k + 1*. A FIFO queue makes sure all cells at distance 1 are labelled before any cell at distance 2, so each value is the true shortest distance + 2. Each cell is labelled once, the first time the wave reaches it.

**2. The walk back.** From the start, the planner keeps stepping to a neighbour whose value is exactly one lower. Every step brings it one move closer to the goal, so the path is a shortest one.

**3. Tie-breaking.** When several neighbours are one lower, the planner takes the first in this order, given by the project. Straight moves come before diagonal ones:

<table>
<tr><td>

|   |   |   |
| :---: | :---: | :---: |
| 8 ↖ | **1 ↑** | 5 ↗ |
| **4 ←** | 🤖 | **2 →** |
| 7 ↙ | **3 ↓** | 6 ↘ |

</td><td>

1. up
2. right
3. down
4. left
5. up-right
6. down-right
7. down-left
8. up-left

</td></tr>
</table>

<details>
<summary><b>🔍 Watch the wave on the small PDF map</b></summary>
<br>
<p align="center">
<img src="report/wavefront_pdf_map.gif" alt="Wave spreading over the 20 x 14 PDF example map" width="560">
</p>

Each frame adds one ring of cells. Cells with the same colour are the same number of moves from the goal.

</details>

---

## 📊 Results

### PDF example: `planner(map, 13, 2)`

The output matches the value map and trajectory printed in the project PDF exactly.

<table>
<tr>
<td align="center"><b>Trajectory map</b></td>
<td align="center"><b>Wave value heatmap</b></td>
</tr>
<tr>
<td><img src="report/trajectory_pdf_map.png" alt="Trajectory on the PDF example map, with the wave value in each cell" width="420"></td>
<td><img src="report/heatmap_pdf_map.png" alt="Heatmap of wave values on the PDF example map" width="420"></td>
</tr>
</table>

<details>
<summary><b>🖨️ Show the printed output of <code>python main.py</code></b></summary>

```text
value_map =
  1   1   1   1   1   1   1   1   1   1   1   1   1   1   1   1   1   1   1   1
  1  21  20  19  18  18   1   1  14  14  14  14  14  14   1   1   3   3   3   1
  1  21  20  19  18  17   1   1  14  13  13  13  13  13   1   1   3   2   3   1
  1  21  20  19  18  17  16  15  14  13  12  12  12  12   1   1   3   3   3   1
  1  21  20  19  18  17  16  15  14  13  12  11  11  11   1   1   4   4   4   1
  1  21  20  19  18  17  16  15  14  13  12  11  10  10   1   1   5   5   5   1
  1  21  20  19   1   1   1   1   1  13  12  11  10   9   1   1   6   6   6   1
  1  21  20  19   1   1   1   1   1  13  12  11  10   9   8   7   7   7   7   1
  1  21  20  19  18  17  17   1   1  13  12  11  10   9   8   8   8   8   8   1
  1  21  20  19  18  17  16   1   1  13  12  11  10   9   9   9   9   9   9   1
  1  21  20  19  18  17  16  15  14  13  12  11  10  10   1  10  10  10  10   1
  1  21  20  19  18  17  16  15  14  13  12  11  11   1   1  11  11  11  11   1
  1  21  20  19  18  17  16  15  14  13  12  12   1   1   1  12  12  12  12   1
  1   1   1   1   1   1   1   1   1   1   1   1   1   1   1   1   1   1   1   1

trajectory =
 13   2
 13   3
 13   4
 13   5
 13   6
 13   7
 13   8
 13   9
 13  10
 13  11
 12  12
 11  13
 10  14
  9  15
  8  16
  7  17
  6  17
  5  17
  4  17
  3  18
```

</details>

### Big maze: `planner(maze, 45, 4)`

`maze.mat` holds a 242 × 242 maze. The goal is at (5, 150), and the shortest path from (45, 4) has **2234 points**. The heatmap shows how far each corridor is from the goal: the wave values go from 2 up to 2286.

<table>
<tr>
<td align="center"><b>Trajectory map</b></td>
<td align="center"><b>Wave value heatmap</b></td>
</tr>
<tr>
<td><img src="report/trajectory_big_maze.png" alt="Shortest path through the big maze" width="420"></td>
<td><img src="report/heatmap_big_maze.png" alt="Heatmap of wave values in the big maze" width="420"></td>
</tr>
</table>

---

## 🧩 Using `planner` in your own code

```python
from planner import planner

grid = [
    [1, 1, 1, 1, 1],
    [1, 0, 0, 0, 1],
    [1, 0, 1, 2, 1],
    [1, 1, 1, 1, 1],
]
value_map, trajectory = planner(grid, 3, 2)   # start: row 3, column 2 (1-based)

print(trajectory)   # [[3, 2], [2, 3], [3, 4]]
```

The map can be a list of lists or a numpy array of any number type, for example the `uint8` array that `scipy.io.loadmat` returns. The input map is never changed. What comes back depends on the case:

| Case | `value_map` | `trajectory` |
| --- | --- | --- |
| ✅ Goal reachable | filled with wave values | start → goal, both included |
| 🎯 Start is the goal | filled | one point: `[[row, column]]` |
| 🧱 Goal unreachable | filled; the start cell stays `0` | `[]` |
| 🚫 Start outside the map or on an obstacle | unfilled copy of the map | `[]` |
| ❓ Map has no goal | unfilled copy of the map | `[]` |

<details>
<summary><b>🎨 Plot a map yourself</b></summary>

```python
from visualize import plot_result, plot_heatmap, animate_wavefront, print_result

print_result(value_map, trajectory)                         # PDF-style printout
plot_result(grid, trajectory, "My map", value_map=value_map)  # opens a window
plot_heatmap(value_map, trajectory, "My heatmap", save_path="heatmap.png")
animate_wavefront(value_map, trajectory, "My wave", "wave.gif")
```

Every plotting function shows a window when `save_path` is left out, and saves the figure when it is given.

</details>

---

## 📁 Project structure

```text
wavefront-planner/
├── planner.py          # the wavefront algorithm: planner(map, start_row, start_column)
├── cell_queue.py       # FIFO queue as a linked list, written from scratch
├── common.py           # shared constants: FREE, OBSTACLE, GOAL and the neighbour order
├── maps.py             # the 20 x 14 example map from the project PDF
├── maze_loader.py      # reads maze.mat into a list of rows
├── maze.mat            # the 242 x 242 big maze
├── visualize.py        # printout, trajectory map, heatmap, wave animation
├── main.py             # runs both required cases
├── tests.py            # 41 unittest tests + timing table
├── requirements.txt    # scipy, matplotlib
└── report/
    ├── testing.md          # full testing report
    ├── planner_problems.md # problems met while writing the planner
    ├── outline.md          # report outline
    └── *.png, *.gif        # figures made by python main.py --save
```

---

## 🧪 Testing

**41 tests, all passing.** Every path the planner returns is checked against six rules:

1. It starts at the start and ends on the goal.
2. Every step goes to one of the 8 neighbours.
3. No step lands on an obstacle.
4. The value drops by exactly 1 at every step.
5. Its length is `value_map[start] - 1`, which proves it is a shortest path.
6. Ties follow the priority order above.

<details>
<summary><b>📋 What the 41 tests cover</b></summary>

| Group | Tests |
| --- | --- |
| PDF example | `maps.py` equals the PDF map; neighbour order equals the PDF order; value map and trajectory equal the PDF exactly |
| The five required cases | valid start, start on goal, goal unreachable, invalid start (on an obstacle, 6 kinds of outside), no goal |
| Edge cases | no outer wall, single row, single column, 1 × 1 map, diagonal gap, narrow corridor, two goals, 60 × 80 open map, input not modified, same result twice |
| Queue | FIFO order, empty queue error, reuse, 1000 items |
| Big maze | loads correctly, start is free, value map matches BFS, trajectory passes all six rules |
| Input types | numpy arrays (`uint8`, `int64`, `float64`) and the raw `maze.mat` array from `scipy.io.loadmat` give the same correct results |
| Stress tests | **500 random maps** compared cell by cell with a separate BFS, including maps with no border, no goal, several goals and starts outside the map |

The full results, the timing data and the bug the tests found are in [`report/testing.md`](report/testing.md).

</details>

---

## ⏱️ Complexity

With **R** rows and **C** columns:

| Step | Work | Why |
| --- | --- | --- |
| Copy the map, find the goal | O(R × C) | each cell is read once |
| The wave | O(R × C) | each cell joins the queue at most once and checks 8 neighbours |
| The walk back | O(R × C) | the path visits each cell at most once |
| **Total time** | **O(R × C)** | |
| Memory | O(R × C) | the value map and the queue |

The timing test agrees: when the number of cells grows 4 times, the time grows about 4 times.

| Map | Cells | Time (s) |
| --- | ---: | ---: |
| 50 × 50 | 2,500 | 0.013 |
| 100 × 100 | 10,000 | 0.049 |
| 200 × 200 | 40,000 | 0.198 |
| 400 × 400 | 160,000 | 1.041 |
| 800 × 800 | 640,000 | 4.667 |

---

## 🛠️ Problems we solved

<details>
<summary><b>Show the main problems and how we fixed them</b></summary>

- **1-based vs 0-based indices.** The PDF counts rows and columns from 1, and Python counts from 0. The start is converted once at the top of `planner`, and converted back only when a point is added to the trajectory.
- **An endless walk back.** An early version started the walk from a 1-based point as if it were 0-based, so it never reached the goal. The walk now starts from the converted cell, and raises an error if it ever gets stuck.
- **Telling "start on goal" from "unreachable".** Start on goal gives a one-point trajectory; an unreachable goal gives `[]`. Reachability is only known after the wave, so it is checked then.
- **Wave values stuck at 255.** `scipy.io.loadmat` reads `maze.mat` as `uint8`, which stops at 255, and the planner kept that type, so big values wrapped back to 0. The planner now copies every cell as a Python `int`, and a test passes the raw `maze.mat` array to make sure.
- **A typo in the example map.** Five rows of `maps.py` were one column off from the PDF. The trajectory test still passed, but the value map test caught it. Now a separate test compares the map with the PDF row by row.

More detail is in [`report/planner_problems.md`](report/planner_problems.md) and [`report/testing.md`](report/testing.md).

</details>

---

## 👥 Contributors

- Ahmad AbdulQader
- Fady Nasser
- Hakeem Mohammed
- Mahmoud Mazen
- Yomna Sabry

<div align="center">
<sub>Licensed under the <a href="LICENSE">MIT License</a>.</sub>
</div>
