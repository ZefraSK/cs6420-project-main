# Algorithm A*

A C++ comparative performance investigation of **Dijkstra’s Algorithm** and **A* Search** (using Manhattan and Euclidean heuristics) on 2D weighted grid graphs. This project evaluates how heuristic tightness, terrain weight variance, and obstacle density affect node expansions, priority queue operations, and wall-clock execution time.

---

## How the Code Works

### 1. Unified Search Engine (`src/alg_a_star.cpp` & `include/alg_a_star.h`)
All three pathfinding variants execute through a single CLRS-aligned `aStarSearch()` engine that evaluates vertices by priority score:

$$f(u) = g(u) + h(u, t)$$

- **Dijkstra’s Algorithm (`HeuristicType::ZERO_DIJKSTRA`):** Sets $h(u, t) = 0$, expanding outward uniformly by path cost $g(u)$ alone.
- **A\* with Manhattan Distance (`HeuristicType::MANHATTAN`):** Uses $h(u, t) = \vert{}u_r - t_r\vert{} + \vert{}u_c - t_c\vert{}$, providing an exact admissible lower bound for 4-directional cardinal movement.
- **A\* with Euclidean Distance (`HeuristicType::EUCLIDEAN`):** Uses $h(u, t) = \sqrt{(u_r - t_r)^2 + (u_c - t_c)^2}$, providing an admissible straight-line distance estimate for both 4-directional and 8-directional movement.

### 2. Core Data Structures & Optimizations
- **Min-Priority Queue (`std::priority_queue`):** Orders frontier states by lowest $f$-score, breaking ties in favor of higher $g$-score (nodes closer to the goal).
- **$O(1)$ Grid State Tables:** Uses 2D arrays (`d`, `f`, `parent`, and `closed`) for constant-time distance lookups and closed-set membership checks, paired with lazy deletion for outdated priority queue entries.
- **High-Resolution Timing (`StopWatch`):** Uses the course-provided `StopWatch` utility (`alg_stopwatch.h`) to measure wall-clock execution time in nanoseconds and convert to microseconds ($\mu\text{s}$).

### 3. Python Implementation & Visualization Pipeline (`scripts/`)
Python is used to orchestrate the experimental benchmark matrix, aggregate trial metrics, and generate publication-ready figures for the ACM report and presentation:

- **Automated Benchmark Aggregation:** Parses the CSV outputs produced by the C++ solver across all grid sizes ($N \in \{50, 100, 250, 500\}$), obstacle densities ($0\%$ to $40\%$), and terrain weight configurations, computing mean path costs, node expansions, priority-queue operations, and runtimes across 10 solvable trials per setting.
- **Comparative Plot Generation (`matplotlib` / `pandas`):** Produces the four high-resolution benchmark figures comparing Dijkstra, Manhattan A\*, and Euclidean A\*—including weighted runtime scaling curves, obstacle-density heuristic dilution ratios, concave U-trap bar charts, and uniform-cost speedup plots.
- **Sanity & Optimality Validation:** Cross-checks that all three algorithms return identical optimal path costs on every solvable trial before exporting summary tables and figures.


---

## Project Structure

```text
├── CMakeLists.txt           # Multi-target build config (prog1 and tester)
├── include/
│   ├── alg_a_star.h         # Data structures, heuristics, and solver declarations
│   └── alg_stopwatch.h      # High-resolution wall-clock timer utility
├── src/
│   ├── alg_a_star.cpp       # File I/O, grid generators, Dijkstra, and A* solvers
│   ├── alg_stopwatch.cpp    # StopWatch implementation
│   └── project.cpp          # CLI driver (single-file run, generator, benchmark)
├── test/
│   └── tester.cpp           # Catch2 unit test suite (8 test cases)
└── resources/               # Sample Option A weighted & obstacle grid matrices
```

---

## Input File Format (Option A)

Grid files begin with a `rows cols` header followed by a 2D matrix of floating-point traversal weights:
* **Traversable Cell ($\ge 1.0$):** Positive cost to enter the cell (e.g., `1.0` for flat terrain, `9.0` for rough terrain).
* **Blocked Obstacle (`-1.0`):** Impassable wall cell.

### Included Resource Test Grids (`resources/`)

#### 1. `grid1_open.txt` — 5×5 Open Uniform Terrain (Optimal Cost: `8.00`)
Baseline open grid with uniform step cost `1.0` to verify minimum path length and heuristic node pruning.
```text
5 5
1.0 1.0 1.0 1.0 1.0
1.0 1.0 1.0 1.0 1.0
1.0 1.0 1.0 1.0 1.0
1.0 1.0 1.0 1.0 1.0
1.0 1.0 1.0 1.0 1.0
```

#### 2. `grid2_weighted_detour.txt` — 5×5 Weighted Terrain Detour (Optimal Cost: `8.00`)
Tests cost-sensitive routing where the solver must avoid expensive `9.0` terrain tiles by taking the `1.0` perimeter path.
```text
5 5
1.0 9.0 9.0 9.0 9.0
1.0 9.0 9.0 9.0 1.0
1.0 1.0 1.0 1.0 1.0
1.0 9.0 9.0 9.0 1.0
1.0 1.0 1.0 1.0 1.0
```

#### 3. `grid3_concave_trap.txt` — 7×7 Concave U-Trap Barrier (Optimal Cost: `12.00`)
Tests heuristic guidance when an obstacle wall (`-1.0`) forces the path to route around a concave pocket.
```text
7 7
1.0  1.0  1.0  1.0  1.0  1.0  1.0
1.0 -1.0 -1.0 -1.0 -1.0  1.0  1.0
1.0  1.0  1.0  1.0 -1.0  1.0  1.0
1.0  1.0  1.0  1.0 -1.0  1.0  1.0
1.0  1.0  1.0  1.0 -1.0  1.0  1.0
1.0 -1.0 -1.0 -1.0 -1.0  1.0  1.0
1.0  1.0  1.0  1.0  1.0  1.0  1.0
```

#### 4. `grid4_unreachable.txt` — 5×5 Unreachable Goal (Optimal Cost: `-1.00` / No Path)
Verifies clean termination when a solid horizontal wall of obstacles (`-1.0`) completely disconnects the goal from the start.
```text
5 5
 1.0  1.0  1.0  1.0  1.0
 1.0  1.0  1.0  1.0  1.0
-1.0 -1.0 -1.0 -1.0 -1.0
 1.0  1.0  1.0  1.0  1.0
 1.0  1.0  1.0  1.0  1.0
```

#### 5. `grid5_single_cell.txt` — 1×1 Trivial Start-Equals-Goal Grid (Optimal Cost: `0.00`)
Verifies the boundary case where `start == goal` at `(0, 0)`.
```text
1 1
1.0
```

#### 6. `grid6_maze.txt` — 8×8 Winding Corridor Maze With Mixed Weights (Optimal Cost: `21.00`)
Tests tight obstacle corridors combined with `2.0` weighted chokepoints.
```text
8 8
 1.0  1.0  1.0 -1.0  1.0  1.0  1.0  1.0
-1.0 -1.0  1.0 -1.0  1.0 -1.0 -1.0  1.0
 1.0  1.0  1.0  1.0  1.0 -1.0  1.0  1.0
 1.0 -1.0 -1.0 -1.0 -1.0 -1.0  1.0 -1.0
 1.0  1.0  2.0  2.0  1.0  1.0  1.0 -1.0
-1.0 -1.0 -1.0  1.0 -1.0 -1.0 -1.0 -1.0
 1.0  1.0  1.0  1.0  1.0  1.0  1.0  1.0
 1.0 -1.0 -1.0 -1.0 -1.0 -1.0  1.0  1.0
```

---

## Building and Running

### 1. Compile Executables
From the project root directory:

```bash
mkdir -p build
cd build
cmake ..
make
```

This builds two targets inside `build/`: `prog1` (the main CLI and benchmark runner) and `tester` (the Catch2 unit test runner).

### 2. Run on a Grid File
Solves from top-left `(0, 0)` to bottom-right `(rows - 1, cols - 1)` across all three algorithms and prints an ASCII path visualization (`S` = Start, `G` = Goal, `#` = Obstacle, `*` = Optimal Path):

```bash
./prog1 ../resources/grid2_weighted_detour.txt
```

### 3. Generate a Random Weighted Grid
Generates an Option A matrix file with random terrain weights in $[1.0, 5.0]$ and a given obstacle density ($0.0$ to $1.0$):

```bash
./prog1 --generate 20 20 0.25 ../resources/custom_grid.txt
```

### 4. Run the Benchmark Suite
Runs Experiment 1 (random weighted grids for $N \in \{50, 100, 250, 500\}$ across obstacle densities $0.00\text{–}0.40$, averaged over 10 solvable trials) and Experiment 2 (concave U-trap degradation tests), exporting CSV output:

```bash
./prog1 --benchmark > ../benchmark_results.csv
```

### 5. Run Unit Tests
Executes the 8 Catch2 test cases covering Option A file I/O, optimality equivalence, weighted detours, concave traps, unreachable goals, and boundary conditions:

```bash
./tester
```

---

## Key Experimental Findings

* **Optimality Guarantee:** Across all benchmark grids and test cases, Dijkstra, Manhattan A*, and Euclidean A* return identical optimal path costs, confirming heuristic admissibility.
* **Uniform Terrain & Concave Traps:** On uniform-cost grids ($w = 1.0$), Manhattan A* reduces node expansions by **68.1%** (`19,830` vs. `62,119` nodes) and executes **3.01× faster** than Dijkstra on a $250 \times 250$ concave U-trap.
* **High-Variance Weighted Terrain:** When cell weights vary across $[1.0, 5.0]$ (mean step cost $3.0$) while the unit-step heuristic assumes $w_{\min} = 1.0$, $g(n)$ dominates $f(n)$ at low obstacle densities ($0.00\text{–}0.30$), causing A* to expand nearly the same number of nodes as Dijkstra before pulling ahead at high obstacle density ($d = 0.40$).