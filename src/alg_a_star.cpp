// Class: CS6420 - Advanced Algorithm
// Author: Ryan Le
// Last Updated: 12/02/2026

#include "alg_a_star.h"
#include "alg_stopwatch.h"

#include <queue>
#include <cmath>
#include <limits>
#include <fstream>
#include <iostream>
#include <iomanip>
#include <random>
#include <algorithm>

namespace {

struct PQNode {
    int r;
    int c;
    double f;
    double g;

    // Order min-heap by f-score; break ties by preferring higher g (deeper progress)
    bool operator>(const PQNode& other) const {
        if (std::abs(f - other.f) > 1e-9) {
            return f > other.f;
        }
        return g < other.g;
    }
};

} // namespace

bool loadGridFromFile(const std::string& filename, std::vector<std::vector<double>>& grid) {
    // Open input stream and verify file access
    std::ifstream inFile(filename);
    if (!inFile.is_open()) {
        std::cerr << "Error: Could not open grid file '" << filename << "'\n";
        return false;
    }

    // Parse and validate grid dimensions
    int rows = 0, cols = 0;
    if (!(inFile >> rows >> cols) || rows <= 0 || cols <= 0) {
        std::cerr << "Error: Invalid grid dimensions in '" << filename << "'\n";
        return false;
    }

    // Read cell weights row by row into the 2D grid
    grid.assign(rows, std::vector<double>(cols, 1.0));
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            if (!(inFile >> grid[r][c])) {
                std::cerr << "Error: Unexpected EOF while reading cell (" << r << ", " << c << ")\n";
                return false;
            }
        }
    }
    return true;
}

bool saveGridToFile(const std::string& filename, const std::vector<std::vector<double>>& grid) {
    if (grid.empty() || grid[0].empty()) return false;

    // Open output stream and verify file access
    std::ofstream outFile(filename);
    if (!outFile.is_open()) {
        std::cerr << "Error: Could not write to '" << filename << "'\n";
        return false;
    }

    // Write grid dimensions header
    int rows = static_cast<int>(grid.size());
    int cols = static_cast<int>(grid[0].size());
    outFile << rows << " " << cols << "\n";
    outFile << std::fixed << std::setprecision(1);

    // Serialize formatted cell weights row by row
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            outFile << std::setw(5) << grid[r][c] << (c + 1 < cols ? " " : "");
        }
        outFile << "\n";
    }
    return true;
}

std::vector<std::vector<double>> createRandomWeightedGrid(int rows, int cols, double obstacleDensity, unsigned int seed) {
    // Initialize seeded RNG and uniform distributions for obstacles and weights
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> probDist(0.0, 1.0);
    std::uniform_int_distribution<int> weightDist(1, 5);

    // Populate cells with either obstacles (-1.0) or random weights in [1, 5]
    std::vector<std::vector<double>> grid(rows, std::vector<double>(cols, 1.0));
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            if (probDist(rng) < obstacleDensity) {
                grid[r][c] = -1.0;
            } else {
                grid[r][c] = static_cast<double>(weightDist(rng));
            }
        }
    }

    // Keep top-left start and bottom-right goal traversable
    grid[0][0] = 1.0;
    grid[rows - 1][cols - 1] = 1.0;
    return grid;
}

std::vector<std::vector<double>> createUniformRandomGrid(int rows, int cols, double obstacleDensity, unsigned int seed) {
    // Initialize seeded RNG and uniform obstacle probability distribution
    std::mt19937 rng(seed);
    std::uniform_real_distribution<double> probDist(0.0, 1.0);

    // Place random obstacles (-1.0) while leaving open cells at uniform cost (1.0)
    std::vector<std::vector<double>> grid(rows, std::vector<double>(cols, 1.0));
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            if (probDist(rng) < obstacleDensity) {
                grid[r][c] = -1.0;
            }
        }
    }

    // Keep corner and center endpoints open for benchmarking
    grid[0][0] = 1.0;
    grid[rows / 2][cols / 2] = 1.0;
    grid[rows - 1][cols - 1] = 1.0;
    return grid;
}

std::vector<std::vector<double>> createConcaveTrapGrid(int size) {
    // Start with an open uniform-cost grid and compute U-trap geometry
    std::vector<std::vector<double>> grid(size, std::vector<double>(size, 1.0));
    if (size < 10) return grid;

    int midR = size / 2;
    int trapCol = (size * 3) / 4;
    int halfHeight = size / 3;
    int armLength = size / 2;

    // Carve vertical back wall of the U-trap
    for (int r = midR - halfHeight; r <= midR + halfHeight; ++r) {
        if (r >= 0 && r < size) grid[r][trapCol] = -1.0;
    }

    // Carve top and bottom horizontal arms extending left toward the start
    for (int c = trapCol - armLength; c <= trapCol; ++c) {
        if (c >= 0 && c < size) {
            if (midR - halfHeight >= 0) grid[midR - halfHeight][c] = -1.0;
            if (midR + halfHeight < size) grid[midR + halfHeight][c] = -1.0;
        }
    }
    return grid;
}

double computeHeuristic(const Cell& u, const Cell& t, HeuristicType type) {
    // Compute row and column deltas between current cell and target
    double dr = std::abs(static_cast<double>(u.r - t.r));
    double dc = std::abs(static_cast<double>(u.c - t.c));

    // Evaluate distance metric based on selected heuristic mode
    switch (type) {
        case HeuristicType::ZERO_DIJKSTRA:
            return 0.0;
        case HeuristicType::MANHATTAN:
            return dr + dc;
        case HeuristicType::EUCLIDEAN:
            return std::sqrt(dr * dr + dc * dc);
    }
    return 0.0;
}

SearchStats aStarSearch(const std::vector<std::vector<double>>& grid, Cell start, Cell goal,
                        HeuristicType heuristic, bool allowDiagonals) {
    SearchStats stats;
    if (grid.empty() || grid[0].empty()) return stats;

    int rows = static_cast<int>(grid.size());
    int cols = static_cast<int>(grid[0].size());

    auto inBounds = [&](int r, int c) {
        return r >= 0 && r < rows && c >= 0 && c < cols;
    };

    // Validate start and goal bounds and confirm neither cell is blocked
    if (!inBounds(start.r, start.c) || !inBounds(goal.r, goal.c)) return stats;
    if (grid[start.r][start.c] < 0.0 || grid[goal.r][goal.c] < 0.0) return stats;

    // Allocate distance, f-score, parent, and closed-set tracking tables
    const double INF = std::numeric_limits<double>::infinity();
    std::vector<std::vector<double>> d(rows, std::vector<double>(cols, INF));
    std::vector<std::vector<double>> f(rows, std::vector<double>(cols, INF));
    std::vector<std::vector<Cell>> parent(rows, std::vector<Cell>(cols, {-1, -1}));
    std::vector<std::vector<bool>> closed(rows, std::vector<bool>(cols, false));

    // Configure 4-way cardinal or 8-way diagonal neighbor offsets
    const int dr4[4] = {-1, 1, 0, 0};
    const int dc4[4] = {0, 0, -1, 1};
    const int dr8[8] = {-1, 1, 0, 0, -1, -1, 1, 1};
    const int dc8[8] = {0, 0, -1, 1, -1, 1, -1, 1};

    int numDirs = allowDiagonals ? 8 : 4;
    const int* dr = allowDiagonals ? dr8 : dr4;
    const int* dc = allowDiagonals ? dc8 : dc4;

    // Start wall-clock timer and push the source cell into the open queue
    StopWatch timer;

    d[start.r][start.c] = 0.0;
    f[start.r][start.c] = computeHeuristic(start, goal, heuristic);

    std::priority_queue<PQNode, std::vector<PQNode>, std::greater<PQNode>> Q;
    Q.push({start.r, start.c, f[start.r][start.c], 0.0});
    stats.pqOperations++;

    // Main best-first search loop
    while (!Q.empty()) {
        PQNode curr = Q.top();
        Q.pop();
        stats.pqOperations++;

        int ur = curr.r;
        int uc = curr.c;

        // Ignore outdated entries via lazy deletion and mark current cell closed
        if (closed[ur][uc]) continue;
        closed[ur][uc] = true;
        stats.nodesExpanded++;

        // Terminate early once the goal cell is extracted
        if (ur == goal.r && uc == goal.c) {
            stats.pathFound = true;
            stats.pathCost = d[ur][uc];
            break;
        }

        // Relax each traversable, unclosed neighbor cell
        for (int dir = 0; dir < numDirs; ++dir) {
            int vr = ur + dr[dir];
            int vc = uc + dc[dir];

            if (!inBounds(vr, vc) || grid[vr][vc] < 0.0 || closed[vr][vc]) {
                continue;
            }

            double stepMultiplier = (allowDiagonals && dir >= 4) ? std::sqrt(2.0) : 1.0;
            double edgeWeight = grid[vr][vc] * stepMultiplier;
            double tentativeG = d[ur][uc] + edgeWeight;

            if (tentativeG < d[vr][vc]) {
                d[vr][vc] = tentativeG;
                parent[vr][vc] = {ur, uc};
                double h = computeHeuristic({vr, vc}, goal, heuristic);
                f[vr][vc] = tentativeG + h;
                Q.push({vr, vc, f[vr][vc], tentativeG});
                stats.pqOperations++;
            }
        }
    }

    // Stop timer and convert elapsed nanoseconds to microseconds
    stats.elapsedMicroseconds = timer.elapsed_time() / 1000.0;

    // Backtrack parent pointers from goal to start to build the final path
    if (stats.pathFound) {
        Cell curr = goal;
        while (curr.r != -1 && curr.c != -1) {
            stats.path.push_back(curr);
            if (curr == start) break;
            curr = parent[curr.r][curr.c];
        }
        std::reverse(stats.path.begin(), stats.path.end());
    }

    return stats;
}

SearchStats dijkstraSearch(const std::vector<std::vector<double>>& grid, Cell start, Cell goal,
                           bool allowDiagonals) {
    // Delegate to unified A* engine with heuristic set to zero
    return aStarSearch(grid, start, goal, HeuristicType::ZERO_DIJKSTRA, allowDiagonals);
}

void printGridWithPath(const std::vector<std::vector<double>>& grid, const std::vector<Cell>& path,
                       Cell start, Cell goal) {
    if (grid.empty() || grid[0].empty()) return;

    int rows = static_cast<int>(grid.size());
    int cols = static_cast<int>(grid[0].size());

    // Skip console output for grids larger than 40x40
    if (rows > 40 || cols > 40) {
        std::cout << "[Grid is " << rows << "x" << cols << " — skipping ASCII map printout]\n";
        return;
    }

    // Build character buffer encoding open terrain, weights, and obstacles
    std::vector<std::vector<char>> canvas(rows, std::vector<char>(cols, '.'));
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            if (grid[r][c] < 0.0) {
                canvas[r][c] = '#';
            } else if (grid[r][c] > 1.0) {
                int wInt = static_cast<int>(std::round(grid[r][c]));
                canvas[r][c] = (wInt <= 9) ? static_cast<char>('0' + wInt) : '+';
            }
        }
    }

    // Overlay shortest path markers, start ('S'), and goal ('G')
    for (const auto& cell : path) {
        canvas[cell.r][cell.c] = '*';
    }
    canvas[start.r][start.c] = 'S';
    canvas[goal.r][goal.c] = 'G';

    // Print formatted grid to stdout
    for (int r = 0; r < rows; ++r) {
        for (int c = 0; c < cols; ++c) {
            std::cout << canvas[r][c] << ' ';
        }
        std::cout << "\n";
    }
}