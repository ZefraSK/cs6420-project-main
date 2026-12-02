// Class: CS6420 - Advanced Algorithm
// Author: Ryan Le
// Last Updated: 12/02/2026

#ifndef ALG_A_STAR_H
#define ALG_A_STAR_H

#include <vector>
#include <string>

struct Cell {
    int r;
    int c;

    bool operator==(const Cell& other) const {
        return r == other.r && c == other.c;
    }
    bool operator!=(const Cell& other) const {
        return !(*this == other);
    }
};

enum class HeuristicType {
    ZERO_DIJKSTRA, // h(u, t) = 0 (Reduces A* to Dijkstra's algorithm)
    MANHATTAN,     // h(u, t) = |u.r - t.r| + |u.c - t.c|
    EUCLIDEAN      // h(u, t) = sqrt((u.r - t.r)^2 + (u.c - t.c)^2)
};

struct SearchStats {
    bool pathFound = false;
    double pathCost = -1.0;
    long long nodesExpanded = 0;
    long long pqOperations = 0;
    double elapsedMicroseconds = 0.0;
    std::vector<Cell> path;
};

// Function: loadGridFromFile
// Description: Reads a 2D weighted grid from a text or CSV file into a 2D vector.
// Input: filename - path to the input grid file; grid - reference to the 2D vector to populate.
// Output: Returns true if the file was successfully opened and parsed, false otherwise.
bool loadGridFromFile(const std::string& filename, std::vector<std::vector<double>>& grid);

// Function: saveGridToFile
// Description: Writes a 2D weighted grid to a file on disk.
// Input: filename - destination file path; grid - 2D vector of cell traversal weights (-1.0 for obstacles).
// Output: Returns true if the file was successfully written, false otherwise.
bool saveGridToFile(const std::string& filename, const std::vector<std::vector<double>>& grid);

// Function: createRandomWeightedGrid
// Description: Generates a 2D grid with blocked obstacles and random integer traversal weights in [1, 5].
// Input: rows - grid height; cols - grid width; obstacleDensity - fraction of blocked cells in [0.0, 1.0]; seed - RNG seed.
// Output: A 2D vector of doubles representing the generated weighted grid.
std::vector<std::vector<double>> createRandomWeightedGrid(int rows, int cols, double obstacleDensity, unsigned int seed);

// Function: createUniformRandomGrid
// Description: Generates a 2D grid with random blocked obstacles and uniform traversal cost (w = 1.0) on open cells.
// Input: rows - grid height; cols - grid width; obstacleDensity - fraction of blocked cells in [0.0, 1.0]; seed - RNG seed.
// Output: A 2D vector of doubles representing the generated uniform-cost grid.
std::vector<std::vector<double>> createUniformRandomGrid(int rows, int cols, double obstacleDensity, unsigned int seed);

// Function: createConcaveTrapGrid
// Description: Generates a deterministic uniform-cost grid (w = 1.0) containing a concave U-shaped obstacle barrier.
// Input: size - dimension N for the N x N grid.
// Output: A 2D vector of doubles representing the concave trap benchmark grid.
std::vector<std::vector<double>> createConcaveTrapGrid(int size);

// Function: computeHeuristic
// Description: Computes the heuristic cost estimate h(u, t) between the current cell and target cell.
// Input: u - current cell; t - target goal cell; type - selected heuristic mode (ZERO_DIJKSTRA, MANHATTAN, or EUCLIDEAN).
// Output: The non-negative estimated remaining distance as a double.
double computeHeuristic(const Cell& u, const Cell& t, HeuristicType type);

// Function: aStarSearch
// Description: Finds the minimum-cost path between start and goal on a 2D grid using A* (or Dijkstra when heuristic is ZERO_DIJKSTRA).
// Input: grid - 2D cell weights (-1.0 for obstacles); start - source cell; goal - target cell; heuristic - heuristic mode; allowDiagonals - enables 8-way movement if true.
// Output: A SearchStats struct containing path validity, optimal cost, node expansions, priority-queue ops, runtime, and reconstructed path.
SearchStats aStarSearch(const std::vector<std::vector<double>>& grid, Cell start, Cell goal,
                        HeuristicType heuristic, bool allowDiagonals = false);

// Function: dijkstraSearch
// Description: Wrapper around aStarSearch that runs Dijkstra's algorithm by setting the heuristic to ZERO_DIJKSTRA.
// Input: grid - 2D cell weights (-1.0 for obstacles); start - source cell; goal - target cell; allowDiagonals - enables 8-way movement if true.
// Output: A SearchStats struct containing path validity, optimal cost, node expansions, priority-queue ops, runtime, and reconstructed path.
SearchStats dijkstraSearch(const std::vector<std::vector<double>>& grid, Cell start, Cell goal,
                           bool allowDiagonals = false);

// Function: printGridWithPath
// Description: Displays the 2D grid in the console with start, goal, obstacles, and the reconstructed shortest path highlighted.
// Input: grid - 2D cell weights; path - sequence of cells from start to goal; start - source cell; goal - target cell.
// Output: None (prints formatted grid visualization to standard output).
void printGridWithPath(const std::vector<std::vector<double>>& grid, const std::vector<Cell>& path,
                       Cell start, Cell goal);

#endif // ALG_A_STAR_H