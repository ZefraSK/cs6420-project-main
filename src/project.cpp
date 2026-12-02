/******************************************************************************
 *  File: project.cpp
 *  CLI Driver & Experimental Benchmark Suite for A* Search vs. Dijkstra.
 *
 *  Usage:
 *    ./prog1 <grid_file.txt>
 *    ./prog1 --generate <rows> <cols> <obstacle_density> <output_file.txt>
 *    ./prog1 --benchmark
 ******************************************************************************/

#include "alg_a_star.h"

#include <iostream>
#include <iomanip>
#include <string>
#include <vector>
#include <cstdlib>

namespace {

void printUsage(const char* progName) {
    std::cout << "Usage:\n"
              << "  " << progName << " <grid_file.txt>\n"
              << "  " << progName << " --generate <rows> <cols> <obstacle_density> <output_file.txt>\n"
              << "  " << progName << " --benchmark\n";
}

void runSingleFileDemo(const std::string& filename) {
    std::vector<std::vector<double>> grid;
    if (!loadGridFromFile(filename, grid)) {
        std::exit(1);
    }

    int rows = static_cast<int>(grid.size());
    int cols = static_cast<int>(grid[0].size());
    Cell start{0, 0};
    Cell goal{rows - 1, cols - 1};

    std::cout << "=================================================================\n";
    std::cout << "Loaded Grid: " << filename << " (" << rows << "x" << cols << ")\n";
    std::cout << "Start: (" << start.r << ", " << start.c << ") -> Goal: (" << goal.r << ", " << goal.c << ")\n";
    std::cout << "=================================================================\n\n";

    SearchStats resD = dijkstraSearch(grid, start, goal, false);
    SearchStats resM = aStarSearch(grid, start, goal, HeuristicType::MANHATTAN, false);
    SearchStats resE = aStarSearch(grid, start, goal, HeuristicType::EUCLIDEAN, false);

    std::cout << std::left << std::setw(18) << "Algorithm"
              << std::setw(12) << "Found"
              << std::setw(14) << "Path Cost"
              << std::setw(16) << "Expanded"
              << std::setw(16) << "PQ Ops"
              << "Time (us)\n";
    std::cout << std::string(88, '-') << "\n";

    auto printRow = [](const std::string& name, const SearchStats& s) {
        std::cout << std::left << std::setw(18) << name
                  << std::setw(12) << (s.pathFound ? "Yes" : "No")
                  << std::setw(14) << std::fixed << std::setprecision(2) << s.pathCost
                  << std::setw(16) << s.nodesExpanded
                  << std::setw(16) << s.pqOperations
                  << std::fixed << std::setprecision(2) << s.elapsedMicroseconds << "\n";
    };

    printRow("Dijkstra (h=0)", resD);
    printRow("A* (Manhattan)", resM);
    printRow("A* (Euclidean)", resE);

    std::cout << "\nOptimal Path Visualization (A* Manhattan):\n";
    printGridWithPath(grid, resM.path, start, goal);
}

void runBenchmarks() {
    const std::vector<int> gridSizes = {50, 100, 250, 500};
    const std::vector<double> densities = {0.00, 0.10, 0.20, 0.30, 0.40};
    const int trialsPerConfig = 10;

    // -------------------------------------------------------------------------
    // EXPERIMENT 1: Weighted Terrain (w in [1, 5]), Corner-to-Corner Scaling
    // -------------------------------------------------------------------------
    std::cout << "=== EXPERIMENT 1: RANDOM WEIGHTED GRIDS (Averaged over " << trialsPerConfig << " solvable trials) ===\n";
    std::cout << "N,Density,Heuristic,SolvedTrials,AvgPathCost,AvgExpanded,AvgPQOps,AvgTime_us\n";

    for (int N : gridSizes) {
        for (double density : densities) {
            int solvedCount = 0;
            double sumCost[3] = {0.0, 0.0, 0.0};
            double sumExp[3]  = {0.0, 0.0, 0.0};
            double sumPQ[3]   = {0.0, 0.0, 0.0};
            double sumTime[3] = {0.0, 0.0, 0.0};

            unsigned int seed = 1000 + N * 10 + static_cast<unsigned int>(density * 100);
            Cell start{0, 0};
            Cell goal{N - 1, N - 1};

            int attempts = 0;
            while (solvedCount < trialsPerConfig && attempts < 200) {
                auto grid = createRandomWeightedGrid(N, N, density, seed + attempts++);
                SearchStats resD = dijkstraSearch(grid, start, goal, false);
                if (!resD.pathFound) continue;

                SearchStats resM = aStarSearch(grid, start, goal, HeuristicType::MANHATTAN, false);
                SearchStats resE = aStarSearch(grid, start, goal, HeuristicType::EUCLIDEAN, false);

                SearchStats all[3] = {resD, resM, resE};
                for (int i = 0; i < 3; ++i) {
                    sumCost[i] += all[i].pathCost;
                    sumExp[i]  += all[i].nodesExpanded;
                    sumPQ[i]   += all[i].pqOperations;
                    sumTime[i] += all[i].elapsedMicroseconds;
                }
                solvedCount++;
            }

            const char* names[3] = {"Dijkstra", "A*_Manhattan", "A*_Euclidean"};
            for (int i = 0; i < 3; ++i) {
                std::cout << N << ","
                          << std::fixed << std::setprecision(2) << density << ","
                          << names[i] << ","
                          << solvedCount << ","
                          << std::setprecision(2) << (solvedCount > 0 ? sumCost[i] / solvedCount : -1.0) << ","
                          << std::setprecision(1) << (solvedCount > 0 ? sumExp[i] / solvedCount : 0.0) << ","
                          << std::setprecision(1) << (solvedCount > 0 ? sumPQ[i] / solvedCount : 0.0) << ","
                          << std::setprecision(2) << (solvedCount > 0 ? sumTime[i] / solvedCount : 0.0) << "\n";
            }
        }
    }

    // -------------------------------------------------------------------------
    // EXPERIMENT 2: Concave U-Trap Obstacle Barrier (w = 1.0)
    // -------------------------------------------------------------------------
    std::cout << "\n=== EXPERIMENT 2: CONCAVE U-TRAP BARRIER (Degradation Test) ===\n";
    std::cout << "N,Heuristic,PathCost,ExpandedNodes,PQOperations,Time_us\n";

    for (int N : {50, 100, 250}) {
        auto trapGrid = createConcaveTrapGrid(N);
        Cell start{N / 2, N / 4};
        Cell goal{N / 2, N - 2};

        SearchStats resD = dijkstraSearch(trapGrid, start, goal, false);
        SearchStats resM = aStarSearch(trapGrid, start, goal, HeuristicType::MANHATTAN, false);
        SearchStats resE = aStarSearch(trapGrid, start, goal, HeuristicType::EUCLIDEAN, false);

        const char* names[3] = {"Dijkstra", "A*_Manhattan", "A*_Euclidean"};
        SearchStats all[3] = {resD, resM, resE};
        for (int i = 0; i < 3; ++i) {
            std::cout << N << ","
                      << names[i] << ","
                      << std::fixed << std::setprecision(2) << all[i].pathCost << ","
                      << all[i].nodesExpanded << ","
                      << all[i].pqOperations << ","
                      << std::setprecision(2) << all[i].elapsedMicroseconds << "\n";
        }
    }

    // -------------------------------------------------------------------------
    // EXPERIMENT 3: Uniform Weight (w = 1.0) Center-to-Corner Scaling
    // -------------------------------------------------------------------------
    std::cout << "\n=== EXPERIMENT 3: UNIFORM WEIGHT (w = 1.0) CENTER-TO-CORNER SCALING (Averaged over " << trialsPerConfig << " solvable trials) ===\n";
    std::cout << "N,Density,Heuristic,SolvedTrials,AvgPathCost,AvgExpanded,AvgPQOps,AvgTime_us\n";

    for (int N : gridSizes) {
        for (double density : densities) {
            int solvedCount = 0;
            double sumCost[3] = {0.0, 0.0, 0.0};
            double sumExp[3]  = {0.0, 0.0, 0.0};
            double sumPQ[3]   = {0.0, 0.0, 0.0};
            double sumTime[3] = {0.0, 0.0, 0.0};

            unsigned int seed = 5000 + N * 10 + static_cast<unsigned int>(density * 100);
            Cell centerStart{N / 2, N / 2};
            Cell cornerGoal{N - 1, N - 1};

            int attempts = 0;
            while (solvedCount < trialsPerConfig && attempts < 200) {
                auto grid = createUniformRandomGrid(N, N, density, seed + attempts++);
                SearchStats resD = dijkstraSearch(grid, centerStart, cornerGoal, false);
                if (!resD.pathFound) continue;

                SearchStats resM = aStarSearch(grid, centerStart, cornerGoal, HeuristicType::MANHATTAN, false);
                SearchStats resE = aStarSearch(grid, centerStart, cornerGoal, HeuristicType::EUCLIDEAN, false);

                SearchStats all[3] = {resD, resM, resE};
                for (int i = 0; i < 3; ++i) {
                    sumCost[i] += all[i].pathCost;
                    sumExp[i]  += all[i].nodesExpanded;
                    sumPQ[i]   += all[i].pqOperations;
                    sumTime[i] += all[i].elapsedMicroseconds;
                }
                solvedCount++;
            }

            const char* names[3] = {"Dijkstra", "A*_Manhattan", "A*_Euclidean"};
            for (int i = 0; i < 3; ++i) {
                std::cout << N << ","
                          << std::fixed << std::setprecision(2) << density << ","
                          << names[i] << ","
                          << solvedCount << ","
                          << std::setprecision(2) << (solvedCount > 0 ? sumCost[i] / solvedCount : -1.0) << ","
                          << std::setprecision(1) << (solvedCount > 0 ? sumExp[i] / solvedCount : 0.0) << ","
                          << std::setprecision(1) << (solvedCount > 0 ? sumPQ[i] / solvedCount : 0.0) << ","
                          << std::setprecision(2) << (solvedCount > 0 ? sumTime[i] / solvedCount : 0.0) << "\n";
            }
        }
    }
}

} // namespace

int main(int argc, char* argv[]) {
    if (argc < 2) {
        printUsage(argv[0]);
        return 1;
    }

    std::string mode = argv[1];
    if (mode == "--benchmark") {
        runBenchmarks();
        return 0;
    }

    if (mode == "--generate") {
        if (argc < 6) {
            printUsage(argv[0]);
            return 1;
        }
        int rows = std::stoi(argv[2]);
        int cols = std::stoi(argv[3]);
        double density = std::stod(argv[4]);
        std::string outPath = argv[5];

        auto grid = createRandomWeightedGrid(rows, cols, density, 42);
        if (saveGridToFile(outPath, grid)) {
            std::cout << "Generated " << rows << "x" << cols << " grid (density=" << density
                      << ") -> " << outPath << "\n";
            return 0;
        }
        return 1;
    }

    runSingleFileDemo(mode);
    return 0;
}