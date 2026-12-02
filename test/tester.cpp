#define CATCH_CONFIG_MAIN
#include <catch2/catch_all.hpp>

#include "alg_a_star.h"

#include <vector>
#include <string>
#include <cmath>
#include <cstdio>
#include <filesystem>

namespace {

// Checks ../resources/ first (default when running ./tester from build/),
// falling back to resources/ if executed from the project root.
bool loadResourceGrid(const std::string& filename, std::vector<std::vector<double>>& grid) {
    const std::string buildRelativePath = "../resources/" + filename;
    if (std::filesystem::exists(buildRelativePath)) {
        return loadGridFromFile(buildRelativePath, grid);
    }
    return loadGridFromFile("resources/" + filename, grid);
}

} // namespace

TEST_CASE("1. Option A File I/O Round-Trip and Error Handling", "[io][file]") {
    SECTION("Save and reload an Option A weighted grid") {
        std::vector<std::vector<double>> original = {
            {1.0,  2.5, -1.0},
            {4.0,  1.0,  3.5}
        };

        const std::string tempPath = "temp_test_grid.txt";
        REQUIRE(saveGridToFile(tempPath, original));

        std::vector<std::vector<double>> loaded;
        REQUIRE(loadGridFromFile(tempPath, loaded));
        REQUIRE(loaded.size() == 2);
        REQUIRE(loaded[0].size() == 3);

        for (size_t r = 0; r < original.size(); ++r) {
            for (size_t c = 0; c < original[r].size(); ++c) {
                CHECK(loaded[r][c] == Catch::Approx(original[r][c]));
            }
        }

        std::remove(tempPath.c_str());
    }

    SECTION("Gracefully reject missing file") {
        std::vector<std::vector<double>> grid;
        CHECK_FALSE(loadGridFromFile("../resources/does_not_exist_999.txt", grid));
    }
}

TEST_CASE("2. Trivial Start Equals Goal and Single-Cell 1x1 Grid", "[edge][trivial]") {
    std::vector<std::vector<double>> grid;
    REQUIRE(loadResourceGrid("grid5_single_cell.txt", grid));

    Cell start{0, 0};
    Cell goal{0, 0};

    SearchStats dRes = dijkstraSearch(grid, start, goal, false);
    SearchStats mRes = aStarSearch(grid, start, goal, HeuristicType::MANHATTAN, false);
    SearchStats eRes = aStarSearch(grid, start, goal, HeuristicType::EUCLIDEAN, false);

    REQUIRE(dRes.pathFound);
    REQUIRE(mRes.pathFound);
    REQUIRE(eRes.pathFound);

    CHECK(dRes.pathCost == Catch::Approx(0.0));
    CHECK(mRes.pathCost == Catch::Approx(0.0));
    CHECK(eRes.pathCost == Catch::Approx(0.0));

    CHECK(dRes.path.size() == 1);
    CHECK(mRes.path.size() == 1);
    CHECK(mRes.path[0] == start);
    CHECK(mRes.nodesExpanded == 1);
}

TEST_CASE("3. Open Uniform Grid Optimality Equivalence and Node Pruning", "[core][open]") {
    std::vector<std::vector<double>> grid;
    REQUIRE(loadResourceGrid("grid1_open.txt", grid));

    Cell start{0, 0};
    Cell goal{4, 4};

    SearchStats dRes = dijkstraSearch(grid, start, goal, false);
    SearchStats mRes = aStarSearch(grid, start, goal, HeuristicType::MANHATTAN, false);
    SearchStats eRes = aStarSearch(grid, start, goal, HeuristicType::EUCLIDEAN, false);

    REQUIRE(dRes.pathFound);
    REQUIRE(mRes.pathFound);
    REQUIRE(eRes.pathFound);

    CHECK(dRes.pathCost == Catch::Approx(8.0));
    CHECK(mRes.pathCost == Catch::Approx(8.0));
    CHECK(eRes.pathCost == Catch::Approx(8.0));

    CHECK(mRes.path.front() == start);
    CHECK(mRes.path.back() == goal);
    CHECK(mRes.path.size() == 9);

    CHECK(mRes.nodesExpanded < dRes.nodesExpanded);
    CHECK(eRes.nodesExpanded < dRes.nodesExpanded);
    CHECK(mRes.nodesExpanded <= eRes.nodesExpanded);
}

TEST_CASE("4. Weighted Terrain Detour Avoidance", "[core][weighted]") {
    std::vector<std::vector<double>> grid;
    REQUIRE(loadResourceGrid("grid2_weighted_detour.txt", grid));

    Cell start{0, 0};
    Cell goal{4, 4};

    SearchStats dRes = dijkstraSearch(grid, start, goal, false);
    SearchStats mRes = aStarSearch(grid, start, goal, HeuristicType::MANHATTAN, false);
    SearchStats eRes = aStarSearch(grid, start, goal, HeuristicType::EUCLIDEAN, false);

    REQUIRE(dRes.pathFound);
    REQUIRE(mRes.pathFound);
    REQUIRE(eRes.pathFound);

    CHECK(dRes.pathCost == Catch::Approx(8.0));
    CHECK(mRes.pathCost == Catch::Approx(8.0));
    CHECK(eRes.pathCost == Catch::Approx(8.0));
    CHECK(mRes.nodesExpanded < dRes.nodesExpanded);
}

TEST_CASE("5. Concave U-Trap Obstacle Barrier Routing", "[core][trap]") {
    std::vector<std::vector<double>> grid;
    REQUIRE(loadResourceGrid("grid3_concave_trap.txt", grid));

    Cell start{0, 0};
    Cell goal{6, 6};

    SearchStats dRes = dijkstraSearch(grid, start, goal, false);
    SearchStats mRes = aStarSearch(grid, start, goal, HeuristicType::MANHATTAN, false);
    SearchStats eRes = aStarSearch(grid, start, goal, HeuristicType::EUCLIDEAN, false);

    REQUIRE(dRes.pathFound);
    REQUIRE(mRes.pathFound);
    REQUIRE(eRes.pathFound);

    CHECK(dRes.pathCost == Catch::Approx(12.0));
    CHECK(mRes.pathCost == Catch::Approx(12.0));
    CHECK(eRes.pathCost == Catch::Approx(12.0));
    CHECK(mRes.nodesExpanded < dRes.nodesExpanded);

    auto procTrap = createConcaveTrapGrid(20);
    Cell trapStart{10, 8};
    Cell trapGoal{10, 18};
    SearchStats trapD = dijkstraSearch(procTrap, trapStart, trapGoal, false);
    SearchStats trapM = aStarSearch(procTrap, trapStart, trapGoal, HeuristicType::MANHATTAN, false);
    REQUIRE(trapD.pathFound);
    REQUIRE(trapM.pathFound);
    CHECK(trapM.pathCost == Catch::Approx(trapD.pathCost));
}

TEST_CASE("6. Unreachable Goal Completely Blocked by Obstacles", "[edge][unreachable]") {
    std::vector<std::vector<double>> grid;
    REQUIRE(loadResourceGrid("grid4_unreachable.txt", grid));

    Cell start{0, 0};
    Cell goal{4, 4};

    SearchStats dRes = dijkstraSearch(grid, start, goal, false);
    SearchStats mRes = aStarSearch(grid, start, goal, HeuristicType::MANHATTAN, false);
    SearchStats eRes = aStarSearch(grid, start, goal, HeuristicType::EUCLIDEAN, false);

    CHECK_FALSE(dRes.pathFound);
    CHECK_FALSE(mRes.pathFound);
    CHECK_FALSE(eRes.pathFound);

    CHECK(dRes.path.empty());
    CHECK(mRes.path.empty());
    CHECK(eRes.path.empty());
}

TEST_CASE("7. Winding Corridor Maze With Mixed Weights", "[core][maze]") {
    std::vector<std::vector<double>> grid;
    REQUIRE(loadResourceGrid("grid6_maze.txt", grid));

    Cell start{0, 0};
    Cell goal{7, 7};

    SearchStats dRes = dijkstraSearch(grid, start, goal, false);
    SearchStats mRes = aStarSearch(grid, start, goal, HeuristicType::MANHATTAN, false);
    SearchStats eRes = aStarSearch(grid, start, goal, HeuristicType::EUCLIDEAN, false);

    REQUIRE(dRes.pathFound);
    REQUIRE(mRes.pathFound);
    REQUIRE(eRes.pathFound);

    CHECK(dRes.pathCost == Catch::Approx(21.0));
    CHECK(mRes.pathCost == Catch::Approx(21.0));
    CHECK(eRes.pathCost == Catch::Approx(21.0));

    for (const auto& cell : mRes.path) {
        CHECK(grid[cell.r][cell.c] >= 1.0);
    }
}

TEST_CASE("8. Invalid Coordinates, Blocked Endpoints, and 8-Directional Movement", "[edge][boundary]") {
    std::vector<std::vector<double>> grid = {
        {1.0,  1.0, 1.0},
        {1.0, -1.0, 1.0},
        {1.0,  1.0, 1.0}
    };

    SECTION("Out-of-bounds start or goal returns pathFound == false") {
        CHECK_FALSE(aStarSearch(grid, {-1, 0}, {2, 2}, HeuristicType::MANHATTAN).pathFound);
        CHECK_FALSE(aStarSearch(grid, {0, 0}, {3, 3}, HeuristicType::MANHATTAN).pathFound);
    }

    SECTION("Start or goal placed directly on an obstacle (-1.0)") {
        CHECK_FALSE(aStarSearch(grid, {1, 1}, {2, 2}, HeuristicType::MANHATTAN).pathFound);
        CHECK_FALSE(aStarSearch(grid, {0, 0}, {1, 1}, HeuristicType::EUCLIDEAN).pathFound);
    }

    SECTION("Empty grid input handled safely") {
        std::vector<std::vector<double>> emptyGrid;
        CHECK_FALSE(aStarSearch(emptyGrid, {0, 0}, {0, 0}, HeuristicType::MANHATTAN).pathFound);
    }

    SECTION("8-directional diagonal movement with Euclidean heuristic") {
        std::vector<std::vector<double>> open3x3(3, std::vector<double>(3, 1.0));
        SearchStats diagD = dijkstraSearch(open3x3, {0, 0}, {2, 2}, true);
        SearchStats diagE = aStarSearch(open3x3, {0, 0}, {2, 2}, HeuristicType::EUCLIDEAN, true);

        REQUIRE(diagD.pathFound);
        REQUIRE(diagE.pathFound);
        CHECK(diagD.pathCost == Catch::Approx(2.0 * std::sqrt(2.0)));
        CHECK(diagE.pathCost == Catch::Approx(2.0 * std::sqrt(2.0)));
        CHECK(diagE.path.size() == 3);
    }
}