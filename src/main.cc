#include <cmath>
#include <cstdio>
#include <iostream>
#include <set>
#include <utility>

#include "Lidar.h"

using namespace lidar;

int main() {
    // A 20 m x 12 m room with three boxes (shelves / crates).
    Environment env;
    env.addBox({0.0, 0.0}, {20.0, 12.0});       // room walls
    env.addBox({6.0, 5.0}, {8.0, 7.0});         // shelf block
    env.addBox({10.0, 1.5}, {12.5, 4.0});       // crate
    env.addBox({10.0, 8.5}, {13.0, 10.5});      // crate

    const Point sensor{2.0, 6.0};
    LidarConfig config;
    config.beams = 360;
    config.maxRange = 10.0;
    config.noiseSigma = 0.02;
    Scan result = scan(env, sensor, 0.0, config);

    std::printf("Scan: %d beams, %d returns, %d no-return\n",
                config.beams, result.returns(),
                config.beams - result.returns());
    const auto nearest = nearestObstacle(result, sensor);
    std::printf("Nearest obstacle: %.2f m at bearing %.0f degrees\n",
                nearest.first, nearest.second * 180.0 / 3.141592653589793);

    auto clusters = clusterPoints(result, sensor, 0.4, 3);
    std::printf("\nObstacle clusters (nearest first):\n");
    std::printf("%-6s %-8s %-18s %s\n", "id", "points", "centroid (x, y)",
                "nearest distance");
    for (std::size_t i = 0; i < clusters.size(); ++i) {
        std::printf("%-6zu %-8zu (%5.2f, %5.2f)      %.2f m\n", i,
                    clusters[i].points.size(), clusters[i].centroid.x,
                    clusters[i].centroid.y, clusters[i].nearestDistance);
    }

    // Build an occupancy grid from this single scan and plan with A*
    // from the sensor to the far side of the room.
    OccupancyGrid grid = buildOccupancyGrid(result, sensor, {0.0, 0.0},
                                            {20.0, 12.0}, 0.5);
    const auto start = grid.worldToCell(sensor);
    const auto goal = grid.worldToCell({18.0, 6.0});
    PathResult path = astar(grid, start, goal);
    std::set<std::pair<int, int>> onPath(path.cells.begin(), path.cells.end());

    std::cout << "\nOccupancy grid from one scan "
                 "(# occupied, . free, ? unobserved, S sensor, G goal, * A* path):\n";
    for (int y = grid.height - 1; y >= 0; --y) {
        for (int x = 0; x < grid.width; ++x) {
            char c = '?';
            if (grid.at(x, y) == 1) c = '#';
            else if (grid.at(x, y) == 0) c = '.';
            if (onPath.count({x, y})) c = '*';
            if (std::pair<int, int>{x, y} == start) c = 'S';
            if (std::pair<int, int>{x, y} == goal) c = 'G';
            std::cout << c;
        }
        std::cout << '\n';
    }
    if (path.found) {
        std::printf("\nA* path: %zu cells, cost %.1f (unobserved cells cost 2.5)\n",
                    path.cells.size(), path.cost);
    } else {
        std::cout << "\nA* found no path on the scan grid\n";
    }
    std::printf("Point cloud CSV would contain %d data rows\n", result.returns());
    return path.found ? 0 : 1;
}
