#include <cmath>
#include <cstdio>
#include <string>

#include "Lidar.h"

using namespace lidar;

static int failures = 0;
static int checks = 0;
static void check(bool ok, const char* name) {
    ++checks;
    std::printf("%s %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) ++failures;
}
static bool near(double a, double b, double tol) { return std::abs(a - b) <= tol; }

int main() {
    Environment env;
    env.addBox({0.0, 0.0}, {20.0, 12.0});
    env.addBox({6.0, 4.0}, {8.0, 8.0});

    // Analytic raycast: east from (2,6) hits the shelf face at x=6.
    check(near(env.raycast({2.0, 6.0}, 0.0, 15.0), 4.0, 1e-9),
          "raycast east hits shelf at exactly 4 m");
    check(near(env.raycast({2.0, 6.0}, 3.141592653589793, 15.0), 2.0, 1e-9),
          "raycast west hits room wall at exactly 2 m");
    check(env.raycast({2.0, 6.0}, 0.0, 3.0) == 3.0,
          "raycast capped at maxRange (no return)");

    // Noise-free scan: every beam in a closed room returns.
    LidarConfig clean;
    clean.beams = 180;
    clean.maxRange = 25.0;
    clean.noiseSigma = 0.0;
    Scan cleanScan = scan(env, {2.0, 6.0}, 0.0, clean);
    check(cleanScan.returns() == 180, "closed room: all 180 beams return");
    check(static_cast<int>(cleanScan.points.size()) == 180,
          "point cloud has one point per return");

    // Short max range: distant walls drop out.
    LidarConfig shortRange = clean;
    shortRange.maxRange = 3.0;
    Scan shortScan = scan(env, {2.0, 6.0}, 0.0, shortRange);
    check(shortScan.returns() < 180 && shortScan.returns() > 0,
          "short maxRange loses distant walls but keeps near ones");

    // Seeded noise is deterministic and small.
    LidarConfig noisy = clean;
    noisy.noiseSigma = 0.02;
    noisy.seed = 7;
    Scan a = scan(env, {2.0, 6.0}, 0.0, noisy);
    Scan b = scan(env, {2.0, 6.0}, 0.0, noisy);
    check(a.ranges == b.ranges, "same seed produces identical noisy scan");
    double maxDev = 0.0;
    for (std::size_t i = 0; i < a.ranges.size(); ++i) {
        maxDev = std::max(maxDev, std::abs(a.ranges[i] - cleanScan.ranges[i]));
    }
    check(maxDev < 0.15, "range noise stays within 0.15 m at sigma=0.02");

    // Nearest obstacle from (2,6) is the west wall, 2 m behind.
    auto nearest = nearestObstacle(cleanScan, {2.0, 6.0});
    check(near(nearest.first, 2.0, 0.05), "nearest obstacle is 2 m away");

    // Clustering separates the shelf from the room walls.
    auto clusters = clusterPoints(cleanScan, {2.0, 6.0});
    check(clusters.size() >= 2, "clustering finds multiple obstacles");
    bool shelfFound = false;
    for (const auto& c : clusters) {
        if (near(c.nearestDistance, 4.0, 0.2)) shelfFound = true;
    }
    check(shelfFound, "one cluster is the shelf 4 m ahead");

    // Occupancy grid + A*: path exists and avoids occupied cells.
    OccupancyGrid grid = buildOccupancyGrid(cleanScan, {2.0, 6.0},
                                            {0.0, 0.0}, {20.0, 12.0}, 0.5);
    auto start = grid.worldToCell({2.0, 6.0});
    auto goal = grid.worldToCell({18.0, 6.0});
    PathResult path = astar(grid, start, goal);
    check(path.found, "A* finds path across the room on scan grid");
    bool throughOccupied = false;
    for (const auto& c : path.cells) {
        if (grid.at(c.first, c.second) == 1 && c != start && c != goal) {
            throughOccupied = true;
        }
    }
    check(!throughOccupied, "A* path never enters an occupied cell");

    // CSV export: header plus one row per point.
    std::string csv = toCsv(cleanScan, {2.0, 6.0});
    int lines = 0;
    for (char ch : csv) if (ch == '\n') ++lines;
    check(csv.rfind("x,y,range,bearing_deg\n", 0) == 0, "CSV starts with header");
    check(lines == 181, "CSV has header + 180 point rows");

    std::printf("%d/%d checks passed\n", checks - failures, checks);
    return failures == 0 ? 0 : 1;
}
