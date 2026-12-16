#include "Lidar.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <queue>
#include <random>
#include <sstream>
#include <stdexcept>
#include <unordered_map>

namespace lidar {
namespace {
constexpr double kPi = 3.14159265358979323846;

// Ray origin + t*dir against segment a + u*(b-a). Returns t if the ray
// hits the segment (t > 0, 0 <= u <= 1), else infinity.
double raySegment(Point origin, Point dir, const Segment& seg) {
    const Point edge{seg.b.x - seg.a.x, seg.b.y - seg.a.y};
    const double denom = dir.x * edge.y - dir.y * edge.x;
    if (std::abs(denom) < 1e-12) return std::numeric_limits<double>::infinity();
    const Point rel{seg.a.x - origin.x, seg.a.y - origin.y};
    const double t = (rel.x * edge.y - rel.y * edge.x) / denom;
    const double u = (rel.x * dir.y - rel.y * dir.x) / denom;
    if (t > 1e-9 && u >= 0.0 && u <= 1.0) return t;
    return std::numeric_limits<double>::infinity();
}
}  // namespace

void Environment::addWall(Point a, Point b) { walls_.push_back({a, b}); }

void Environment::addBox(Point lo, Point hi) {
    addWall({lo.x, lo.y}, {hi.x, lo.y});
    addWall({hi.x, lo.y}, {hi.x, hi.y});
    addWall({hi.x, hi.y}, {lo.x, hi.y});
    addWall({lo.x, hi.y}, {lo.x, lo.y});
}

double Environment::raycast(Point origin, double bearing, double maxRange) const {
    const Point dir{std::cos(bearing), std::sin(bearing)};
    double nearest = maxRange;
    for (const auto& wall : walls_) {
        nearest = std::min(nearest, raySegment(origin, dir, wall));
    }
    return nearest;
}

int Scan::returns() const {
    int n = 0;
    for (double r : ranges) if (r < maxRange) ++n;
    return n;
}

Scan scan(const Environment& env, Point position, double heading,
          const LidarConfig& config) {
    if (config.beams <= 0) throw std::invalid_argument("beams must be positive");
    if (config.maxRange <= 0) throw std::invalid_argument("maxRange must be positive");
    Scan result;
    result.maxRange = config.maxRange;
    result.heading = heading;
    result.angleMin = -config.fovRadians / 2.0;
    result.angleStep = config.beams > 1
                           ? config.fovRadians / (config.beams - 1)
                           : 0.0;
    // A full 360-degree scan would duplicate the first beam at the end;
    // spread beams evenly over the circle instead.
    if (config.fovRadians >= 2.0 * kPi - 1e-9) {
        result.angleStep = 2.0 * kPi / config.beams;
    }
    std::mt19937 rng(config.seed);
    std::normal_distribution<double> noise(0.0, config.noiseSigma);
    result.ranges.reserve(config.beams);
    for (int i = 0; i < config.beams; ++i) {
        const double bearing = heading + result.angleMin + i * result.angleStep;
        double range = env.raycast(position, bearing, config.maxRange);
        if (range < config.maxRange && config.noiseSigma > 0.0) {
            range = std::clamp(range + noise(rng), 0.05, config.maxRange);
        }
        result.ranges.push_back(range);
        if (range < config.maxRange) {
            result.points.push_back({position.x + range * std::cos(bearing),
                                     position.y + range * std::sin(bearing)});
        }
    }
    return result;
}

std::vector<Cluster> clusterPoints(const Scan& scan, Point sensorPosition,
                                   double gapThreshold, std::size_t minPoints) {
    const std::vector<Point>& points = scan.points;
    std::vector<Cluster> clusters;
    if (points.empty()) return clusters;

    // Bucket points into gapThreshold-sized cells so neighbour lookup
    // only checks the 3x3 surrounding buckets.
    std::unordered_map<long long, std::vector<int>> buckets;
    auto bucketKey = [](int bx, int by) {
        return (static_cast<long long>(bx + 10000) << 32) |
               static_cast<unsigned int>(by + 10000);
    };
    auto bucketOf = [&](const Point& p) {
        return std::pair<int, int>{
            static_cast<int>(std::floor(p.x / gapThreshold)),
            static_cast<int>(std::floor(p.y / gapThreshold))};
    };
    for (int i = 0; i < static_cast<int>(points.size()); ++i) {
        const auto b = bucketOf(points[i]);
        buckets[bucketKey(b.first, b.second)].push_back(i);
    }

    std::vector<bool> visited(points.size(), false);
    for (int i = 0; i < static_cast<int>(points.size()); ++i) {
        if (visited[i]) continue;
        // Breadth-first flood fill over points within gapThreshold.
        std::vector<int> members;
        std::queue<int> frontier;
        frontier.push(i);
        visited[i] = true;
        while (!frontier.empty()) {
            const int cur = frontier.front();
            frontier.pop();
            members.push_back(cur);
            const auto b = bucketOf(points[cur]);
            for (int dx = -1; dx <= 1; ++dx) {
                for (int dy = -1; dy <= 1; ++dy) {
                    auto it = buckets.find(bucketKey(b.first + dx, b.second + dy));
                    if (it == buckets.end()) continue;
                    for (int other : it->second) {
                        if (visited[other]) continue;
                        if (std::hypot(points[other].x - points[cur].x,
                                       points[other].y - points[cur].y) <= gapThreshold) {
                            visited[other] = true;
                            frontier.push(other);
                        }
                    }
                }
            }
        }
        if (members.size() < minPoints) continue;
        Cluster cluster;
        double sx = 0.0, sy = 0.0;
        cluster.nearestDistance = std::numeric_limits<double>::infinity();
        for (int idx : members) {
            cluster.points.push_back(points[idx]);
            sx += points[idx].x;
            sy += points[idx].y;
            const double d = std::hypot(points[idx].x - sensorPosition.x,
                                        points[idx].y - sensorPosition.y);
            if (d < cluster.nearestDistance) {
                cluster.nearestDistance = d;
                cluster.nearestBearing = std::atan2(points[idx].y - sensorPosition.y,
                                                    points[idx].x - sensorPosition.x);
            }
        }
        cluster.centroid = {sx / members.size(), sy / members.size()};
        clusters.push_back(std::move(cluster));
    }
    std::sort(clusters.begin(), clusters.end(), [](const Cluster& a, const Cluster& b) {
        return a.nearestDistance < b.nearestDistance;
    });
    return clusters;
}

std::pair<double, double> nearestObstacle(const Scan& scan, Point sensorPosition) {
    double best = std::numeric_limits<double>::infinity();
    double bearing = 0.0;
    for (const auto& p : scan.points) {
        const double d = std::hypot(p.x - sensorPosition.x, p.y - sensorPosition.y);
        if (d < best) {
            best = d;
            bearing = std::atan2(p.y - sensorPosition.y, p.x - sensorPosition.x);
        }
    }
    if (!std::isfinite(best)) return {-1.0, 0.0};
    return {best, bearing};
}

int OccupancyGrid::at(int cx, int cy) const {
    if (cx < 0 || cy < 0 || cx >= width || cy >= height) return 1;
    return cells[cy * width + cx];
}

std::pair<int, int> OccupancyGrid::worldToCell(Point p) const {
    return {static_cast<int>(std::floor((p.x - origin.x) / resolution)),
            static_cast<int>(std::floor((p.y - origin.y) / resolution))};
}

OccupancyGrid buildOccupancyGrid(const Scan& scan, Point sensorPosition,
                                 Point minCorner, Point maxCorner, double resolution) {
    if (resolution <= 0) throw std::invalid_argument("resolution must be positive");
    OccupancyGrid grid;
    grid.resolution = resolution;
    grid.origin = minCorner;
    grid.width = std::max(1, static_cast<int>(std::ceil(
                                 (maxCorner.x - minCorner.x) / resolution)));
    grid.height = std::max(1, static_cast<int>(std::ceil(
                                  (maxCorner.y - minCorner.y) / resolution)));
    grid.cells.assign(grid.width * grid.height, -1);
    auto mark = [&](Point p, int value) {
        const auto cell = grid.worldToCell(p);
        if (cell.first < 0 || cell.second < 0 || cell.first >= grid.width ||
            cell.second >= grid.height) return;
        int& current = grid.cells[cell.second * grid.width + cell.first];
        if (value == 1 || current == -1) current = value;  // occupied wins
    };
    for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
        const double bearing = scan.heading + scan.angleMin + i * scan.angleStep;
        const double range = scan.ranges[i];
        const bool hit = range < scan.maxRange;
        const double freeUpTo = hit ? std::max(0.0, range - resolution) : range;
        for (double d = resolution * 0.5; d < freeUpTo; d += resolution * 0.5) {
            mark({sensorPosition.x + d * std::cos(bearing),
                  sensorPosition.y + d * std::sin(bearing)}, 0);
        }
        if (hit) {
            mark({sensorPosition.x + range * std::cos(bearing),
                  sensorPosition.y + range * std::sin(bearing)}, 1);
        }
    }
    return grid;
}

PathResult astar(const OccupancyGrid& grid, std::pair<int, int> start,
                 std::pair<int, int> goal) {
    const int w = grid.width, h = grid.height;
    auto inside = [&](int x, int y) { return x >= 0 && y >= 0 && x < w && y < h; };
    if (!inside(start.first, start.second) || !inside(goal.first, goal.second)) {
        throw std::invalid_argument("start/goal outside the grid");
    }
    auto enterCost = [&](int x, int y) {
        if ((x == start.first && y == start.second) ||
            (x == goal.first && y == goal.second)) return 1.0;
        const int v = grid.at(x, y);
        if (v == 1) return std::numeric_limits<double>::infinity();
        return v == 0 ? 1.0 : 2.5;
    };
    auto heuristic = [&](int x, int y) {
        return static_cast<double>(std::abs(x - goal.first) + std::abs(y - goal.second));
    };
    std::unordered_map<int, double> gScore;
    std::unordered_map<int, int> cameFrom;
    using Node = std::pair<double, int>;
    std::priority_queue<Node, std::vector<Node>, std::greater<Node>> open;
    const int startIdx = start.second * w + start.first;
    const int goalIdx = goal.second * w + goal.first;
    gScore[startIdx] = 0.0;
    open.push({heuristic(start.first, start.second), startIdx});
    const int dirs[4][2] = {{1, 0}, {-1, 0}, {0, 1}, {0, -1}};
    while (!open.empty()) {
        const auto [f, idx] = open.top();
        open.pop();
        const int x = idx % w, y = idx / w;
        if (f > gScore[idx] + heuristic(x, y) + 1e-9) continue;
        if (idx == goalIdx) {
            PathResult result;
            result.found = true;
            result.cost = gScore[idx];
            for (int cur = idx;; cur = cameFrom[cur]) {
                result.cells.push_back({cur % w, cur / w});
                if (cur == startIdx) break;
            }
            std::reverse(result.cells.begin(), result.cells.end());
            return result;
        }
        for (const auto& d : dirs) {
            const int nx = x + d[0], ny = y + d[1];
            if (!inside(nx, ny)) continue;
            const double step = enterCost(nx, ny);
            if (!std::isfinite(step)) continue;
            const int nIdx = ny * w + nx;
            const double tentative = gScore[idx] + step;
            auto it = gScore.find(nIdx);
            if (it == gScore.end() || tentative < it->second) {
                gScore[nIdx] = tentative;
                cameFrom[nIdx] = idx;
                open.push({tentative + heuristic(nx, ny), nIdx});
            }
        }
    }
    return PathResult{};
}

std::string toCsv(const Scan& scan, Point sensorPosition) {
    std::ostringstream out;
    out << "x,y,range,bearing_deg\n";
    out.setf(std::ios::fixed);
    out.precision(3);
    for (const auto& p : scan.points) {
        const double dx = p.x - sensorPosition.x;
        const double dy = p.y - sensorPosition.y;
        out << p.x << ',' << p.y << ',' << std::hypot(dx, dy) << ','
            << std::atan2(dy, dx) * 180.0 / kPi << '\n';
    }
    return out.str();
}

}  // namespace lidar
