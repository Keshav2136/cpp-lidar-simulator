#pragma once
#include <cstdint>
#include <string>
#include <utility>
#include <vector>

namespace lidar {

struct Point {
    double x = 0.0, y = 0.0;
};

// A wall is a line segment in the plane (metres).
struct Segment {
    Point a, b;
};

// Static 2D environment made of wall segments.
class Environment {
public:
    void addWall(Point a, Point b);
    void addBox(Point minCorner, Point maxCorner);  // axis-aligned rectangle
    const std::vector<Segment>& walls() const { return walls_; }
    // Distance from origin along bearing to the nearest wall, or
    // maxRange if nothing is hit within range ("no return").
    double raycast(Point origin, double bearing, double maxRange) const;

private:
    std::vector<Segment> walls_;
};

struct LidarConfig {
    int beams = 180;              // rays per scan
    double fovRadians = 6.283185307179586;  // 360 degrees
    double maxRange = 12.0;       // metres
    double noiseSigma = 0.02;     // Gaussian range noise, metres (0 = perfect)
    std::uint32_t seed = 42;      // deterministic noise
};

struct Scan {
    std::vector<double> ranges;   // per beam; == maxRange means no return
    std::vector<Point> points;    // world-frame endpoints of returned beams
    double angleMin = 0.0;        // bearing of beam 0, relative to sensor
    double heading = 0.0;         // sensor heading when the scan was taken
    double angleStep = 0.0;
    double maxRange = 0.0;
    int returns() const;
};

// Simulated 2D lidar at a pose (position + heading). Beams are spread
// evenly over the field of view centred on the heading.
Scan scan(const Environment& env, Point position, double heading,
          const LidarConfig& config);

struct Cluster {
    std::vector<Point> points;
    Point centroid;
    double nearestDistance = 0.0;  // from the sensor position
    double nearestBearing = 0.0;   // radians, world frame
};

// Group scan points into obstacles by Euclidean clustering: points
// within gapThreshold of any point in a cluster join that cluster
// (breadth-first search over a spatial bucket grid). Clusters with
// fewer than minPoints are discarded as noise.
std::vector<Cluster> clusterPoints(const Scan& scan, Point sensorPosition,
                                   double gapThreshold = 0.6, std::size_t minPoints = 3);

// Nearest returned point to the sensor, or {-1, 0} if the scan is empty.
// Returns {distance, bearing}.
std::pair<double, double> nearestObstacle(const Scan& scan, Point sensorPosition);

// Occupancy grid built from one scan, for path planning.
// Cell values: 1 = occupied, 0 = free, -1 = unobserved.
struct OccupancyGrid {
    int width = 0, height = 0;
    double resolution = 0.5;      // metres per cell
    Point origin;                 // world coords of cell (0,0) corner
    std::vector<int> cells;
    int at(int cx, int cy) const;
    std::pair<int, int> worldToCell(Point p) const;
};

OccupancyGrid buildOccupancyGrid(const Scan& scan, Point sensorPosition,
                                 Point minCorner, Point maxCorner,
                                 double resolution = 0.5);

struct PathResult {
    bool found = false;
    std::vector<std::pair<int, int>> cells;
    double cost = 0.0;
};

// A* over the lidar occupancy grid. Occupied cells are blocked, free
// cells cost 1, unobserved cells cost 2.5 (a single scan cannot see
// behind obstacles, so unknown space is traversable but discouraged).
PathResult astar(const OccupancyGrid& grid, std::pair<int, int> start,
                 std::pair<int, int> goal);

// Point cloud as CSV text: header "x,y,range,bearing_deg" then one row
// per returned beam. Suitable for plotting in any spreadsheet/tool.
std::string toCsv(const Scan& scan, Point sensorPosition);

}  // namespace lidar
