# C++ LIDAR Simulator

A dependency-free C++17 simulation of a 2D lidar scanner: analytic
raycasting against wall segments, configurable field of view / beam
count / max range, seeded Gaussian range noise, point-cloud generation,
obstacle clustering, nearest-obstacle reporting, CSV export, and A*
path planning over an occupancy grid built from a single scan.

Everything is simulated in-process against a hand-built room. There is
no sensor driver, no ROS, and no real point-cloud data.

## What it demonstrates

- **Ray-segment intersection** for exact ranges against wall segments
  and axis-aligned boxes (`Environment::raycast`), with max-range
  "no return" handling.
- **Scan generation**: beams spread over a configurable FOV (360 degrees
  by default) centred on the sensor heading, optional Gaussian noise
  with a fixed seed so runs are reproducible.
- **Point cloud**: world-frame endpoints for every returned beam, plus
  CSV export (`x,y,range,bearing_deg`) for plotting elsewhere.
- **Obstacle clustering**: Euclidean clustering (breadth-first search
  over a spatial bucket grid) groups points within a gap threshold,
  with centroid, nearest distance and bearing per cluster, so crates
  separate cleanly from the room walls.
- **Occupancy grid from one scan**: free space carved along each beam,
  endpoints marked occupied, everything behind obstacles left
  unobserved (occlusion is visible in the demo map).
- **A\* planning on the scan grid**: occupied cells blocked, free cells
  cost 1, unobserved cells cost 2.5, so the route prefers space the
  lidar has actually seen.

## Build and run

With CMake:

```sh
cmake -S . -B build
cmake --build build
./build/lidar_sim
```

Or directly with g++:

```sh
g++ -std=c++17 -O2 -Wall -Wextra -Isrc src/Lidar.cc src/main.cc -o lidar_sim
./lidar_sim
```

## Tests

```sh
cmake -S . -B build && cmake --build build && ctest --test-dir build
# or
g++ -std=c++17 -O2 -Wall -Wextra -Isrc src/Lidar.cc tests/test_lidar.cc -o test_lidar
./test_lidar
```

Tests cover exact raycast distances, max-range capping, all-beams-return
in a closed room, short-range dropouts, deterministic seeded noise and
its magnitude bound, nearest obstacle, clustering separating the shelf
from the walls, A* path validity on the scan grid, and CSV shape.

## Example output

```
Scan: 360 beams, 346 returns, 14 no-return
Nearest obstacle: 1.97 m at bearing -174 degrees

Obstacle clusters (nearest first):
id     points   centroid (x, y)    nearest distance
0      287      ( 2.12,  6.00)      1.97 m
1      29       ( 6.00,  6.00)      3.96 m
2      15       (10.00,  2.75)      8.27 m
3      13       (10.02,  9.42)      8.38 m
...
A* path: 41 cells, cost 67.0 (unobserved cells cost 2.5)
```

## Layout

```
src/Lidar.h / src/Lidar.cc  environment, raycasting, scan, clustering,
                            occupancy grid, A*, CSV export
src/main.cc                 room + boxes demo, clusters, map + path printout
tests/test_lidar.cc         self-contained checks, no test framework needed
```

## Limitations (read before trusting the scan)

- 2D only: real automotive/robotics lidars are 3D (multiple elevation
  channels). There is no intensity/reflectivity, no beam divergence,
  no multi-return, and no motion distortion during a sweep.
- Walls are infinitely thin line segments with perfect reflectivity:
  no material absorption, specular dropouts, glass, rain/fog effects,
  or minimum-range blind zone beyond the noise clamp.
- Noise is simple zero-mean Gaussian on range; real sensors have
  range-dependent and incidence-angle-dependent error.
- Clustering is plain Euclidean clustering in 2D. Production
  perception adds ground removal, tracking and classification; none of
  that is here, and clusters here can still merge objects that touch
  or split one object whose returns are sparse at long range.
- The occupancy grid comes from a single scan at a known pose. There is
  no pose estimation, no scan accumulation, and unobserved cells are
  treated as traversable at extra cost, so an A* path is not guaranteed
  collision-free in the true room.
