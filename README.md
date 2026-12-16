# C++ LiDAR Simulator

![C++](https://img.shields.io/badge/C%2B%2B-00599C?style=for-the-badge&logo=cplusplus&logoColor=white)

A C++ simulator for a LiDAR (Light Detection and Ranging) sensor — generating simulated range measurements and point-cloud data from a virtual environment for perception and mapping experiments.

## 🛠️ Tech Stack
- C++17
- CMake (if included in the archive)
- STL data structures and basic geometry/trigonometry

## 📦 Project Archive
The full source code is provided in `cpp-lidar-simulator.zip` in this repository. Download and unzip it to explore or run the project.

## 🚀 Getting Started

### Prerequisites
- C++17 compiler (GCC or Clang)
- CMake 3.5 or newer (if the archive includes `CMakeLists.txt`)
- Any additional dependencies listed in `CMakeLists.txt`

### 1. Unzip the project
```bash
unzip cpp-lidar-simulator.zip
cd cpp-lidar-simulator
```
If the extracted folder has a different name, `cd` into that folder.

### 2. Build with CMake
```bash
cmake -S . -B build
cmake --build build -j
```
If there is no `CMakeLists.txt`, compile the sources directly, for example:

```bash
g++ -std=c++17 -O2 -o lidar-simulator src/*.cpp
```
Adjust the source paths to match the archive layout.

### 3. Run tests (if included)
```bash
ctest --test-dir build
```

### 4. Run the simulator
```bash
./build/cpp-lidar-simulator
```
If the executable has a different name, run the binary produced in the `build` folder (or `./lidar-simulator` if you compiled it directly). This is a console simulation, so it does not open a network port; check the source or config files in the archive for parameters such as angular resolution, max range, and noise settings.

## 👤 Author
**Keshav Sharma** — Software Engineer
- GitHub: https://github.com/Keshav2136
- Portfolio: https://developer.fluxiondynamic.com
- LinkedIn: https://www.linkedin.com/in/keshav2136
