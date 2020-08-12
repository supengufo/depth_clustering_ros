# depth_clustering_ros

Lightweight C++17 range-image ground removal and 3D instance clustering for spinning LiDAR point clouds, with an optional zero-PCL ROS wrapper.

[![C++17](https://img.shields.io/badge/C%2B%2B-17-38BDF8?style=flat-square&logo=cplusplus&logoColor=white)](https://en.cppreference.com/w/cpp/17)
[![Core Dependencies](https://img.shields.io/badge/Core_Deps-STL_Only-2DD4BF?style=flat-square)](#architecture)
[![ROS1](https://img.shields.io/badge/ROS1-Optional_Wrapper-F97316?style=flat-square)](#ros-node)
[![License: MIT](https://img.shields.io/badge/License-MIT-8B949E?style=flat-square)](LICENSE)

<p align="center">
  <img src="docs/media/overview.png" alt="Multi-sensor evaluation: KITTI Velodyne HDL-64E and nuScenes Velodyne HDL-32E" width="100%" />
</p>

## Key Features

- **Zero external core dependencies**: `libdepth_clustering_core` is implemented in pure C++17 STL (no PCL, OpenCV, Eigen, or ROS coupling) and builds warning-free under `-Wall -Wextra -Wpedantic`.
- **Preallocated, cache-friendly memory layout**: Flat Structure-of-Arrays (SoA) range image and fixed-capacity BFS queues avoid per-frame heap allocations in the hot path, requiring `993 KB` (VLP-16), `1.09 MB` (HDL-32E), and `3.61 MB` (HDL-64E) of working-set memory.
- **Lookup-table range projection**: A 4096-entry `sin(elevation)`-to-ring LUT paired with a minimax `fast_atan2` approximation (`< 2e-5 rad` max error) eliminates `std::atan2` and `std::asin` calls during spherical projection.
- **Pitch-angle ground segmentation**: Row-major vertical slope estimation with an edge-preserving 5-point Savitzky–Golay filter and 4-connected BFS (with 1-cell dropout bridging) handles sloped roads without global cloud sorting or SVD.
- **LUT-accelerated angle-criterion BFS**: Reformulates the Bogoslavskyi–Stachniss criterion into a per-ring precomputed ratio check:
  $$\beta = \arctan\!\left(\frac{d_2 \sin\alpha}{d_1 - d_2 \cos\alpha}\right) > \theta \iff d_2 > d_1 \cdot \frac{\sin\theta}{\sin(\alpha + \theta)}$$
  reducing the inner BFS edge test to a single multiply-compare across 4- or 8-connected neighborhoods with azimuth seam wraparound.
- **Multi-beam sensor presets**: Built-in configurations for Velodyne VLP-16, HDL-32E, and HDL-64E (including dual-block non-uniform ring elevations), plus custom elevation tables.

## Visual Results

Rendered directly from the C++17 `DepthClusterer` output on real driving sequences from **KITTI (2012, Velodyne HDL-64E)** and **nuScenes (2019, Velodyne HDL-32E)**.

### 3D Instance Clustering and BEV (KITTI Velodyne HDL-64E, 10 Hz)

<p align="center">
  <img src="docs/media/clustering_demo.gif" alt="Real KITTI HDL-64E 3D clustering and BEV" width="96%" />
</p>

### Pitch-Angle + Savitzky–Golay Ground Removal (KITTI Velodyne HDL-64E, 10 Hz)

<p align="center">
  <img src="docs/media/ground_removal_demo.gif" alt="Real KITTI HDL-64E ground removal" width="96%" />
</p>

## Real-World Benchmarks

Evaluated single-threaded (`-O3` Release, 5-pass steady-state median) over consecutive real urban driving scans via `./build/depth_clustering_bench --eval-real`:

| Dataset & Sensor | Range Image | Avg Points / Frame | Projection | Ground Removal | Clustering | Total | Throughput | Workspace |
| :--- | :---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| **KITTI (2012) · Velodyne HDL-64E** | `64 × 1800` | 117,769 | 0.903 ms | 0.973 ms | 0.905 ms | **2.788 ms** | **359 FPS** | **3.61 MB** |
| **nuScenes (2019) · Velodyne HDL-32E** | `32 × 1080` | 34,734 | 0.117 ms | 0.260 ms | 0.203 ms | **0.584 ms** | **1,713 FPS** | **1.09 MB** |

Comparison against a naive baseline implementation (`std::atan2` per point and neighbor, per-frame nested `std::vector<std::vector<>>`, $O(N \log N)$ z-sort seeding, per-cluster `std::queue` allocation) on the same real scans:

| Sensor | Naive Baseline | Refactored C++17 Core | Speedup |
| :--- | ---: | ---: | ---: |
| **KITTI · Velodyne HDL-64E** (`64 × 1800`) | 5.28 ms | **2.79 ms** | **1.9×** |
| **nuScenes · Velodyne HDL-32E** (`32 × 1080`) | 1.99 ms | **0.58 ms** | **3.4×** |

Preallocated working-set footprint for **Velodyne VLP-16** (`16 × 1800`) is **993 KB**.

## Quick Start

### Standalone Build and Test (No ROS Required)

```bash
cmake -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build --parallel
ctest --test-dir build --output-on-failure && ./build/depth_clustering_bench
```

`CMakeLists.txt` auto-detects `catkin` (`-DBUILD_ROS=AUTO`). Pass `-DBUILD_ROS=OFF` or `-DBUILD_ROS=ON` to override explicitly.

### Evaluating Real Scan Directories

Supports KITTI `.bin` / binary `.pcd` and nuScenes `.pcd.bin` sequences:

```bash
./build/depth_clustering_bench --eval-real hdl64e /path/to/kitti_scans
./build/depth_clustering_bench --eval-real hdl32e /path/to/nuscenes_scans --rotate-nuscenes
```

### C++17 API Usage

```cpp
#include <depth_clustering/depth_clusterer.hpp>

depth_clustering::Config cfg;
cfg.lidar = depth_clustering::LidarConfig::hdl64e();  // vlp16(), hdl32e(), custom(...)
cfg.clustering.angle_threshold_deg = 10.0f;
cfg.clustering.min_cluster_size = 20;

depth_clustering::DepthClusterer clusterer(cfg);
depth_clustering::SegmentResult result;  // reuse across frames to avoid allocations

clusterer.segment(points, result);
// result.ground_indices     : point indices classified as ground
// result.clusters[i]        : id, point_indices, bbox, centroid
// result.timing             : projection_ms, ground_removal_ms, clustering_ms, total_ms
```

## ROS Node

The optional ROS1 wrapper (`src/ros/depth_cluster_node.cpp`) operates directly on `sensor_msgs::PointCloud2` iterators without PCL and preserves the original topic interface (`velodyne_points` -> `cluster_result`, `ground_result`):

```bash
cd ~/catkin_ws/src
git clone https://github.com/supengufo/depth_clustering_ros.git
cd ~/catkin_ws && catkin_make -DCMAKE_BUILD_TYPE=Release
source devel/setup.bash
roslaunch depth_cluster_ros depth_cluster_ros.launch lidar_preset:=vlp16
```

Parameters: `lidar_preset` (`vlp16` | `hdl32e` | `hdl64e` | `custom`), `input_topic`, `cluster_topic`, `ground_topic`, `sensor_height`, `ground_max_slope_deg`, `cluster_angle_threshold_deg`, `min_cluster_size`, `use_eight_neighborhood`.

## Architecture

```text
depth_clustering_ros/
├── include/depth_clustering/
│   ├── types.hpp              # 16-byte POD Point3f, BoundingBox3D, Cluster, TimingStats, MemoryStats
│   ├── config.hpp             # Multi-beam presets (VLP-16 / HDL-32E / HDL-64E) and config validation
│   ├── range_image.hpp        # Flat SoA spherical range image, elevation LUT, fast_atan2
│   ├── ground_remover.hpp     # Row-major pitch-angle estimation, 5-pt Savitzky-Golay filter, ground BFS
│   └── depth_clusterer.hpp    # Precomputed ratio-LUT angle-criterion BFS and 3D bbox extraction
├── src/
│   ├── core/                  # Pure C++17 STL library implementation
│   └── ros/                   # Optional zero-PCL ROS1 PointCloud2 node
├── tests/                     # Standalone CTest unit suite (projection, slopes, seam wrap, NaN/Inf)
├── bench/                     # Real-scan evaluator (.bin/.pcd/.pcd.bin) and standalone benchmark
├── scripts/render_demo.py     # Offline visualization script reading exported C++ outputs
├── launch/ & rviz/            # ROS1 launch and RViz configuration
└── docs/media/                # Overview figure, GIFs, and MP4
```

### Reproducing Visuals

```bash
./build/depth_clustering_bench --eval-real hdl64e /path/to/kitti --export /tmp/dc_kitti
./build/depth_clustering_bench --eval-real hdl32e /path/to/nuscenes --export /tmp/dc_nusc --rotate-nuscenes
python3 scripts/render_demo.py --kitti-dir /tmp/dc_kitti --nuscenes-dir /tmp/dc_nusc --out-dir docs/media
```

## References

- I. Bogoslavskyi and C. Stachniss, *"Fast Range Image-Based Segmentation of Sparse 3D Laser Scans for Online Operation"*, IEEE/RSJ IROS, 2016; *"Efficient Online Segmentation for Sparse 3D Laser Scans"*, PFG, 2017. (Included in `doc/`)
- D. Zermas, I. Izzat, and N. Papanikolopoulos, *"Fast Segmentation of 3D Point Clouds: A Paradigm on LiDAR Data for Autonomous Vehicle Applications"*, IEEE ICRA, 2017. (Included in `doc/`)
- A. Geiger, P. Lenz, and R. Urtasun, *"Are we ready for Autonomous Driving? The KITTI Vision Benchmark Suite"*, CVPR, 2012.
- H. Caesar et al., *"nuScenes: A multimodal dataset for autonomous driving"*, CVPR, 2020.

## License

MIT License — see [LICENSE](LICENSE).
