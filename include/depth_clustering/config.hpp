#pragma once

#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <vector>

namespace depth_clustering {

/// Connectivity pattern used by range-image BFS clustering.
enum class Neighborhood : uint8_t {
  Four = 4,
  Eight = 8,
};

/// Generic mechanical / multi-beam LiDAR geometry configuration.
struct LidarConfig {
  int num_rows = 16;                  ///< Vertical laser rings (16 / 32 / 64 / custom)
  int num_cols = 1800;                ///< Horizontal azimuth bins (e.g. 360 / 0.2 deg)
  float min_elevation_deg = -15.0f;   ///< Lowest beam elevation angle (degrees)
  float max_elevation_deg = 15.0f;    ///< Highest beam elevation angle (degrees)
  std::vector<float> custom_elevations_deg;  ///< Optional non-uniform beam angles (deg)
  float min_range_m = 0.3f;           ///< Near-field range cutoff (meters)
  float max_range_m = 100.0f;         ///< Far-field range cutoff (meters)
  float sensor_height_m = 1.73f;      ///< Mounting height above ground (<=0 disables height prior)

  [[nodiscard]] static LidarConfig vlp16(int cols = 1800) {
    LidarConfig cfg;
    cfg.num_rows = 16;
    cfg.num_cols = cols;
    cfg.min_elevation_deg = -15.0f;
    cfg.max_elevation_deg = 15.0f;
    cfg.min_range_m = 0.4f;
    cfg.max_range_m = 100.0f;
    cfg.sensor_height_m = 1.73f;
    return cfg;
  }

  [[nodiscard]] static LidarConfig hdl32e(int cols = 1080) {
    LidarConfig cfg;
    cfg.num_rows = 32;
    cfg.num_cols = cols;
    cfg.min_elevation_deg = -30.67f;
    cfg.max_elevation_deg = 10.67f;
    cfg.min_range_m = 0.5f;
    cfg.max_range_m = 100.0f;
    cfg.sensor_height_m = 1.84f;
    return cfg;
  }

  [[nodiscard]] static LidarConfig hdl64e(int cols = 1800) {
    LidarConfig cfg;
    cfg.num_rows = 64;
    cfg.num_cols = cols;
    cfg.min_elevation_deg = -24.33f;
    cfg.max_elevation_deg = 2.0f;
    // Authentic Velodyne HDL-64E dual-block spacing:
    // lower 32 lasers @ 0.50 deg (-24.33..-8.83), upper 32 lasers @ 0.333 deg (-8.33..+2.00)
    cfg.custom_elevations_deg.reserve(64);
    for (int i = 0; i < 32; ++i) {
      cfg.custom_elevations_deg.push_back(-24.33f + 0.50f * static_cast<float>(i));
    }
    for (int i = 0; i < 32; ++i) {
      cfg.custom_elevations_deg.push_back(-8.33f + (1.0f / 3.0f) * static_cast<float>(i));
    }
    cfg.min_range_m = 0.5f;
    cfg.max_range_m = 120.0f;
    cfg.sensor_height_m = 1.73f;
    return cfg;
  }

  [[nodiscard]] static LidarConfig custom(int lines,
                                          float horizontal_resolution_deg,
                                          float min_elev_deg,
                                          float max_elev_deg) {
    LidarConfig cfg;
    cfg.num_rows = lines;
    cfg.num_cols = static_cast<int>(std::lround(360.0f / horizontal_resolution_deg));
    cfg.min_elevation_deg = min_elev_deg;
    cfg.max_elevation_deg = max_elev_deg;
    return cfg;
  }
};

/// Parameters for pitch-angle smoothing and BFS-based ground segmentation.
struct GroundRemovalConfig {
  bool enabled = true;
  float max_slope_deg = 10.0f;          ///< Max slope angle for ground transitions
  float slope_diff_deg = 6.0f;          ///< Max smoothed slope difference between neighbors
  float seed_height_tolerance_m = 0.55f;  ///< Tolerance around -sensor_height_m for ground seeds
  float max_horiz_step_m = 0.30f;       ///< Max |dz| between horizontally adjacent ground pixels
  int smoothing_window = 5;             ///< 5-point Savitzky-Golay vertical filter (0 disables)
  float smoothing_edge_deg = 15.0f;     ///< Edge-preserving guard against smearing obstacle jumps
};

/// Parameters for Bogoslavskyi-Stachniss range-image angle-criterion BFS clustering.
struct ClusteringConfig {
  float angle_threshold_deg = 10.0f;    ///< Primary angle threshold theta in beta > theta
  float distance_fallback_m = 0.40f;    ///< Hybrid |d1 - d2| < d fallback for grazing surfaces (0 = pure angle)
  Neighborhood neighborhood = Neighborhood::Eight;
  int min_cluster_size = 20;            ///< Discard clusters with fewer points
  int max_cluster_size = 100000;        ///< Discard overly large background clusters
  int horizontal_skip = 1;              ///< 1 = adjacent only; 2 = bridge single missing azimuth bin
};

/// Top-level segmenter configuration.
struct Config {
  LidarConfig lidar = LidarConfig::vlp16();
  GroundRemovalConfig ground{};
  ClusteringConfig clustering{};

  void validate() const {
    const int rows = lidar.custom_elevations_deg.empty()
                         ? lidar.num_rows
                         : static_cast<int>(lidar.custom_elevations_deg.size());
    if (rows < 2 || rows > 1024) {
      throw std::invalid_argument("LidarConfig: num_rows must be in [2, 1024]");
    }
    if (lidar.num_cols < 8 || lidar.num_cols > 16384) {
      throw std::invalid_argument("LidarConfig: num_cols must be in [8, 16384]");
    }
    if (lidar.custom_elevations_deg.empty() && lidar.max_elevation_deg <= lidar.min_elevation_deg) {
      throw std::invalid_argument("LidarConfig: max_elevation_deg must exceed min_elevation_deg");
    }
    if (lidar.min_range_m < 0.0f || lidar.max_range_m <= lidar.min_range_m) {
      throw std::invalid_argument("LidarConfig: invalid range bounds");
    }
    if (clustering.angle_threshold_deg <= 0.0f || clustering.angle_threshold_deg >= 89.0f) {
      throw std::invalid_argument("ClusteringConfig: angle_threshold_deg must be in (0, 89)");
    }
    if (clustering.min_cluster_size < 1 || clustering.max_cluster_size < clustering.min_cluster_size) {
      throw std::invalid_argument("ClusteringConfig: invalid cluster size bounds");
    }
    if (clustering.horizontal_skip < 1 || clustering.horizontal_skip > 3) {
      throw std::invalid_argument("ClusteringConfig: horizontal_skip must be in [1, 3]");
    }
    if (ground.max_slope_deg <= 0.0f || ground.max_slope_deg >= 60.0f) {
      throw std::invalid_argument("GroundRemovalConfig: max_slope_deg must be in (0, 60)");
    }
  }
};

}  // namespace depth_clustering
