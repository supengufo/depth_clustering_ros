#pragma once

#include <cstddef>
#include <cstdint>
#include <type_traits>
#include <vector>

namespace depth_clustering {

/// Lightweight POD 3D LiDAR point (matches XYZI binary layout, 16 bytes).
struct Point3f {
  float x = 0.0f;
  float y = 0.0f;
  float z = 0.0f;
  float intensity = 0.0f;
};

static_assert(sizeof(Point3f) == 16, "Point3f must remain compact (16 bytes)");
static_assert(std::is_trivially_copyable_v<Point3f>, "Point3f must be trivially copyable");

/// Axis-aligned 3D bounding box for an extracted obstacle cluster.
struct BoundingBox3D {
  float min_x = 0.0f;
  float min_y = 0.0f;
  float min_z = 0.0f;
  float max_x = 0.0f;
  float max_y = 0.0f;
  float max_z = 0.0f;

  [[nodiscard]] float size_x() const noexcept { return max_x - min_x; }
  [[nodiscard]] float size_y() const noexcept { return max_y - min_y; }
  [[nodiscard]] float size_z() const noexcept { return max_z - min_z; }

  [[nodiscard]] Point3f center() const noexcept {
    return Point3f{
        0.5f * (min_x + max_x),
        0.5f * (min_y + max_y),
        0.5f * (min_z + max_z),
        0.0f,
    };
  }
};

/// Single segmented non-ground obstacle cluster.
struct Cluster {
  int32_t id = 0;
  std::vector<int32_t> point_indices;
  BoundingBox3D bbox{};
  Point3f centroid{};
};

/// Per-stage execution latency in milliseconds.
struct TimingStats {
  double projection_ms = 0.0;
  double ground_removal_ms = 0.0;
  double clustering_ms = 0.0;
  double total_ms = 0.0;
};

/// Preallocated working-set footprint in bytes.
struct MemoryStats {
  std::size_t range_image_bytes = 0;
  std::size_t ground_remover_bytes = 0;
  std::size_t clustering_workspace_bytes = 0;

  [[nodiscard]] std::size_t total_workspace_bytes() const noexcept {
    return range_image_bytes + ground_remover_bytes + clustering_workspace_bytes;
  }
};

/// Output container for a single LiDAR frame. Reusing across frames avoids heap churn.
struct SegmentResult {
  std::vector<int32_t> ground_indices;
  std::vector<Cluster> clusters;
  TimingStats timing{};
  std::size_t valid_projected_points = 0;

  void clear() noexcept {
    ground_indices.clear();
    clusters.clear();
    timing = TimingStats{};
    valid_projected_points = 0;
  }
};

}  // namespace depth_clustering
