#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "depth_clustering/config.hpp"
#include "depth_clustering/ground_remover.hpp"
#include "depth_clustering/range_image.hpp"
#include "depth_clustering/types.hpp"

namespace depth_clustering {

/// Ultra-lightweight, zero-dependency C++17 LiDAR range-image depth clusterer.
///
/// Pipeline:
///   1. Spherical range-image projection with precomputed elevation LUT + fast_atan2
///   2. Pitch-angle + Savitzky-Golay smoothing + BFS ground segmentation
///   3. Bogoslavskyi-Stachniss angle-criterion BFS clustering using precomputed
///      ratio lookup tables (zero trig / division in BFS inner loop)
class DepthClusterer {
 public:
  explicit DepthClusterer(const Config& config = Config{});

  /// Reconfigure LiDAR geometry, ground removal, or clustering parameters.
  void configure(const Config& config);

  /// Run full pipeline on a contiguous array of points.
  void segment(const Point3f* points, std::size_t count, SegmentResult& result);

  /// Convenience overload for std::vector<Point3f>.
  void segment(const std::vector<Point3f>& points, SegmentResult& result) {
    segment(points.data(), points.size(), result);
  }

  /// Convenience overload returning a fresh SegmentResult.
  [[nodiscard]] SegmentResult segment(const std::vector<Point3f>& points) {
    SegmentResult result;
    segment(points, result);
    return result;
  }

  [[nodiscard]] const Config& config() const noexcept { return config_; }
  [[nodiscard]] const RangeImage& rangeImage() const noexcept { return range_image_; }
  [[nodiscard]] const std::vector<int32_t>& labelImage() const noexcept { return labels_; }

  /// Exact preallocated working-set footprint in bytes.
  [[nodiscard]] MemoryStats memoryStats() const noexcept;

 private:
  struct Pixel {
    int16_t r = 0;
    int16_t c = 0;
  };

  void buildAngleCriterionLuts();
  void labelClusters(const Point3f* points, SegmentResult& result);

  [[nodiscard]] inline bool isSameCluster(float d_a, float d_b, float ratio) const noexcept {
    const float d1 = (d_a > d_b) ? d_a : d_b;
    const float d2 = (d_a > d_b) ? d_b : d_a;
    if (d2 > d1 * ratio) {
      return true;
    }
    return (dist_fallback_m_ > 0.0f) && ((d1 - d2) < dist_fallback_m_);
  }

  Config config_{};
  RangeImage range_image_{};
  GroundRemover ground_remover_{};

  // Precomputed ratio LUTs: beta > theta  <==>  d2 > d1 * (sin(theta) / sin(alpha + theta))
  float horiz_ratio_step_[4] = {1.0f, 1.0f, 1.0f, 1.0f};
  std::vector<float> vert_ratio_;
  std::vector<float> diag_ratio_;
  float dist_fallback_m_ = 0.0f;

  // Preallocated clustering workspace
  std::vector<int32_t> labels_;
  std::vector<Pixel> bfs_queue_;
  std::vector<int32_t> cluster_buf_;
};

}  // namespace depth_clustering
