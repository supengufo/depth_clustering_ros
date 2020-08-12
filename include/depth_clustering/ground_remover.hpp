#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "depth_clustering/config.hpp"
#include "depth_clustering/range_image.hpp"

namespace depth_clustering {

/// Fast range-image ground segmenter using row-major pitch-angle estimation,
/// edge-preserving 5-point Savitzky-Golay vertical smoothing, and seed-based BFS.
/// Completely eliminates global cloud sorting, Eigen matrices, and SVD.
class GroundRemover {
 public:
  static constexpr int32_t kGroundLabel = 0;
  static constexpr int32_t kUnlabeled = -1;

  GroundRemover() = default;
  GroundRemover(int rows, int cols, const GroundRemovalConfig& config);

  /// Resize working buffers and update ground segmentation parameters.
  void configure(int rows, int cols, const GroundRemovalConfig& config);

  /// Label ground cells as kGroundLabel (0) in `labels` and append their
  /// original point indices to `ground_indices`.
  void removeGround(const RangeImage& range_image,
                    std::vector<int32_t>& labels,
                    std::vector<int32_t>& ground_indices);

  /// Preallocated working-set footprint in bytes.
  [[nodiscard]] std::size_t memoryBytes() const noexcept;

 private:
  struct Pixel {
    int16_t r = 0;
    int16_t c = 0;
  };

  void computePitchAngles(const RangeImage& range_image) noexcept;
  void smoothPitchAngles() noexcept;
  void labelGroundBfs(const RangeImage& range_image,
                      std::vector<int32_t>& labels,
                      std::vector<int32_t>& ground_indices) noexcept;

  int rows_ = 0;
  int cols_ = 0;
  GroundRemovalConfig config_{};

  float max_slope_rad_ = 0.0f;
  float slope_diff_rad_ = 0.0f;
  float smoothing_edge_rad_ = 0.0f;
  float tan_max_slope_ = 0.0f;

  // Preallocated flat buffers (zero per-frame heap allocations)
  std::vector<float> slope_angle_;
  std::vector<float> smooth_angle_;
  std::vector<float> prev_z_;
  std::vector<float> prev_rho_;
  std::vector<int16_t> prev_row_;
  std::vector<int16_t> first_row_;
  std::vector<Pixel> bfs_queue_;
};

}  // namespace depth_clustering
