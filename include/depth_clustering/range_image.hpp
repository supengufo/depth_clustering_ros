#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include "depth_clustering/config.hpp"
#include "depth_clustering/types.hpp"

namespace depth_clustering {

inline constexpr float kPi = 3.14159265358979323846f;
inline constexpr float kTwoPi = 6.28318530717958647692f;
inline constexpr float kHalfPi = 1.57079632679489661923f;
inline constexpr float kDegToRad = kPi / 180.0f;
inline constexpr float kRadToDeg = 180.0f / kPi;

/// Fast minimax rational approximation of atan2(y, x).
/// Max error < 2e-5 rad (~0.001 deg) across all quadrants with zero libm calls.
[[nodiscard]] inline float fast_atan2(float y, float x) noexcept {
  const float ax = std::fabs(x);
  const float ay = std::fabs(y);
  if (ax == 0.0f && ay == 0.0f) {
    return 0.0f;
  }
  const float a = (ax < ay) ? (ax / ay) : (ay / ax);
  const float s = a * a;
  float r = a * (0.9998660f +
                 s * (-0.3302995f +
                      s * (0.1801410f + s * (-0.0851330f + s * 0.0208351f))));
  if (ay > ax) {
    r = kHalfPi - r;
  }
  if (x < 0.0f) {
    r = kPi - r;
  }
  if (y < 0.0f) {
    r = -r;
  }
  return r;
}

/// Cache-friendly flat Structure-of-Arrays (SoA) spherical range image
/// with precomputed elevation/trig lookup tables for zero-trig inner loops.
class RangeImage {
 public:
  static constexpr int32_t kInvalidIndex = -1;
  static constexpr std::size_t kElevationLutSize = 4096;

  RangeImage() = default;
  explicit RangeImage(const LidarConfig& config);

  /// Reconfigure dimensions and rebuild lookup tables.
  void configure(const LidarConfig& config);

  /// Clear range/z/index buffers without releasing heap memory.
  void clear() noexcept;

  /// Project raw 3D point cloud into the spherical range image.
  /// Keeps the nearest valid point when multiple points hit the same cell.
  void project(const Point3f* points, std::size_t count) noexcept;

  /// Project a single 3D point into (row, col) and return true if in FOV & range.
  [[nodiscard]] bool projectPoint(const Point3f& pt,
                                  int& row,
                                  int& col,
                                  float& range_out) const noexcept;

  [[nodiscard]] int rows() const noexcept { return rows_; }
  [[nodiscard]] int cols() const noexcept { return cols_; }
  [[nodiscard]] std::size_t size() const noexcept {
    return static_cast<std::size_t>(rows_) * static_cast<std::size_t>(cols_);
  }
  [[nodiscard]] std::size_t validCount() const noexcept { return valid_count_; }

  [[nodiscard]] const float* rangeData() const noexcept { return range_.data(); }
  [[nodiscard]] const float* zData() const noexcept { return z_.data(); }
  [[nodiscard]] const int32_t* pointIndexData() const noexcept { return point_index_.data(); }

  [[nodiscard]] float rangeAt(int row, int col) const noexcept {
    return range_[static_cast<std::size_t>(row) * static_cast<std::size_t>(cols_) +
                  static_cast<std::size_t>(col)];
  }
  [[nodiscard]] float zAt(int row, int col) const noexcept {
    return z_[static_cast<std::size_t>(row) * static_cast<std::size_t>(cols_) +
              static_cast<std::size_t>(col)];
  }
  [[nodiscard]] int32_t pointIndexAt(int row, int col) const noexcept {
    return point_index_[static_cast<std::size_t>(row) * static_cast<std::size_t>(cols_) +
                        static_cast<std::size_t>(col)];
  }

  [[nodiscard]] const std::vector<float>& elevationsRad() const noexcept {
    return elevations_rad_;
  }
  [[nodiscard]] const std::vector<float>& sinElevations() const noexcept {
    return sin_elev_;
  }
  [[nodiscard]] const std::vector<float>& cosElevations() const noexcept {
    return cos_elev_;
  }
  [[nodiscard]] float horizontalResolutionRad() const noexcept { return horiz_res_rad_; }
  [[nodiscard]] float sensorHeight() const noexcept { return sensor_height_m_; }

  /// Exact preallocated buffer footprint in bytes.
  [[nodiscard]] std::size_t memoryBytes() const noexcept;

 private:
  void buildLookupTables(const LidarConfig& config);

  int rows_ = 0;
  int cols_ = 0;
  float min_range_sq_ = 0.0f;
  float max_range_sq_ = 0.0f;
  float horiz_res_rad_ = 0.0f;
  float inv_horiz_res_rad_ = 0.0f;
  float sensor_height_m_ = 0.0f;

  // Precomputed per-ring geometry
  std::vector<float> elevations_rad_;
  std::vector<float> sin_elev_;
  std::vector<float> cos_elev_;

  // Direct sin(elevation) -> row LUT (eliminates asin/atan2 in vertical projection)
  float lut_sin_min_ = -1.0f;
  float lut_sin_max_ = 1.0f;
  float lut_scale_ = 0.0f;
  std::vector<int16_t> sin_elev_to_row_lut_;

  // Flat contiguous SoA range-image buffers
  std::vector<float> range_;
  std::vector<float> z_;
  std::vector<int32_t> point_index_;
  std::size_t valid_count_ = 0;
};

}  // namespace depth_clustering
