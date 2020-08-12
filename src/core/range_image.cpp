#include "depth_clustering/range_image.hpp"

#include <algorithm>
#include <cmath>

namespace depth_clustering {

RangeImage::RangeImage(const LidarConfig& config) {
  configure(config);
}

void RangeImage::configure(const LidarConfig& config) {
  buildLookupTables(config);

  const std::size_t total_cells =
      static_cast<std::size_t>(rows_) * static_cast<std::size_t>(cols_);
  range_.assign(total_cells, 0.0f);
  z_.assign(total_cells, 0.0f);
  point_index_.assign(total_cells, kInvalidIndex);
  valid_count_ = 0;
}

void RangeImage::buildLookupTables(const LidarConfig& config) {
  cols_ = config.num_cols;
  min_range_sq_ = config.min_range_m * config.min_range_m;
  max_range_sq_ = config.max_range_m * config.max_range_m;
  horiz_res_rad_ = kTwoPi / static_cast<float>(cols_);
  inv_horiz_res_rad_ = static_cast<float>(cols_) / kTwoPi;
  sensor_height_m_ = config.sensor_height_m;

  // Build sorted ascending per-ring elevation angles.
  elevations_rad_.clear();
  if (!config.custom_elevations_deg.empty()) {
    rows_ = static_cast<int>(config.custom_elevations_deg.size());
    elevations_rad_.reserve(static_cast<std::size_t>(rows_));
    for (float deg : config.custom_elevations_deg) {
      elevations_rad_.push_back(deg * kDegToRad);
    }
    std::sort(elevations_rad_.begin(), elevations_rad_.end());
  } else {
    rows_ = config.num_rows;
    elevations_rad_.resize(static_cast<std::size_t>(rows_));
    const float min_rad = config.min_elevation_deg * kDegToRad;
    const float max_rad = config.max_elevation_deg * kDegToRad;
    const float step = (max_rad - min_rad) / static_cast<float>(rows_ - 1);
    for (int r = 0; r < rows_; ++r) {
      elevations_rad_[static_cast<std::size_t>(r)] = min_rad + step * static_cast<float>(r);
    }
  }

  sin_elev_.resize(static_cast<std::size_t>(rows_));
  cos_elev_.resize(static_cast<std::size_t>(rows_));
  for (int r = 0; r < rows_; ++r) {
    const std::size_t idx = static_cast<std::size_t>(r);
    sin_elev_[idx] = std::sin(elevations_rad_[idx]);
    cos_elev_[idx] = std::cos(elevations_rad_[idx]);
  }

  // Build sin(elevation) -> ring index LUT with half-step boundary margins.
  const float bottom_step = elevations_rad_[1] - elevations_rad_[0];
  const float top_step = elevations_rad_[static_cast<std::size_t>(rows_ - 1)] -
                         elevations_rad_[static_cast<std::size_t>(rows_ - 2)];
  const float min_bound_rad = std::max(-kHalfPi, elevations_rad_.front() - 0.5f * bottom_step);
  const float max_bound_rad = std::min(kHalfPi, elevations_rad_.back() + 0.5f * top_step);

  lut_sin_min_ = std::sin(min_bound_rad);
  lut_sin_max_ = std::sin(max_bound_rad);
  const float span = std::max(1e-6f, lut_sin_max_ - lut_sin_min_);
  lut_scale_ = static_cast<float>(kElevationLutSize - 1) / span;

  sin_elev_to_row_lut_.resize(kElevationLutSize);
  for (std::size_t i = 0; i < kElevationLutSize; ++i) {
    const float sin_val =
        lut_sin_min_ + (static_cast<float>(i) / static_cast<float>(kElevationLutSize - 1)) * span;
    auto it = std::lower_bound(sin_elev_.begin(), sin_elev_.end(), sin_val);
    int best_row = 0;
    if (it == sin_elev_.begin()) {
      best_row = 0;
    } else if (it == sin_elev_.end()) {
      best_row = rows_ - 1;
    } else {
      const auto hi = static_cast<int>(it - sin_elev_.begin());
      const int lo = hi - 1;
      best_row = (std::fabs(sin_elev_[static_cast<std::size_t>(hi)] - sin_val) <
                  std::fabs(sin_val - sin_elev_[static_cast<std::size_t>(lo)]))
                     ? hi
                     : lo;
    }
    sin_elev_to_row_lut_[i] = static_cast<int16_t>(best_row);
  }
}

void RangeImage::clear() noexcept {
  std::fill(range_.begin(), range_.end(), 0.0f);
  std::fill(point_index_.begin(), point_index_.end(), kInvalidIndex);
  valid_count_ = 0;
}

bool RangeImage::projectPoint(const Point3f& pt,
                              int& row,
                              int& col,
                              float& range_out) const noexcept {
  const float r2 = pt.x * pt.x + pt.y * pt.y + pt.z * pt.z;
  // Single NaN/Inf/range check: any comparison with NaN yields false.
  if (!(r2 >= min_range_sq_ && r2 <= max_range_sq_)) {
    return false;
  }

  const float range = std::sqrt(r2);
  const float sin_e = pt.z / range;
  if (sin_e < lut_sin_min_ || sin_e > lut_sin_max_) {
    return false;
  }

  int lut_idx = static_cast<int>((sin_e - lut_sin_min_) * lut_scale_);
  if (lut_idx < 0) {
    lut_idx = 0;
  } else if (lut_idx >= static_cast<int>(kElevationLutSize)) {
    lut_idx = static_cast<int>(kElevationLutSize - 1);
  }
  row = static_cast<int>(sin_elev_to_row_lut_[static_cast<std::size_t>(lut_idx)]);

  const float az = fast_atan2(pt.y, pt.x);
  col = static_cast<int>((az + kPi) * inv_horiz_res_rad_);
  if (col >= cols_) {
    col -= cols_;
  } else if (col < 0) {
    col += cols_;
  }
  range_out = range;
  return true;
}

void RangeImage::project(const Point3f* points, std::size_t count) noexcept {
  clear();
  if (points == nullptr || count == 0 || rows_ <= 0 || cols_ <= 0) {
    return;
  }

  float* __restrict range_ptr = range_.data();
  float* __restrict z_ptr = z_.data();
  int32_t* __restrict idx_ptr = point_index_.data();
  const int16_t* __restrict lut_ptr = sin_elev_to_row_lut_.data();

  const int cols = cols_;
  const float min_r2 = min_range_sq_;
  const float max_r2 = max_range_sq_;
  const float lut_min = lut_sin_min_;
  const float lut_max = lut_sin_max_;
  const float lut_scale = lut_scale_;
  const float inv_hres = inv_horiz_res_rad_;
  constexpr int kLutMaxIdx = static_cast<int>(kElevationLutSize - 1);

  std::size_t valid = 0;
  for (std::size_t i = 0; i < count; ++i) {
    const float x = points[i].x;
    const float y = points[i].y;
    const float z = points[i].z;
    const float r2 = x * x + y * y + z * z;
    if (!(r2 >= min_r2 && r2 <= max_r2)) {
      continue;
    }

    const float range = std::sqrt(r2);
    const float sin_e = z / range;
    if (sin_e < lut_min || sin_e > lut_max) {
      continue;
    }

    int lut_idx = static_cast<int>((sin_e - lut_min) * lut_scale);
    if (lut_idx < 0) {
      lut_idx = 0;
    } else if (lut_idx > kLutMaxIdx) {
      lut_idx = kLutMaxIdx;
    }
    const int row = static_cast<int>(lut_ptr[lut_idx]);

    const float az = fast_atan2(y, x);
    int col = static_cast<int>((az + kPi) * inv_hres);
    if (col >= cols) {
      col -= cols;
    } else if (col < 0) {
      col += cols;
    }

    const std::size_t cell =
        static_cast<std::size_t>(row) * static_cast<std::size_t>(cols) +
        static_cast<std::size_t>(col);
    const float existing = range_ptr[cell];
    if (existing <= 0.0f) {
      range_ptr[cell] = range;
      z_ptr[cell] = z;
      idx_ptr[cell] = static_cast<int32_t>(i);
      ++valid;
    } else if (range < existing) {
      range_ptr[cell] = range;
      z_ptr[cell] = z;
      idx_ptr[cell] = static_cast<int32_t>(i);
    }
  }

  valid_count_ = valid;
}

std::size_t RangeImage::memoryBytes() const noexcept {
  return range_.capacity() * sizeof(float) +
         z_.capacity() * sizeof(float) +
         point_index_.capacity() * sizeof(int32_t) +
         elevations_rad_.capacity() * sizeof(float) +
         sin_elev_.capacity() * sizeof(float) +
         cos_elev_.capacity() * sizeof(float) +
         sin_elev_to_row_lut_.capacity() * sizeof(int16_t);
}

}  // namespace depth_clustering
