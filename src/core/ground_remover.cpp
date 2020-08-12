#include "depth_clustering/ground_remover.hpp"

#include <algorithm>
#include <cmath>

namespace depth_clustering {

namespace {
constexpr float kInvalidAngle = -1.0f;
}  // namespace

GroundRemover::GroundRemover(int rows, int cols, const GroundRemovalConfig& config) {
  configure(rows, cols, config);
}

void GroundRemover::configure(int rows, int cols, const GroundRemovalConfig& config) {
  rows_ = rows;
  cols_ = cols;
  config_ = config;

  max_slope_rad_ = config.max_slope_deg * kDegToRad;
  slope_diff_rad_ = config.slope_diff_deg * kDegToRad;
  smoothing_edge_rad_ = config.smoothing_edge_deg * kDegToRad;
  tan_max_slope_ = std::tan(max_slope_rad_);

  const std::size_t total = static_cast<std::size_t>(rows_) * static_cast<std::size_t>(cols_);
  slope_angle_.assign(total, kInvalidAngle);
  smooth_angle_.assign(total, kInvalidAngle);
  prev_z_.assign(static_cast<std::size_t>(cols_), 0.0f);
  prev_rho_.assign(static_cast<std::size_t>(cols_), 0.0f);
  prev_row_.assign(static_cast<std::size_t>(cols_), -1);
  first_row_.assign(static_cast<std::size_t>(cols_), -1);
  bfs_queue_.resize(total);
}

void GroundRemover::removeGround(const RangeImage& range_image,
                                 std::vector<int32_t>& labels,
                                 std::vector<int32_t>& ground_indices) {
  if (!config_.enabled || rows_ <= 0 || cols_ <= 0 || range_image.validCount() == 0) {
    return;
  }
  computePitchAngles(range_image);
  smoothPitchAngles();
  labelGroundBfs(range_image, labels, ground_indices);
}

void GroundRemover::computePitchAngles(const RangeImage& range_image) noexcept {
  std::fill(slope_angle_.begin(), slope_angle_.end(), kInvalidAngle);
  std::fill(prev_row_.begin(), prev_row_.end(), static_cast<int16_t>(-1));
  std::fill(first_row_.begin(), first_row_.end(), static_cast<int16_t>(-1));

  const float* __restrict range = range_image.rangeData();
  const float* __restrict z_img = range_image.zData();
  float* __restrict slope = slope_angle_.data();

  const int rows = rows_;
  const int cols = cols_;

  // Row-major traversal keeps memory access strictly sequential (stride-1).
  for (int r = 0; r < rows; ++r) {
    const std::size_t row_off = static_cast<std::size_t>(r) * static_cast<std::size_t>(cols);
    for (int c = 0; c < cols; ++c) {
      const std::size_t idx = row_off + static_cast<std::size_t>(c);
      const float d = range[idx];
      if (d <= 0.0f) {
        continue;
      }

      const float z = z_img[idx];
      const float rho_sq = d * d - z * z;
      const float rho = (rho_sq > 0.0f) ? std::sqrt(rho_sq) : 0.0f;

      const int16_t pr = prev_row_[static_cast<std::size_t>(c)];
      if (pr < 0) {
        first_row_[static_cast<std::size_t>(c)] = static_cast<int16_t>(r);
        prev_row_[static_cast<std::size_t>(c)] = static_cast<int16_t>(r);
        prev_z_[static_cast<std::size_t>(c)] = z;
        prev_rho_[static_cast<std::size_t>(c)] = rho;
      } else {
        const float dz = z - prev_z_[static_cast<std::size_t>(c)];
        const float drho = rho - prev_rho_[static_cast<std::size_t>(c)];
        const float ang = fast_atan2(std::fabs(dz), drho);
        slope[idx] = ang;

        if (pr == first_row_[static_cast<std::size_t>(c)]) {
          const std::size_t first_idx =
              static_cast<std::size_t>(pr) * static_cast<std::size_t>(cols) +
              static_cast<std::size_t>(c);
          slope[first_idx] = ang;
        }

        prev_row_[static_cast<std::size_t>(c)] = static_cast<int16_t>(r);
        prev_z_[static_cast<std::size_t>(c)] = z;
        prev_rho_[static_cast<std::size_t>(c)] = rho;
      }
    }
  }

  // Handle rare columns with only a single valid return near expected ground height.
  const float sensor_h = range_image.sensorHeight();
  if (sensor_h > 0.0f) {
    for (int c = 0; c < cols; ++c) {
      const int16_t fr = first_row_[static_cast<std::size_t>(c)];
      if (fr >= 0 && fr == prev_row_[static_cast<std::size_t>(c)]) {
        const std::size_t idx =
            static_cast<std::size_t>(fr) * static_cast<std::size_t>(cols) +
            static_cast<std::size_t>(c);
        if (std::fabs(z_img[idx] + sensor_h) <= config_.seed_height_tolerance_m) {
          slope[idx] = 0.0f;
        }
      }
    }
  }
}

void GroundRemover::smoothPitchAngles() noexcept {
  if (config_.smoothing_window <= 1) {
    std::copy(slope_angle_.begin(), slope_angle_.end(), smooth_angle_.begin());
    return;
  }

  const float* __restrict src = slope_angle_.data();
  float* __restrict dst = smooth_angle_.data();
  const int rows = rows_;
  const int cols = cols_;
  const float edge = smoothing_edge_rad_;
  constexpr float kInv35 = 1.0f / 35.0f;

  // Edge-preserving 5-point Savitzky-Golay filter [-3, 12, 17, 12, -3] / 35
  // along the vertical ring axis, with 3-tap fallback near edges/discontinuities.
  for (int r = 0; r < rows; ++r) {
    const std::size_t row_off = static_cast<std::size_t>(r) * static_cast<std::size_t>(cols);
    const bool has_sg5 = (r >= 2 && r + 2 < rows);

    for (int c = 0; c < cols; ++c) {
      const std::size_t idx = row_off + static_cast<std::size_t>(c);
      const float a0 = src[idx];
      if (a0 < 0.0f) {
        dst[idx] = kInvalidAngle;
        continue;
      }

      if (has_sg5) {
        const float am2 = src[idx - 2U * static_cast<std::size_t>(cols)];
        const float am1 = src[idx - static_cast<std::size_t>(cols)];
        const float ap1 = src[idx + static_cast<std::size_t>(cols)];
        const float ap2 = src[idx + 2U * static_cast<std::size_t>(cols)];
        if (am2 >= 0.0f && am1 >= 0.0f && ap1 >= 0.0f && ap2 >= 0.0f &&
            std::fabs(am2 - a0) <= edge && std::fabs(am1 - a0) <= edge &&
            std::fabs(ap1 - a0) <= edge && std::fabs(ap2 - a0) <= edge) {
          const float sg = (-3.0f * am2 + 12.0f * am1 + 17.0f * a0 + 12.0f * ap1 - 3.0f * ap2) *
                           kInv35;
          dst[idx] = (sg > 0.0f) ? sg : 0.0f;
          continue;
        }
      }

      float weighted_sum = 2.0f * a0;
      float weight_total = 2.0f;
      if (r > 0) {
        const float am1 = src[idx - static_cast<std::size_t>(cols)];
        if (am1 >= 0.0f && std::fabs(am1 - a0) <= edge) {
          weighted_sum += am1;
          weight_total += 1.0f;
        }
      }
      if (r + 1 < rows) {
        const float ap1 = src[idx + static_cast<std::size_t>(cols)];
        if (ap1 >= 0.0f && std::fabs(ap1 - a0) <= edge) {
          weighted_sum += ap1;
          weight_total += 1.0f;
        }
      }
      dst[idx] = weighted_sum / weight_total;
    }
  }
}

void GroundRemover::labelGroundBfs(const RangeImage& range_image,
                                   std::vector<int32_t>& labels,
                                   std::vector<int32_t>& ground_indices) noexcept {
  const float* __restrict range = range_image.rangeData();
  const float* __restrict z_img = range_image.zData();
  const int32_t* __restrict pt_idx = range_image.pointIndexData();
  const float* __restrict raw_ang = slope_angle_.data();
  const float* __restrict smooth = smooth_angle_.data();
  int32_t* __restrict lbl = labels.data();

  const int rows = rows_;
  const int cols = cols_;
  const float sensor_h = range_image.sensorHeight();
  const float max_slope = max_slope_rad_;
  const float raw_slope_guard = max_slope * 1.5f;
  const float slope_diff = slope_diff_rad_;
  const float seed_tol = config_.seed_height_tolerance_m;
  const float max_hstep = config_.max_horiz_step_m;
  const float tan_max = tan_max_slope_;

  std::size_t head = 0;
  std::size_t tail = 0;

  // Seed BFS from lowest valid ground-consistent pixels per azimuth column.
  for (int c = 0; c < cols; ++c) {
    const int16_t fr = first_row_[static_cast<std::size_t>(c)];
    if (fr < 0) {
      continue;
    }
    const std::size_t idx =
        static_cast<std::size_t>(fr) * static_cast<std::size_t>(cols) +
        static_cast<std::size_t>(c);
    const float ang = smooth[idx];
    if (ang < 0.0f || ang > max_slope) {
      continue;
    }

    const float z = z_img[idx];
    if (sensor_h > 0.0f) {
      const float d = range[idx];
      const float rho_sq = d * d - z * z;
      const float rho = (rho_sq > 0.0f) ? std::sqrt(rho_sq) : 0.0f;
      const float dz_foot = std::fabs(z + sensor_h);
      if (dz_foot > seed_tol && dz_foot > rho * tan_max) {
        continue;
      }
    } else if (z >= 0.0f) {
      continue;
    }

    lbl[idx] = kGroundLabel;
    bfs_queue_[tail++] = Pixel{fr, static_cast<int16_t>(c)};
    ground_indices.push_back(pt_idx[idx]);
  }

  // 4-connected BFS with horizontal azimuth wraparound.
  while (head < tail) {
    const Pixel cur = bfs_queue_[head++];
    const int r = static_cast<int>(cur.r);
    const int c = static_cast<int>(cur.c);
    const std::size_t cur_idx =
        static_cast<std::size_t>(r) * static_cast<std::size_t>(cols) +
        static_cast<std::size_t>(c);
    const float cur_smooth = smooth[cur_idx];
    const float cur_raw = raw_ang[cur_idx];
    const float cur_z = z_img[cur_idx];

    // Returns true if neighbor cell is occupied (stops empty-gap bridging).
    auto try_vertical = [&](int nr, bool upward) -> bool {
      if (nr < 0 || nr >= rows) {
        return true;
      }
      const std::size_t nidx =
          static_cast<std::size_t>(nr) * static_cast<std::size_t>(cols) +
          static_cast<std::size_t>(c);
      if (range[nidx] <= 0.0f) {
        return false;  // empty cell -> allow 1-cell dropout bridge
      }
      if (lbl[nidx] != kUnlabeled) {
        return true;
      }
      const float ns = smooth[nidx];
      if (ns < 0.0f || ns > max_slope || std::fabs(ns - cur_smooth) > slope_diff) {
        return true;
      }
      const float step_raw = upward ? raw_ang[nidx] : cur_raw;
      if (step_raw > raw_slope_guard) {
        return true;
      }
      lbl[nidx] = kGroundLabel;
      bfs_queue_[tail++] = Pixel{static_cast<int16_t>(nr), cur.c};
      ground_indices.push_back(pt_idx[nidx]);
      return true;
    };

    auto try_horizontal = [&](int nc) -> bool {
      if (nc < 0) {
        nc += cols;
      } else if (nc >= cols) {
        nc -= cols;
      }
      const std::size_t nidx =
          static_cast<std::size_t>(r) * static_cast<std::size_t>(cols) +
          static_cast<std::size_t>(nc);
      if (range[nidx] <= 0.0f) {
        return false;  // empty cell -> allow 1-cell dropout bridge
      }
      if (lbl[nidx] != kUnlabeled) {
        return true;
      }
      const float ns = smooth[nidx];
      if (ns < 0.0f || ns > max_slope || std::fabs(ns - cur_smooth) > slope_diff) {
        return true;
      }
      if (std::fabs(z_img[nidx] - cur_z) > max_hstep) {
        return true;
      }
      lbl[nidx] = kGroundLabel;
      bfs_queue_[tail++] = Pixel{cur.r, static_cast<int16_t>(nc)};
      ground_indices.push_back(pt_idx[nidx]);
      return true;
    };

    if (!try_vertical(r + 1, true)) {
      try_vertical(r + 2, true);
    }
    if (!try_vertical(r - 1, false)) {
      try_vertical(r - 2, false);
    }
    if (!try_horizontal(c - 1)) {
      try_horizontal(c - 2);
    }
    if (!try_horizontal(c + 1)) {
      try_horizontal(c + 2);
    }
  }
}

std::size_t GroundRemover::memoryBytes() const noexcept {
  return slope_angle_.capacity() * sizeof(float) +
         smooth_angle_.capacity() * sizeof(float) +
         prev_z_.capacity() * sizeof(float) +
         prev_rho_.capacity() * sizeof(float) +
         prev_row_.capacity() * sizeof(int16_t) +
         first_row_.capacity() * sizeof(int16_t) +
         bfs_queue_.capacity() * sizeof(Pixel);
}

}  // namespace depth_clustering
