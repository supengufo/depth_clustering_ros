#include "depth_clustering/depth_clusterer.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>

namespace depth_clustering {

DepthClusterer::DepthClusterer(const Config& config) {
  configure(config);
}

void DepthClusterer::configure(const Config& config) {
  config.validate();
  config_ = config;

  range_image_.configure(config_.lidar);
  const int rows = range_image_.rows();
  const int cols = range_image_.cols();

  ground_remover_.configure(rows, cols, config_.ground);
  buildAngleCriterionLuts();

  const std::size_t total = static_cast<std::size_t>(rows) * static_cast<std::size_t>(cols);
  labels_.assign(total, GroundRemover::kUnlabeled);
  bfs_queue_.resize(total);
  cluster_buf_.reserve(4096);
}

void DepthClusterer::buildAngleCriterionLuts() {
  const float theta = config_.clustering.angle_threshold_deg * kDegToRad;
  const float sin_theta = std::sin(theta);
  const float horiz_alpha = range_image_.horizontalResolutionRad();
  dist_fallback_m_ = config_.clustering.distance_fallback_m;

  // Exact algebraic equivalence of Bogoslavskyi & Stachniss (2017):
  //   atan2(d2 * sin(alpha), d1 - d2 * cos(alpha)) > theta
  //   <==>  d2 > d1 * sin(theta) / sin(alpha + theta)
  horiz_ratio_step_[0] = 1.0f;
  for (int step = 1; step <= 3; ++step) {
    const float alpha = horiz_alpha * static_cast<float>(step);
    horiz_ratio_step_[step] = sin_theta / std::sin(alpha + theta);
  }

  const auto& elev = range_image_.elevationsRad();
  const int rows = range_image_.rows();
  vert_ratio_.resize(static_cast<std::size_t>(rows - 1));
  diag_ratio_.resize(static_cast<std::size_t>(rows - 1));

  for (int r = 0; r < rows - 1; ++r) {
    const float v_alpha = std::max(1e-4f, std::fabs(elev[static_cast<std::size_t>(r + 1)] -
                                                    elev[static_cast<std::size_t>(r)]));
    const float d_alpha = std::hypot(v_alpha, horiz_alpha);
    vert_ratio_[static_cast<std::size_t>(r)] = sin_theta / std::sin(v_alpha + theta);
    diag_ratio_[static_cast<std::size_t>(r)] = sin_theta / std::sin(d_alpha + theta);
  }
}

void DepthClusterer::segment(const Point3f* points,
                             std::size_t count,
                             SegmentResult& result) {
  using Clock = std::chrono::steady_clock;
  using Ms = std::chrono::duration<double, std::milli>;

  result.clear();
  const auto t0 = Clock::now();

  // Stage 1: Spherical range-image projection.
  range_image_.project(points, count);
  result.valid_projected_points = range_image_.validCount();
  const auto t1 = Clock::now();

  if (result.valid_projected_points == 0) {
    result.timing.projection_ms = Ms(t1 - t0).count();
    result.timing.total_ms = result.timing.projection_ms;
    return;
  }

  // Stage 2: Pitch-angle smoothing & BFS ground segmentation.
  std::fill(labels_.begin(), labels_.end(), GroundRemover::kUnlabeled);
  ground_remover_.removeGround(range_image_, labels_, result.ground_indices);
  const auto t2 = Clock::now();

  // Stage 3: Angle-criterion BFS clustering + 3D bounding box extraction.
  labelClusters(points, result);
  const auto t3 = Clock::now();

  result.timing.projection_ms = Ms(t1 - t0).count();
  result.timing.ground_removal_ms = Ms(t2 - t1).count();
  result.timing.clustering_ms = Ms(t3 - t2).count();
  result.timing.total_ms = Ms(t3 - t0).count();
}

void DepthClusterer::labelClusters(const Point3f* points, SegmentResult& result) {
  const float* __restrict range = range_image_.rangeData();
  const int32_t* __restrict pt_idx = range_image_.pointIndexData();
  int32_t* __restrict lbl = labels_.data();
  const float* __restrict vert_r = vert_ratio_.data();
  const float* __restrict diag_r = diag_ratio_.data();

  const int rows = range_image_.rows();
  const int cols = range_image_.cols();
  const bool eight_conn = (config_.clustering.neighborhood == Neighborhood::Eight);
  const int horiz_skip = config_.clustering.horizontal_skip;
  const int min_size = config_.clustering.min_cluster_size;
  const int max_size = config_.clustering.max_cluster_size;
  const float h_ratio_1 = horiz_ratio_step_[1];

  int32_t next_label = 1;
  int32_t next_cluster_id = 1;

  for (int start_r = 0; start_r < rows; ++start_r) {
    const std::size_t row_off =
        static_cast<std::size_t>(start_r) * static_cast<std::size_t>(cols);
    for (int start_c = 0; start_c < cols; ++start_c) {
      const std::size_t start_idx = row_off + static_cast<std::size_t>(start_c);
      if (lbl[start_idx] != GroundRemover::kUnlabeled || range[start_idx] <= 0.0f) {
        continue;
      }

      const int32_t cur_label = next_label++;
      std::size_t head = 0;
      std::size_t tail = 0;
      lbl[start_idx] = cur_label;
      bfs_queue_[tail++] = Pixel{static_cast<int16_t>(start_r), static_cast<int16_t>(start_c)};
      cluster_buf_.clear();

      while (head < tail) {
        const Pixel cur = bfs_queue_[head++];
        const int cr = static_cast<int>(cur.r);
        const int cc = static_cast<int>(cur.c);
        const std::size_t cidx =
            static_cast<std::size_t>(cr) * static_cast<std::size_t>(cols) +
            static_cast<std::size_t>(cc);
        const float d_cur = range[cidx];
        cluster_buf_.push_back(pt_idx[cidx]);

        auto try_neighbor = [&](int nr, int nc, float ratio) -> bool {
          if (nc < 0) {
            nc += cols;
          } else if (nc >= cols) {
            nc -= cols;
          }
          const std::size_t nidx =
              static_cast<std::size_t>(nr) * static_cast<std::size_t>(cols) +
              static_cast<std::size_t>(nc);
          const float d_n = range[nidx];
          if (d_n <= 0.0f) {
            return false;
          }
          if (lbl[nidx] != GroundRemover::kUnlabeled) {
            return true;
          }
          if (isSameCluster(d_cur, d_n, ratio)) {
            lbl[nidx] = cur_label;
            bfs_queue_[tail++] = Pixel{static_cast<int16_t>(nr), static_cast<int16_t>(nc)};
          }
          return true;
        };

        // Horizontal neighbors (with optional dropout bridging).
        if (!try_neighbor(cr, cc - 1, h_ratio_1) && horiz_skip > 1) {
          for (int s = 2; s <= horiz_skip; ++s) {
            if (try_neighbor(cr, cc - s, horiz_ratio_step_[s])) {
              break;
            }
          }
        }
        if (!try_neighbor(cr, cc + 1, h_ratio_1) && horiz_skip > 1) {
          for (int s = 2; s <= horiz_skip; ++s) {
            if (try_neighbor(cr, cc + s, horiz_ratio_step_[s])) {
              break;
            }
          }
        }

        // Vertical neighbors (and diagonal neighbors if 8-connected).
        if (cr + 1 < rows) {
          try_neighbor(cr + 1, cc, vert_r[cr]);
          if (eight_conn) {
            const float dr = diag_r[cr];
            try_neighbor(cr + 1, cc - 1, dr);
            try_neighbor(cr + 1, cc + 1, dr);
          }
        }
        if (cr > 0) {
          try_neighbor(cr - 1, cc, vert_r[cr - 1]);
          if (eight_conn) {
            const float dr = diag_r[cr - 1];
            try_neighbor(cr - 1, cc - 1, dr);
            try_neighbor(cr - 1, cc + 1, dr);
          }
        }
      }

      const int count = static_cast<int>(cluster_buf_.size());
      if (count < min_size || count > max_size) {
        continue;
      }

      Cluster cluster;
      cluster.id = next_cluster_id++;
      cluster.point_indices = cluster_buf_;

      float min_x = std::numeric_limits<float>::max();
      float min_y = std::numeric_limits<float>::max();
      float min_z = std::numeric_limits<float>::max();
      float max_x = std::numeric_limits<float>::lowest();
      float max_y = std::numeric_limits<float>::lowest();
      float max_z = std::numeric_limits<float>::lowest();
      double sum_x = 0.0;
      double sum_y = 0.0;
      double sum_z = 0.0;

      for (int32_t pid : cluster.point_indices) {
        const Point3f& p = points[static_cast<std::size_t>(pid)];
        min_x = std::min(min_x, p.x);
        min_y = std::min(min_y, p.y);
        min_z = std::min(min_z, p.z);
        max_x = std::max(max_x, p.x);
        max_y = std::max(max_y, p.y);
        max_z = std::max(max_z, p.z);
        sum_x += static_cast<double>(p.x);
        sum_y += static_cast<double>(p.y);
        sum_z += static_cast<double>(p.z);
      }

      const double inv_n = 1.0 / static_cast<double>(count);
      cluster.bbox = BoundingBox3D{min_x, min_y, min_z, max_x, max_y, max_z};
      cluster.centroid = Point3f{
          static_cast<float>(sum_x * inv_n),
          static_cast<float>(sum_y * inv_n),
          static_cast<float>(sum_z * inv_n),
          0.0f,
      };
      result.clusters.push_back(std::move(cluster));
    }
  }
}

MemoryStats DepthClusterer::memoryStats() const noexcept {
  MemoryStats stats;
  stats.range_image_bytes = range_image_.memoryBytes();
  stats.ground_remover_bytes = ground_remover_.memoryBytes();
  stats.clustering_workspace_bytes =
      labels_.capacity() * sizeof(int32_t) +
      bfs_queue_.capacity() * sizeof(Pixel) +
      cluster_buf_.capacity() * sizeof(int32_t) +
      vert_ratio_.capacity() * sizeof(float) +
      diag_ratio_.capacity() * sizeof(float);
  return stats;
}

}  // namespace depth_clustering
