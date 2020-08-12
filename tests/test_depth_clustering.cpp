#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <string>
#include <unordered_set>
#include <vector>

#include "depth_clustering/depth_clusterer.hpp"

namespace {

using depth_clustering::Config;
using depth_clustering::DepthClusterer;
using depth_clustering::LidarConfig;
using depth_clustering::Neighborhood;
using depth_clustering::Point3f;
using depth_clustering::RangeImage;
using depth_clustering::SegmentResult;
using depth_clustering::fast_atan2;
using depth_clustering::kDegToRad;
using depth_clustering::kPi;

int g_failures = 0;

#define CHECK(cond, msg)                                                                  \
  do {                                                                                    \
    if (!(cond)) {                                                                        \
      std::cerr << "[FAIL] " << __func__ << ":" << __LINE__ << " - " << (msg) << "\n";    \
      ++g_failures;                                                                       \
    }                                                                                     \
  } while (false)

struct BoxObstacle {
  float cx, cy, cz;
  float hx, hy, hz;  // half-extents
};

// Analytical ray-AABB intersection returning distance t > 0, or -1 if miss.
float intersectRayBox(float dx, float dy, float dz, const BoxObstacle& b) {
  float tmin = 0.0f;
  float tmax = 1e6f;
  const float dirs[3] = {dx, dy, dz};
  const float mins[3] = {b.cx - b.hx, b.cy - b.hy, b.cz - b.hz};
  const float maxs[3] = {b.cx + b.hx, b.cy + b.hy, b.cz + b.hz};

  for (int i = 0; i < 3; ++i) {
    if (std::fabs(dirs[i]) < 1e-7f) {
      if (0.0f < mins[i] || 0.0f > maxs[i]) {
        return -1.0f;
      }
    } else {
      const float inv = 1.0f / dirs[i];
      float t1 = mins[i] * inv;
      float t2 = maxs[i] * inv;
      if (t1 > t2) {
        std::swap(t1, t2);
      }
      tmin = std::max(tmin, t1);
      tmax = std::min(tmax, t2);
      if (tmin > tmax) {
        return -1.0f;
      }
    }
  }
  return (tmin > 0.0f) ? tmin : -1.0f;
}

// Raycast a synthetic LiDAR scan over a tilted ground plane + AABB obstacles.
struct SyntheticScan {
  std::vector<Point3f> points;
  std::vector<int> gt_label;  // 0 = ground, 1..K = obstacle index
};

SyntheticScan raycastScene(const LidarConfig& lidar,
                           const std::vector<BoxObstacle>& boxes,
                           float slope_x_rad = 0.0f) {
  SyntheticScan scan;
  const int rows = lidar.custom_elevations_deg.empty()
                       ? lidar.num_rows
                       : static_cast<int>(lidar.custom_elevations_deg.size());
  const int cols = lidar.num_cols;
  scan.points.reserve(static_cast<std::size_t>(rows) * static_cast<std::size_t>(cols));
  scan.gt_label.reserve(static_cast<std::size_t>(rows) * static_cast<std::size_t>(cols));

  const float tan_slope = std::tan(slope_x_rad);
  const float ground_z0 = -lidar.sensor_height_m;

  for (int r = 0; r < rows; ++r) {
    const float elev_deg = lidar.custom_elevations_deg.empty()
                               ? (lidar.min_elevation_deg +
                                  (lidar.max_elevation_deg - lidar.min_elevation_deg) *
                                      static_cast<float>(r) / static_cast<float>(rows - 1))
                               : lidar.custom_elevations_deg[static_cast<std::size_t>(r)];
    const float elev = elev_deg * kDegToRad;
    const float cos_e = std::cos(elev);
    const float sin_e = std::sin(elev);

    for (int c = 0; c < cols; ++c) {
      const float az = -kPi + (static_cast<float>(c) + 0.5f) * (2.0f * kPi / static_cast<float>(cols));
      const float dx = cos_e * std::cos(az);
      const float dy = cos_e * std::sin(az);
      const float dz = sin_e;

      float best_t = lidar.max_range_m + 1.0f;
      int best_lbl = -1;

      // Ground plane: z = ground_z0 + x * tan_slope  ==>  t * (dz - dx * tan_slope) = ground_z0
      const float denom = dz - dx * tan_slope;
      if (denom < -1e-5f) {
        const float t_ground = ground_z0 / denom;
        if (t_ground >= lidar.min_range_m && t_ground <= lidar.max_range_m) {
          best_t = t_ground;
          best_lbl = 0;
        }
      }

      for (std::size_t k = 0; k < boxes.size(); ++k) {
        const float t_box = intersectRayBox(dx, dy, dz, boxes[k]);
        if (t_box >= lidar.min_range_m && t_box < best_t) {
          best_t = t_box;
          best_lbl = static_cast<int>(k) + 1;
        }
      }

      if (best_lbl >= 0 && best_t <= lidar.max_range_m) {
        scan.points.push_back(Point3f{dx * best_t, dy * best_t, dz * best_t, 0.0f});
        scan.gt_label.push_back(best_lbl);
      }
    }
  }
  return scan;
}

void test_fast_atan2_accuracy() {
  float max_err = 0.0f;
  for (int i = 0; i < 3600; ++i) {
    const float angle = -kPi + (2.0f * kPi * static_cast<float>(i)) / 3600.0f;
    const float x = std::cos(angle) * 13.7f;
    const float y = std::sin(angle) * 13.7f;
    const float ref = std::atan2(y, x);
    const float approx = fast_atan2(y, x);
    float diff = std::fabs(ref - approx);
    if (diff > kPi) {
      diff = 2.0f * kPi - diff;
    }
    max_err = std::max(max_err, diff);
  }
  CHECK(max_err < 3e-5f, "fast_atan2 max error exceeded 3e-5 rad");
  CHECK(fast_atan2(0.0f, 0.0f) == 0.0f, "fast_atan2(0,0) should be 0");
}

void test_spherical_projection_and_non_uniform_rings() {
  LidarConfig cfg;
  cfg.custom_elevations_deg = {-15.0f, -10.0f, -5.0f, -1.0f, 2.0f, 7.0f, 15.0f};
  cfg.num_cols = 360;
  cfg.min_range_m = 0.5f;
  cfg.max_range_m = 80.0f;

  RangeImage img(cfg);
  CHECK(img.rows() == 7, "Custom ring count mismatch");
  CHECK(img.cols() == 360, "Column count mismatch");

  // Two points in the exact same (row, col): nearer one (r=10) must win over farther (r=25).
  const float elev = -5.0f * kDegToRad;  // ring index 2
  const float az = 0.0f;                 // col = 180
  std::vector<Point3f> pts = {
      Point3f{25.0f * std::cos(elev) * std::cos(az),
              25.0f * std::cos(elev) * std::sin(az),
              25.0f * std::sin(elev), 0.0f},
      Point3f{10.0f * std::cos(elev) * std::cos(az),
              10.0f * std::cos(elev) * std::sin(az),
              10.0f * std::sin(elev), 0.0f},
      Point3f{0.1f, 0.0f, 0.0f, 0.0f},    // below min_range
      Point3f{200.0f, 0.0f, 0.0f, 0.0f},  // above max_range
  };
  img.project(pts.data(), pts.size());

  CHECK(img.validCount() == 1, "Only one unique valid cell should be occupied");
  CHECK(std::fabs(img.rangeAt(2, 180) - 10.0f) < 1e-3f, "Nearest point must win cell collision");
  CHECK(img.pointIndexAt(2, 180) == 1, "Winning point index mismatch");
}

void test_empty_and_nan_inf_safety() {
  Config cfg;
  cfg.lidar = LidarConfig::vlp16();
  DepthClusterer clusterer(cfg);
  SegmentResult res;

  // Empty cloud
  clusterer.segment(nullptr, 0, res);
  CHECK(res.valid_projected_points == 0, "Empty cloud must have 0 projected points");
  CHECK(res.clusters.empty() && res.ground_indices.empty(), "Empty cloud must yield empty output");

  // NaN / Inf / Zero points
  const float qnan = std::numeric_limits<float>::quiet_NaN();
  const float inf = std::numeric_limits<float>::infinity();
  std::vector<Point3f> bad = {
      Point3f{qnan, 1.0f, 0.0f, 0.0f},
      Point3f{1.0f, qnan, 0.0f, 0.0f},
      Point3f{1.0f, 1.0f, qnan, 0.0f},
      Point3f{inf, 0.0f, 0.0f, 0.0f},
      Point3f{-inf, 2.0f, 0.0f, 0.0f},
      Point3f{0.0f, 0.0f, 0.0f, 0.0f},
  };
  clusterer.segment(bad, res);
  CHECK(res.valid_projected_points == 0, "NaN/Inf/zero cloud must project 0 valid points");
  CHECK(res.clusters.empty() && res.ground_indices.empty(), "NaN/Inf cloud must yield no results");
}

void test_flat_and_sloped_ground_removal() {
  Config cfg;
  cfg.lidar = LidarConfig::hdl64e();
  cfg.ground.max_slope_deg = 10.0f;
  DepthClusterer clusterer(cfg);

  // Test both flat ground (0 deg) and sloped road (5 deg uphill).
  for (float slope_deg : {0.0f, 5.0f}) {
    auto scan = raycastScene(cfg.lidar, {}, slope_deg * kDegToRad);
    SegmentResult res;
    clusterer.segment(scan.points, res);

    const double recall =
        static_cast<double>(res.ground_indices.size()) / static_cast<double>(scan.points.size());
    CHECK(recall > 0.97, "Ground recall dropped below 97% on slope=" + std::to_string(slope_deg));
    CHECK(res.clusters.empty(), "Pure ground scan should produce 0 obstacle clusters");
  }
}

void test_multi_obstacle_separation_and_recall() {
  Config cfg;
  cfg.lidar = LidarConfig::hdl64e();
  cfg.clustering.min_cluster_size = 20;
  cfg.clustering.angle_threshold_deg = 10.0f;
  cfg.clustering.neighborhood = Neighborhood::Eight;
  DepthClusterer clusterer(cfg);

  // 6 well-separated urban obstacles sitting on ground z = -1.73 m
  // (plus a close-depth pair at x=12m and x=16m to verify zero under-segmentation)
  const std::vector<BoxObstacle> boxes = {
      {12.0f, 0.0f, -0.73f, 2.2f, 0.95f, 1.00f},    // SUV ahead (height 2.0m)
      {12.0f, 4.5f, -0.73f, 2.2f, 0.95f, 1.00f},    // Adjacent-lane SUV
      {22.0f, -3.5f, -0.48f, 3.0f, 1.15f, 1.25f},   // Delivery van (height 2.5m)
      {-10.0f, 5.5f, -0.73f, 2.1f, 0.90f, 1.00f},   // Rear-left SUV
      {8.0f, -5.0f, -0.88f, 0.35f, 0.35f, 0.85f},   // Pedestrian 1
      {14.5f, 9.5f, -0.88f, 0.35f, 0.35f, 0.85f},   // Pedestrian 2 (clear line of sight)
  };

  auto scan = raycastScene(cfg.lidar, boxes);
  SegmentResult res;
  clusterer.segment(scan.points, res);

  if (res.clusters.size() != boxes.size()) {
    for (const auto& c : res.clusters) {
      std::cerr << "  cluster id=" << c.id << " n=" << c.point_indices.size()
                << " center=(" << c.centroid.x << "," << c.centroid.y << "," << c.centroid.z
                << ") bbox_z=[" << c.bbox.min_z << "," << c.bbox.max_z << "]\n";
    }
  }
  CHECK(res.clusters.size() == boxes.size(),
        "Expected " + std::to_string(boxes.size()) + " clusters, got " +
            std::to_string(res.clusters.size()));

  // Verify ground and obstacle indices are strictly disjoint.
  std::unordered_set<int32_t> ground_set(res.ground_indices.begin(), res.ground_indices.end());
  int ground_false_positives = 0;
  for (int32_t gidx : res.ground_indices) {
    if (scan.gt_label[static_cast<std::size_t>(gidx)] != 0) {
      ++ground_false_positives;
    }
  }
  const double ground_fp_rate =
      static_cast<double>(ground_false_positives) /
      std::max<double>(1.0, static_cast<double>(res.ground_indices.size()));
  CHECK(ground_fp_rate < 0.02, "Too many obstacle points misclassified as ground");

  for (const auto& c : res.clusters) {
    for (int32_t pid : c.point_indices) {
      CHECK(ground_set.find(pid) == ground_set.end(), "Cluster and ground indices must be disjoint");
    }
  }

  // Verify every true obstacle is matched by a cluster with close centroid.
  for (const auto& box : boxes) {
    bool matched = false;
    for (const auto& c : res.clusters) {
      const float dx = c.centroid.x - box.cx;
      const float dy = c.centroid.y - box.cy;
      if (std::hypot(dx, dy) < box.hx + box.hy + 0.8f) {
        matched = true;
        break;
      }
    }
    CHECK(matched, "Missed obstacle cluster in multi-obstacle scene");
  }
}

void test_azimuth_seam_wraparound() {
  Config cfg;
  cfg.lidar = LidarConfig::hdl32e();
  cfg.clustering.min_cluster_size = 15;
  DepthClusterer clusterer(cfg);

  // Place a wide vehicle directly across the -X axis (azimuth +/- pi seam).
  const std::vector<BoxObstacle> boxes = {
      {-12.0f, 0.0f, -0.95f, 1.0f, 2.2f, 0.78f},
  };
  auto scan = raycastScene(cfg.lidar, boxes);
  SegmentResult res;
  clusterer.segment(scan.points, res);

  CHECK(res.clusters.size() == 1,
        "Object straddling +/-pi seam must be 1 cluster, got " +
            std::to_string(res.clusters.size()));
  if (!res.clusters.empty()) {
    const auto& bbox = res.clusters[0].bbox;
    CHECK(bbox.min_y < -1.5f && bbox.max_y > 1.5f,
          "Seam cluster bounding box must span both sides of y=0");
  }
}

void test_multi_beam_presets() {
  const std::vector<LidarConfig> presets = {
      LidarConfig::vlp16(),
      LidarConfig::hdl32e(),
      LidarConfig::hdl64e(),
  };

  const std::vector<BoxObstacle> boxes = {
      {10.0f, 3.2f, -0.78f, 2.0f, 0.9f, 0.95f},
      {14.0f, -4.0f, -0.78f, 2.2f, 1.0f, 0.95f},
  };

  for (const auto& preset : presets) {
    Config cfg;
    cfg.lidar = preset;
    cfg.clustering.min_cluster_size = 15;
    DepthClusterer clusterer(cfg);
    auto scan = raycastScene(cfg.lidar, boxes);
    SegmentResult res;
    clusterer.segment(scan.points, res);
    if (res.clusters.size() != 2) {
      for (const auto& c : res.clusters) {
        std::cerr << "  preset rows=" << preset.num_rows << " cluster id=" << c.id
                  << " n=" << c.point_indices.size()
                  << " center=(" << c.centroid.x << "," << c.centroid.y << "," << c.centroid.z
                  << ")\n";
      }
    }
    CHECK(res.clusters.size() == 2,
          "Preset with rows=" + std::to_string(preset.num_rows) + " failed 2-obstacle recovery");
  }
}

void test_close_depth_anti_undersegmentation() {
  Config cfg;
  cfg.lidar = LidarConfig::hdl64e();
  cfg.clustering.angle_threshold_deg = 10.0f;
  cfg.clustering.distance_fallback_m = 0.40f;
  cfg.clustering.min_cluster_size = 15;
  DepthClusterer clusterer(cfg);

  // Foreground pedestrian at x=10m directly in front of a wider vehicle at x=13m
  // (overlapping azimuth columns, ~1.2m depth separation between pedestrian and bumper).
  const std::vector<BoxObstacle> boxes = {
      {10.0f, 0.0f, -0.88f, 0.35f, 0.35f, 0.85f},
      {13.5f, 0.8f, -0.73f, 1.8f, 1.4f, 1.00f},
  };
  auto scan = raycastScene(cfg.lidar, boxes);
  SegmentResult res;
  clusterer.segment(scan.points, res);

  CHECK(res.clusters.size() == 2,
        "Foreground/background objects separated by >1m must not under-segment (got " +
            std::to_string(res.clusters.size()) + ")");
}

void test_config_validation() {
  Config bad;
  bad.lidar.num_rows = 1;
  bool threw = false;
  try {
    DepthClusterer c(bad);
    (void)c;
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  CHECK(threw, "Invalid num_rows=1 must throw std::invalid_argument");

  Config bad2;
  bad2.clustering.angle_threshold_deg = 0.0f;
  threw = false;
  try {
    DepthClusterer c(bad2);
    (void)c;
  } catch (const std::invalid_argument&) {
    threw = true;
  }
  CHECK(threw, "Invalid angle_threshold_deg=0 must throw std::invalid_argument");
}

}  // namespace

int main() {
  test_fast_atan2_accuracy();
  test_spherical_projection_and_non_uniform_rings();
  test_empty_and_nan_inf_safety();
  test_flat_and_sloped_ground_removal();
  test_multi_obstacle_separation_and_recall();
  test_azimuth_seam_wraparound();
  test_close_depth_anti_undersegmentation();
  test_multi_beam_presets();
  test_config_validation();

  if (g_failures == 0) {
    std::cout << "[PASS] All depth_clustering unit tests passed.\n";
    return 0;
  }
  std::cerr << "[FAIL] " << g_failures << " assertion(s) failed.\n";
  return 1;
}
