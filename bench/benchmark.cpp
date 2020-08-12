#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <queue>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#if defined(__APPLE__) || defined(__linux__)
#include <sys/resource.h>
#endif

#include "depth_clustering/depth_clusterer.hpp"

namespace {

using depth_clustering::Config;
using depth_clustering::DepthClusterer;
using depth_clustering::LidarConfig;
using depth_clustering::Neighborhood;
using depth_clustering::Point3f;
using depth_clustering::SegmentResult;
using depth_clustering::kDegToRad;
using depth_clustering::kPi;

namespace fs = std::filesystem;

bool endsWith(const std::string& s, const std::string& suffix) {
  return s.size() >= suffix.size() &&
         s.compare(s.size() - suffix.size(), suffix.size(), suffix) == 0;
}

// Load real LiDAR scan from:
//  - Binary PCD v0.7 (FIELDS x y z intensity, float32x4, e.g. KITTI Velodyne HDL-64E)
//  - nuScenes .pcd.bin (float32x5: x, y, z, intensity, ring, e.g. Velodyne HDL-32E)
//  - KITTI .bin (float32x4: x, y, z, intensity)
std::vector<Point3f> loadRealScan(const fs::path& path, bool rotate_nuscenes) {
  std::vector<Point3f> pts;
  const std::string fname = path.filename().string();

  if (endsWith(fname, ".pcd.bin")) {
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in) return pts;
    const std::size_t bytes = static_cast<std::size_t>(in.tellg());
    in.seekg(0, std::ios::beg);
    const std::size_t n = bytes / (5 * sizeof(float));
    std::vector<float> buf(n * 5);
    in.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(n * 5 * sizeof(float)));
    pts.reserve(n);
    for (std::size_t i = 0; i < n; ++i) {
      float x = buf[i * 5 + 0];
      float y = buf[i * 5 + 1];
      const float z = buf[i * 5 + 2];
      const float intensity = buf[i * 5 + 3];
      if (rotate_nuscenes) {
        const float rx = y;
        const float ry = -x;
        x = rx;
        y = ry;
      }
      pts.push_back(Point3f{x, y, z, intensity});
    }
    return pts;
  }

  if (endsWith(fname, ".bin")) {
    std::ifstream in(path, std::ios::binary | std::ios::ate);
    if (!in) return pts;
    const std::size_t bytes = static_cast<std::size_t>(in.tellg());
    in.seekg(0, std::ios::beg);
    const std::size_t n = bytes / sizeof(Point3f);
    pts.resize(n);
    in.read(reinterpret_cast<char*>(pts.data()), static_cast<std::streamsize>(n * sizeof(Point3f)));
    return pts;
  }

  if (endsWith(fname, ".pcd")) {
    std::ifstream in(path, std::ios::binary);
    if (!in) return pts;
    std::string line;
    std::size_t n_pts = 0;
    bool is_binary = false;
    while (std::getline(in, line)) {
      if (line.rfind("POINTS ", 0) == 0) {
        n_pts = static_cast<std::size_t>(std::stoull(line.substr(7)));
      } else if (line.rfind("DATA ", 0) == 0) {
        is_binary = (line.find("binary") != std::string::npos);
        break;
      }
    }
    if (is_binary && n_pts > 0) {
      pts.resize(n_pts);
      in.read(reinterpret_cast<char*>(pts.data()),
              static_cast<std::streamsize>(n_pts * sizeof(Point3f)));
    }
    return pts;
  }

  return pts;
}

// Lightweight fallback scan generator for standalone CI runs without external datasets.
std::vector<Point3f> generateSyntheticBenchmarkScan(const LidarConfig& lidar) {
  const int rows = lidar.num_rows;
  const int cols = lidar.num_cols;
  const float gz = -lidar.sensor_height_m;
  std::vector<Point3f> cloud;
  cloud.reserve(static_cast<std::size_t>(rows) * static_cast<std::size_t>(cols));

  for (int r = 0; r < rows; ++r) {
    const float elev = (lidar.min_elevation_deg +
                        (lidar.max_elevation_deg - lidar.min_elevation_deg) *
                            static_cast<float>(r) / static_cast<float>(rows - 1)) *
                       kDegToRad;
    const float cos_e = std::cos(elev);
    const float sin_e = std::sin(elev);
    for (int c = 0; c < cols; ++c) {
      const float az = -kPi + (static_cast<float>(c) + 0.5f) * (2.0f * kPi / static_cast<float>(cols));
      const float dx = cos_e * std::cos(az);
      const float dy = cos_e * std::sin(az);
      const float dz = sin_e;

      float t = (dz < -1e-4f) ? (gz / dz) : 35.0f;
      if (t < lidar.min_range_m || t > lidar.max_range_m) {
        t = 35.0f;
      }
      // Periodic roadside structures to keep occupancy realistic
      if (std::fabs(dy) > 0.2f) {
        const float tw = 16.0f / std::fabs(dy);
        if (tw >= lidar.min_range_m && tw < t) {
          t = tw;
        }
      }
      if (t <= lidar.max_range_m) {
        cloud.push_back(Point3f{dx * t, dy * t, dz * t, 0.5f});
      }
    }
  }
  return cloud;
}

// Naive baseline reflecting the legacy pre-refactor implementation pattern:
// - std::atan2 + std::sqrt per point (no LUT)
// - Per-frame heap-allocated nested vector<vector<>> range & label images
// - O(N log N) z-sort ground seeding
// - Per-cluster std::queue<pair<int,int>> BFS with std::atan2 inside inner loop
double runNaiveBaselineMs(const std::vector<Point3f>& points, const Config& cfg) {
  using Clock = std::chrono::steady_clock;
  using Ms = std::chrono::duration<double, std::milli>;
  const auto t0 = Clock::now();

  const int rows = cfg.lidar.num_rows;
  const int cols = cfg.lidar.num_cols;
  const float min_e = cfg.lidar.min_elevation_deg;
  const float v_res = (cfg.lidar.max_elevation_deg - cfg.lidar.min_elevation_deg) /
                      static_cast<float>(rows - 1);
  const float h_res = 360.0f / static_cast<float>(cols);

  std::vector<std::vector<float>> depth_img(rows, std::vector<float>(cols, -1.0f));
  std::vector<std::vector<int>> label_img(rows, std::vector<int>(cols, -1));

  std::vector<Point3f> sorted = points;
  std::sort(sorted.begin(), sorted.end(),
            [](const Point3f& a, const Point3f& b) { return a.z < b.z; });
  float seed_z = -cfg.lidar.sensor_height_m;
  const std::size_t n_seed = std::min<std::size_t>(200, sorted.size());
  if (n_seed > 0) {
    float s = 0.0f;
    for (std::size_t i = 0; i < n_seed; ++i) s += sorted[i].z;
    seed_z = s / static_cast<float>(n_seed);
  }

  for (const auto& pt : points) {
    const float xy = std::sqrt(pt.x * pt.x + pt.y * pt.y);
    const float r = std::sqrt(xy * xy + pt.z * pt.z);
    if (r < cfg.lidar.min_range_m || r > cfg.lidar.max_range_m) continue;
    const float v_ang = std::atan2(pt.z, xy) * 180.0f / kPi;
    const float h_ang = std::atan2(pt.y, pt.x) * 180.0f / kPi;
    const int row = static_cast<int>(std::lround((v_ang - min_e) / v_res));
    int col = static_cast<int>((h_ang + 180.0f) / h_res);
    if (row < 0 || row >= rows) continue;
    if (col < 0) col += cols;
    if (col >= cols) col -= cols;
    depth_img[row][col] = r;
    if (pt.z < seed_z + 0.25f) label_img[row][col] = 0;
  }

  const float theta_rad = cfg.clustering.angle_threshold_deg * kDegToRad;
  const float v_alpha = v_res * kDegToRad;
  const float h_alpha = h_res * kDegToRad;
  const int dr[8] = {1, 1, 1, -1, -1, -1, 0, 0};
  const int dc[8] = {0, 1, -1, 0, -1, 1, 1, -1};

  int cur_label = 1;
  volatile std::size_t clusters_found = 0;
  for (int r = 0; r < rows; ++r) {
    for (int c = 0; c < cols; ++c) {
      if (label_img[r][c] != -1 || depth_img[r][c] <= 0.0f) continue;
      std::queue<std::pair<int, int>> q;
      q.push({r, c});
      label_img[r][c] = cur_label;
      int cnt = 0;
      while (!q.empty()) {
        auto [cr, cc] = q.front();
        q.pop();
        ++cnt;
        const float d_cur = depth_img[cr][cc];
        for (int k = 0; k < 8; ++k) {
          const int nr = cr + dr[k];
          int nc = cc + dc[k];
          if (nr < 0 || nr >= rows) continue;
          if (nc < 0) nc += cols;
          if (nc >= cols) nc -= cols;
          if (label_img[nr][nc] != -1 || depth_img[nr][nc] <= 0.0f) continue;
          const float d_n = depth_img[nr][nc];
          const float d1 = std::max(d_cur, d_n);
          const float d2 = std::min(d_cur, d_n);
          const float alpha = (dr[k] == 0) ? h_alpha : (dc[k] == 0 ? v_alpha : std::hypot(v_alpha, h_alpha));
          const float beta = std::atan2(d2 * std::sin(alpha), d1 - d2 * std::cos(alpha));
          if (beta > theta_rad) {
            label_img[nr][nc] = cur_label;
            q.push({nr, nc});
          }
        }
      }
      if (cnt >= cfg.clustering.min_cluster_size) clusters_found = clusters_found + 1;
      ++cur_label;
    }
  }
  const auto t1 = Clock::now();
  return Ms(t1 - t0).count();
}

Config buildRealConfig(const std::string& preset) {
  Config cfg;
  if (preset == "hdl64e") {
    cfg.lidar = LidarConfig::hdl64e(1800);
    cfg.lidar.min_range_m = 2.4f;
    cfg.lidar.max_range_m = 80.0f;
    cfg.lidar.sensor_height_m = 1.73f;
    cfg.ground.max_slope_deg = 10.0f;
    cfg.ground.slope_diff_deg = 6.0f;
    cfg.ground.seed_height_tolerance_m = 0.45f;
    cfg.clustering.angle_threshold_deg = 10.0f;
    cfg.clustering.distance_fallback_m = 0.45f;
    cfg.clustering.min_cluster_size = 30;
    cfg.clustering.horizontal_skip = 2;
  } else if (preset == "hdl32e") {
    cfg.lidar = LidarConfig::hdl32e(1080);
    cfg.lidar.min_range_m = 2.6f;
    cfg.lidar.max_range_m = 80.0f;
    cfg.lidar.sensor_height_m = 1.84f;
    cfg.ground.max_slope_deg = 10.0f;
    cfg.ground.slope_diff_deg = 6.0f;
    cfg.ground.seed_height_tolerance_m = 0.50f;
    cfg.clustering.angle_threshold_deg = 10.0f;
    cfg.clustering.distance_fallback_m = 0.55f;
    cfg.clustering.min_cluster_size = 18;
    cfg.clustering.horizontal_skip = 2;
  } else {
    cfg.lidar = LidarConfig::vlp16(1800);
    cfg.lidar.min_range_m = 1.8f;
    cfg.lidar.max_range_m = 80.0f;
    cfg.clustering.min_cluster_size = 15;
    cfg.clustering.horizontal_skip = 2;
  }
  cfg.clustering.neighborhood = Neighborhood::Eight;
  return cfg;
}

double medianVal(std::vector<double> v) {
  if (v.empty()) return 0.0;
  std::sort(v.begin(), v.end());
  return v[v.size() / 2];
}

void printPeakRss() {
#if defined(__APPLE__)
  struct rusage usage {};
  if (getrusage(RUSAGE_SELF, &usage) == 0) {
    const double rss_mb = static_cast<double>(usage.ru_maxrss) / (1024.0 * 1024.0);
    std::cout << "Process Peak RSS: " << std::fixed << std::setprecision(2) << rss_mb << " MB\n";
  }
#elif defined(__linux__)
  struct rusage usage {};
  if (getrusage(RUSAGE_SELF, &usage) == 0) {
    const double rss_mb = static_cast<double>(usage.ru_maxrss) / 1024.0;
    std::cout << "Process Peak RSS: " << std::fixed << std::setprecision(2) << rss_mb << " MB\n";
  }
#endif
}

int evalRealDirectory(const std::string& preset,
                      const fs::path& in_dir,
                      const fs::path& export_dir,
                      bool rotate_nuscenes) {
  std::vector<fs::path> files;
  for (const auto& entry : fs::directory_iterator(in_dir)) {
    if (!entry.is_regular_file()) continue;
    const std::string name = entry.path().filename().string();
    if (endsWith(name, ".pcd") || endsWith(name, ".bin") || endsWith(name, ".pcd.bin")) {
      files.push_back(entry.path());
    }
  }
  std::sort(files.begin(), files.end());
  if (files.empty()) {
    std::cerr << "No scan files found in " << in_dir << "\n";
    return 1;
  }

  std::vector<std::vector<Point3f>> scans;
  scans.reserve(files.size());
  for (const auto& f : files) {
    auto pts = loadRealScan(f, rotate_nuscenes);
    if (!pts.empty()) scans.push_back(std::move(pts));
  }
  if (scans.empty()) {
    std::cerr << "Failed to load scans from " << in_dir << "\n";
    return 1;
  }

  Config cfg = buildRealConfig(preset);
  DepthClusterer clusterer(cfg);
  SegmentResult res;

  // Warmup
  for (int w = 0; w < 10; ++w) {
    clusterer.segment(scans[0], res);
  }

  // Multi-pass timing across the real sequence for steady-state median
  std::vector<double> t_proj, t_gnd, t_cls, t_tot, t_naive;
  constexpr int kPasses = 5;
  for (int p = 0; p < kPasses; ++p) {
    for (const auto& cloud : scans) {
      clusterer.segment(cloud, res);
      t_proj.push_back(res.timing.projection_ms);
      t_gnd.push_back(res.timing.ground_removal_ms);
      t_cls.push_back(res.timing.clustering_ms);
      t_tot.push_back(res.timing.total_ms);
    }
  }
  for (std::size_t i = 0; i < std::min<std::size_t>(scans.size(), 10); ++i) {
    t_naive.push_back(runNaiveBaselineMs(scans[i], cfg));
  }

  double avg_pts = 0.0;
  for (const auto& s : scans) avg_pts += static_cast<double>(s.size());
  avg_pts /= static_cast<double>(scans.size());

  const double proj_ms = medianVal(t_proj);
  const double gnd_ms = medianVal(t_gnd);
  const double cls_ms = medianVal(t_cls);
  const double tot_ms = medianVal(t_tot);
  const double naive_ms = medianVal(t_naive);
  const double mem_kb =
      static_cast<double>(clusterer.memoryStats().total_workspace_bytes()) / 1024.0;

  // Export segmented frames if requested
  std::ofstream meta;
  if (!export_dir.empty()) {
    fs::create_directories(export_dir);
    meta.open(export_dir / "sequence_meta.json");
    meta << "{\n  \"preset\": \"" << preset << "\""
         << ",\n  \"rows\": " << cfg.lidar.num_rows
         << ",\n  \"cols\": " << cfg.lidar.num_cols
         << ",\n  \"num_frames\": " << scans.size()
         << ",\n  \"workspace_kb\": " << std::fixed << std::setprecision(1) << mem_kb
         << ",\n  \"median_proj_ms\": " << std::setprecision(3) << proj_ms
         << ",\n  \"median_ground_ms\": " << gnd_ms
         << ",\n  \"median_clustering_ms\": " << cls_ms
         << ",\n  \"median_total_ms\": " << tot_ms
         << ",\n  \"naive_ms\": " << naive_ms
         << ",\n  \"frames\": [\n";
  }

  std::size_t sum_ground = 0;
  std::size_t sum_clusters = 0;
  for (std::size_t f = 0; f < scans.size(); ++f) {
    const auto& cloud = scans[f];
    clusterer.segment(cloud, res);
    sum_ground += res.ground_indices.size();
    sum_clusters += res.clusters.size();

    if (!export_dir.empty()) {
      std::vector<int32_t> pt_labels(cloud.size(), -1);
      for (int32_t idx : res.ground_indices) {
        pt_labels[static_cast<std::size_t>(idx)] = 0;
      }
      for (const auto& c : res.clusters) {
        for (int32_t idx : c.point_indices) {
          pt_labels[static_cast<std::size_t>(idx)] = c.id;
        }
      }

      std::ostringstream fname;
      fname << "frame_" << std::setw(3) << std::setfill('0') << f << ".bin";
      std::ofstream bin(export_dir / fname.str(), std::ios::binary);
      for (std::size_t i = 0; i < cloud.size(); ++i) {
        float rec[4] = {cloud[i].x, cloud[i].y, cloud[i].z, static_cast<float>(pt_labels[i])};
        bin.write(reinterpret_cast<const char*>(rec), sizeof(rec));
      }

      if (f == 0) {
        std::ofstream rbin(export_dir / "range_image_000.bin", std::ios::binary);
        rbin.write(reinterpret_cast<const char*>(clusterer.rangeImage().rangeData()),
                   static_cast<std::streamsize>(clusterer.rangeImage().size() * sizeof(float)));

        const std::size_t n_cells = clusterer.rangeImage().size();
        const int32_t* cell_pt_idx = clusterer.rangeImage().pointIndexData();
        std::vector<int32_t> remapped(n_cells, -1);
        for (std::size_t cell = 0; cell < n_cells; ++cell) {
          const int32_t pid = cell_pt_idx[cell];
          if (pid >= 0) remapped[cell] = pt_labels[static_cast<std::size_t>(pid)];
        }
        std::ofstream lbin(export_dir / "label_image_000.bin", std::ios::binary);
        lbin.write(reinterpret_cast<const char*>(remapped.data()),
                   static_cast<std::streamsize>(remapped.size() * sizeof(int32_t)));
      }

      meta << "    {\"frame\": " << f
           << ", \"num_points\": " << cloud.size()
           << ", \"ground_points\": " << res.ground_indices.size()
           << ", \"num_clusters\": " << res.clusters.size()
           << ", \"projection_ms\": " << std::setprecision(3) << res.timing.projection_ms
           << ", \"ground_ms\": " << res.timing.ground_removal_ms
           << ", \"clustering_ms\": " << res.timing.clustering_ms
           << ", \"total_ms\": " << res.timing.total_ms
           << ", \"boxes\": [";
      for (std::size_t k = 0; k < res.clusters.size(); ++k) {
        const auto& c = res.clusters[k];
        if (k > 0) meta << ", ";
        meta << "[" << c.id << ","
             << c.bbox.min_x << "," << c.bbox.min_y << "," << c.bbox.min_z << ","
             << c.bbox.max_x << "," << c.bbox.max_y << "," << c.bbox.max_z << ","
             << c.point_indices.size() << "]";
      }
      meta << "]}" << (f + 1 < scans.size() ? "," : "") << "\n";
    }
  }
  if (!export_dir.empty()) {
    meta << "  ]\n}\n";
  }

  std::cout << "===================================================================================\n";
  std::cout << " Real LiDAR Evaluation [" << preset << "] (" << scans.size() << " real frames)\n";
  std::cout << "===================================================================================\n";
  std::cout << std::fixed << std::setprecision(3)
            << "  Avg Points / Frame : " << static_cast<int>(avg_pts) << "\n"
            << "  Range Image        : " << cfg.lidar.num_rows << " x " << cfg.lidar.num_cols << "\n"
            << "  Projection (med)   : " << proj_ms << " ms\n"
            << "  Ground (med)       : " << gnd_ms << " ms  (avg " << (sum_ground / scans.size()) << " pts)\n"
            << "  Clustering (med)   : " << cls_ms << " ms  (avg " << (sum_clusters / scans.size()) << " clusters)\n"
            << "  Total (med)        : " << tot_ms << " ms  (" << std::setprecision(1) << (1000.0 / tot_ms) << " FPS)\n"
            << "  Workspace Memory   : " << std::setprecision(2) << (mem_kb / 1024.0) << " MB (" << static_cast<int>(mem_kb) << " KB)\n"
            << "  Naive Baseline     : " << std::setprecision(2) << naive_ms << " ms  ->  Speedup: "
            << std::setprecision(1) << (naive_ms / tot_ms) << "x\n";
  printPeakRss();
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc >= 4 && std::string(argv[1]) == "--eval-real") {
    const std::string preset = argv[2];
    const fs::path in_dir = argv[3];
    fs::path export_dir;
    bool rotate_nuscenes = false;
    for (int i = 4; i < argc; ++i) {
      if (std::string(argv[i]) == "--export" && i + 1 < argc) {
        export_dir = argv[++i];
      } else if (std::string(argv[i]) == "--rotate-nuscenes") {
        rotate_nuscenes = true;
      }
    }
    return evalRealDirectory(preset, in_dir, export_dir, rotate_nuscenes);
  }

  struct Case {
    std::string name;
    LidarConfig lidar;
  };
  const std::vector<Case> cases = {
      {"VLP-16  (16x1800)", LidarConfig::vlp16(1800)},
      {"HDL-32E (32x1080)", LidarConfig::hdl32e(1080)},
      {"HDL-64E (64x1800)", LidarConfig::hdl64e(1800)},
  };

  constexpr int kWarmup = 10;
  constexpr int kIters = 100;

  std::cout << "=======================================================================================\n";
  std::cout << " depth_clustering_core Standalone Benchmark (Pure C++17, " << kIters << " iters median)\n";
  std::cout << "=======================================================================================\n";
  std::cout << std::left << std::setw(20) << "LiDAR Preset"
            << std::right << std::setw(9) << "Points"
            << std::setw(10) << "Proj(ms)"
            << std::setw(11) << "Ground(ms)"
            << std::setw(11) << "Clust(ms)"
            << std::setw(10) << "Total(ms)"
            << std::setw(9) << "FPS"
            << std::setw(11) << "WorkMem"
            << "\n";
  std::cout << "---------------------------------------------------------------------------------------\n";

  for (const auto& tc : cases) {
    Config cfg;
    cfg.lidar = tc.lidar;
    cfg.clustering.neighborhood = Neighborhood::Eight;

    DepthClusterer clusterer(cfg);
    auto cloud = generateSyntheticBenchmarkScan(cfg.lidar);
    SegmentResult res;

    for (int w = 0; w < kWarmup; ++w) clusterer.segment(cloud, res);

    std::vector<double> t_proj, t_gnd, t_cls, t_tot;
    t_proj.reserve(kIters);
    t_gnd.reserve(kIters);
    t_cls.reserve(kIters);
    t_tot.reserve(kIters);
    for (int it = 0; it < kIters; ++it) {
      clusterer.segment(cloud, res);
      t_proj.push_back(res.timing.projection_ms);
      t_gnd.push_back(res.timing.ground_removal_ms);
      t_cls.push_back(res.timing.clustering_ms);
      t_tot.push_back(res.timing.total_ms);
    }

    const double tot_ms = medianVal(t_tot);
    const double mem_kb =
        static_cast<double>(clusterer.memoryStats().total_workspace_bytes()) / 1024.0;
    std::ostringstream mem_str;
    if (mem_kb >= 1024.0) {
      mem_str << std::fixed << std::setprecision(2) << (mem_kb / 1024.0) << " MB";
    } else {
      mem_str << std::fixed << std::setprecision(0) << mem_kb << " KB";
    }

    std::cout << std::left << std::setw(20) << tc.name
              << std::right << std::setw(9) << cloud.size()
              << std::fixed << std::setprecision(3)
              << std::setw(10) << medianVal(t_proj)
              << std::setw(11) << medianVal(t_gnd)
              << std::setw(11) << medianVal(t_cls)
              << std::setw(10) << tot_ms
              << std::setprecision(1) << std::setw(9) << (1000.0 / tot_ms)
              << std::setw(11) << mem_str.str()
              << "\n";
  }
  printPeakRss();
  return 0;
}
