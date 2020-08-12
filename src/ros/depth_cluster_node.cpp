#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>

#include <cstdint>
#include <string>
#include <vector>

#include "depth_clustering/depth_clusterer.hpp"

namespace {

using depth_clustering::Config;
using depth_clustering::DepthClusterer;
using depth_clustering::LidarConfig;
using depth_clustering::Neighborhood;
using depth_clustering::Point3f;
using depth_clustering::SegmentResult;

class DepthClusterRosNode {
 public:
  DepthClusterRosNode(ros::NodeHandle& nh, ros::NodeHandle& pnh) {
    Config cfg = loadConfig(pnh);
    clusterer_.configure(cfg);

    std::string input_topic = "velodyne_points";
    std::string cluster_topic = "cluster_result";
    std::string ground_topic = "ground_result";
    pnh.param("input_topic", input_topic, input_topic);
    pnh.param("cluster_topic", cluster_topic, cluster_topic);
    pnh.param("ground_topic", ground_topic, ground_topic);

    cluster_pub_ = nh.advertise<sensor_msgs::PointCloud2>(cluster_topic, 1);
    ground_pub_ = nh.advertise<sensor_msgs::PointCloud2>(ground_topic, 1);
    cloud_sub_ = nh.subscribe(input_topic, 1, &DepthClusterRosNode::cloudCallback, this);

    const auto mem = clusterer_.memoryStats();
    ROS_INFO("depth_cluster_node ready: %dx%d range image, workspace %.1f KB",
             clusterer_.rangeImage().rows(),
             clusterer_.rangeImage().cols(),
             static_cast<double>(mem.total_workspace_bytes()) / 1024.0);
  }

 private:
  static Config loadConfig(const ros::NodeHandle& pnh) {
    Config cfg;
    std::string preset = "vlp16";
    pnh.param("lidar_preset", preset, preset);

    if (preset == "vlp16") {
      cfg.lidar = LidarConfig::vlp16();
    } else if (preset == "hdl32e") {
      cfg.lidar = LidarConfig::hdl32e();
    } else if (preset == "hdl64e") {
      cfg.lidar = LidarConfig::hdl64e();
    } else {
      int lines = 16;
      double horiz_res = 0.2;
      double min_elev = -15.0;
      double max_elev = 15.0;
      pnh.param("lidar_lines", lines, lines);
      pnh.param("horizontal_resolution_deg", horiz_res, horiz_res);
      pnh.param("min_elevation_deg", min_elev, min_elev);
      pnh.param("max_elevation_deg", max_elev, max_elev);
      cfg.lidar = LidarConfig::custom(lines,
                                      static_cast<float>(horiz_res),
                                      static_cast<float>(min_elev),
                                      static_cast<float>(max_elev));
    }

    double sensor_height = cfg.lidar.sensor_height_m;
    double ground_max_slope = cfg.ground.max_slope_deg;
    double cluster_angle_deg = cfg.clustering.angle_threshold_deg;
    int min_cluster_size = cfg.clustering.min_cluster_size;
    bool use_eight = true;

    pnh.param("sensor_height", sensor_height, sensor_height);
    pnh.param("ground_max_slope_deg", ground_max_slope, ground_max_slope);
    pnh.param("cluster_angle_threshold_deg", cluster_angle_deg, cluster_angle_deg);
    pnh.param("min_cluster_size", min_cluster_size, min_cluster_size);
    pnh.param("use_eight_neighborhood", use_eight, use_eight);

    cfg.lidar.sensor_height_m = static_cast<float>(sensor_height);
    cfg.ground.max_slope_deg = static_cast<float>(ground_max_slope);
    cfg.clustering.angle_threshold_deg = static_cast<float>(cluster_angle_deg);
    cfg.clustering.min_cluster_size = min_cluster_size;
    cfg.clustering.neighborhood = use_eight ? Neighborhood::Eight : Neighborhood::Four;
    return cfg;
  }

  static void publishIndexedCloud(const ros::Publisher& pub,
                                  const std_msgs::Header& header,
                                  const std::vector<Point3f>& points,
                                  const std::vector<int32_t>& indices,
                                  const std::vector<float>& intensities) {
    sensor_msgs::PointCloud2 msg;
    msg.header = header;
    msg.height = 1;
    msg.width = static_cast<uint32_t>(indices.size());
    msg.is_dense = true;

    sensor_msgs::PointCloud2Modifier modifier(msg);
    modifier.setPointCloud2Fields(4,
                                  "x", 1, sensor_msgs::PointField::FLOAT32,
                                  "y", 1, sensor_msgs::PointField::FLOAT32,
                                  "z", 1, sensor_msgs::PointField::FLOAT32,
                                  "intensity", 1, sensor_msgs::PointField::FLOAT32);
    modifier.resize(indices.size());

    sensor_msgs::PointCloud2Iterator<float> iter_x(msg, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(msg, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(msg, "z");
    sensor_msgs::PointCloud2Iterator<float> iter_i(msg, "intensity");

    for (std::size_t k = 0; k < indices.size(); ++k) {
      const Point3f& pt = points[static_cast<std::size_t>(indices[k])];
      *iter_x = pt.x;
      *iter_y = pt.y;
      *iter_z = pt.z;
      *iter_i = intensities[k];
      ++iter_x;
      ++iter_y;
      ++iter_z;
      ++iter_i;
    }
    pub.publish(msg);
  }

  void cloudCallback(const sensor_msgs::PointCloud2ConstPtr& msg) {
    const std::size_t num_pts =
        static_cast<std::size_t>(msg->width) * static_cast<std::size_t>(msg->height);
    cloud_buf_.clear();
    cloud_buf_.reserve(num_pts);

    sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
      cloud_buf_.push_back(Point3f{*iter_x, *iter_y, *iter_z, 0.0f});
    }

    clusterer_.segment(cloud_buf_, result_);

    if (ground_pub_.getNumSubscribers() > 0) {
      ground_intensities_.assign(result_.ground_indices.size(), 100.0f);
      publishIndexedCloud(ground_pub_, msg->header, cloud_buf_,
                          result_.ground_indices, ground_intensities_);
    }

    if (cluster_pub_.getNumSubscribers() > 0) {
      cluster_indices_.clear();
      cluster_intensities_.clear();
      for (const auto& cluster : result_.clusters) {
        const float color_id = static_cast<float>((cluster.id * 53) % 255);
        for (int32_t idx : cluster.point_indices) {
          cluster_indices_.push_back(idx);
          cluster_intensities_.push_back(color_id);
        }
      }
      publishIndexedCloud(cluster_pub_, msg->header, cloud_buf_,
                          cluster_indices_, cluster_intensities_);
    }

    ROS_DEBUG("Frame segmented in %.2f ms (proj=%.2f, ground=%.2f, cluster=%.2f, clusters=%zu)",
              result_.timing.total_ms,
              result_.timing.projection_ms,
              result_.timing.ground_removal_ms,
              result_.timing.clustering_ms,
              result_.clusters.size());
  }

  DepthClusterer clusterer_;
  SegmentResult result_;
  std::vector<Point3f> cloud_buf_;
  std::vector<int32_t> cluster_indices_;
  std::vector<float> cluster_intensities_;
  std::vector<float> ground_intensities_;

  ros::Subscriber cloud_sub_;
  ros::Publisher cluster_pub_;
  ros::Publisher ground_pub_;
};

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "depth_cluster");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  DepthClusterRosNode node(nh, pnh);
  ros::spin();
  return 0;
}
