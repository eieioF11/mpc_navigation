#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/header.hpp>

#include "mpc_navigation/core/terrain/terrain_map_25d.hpp"
#include "mpc_navigation/core/types/grid_map.hpp"

namespace mpc_terrain {

  using FootprintShape   = mpc_nav_core::FootprintShape;
  using FootprintConfig  = mpc_nav_core::FootprintConfig;
  using TerrainMapConfig = mpc_nav_core::TerrainMapConfig;
  using TerrainMap25D    = mpc_nav_core::TerrainMap25D;

  /**
   * @brief Extract finite 3D points from a ROS PointCloud2 message, optionally applying a TF transform to map frame
   * @param msg Input ROS PointCloud2 message
   * @param tf_to_map Optional pointer to a TransformStamped to transform points into the map frame (nullable)
   * @return Vector of finite 3D points in the target frame
   */
  inline std::vector<Eigen::Vector3f> extract_points_from_pointcloud2(const sensor_msgs::msg::PointCloud2& msg,
                                                                      const geometry_msgs::msg::TransformStamped* tf_to_map = nullptr) {
    std::vector<Eigen::Vector3f> pts;
    const size_t n_total = static_cast<size_t>(msg.width) * static_cast<size_t>(msg.height);
    if (n_total == 0) return pts;
    pts.reserve(n_total);

    const bool use_tf = (tf_to_map != nullptr);
    Eigen::Matrix3f R = Eigen::Matrix3f::Identity();
    Eigen::Vector3f t = Eigen::Vector3f::Zero();
    if (use_tf) {
      const auto& tr = tf_to_map->transform;
      Eigen::Quaternionf q(static_cast<float>(tr.rotation.w), static_cast<float>(tr.rotation.x), static_cast<float>(tr.rotation.y),
                           static_cast<float>(tr.rotation.z));
      R = q.normalized().toRotationMatrix();
      t = Eigen::Vector3f(static_cast<float>(tr.translation.x), static_cast<float>(tr.translation.y), static_cast<float>(tr.translation.z));
    }

    sensor_msgs::PointCloud2ConstIterator<float> iter_x(msg, "x");
    sensor_msgs::PointCloud2ConstIterator<float> iter_y(msg, "y");
    sensor_msgs::PointCloud2ConstIterator<float> iter_z(msg, "z");
    for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
      const float px = *iter_x;
      const float py = *iter_y;
      const float pz = *iter_z;
      if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) continue;
      Eigen::Vector3f p(px, py, pz);
      if (use_tf) {
        p = R * p + t;
      }
      pts.push_back(p);
    }
    return pts;
  }

  /**
   * @brief Convert a TerrainMap25D cost layer into a ROS OccupancyGrid message for RViz visualization
   * @param terrain_map Source 2.5D terrain map
   * @param header ROS message header (timestamp and frame ID)
   * @param z_display Display elevation Z coordinate for the OccupancyGrid origin in meters
   * @return OccupancyGrid message with quantized [0, 100] cost data
   */
  inline nav_msgs::msg::OccupancyGrid to_occupancy_grid(const mpc_nav_core::TerrainMap25D& terrain_map, const std_msgs::msg::Header& header,
                                                        double z_display = 0.0) {
    nav_msgs::msg::OccupancyGrid msg;
    msg.header                    = header;
    msg.info.resolution           = static_cast<float>(terrain_map.resolution());
    msg.info.width                = static_cast<uint32_t>(std::max(0, terrain_map.width()));
    msg.info.height               = static_cast<uint32_t>(std::max(0, terrain_map.height()));
    msg.info.origin.position.x    = terrain_map.origin_x();
    msg.info.origin.position.y    = terrain_map.origin_y();
    msg.info.origin.position.z    = z_display;
    msg.info.origin.orientation.w = 1.0;

    const auto& costs = terrain_map.cost_data();
    msg.data.resize(costs.size(), 0);
    for (size_t i = 0; i < costs.size(); ++i) {
      const int v = static_cast<int>(std::lround(std::clamp(costs[i], 0.0f, 1.0f) * 100.0f));
      msg.data[i] = static_cast<int8_t>(std::clamp(v, 0, 100));
    }
    return msg;
  }

  /**
   * @brief Convert a ROS OccupancyGrid message into a pure C++ GridMap
   * @param msg Input ROS OccupancyGrid message
   * @return Pure C++ GridMap containing copied metadata and cell data
   */
  inline mpc_nav_core::GridMap from_occupancy_grid(const nav_msgs::msg::OccupancyGrid& msg) {
    mpc_nav_core::MapInfo info;
    info.resolution  = static_cast<double>(msg.info.resolution);
    info.width       = msg.info.width;
    info.height      = msg.info.height;
    const auto& q    = msg.info.origin.orientation;
    const double yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    info.origin      = Eigen::Vector3d(msg.info.origin.position.x, msg.info.origin.position.y, yaw);
    return mpc_nav_core::GridMap(info, msg.data);
  }

} // namespace mpc_terrain
