#pragma once

#include <string>
#include <vector>

#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>

#include "mpc_terrain/terrain_map_25d.hpp"

namespace mpc_terrain {

  /**
   * @brief ROS 2 ノードから robot_footprint パラメータを読み込む共通ヘルパー
   *
   * YAML 形式 (prefix = "mpc_path_planning.robot_footprint" 等):
   *   enable: true
   *   shape: "polygon"   # "polygon" または "circle"
   *   radius: 0.45       # shape: "circle" 時の半径 [m]
   *   points: "[[0.45, 0.38], [0.45, -0.38], [-0.45, -0.38], [-0.45, 0.38]]"
   *     ※ points は以下の3形式すべてに対応:
   *       1) 文字列: "[[x0, y0], [x1, y1], ...]" (Nav2 互換)
   *       2) 1次元数値配列: [x0, y0, x1, y1, ...]
   *       3) 文字列配列: ["0.45, 0.38", "0.45, -0.38", ...]
   *   後方互換: points が未指定かつ旧パラメータ front/rear/left/right が設定されている場合は矩形を自動生成
   */
  inline FootprintConfig load_footprint_from_node(rclcpp::Node& node, const std::string& prefix) {
    FootprintConfig fp;

    auto declare_or_get_bool = [&](const std::string& name, bool def) {
      if (!node.has_parameter(name)) node.declare_parameter<bool>(name, def);
      return node.get_parameter(name).as_bool();
    };
    auto declare_or_get_double = [&](const std::string& name, double def) {
      if (!node.has_parameter(name)) node.declare_parameter<double>(name, def);
      return node.get_parameter(name).as_double();
    };
    auto declare_or_get_string = [&](const std::string& name, const std::string& def) {
      if (!node.has_parameter(name)) node.declare_parameter<std::string>(name, def);
      return node.get_parameter(name).as_string();
    };

    fp.enable = declare_or_get_bool(prefix + ".enable", true);
    fp.shape  = FootprintConfig::parse_shape(declare_or_get_string(prefix + ".shape", "polygon"));
    fp.radius = std::max(0.0, declare_or_get_double(prefix + ".radius", 0.45));

    // points は dynamic_typing により string / double[] / string[] のいずれもそのまま受け取る
    const std::string pts_key = prefix + ".points";
    if (!node.has_parameter(pts_key)) {
      rcl_interfaces::msg::ParameterDescriptor desc;
      desc.dynamic_typing = true;
      node.declare_parameter(pts_key, rclcpp::ParameterValue{}, desc);
    }

    std::vector<Eigen::Vector2d> parsed_pts;
    if (node.has_parameter(pts_key)) {
      const rclcpp::Parameter p = node.get_parameter(pts_key);
      if (p.get_type() == rclcpp::ParameterType::PARAMETER_STRING) {
        parsed_pts = FootprintConfig::parse_points_string(p.as_string());
      } else if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) {
        parsed_pts = FootprintConfig::parse_points_flat(p.as_double_array());
      } else if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY) {
        const auto ints = p.as_integer_array();
        std::vector<double> dbls(ints.begin(), ints.end());
        parsed_pts = FootprintConfig::parse_points_flat(dbls);
      } else if (p.get_type() == rclcpp::ParameterType::PARAMETER_STRING_ARRAY) {
        parsed_pts = FootprintConfig::parse_points_string_array(p.as_string_array());
      }
    }

    if (parsed_pts.size() >= 3) {
      fp.polygon = std::move(parsed_pts);
    } else if (fp.shape == FootprintShape::Polygon) {
      // 後方互換: 旧 front/rear/left/right パラメータが存在すれば矩形を構成
      const std::string f_key = prefix + ".front";
      const std::string r_key = prefix + ".rear";
      const std::string l_key = prefix + ".left";
      const std::string rt_key = prefix + ".right";
      const bool has_legacy = node.has_parameter(f_key) || node.has_parameter(r_key) || node.has_parameter(l_key) || node.has_parameter(rt_key);
      if (has_legacy) {
        const double front = declare_or_get_double(f_key, 0.45);
        const double rear  = declare_or_get_double(r_key, 0.45);
        const double left  = declare_or_get_double(l_key, 0.38);
        const double right = declare_or_get_double(rt_key, 0.38);
        fp.set_box(front, rear, left, right);
      }
    }

    fp.update_bounds();
    return fp;
  }

} // namespace mpc_terrain
