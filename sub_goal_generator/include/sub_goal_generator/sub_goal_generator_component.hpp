#pragma once
#include <algorithm>
#include <cctype>
#include <cmath>
#include <execution>
#include <iostream>
#include <limits>
#include <mutex>
#include <optional>
#include <queue>
#include <sstream>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>
// Eigen
#include <Eigen/Dense>
#include <Eigen/Eigenvalues>
// spdlog
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>
// ROS
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
// extention node
#include "extension_node/extension_node.hpp"
// common_utils
#define USE_ROS2
#include "common_utils/common_utils.hpp"

#define _ENABLE_ATOMIC_ALIGNMENT_FIX

using namespace std::chrono_literals;
namespace mpc_navigation {
  class SubGoalGenerator : public ext_rclcpp::ExtensionNode {

  public:
    SubGoalGenerator(const rclcpp::NodeOptions& options) : SubGoalGenerator("", options) {}
    SubGoalGenerator(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("sub_goal_generator_node", name_space, options), tf_buffer_(get_clock()), listener_(tf_buffer_) {
      using namespace common_utils;
      RCLCPP_INFO(get_logger(), "start sub_goal_generator_node");
      path_     = std::nullopt;
      target_   = std::nullopt;
      grid_map_ = std::nullopt;
      // frame
      MAP_FRAME   = param<std::string>("sub_goal_generator.tf_frame.map_frame", "map");
      ROBOT_FRAME = param<std::string>("sub_goal_generator.tf_frame.robot_frame", "base_link");
      // topic name
      std::string GLOBALPATH_TOPIC = param<std::string>("sub_goal_generator.topic_name.path", "global_path_planning/path");
      std::string SUB_GOAL_TOPIC   = param<std::string>("sub_goal_generator.topic_name.sub_goal", "/mpc_nav/sub_goal");
      std::string TARGET_TOPIC     = param<std::string>("sub_goal_generator.topic_name.target", "/goal_pose");
      std::string MAP_TOPIC        = param<std::string>("sub_goal_generator.topic_name.map", "/map");
      // param
      PERIOD                    = param<double>("sub_goal_generator.generator_period", 0.05);
      USE_3D                    = param<bool>("sub_goal_generator.use_3d", false);
      std::string LOG_LEVEL_STR = param<std::string>("sub_goal_generator.log_level", "DEBUG"); // TRACE, DEBUG, INFO, WARN, ERROR, CRITICAL, NONE
      TARGET_DISTANCE           = std::max(0.05, param<double>("sub_goal_generator.target_distance", 1.2));
      SMOOTH_TAU                = std::max(0.0, param<double>("sub_goal_generator.smoothing_time_constant", 0.20));
      // 曲率ベース可変先読みパラメータ
      ADAPTIVE_ENABLE         = param<bool>("sub_goal_generator.adaptive.enable", true);
      MIN_TARGET_DISTANCE     = std::max(0.05, param<double>("sub_goal_generator.adaptive.min_distance", 0.6));
      MAX_TARGET_DISTANCE     = std::max(MIN_TARGET_DISTANCE, param<double>("sub_goal_generator.adaptive.max_distance", 1.8));
      CURVATURE_GAIN          = std::max(0.0, param<double>("sub_goal_generator.adaptive.curvature_gain", 1.5));
      CURVATURE_LOOKAHEAD     = std::max(0.2, param<double>("sub_goal_generator.adaptive.curvature_lookahead", 2.0));
      CURVATURE_SAMPLE_STEP   = std::max(0.05, param<double>("sub_goal_generator.adaptive.curvature_sample_step", 0.30));
      DISTANCE_SMOOTHING_TAU  = std::max(0.0, param<double>("sub_goal_generator.adaptive.distance_smoothing_tau", 0.30));
      logger_                 = init_logger("sub_goal_generator_node", LOG_LEVEL_STR);
      if (SUB_GOAL_TOPIC.empty()) SUB_GOAL_TOPIC = "/mpc_nav/sub_goal";

      RCLCPP_INFO(get_logger(),
                  "target_distance=%.2f m, adaptive=%s (range=[%.2f, %.2f] m, curv_gain=%.2f, curv_lookahead=%.2f m, step=%.2f m)",
                  TARGET_DISTANCE, ADAPTIVE_ENABLE ? "true" : "false", MIN_TARGET_DISTANCE, MAX_TARGET_DISTANCE, CURVATURE_GAIN,
                  CURVATURE_LOOKAHEAD, CURVATURE_SAMPLE_STEP);

      // publisher
      set_time_sync("/mpc_nav/control_clock", rclcpp::QoS(10).reliable());
      sub_goal_pub_      = create_publisher<geometry_msgs::msg::PoseStamped>(SUB_GOAL_TOPIC, rclcpp::QoS(10));
      target_dist_pub_   = create_publisher<std_msgs::msg::Float32>("/mpc_nav/sub_goal_distance", rclcpp::QoS(10));

      // dynamic parameter callback（実行中の先読み距離・曲率可変パラメータ変更に対応）
      param_cb_handle_ = this->add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;

        std::lock_guard<std::mutex> lock(param_mutex_);
        double next_target_dist = TARGET_DISTANCE;
        double next_smooth_tau  = SMOOTH_TAU;
        bool next_adaptive      = ADAPTIVE_ENABLE;
        double next_min_dist    = MIN_TARGET_DISTANCE;
        double next_max_dist    = MAX_TARGET_DISTANCE;
        double next_curv_gain   = CURVATURE_GAIN;
        double next_curv_la     = CURVATURE_LOOKAHEAD;
        double next_curv_step   = CURVATURE_SAMPLE_STEP;
        double next_dist_tau    = DISTANCE_SMOOTHING_TAU;

        auto get_numeric = [](const rclcpp::Parameter& p, double& out) -> bool {
          if (p.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
            out = p.as_double();
            return std::isfinite(out);
          }
          if (p.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
            out = static_cast<double>(p.as_int());
            return true;
          }
          return false;
        };

        for (const auto& p : params) {
          const std::string& name = p.get_name();
          double val              = 0.0;
          if (name == "sub_goal_generator.target_distance") {
            if (!get_numeric(p, val) || val <= 0.0) {
              result.successful = false;
              result.reason     = "sub_goal_generator.target_distance must be > 0";
              return result;
            }
            next_target_dist = val;
          } else if (name == "sub_goal_generator.smoothing_time_constant") {
            if (!get_numeric(p, val) || val < 0.0) {
              result.successful = false;
              result.reason     = "sub_goal_generator.smoothing_time_constant must be >= 0";
              return result;
            }
            next_smooth_tau = val;
          } else if (name == "sub_goal_generator.adaptive.enable") {
            if (p.get_type() != rclcpp::ParameterType::PARAMETER_BOOL) {
              result.successful = false;
              result.reason     = "sub_goal_generator.adaptive.enable must be bool";
              return result;
            }
            next_adaptive = p.as_bool();
          } else if (name == "sub_goal_generator.adaptive.min_distance") {
            if (!get_numeric(p, val) || val <= 0.0) {
              result.successful = false;
              result.reason     = "sub_goal_generator.adaptive.min_distance must be > 0";
              return result;
            }
            next_min_dist = val;
          } else if (name == "sub_goal_generator.adaptive.max_distance") {
            if (!get_numeric(p, val) || val <= 0.0) {
              result.successful = false;
              result.reason     = "sub_goal_generator.adaptive.max_distance must be > 0";
              return result;
            }
            next_max_dist = val;
          } else if (name == "sub_goal_generator.adaptive.curvature_gain") {
            if (!get_numeric(p, val) || val < 0.0) {
              result.successful = false;
              result.reason     = "sub_goal_generator.adaptive.curvature_gain must be >= 0";
              return result;
            }
            next_curv_gain = val;
          } else if (name == "sub_goal_generator.adaptive.curvature_lookahead") {
            if (!get_numeric(p, val) || val <= 0.0) {
              result.successful = false;
              result.reason     = "sub_goal_generator.adaptive.curvature_lookahead must be > 0";
              return result;
            }
            next_curv_la = val;
          } else if (name == "sub_goal_generator.adaptive.curvature_sample_step") {
            if (!get_numeric(p, val) || val < 0.05) {
              result.successful = false;
              result.reason     = "sub_goal_generator.adaptive.curvature_sample_step must be >= 0.05";
              return result;
            }
            next_curv_step = val;
          } else if (name == "sub_goal_generator.adaptive.distance_smoothing_tau") {
            if (!get_numeric(p, val) || val < 0.0) {
              result.successful = false;
              result.reason     = "sub_goal_generator.adaptive.distance_smoothing_tau must be >= 0";
              return result;
            }
            next_dist_tau = val;
          }
        }

        if (next_min_dist > next_max_dist) {
          result.successful = false;
          result.reason     = "sub_goal_generator.adaptive.min_distance must be <= max_distance";
          return result;
        }

        TARGET_DISTANCE        = next_target_dist;
        SMOOTH_TAU             = next_smooth_tau;
        ADAPTIVE_ENABLE        = next_adaptive;
        MIN_TARGET_DISTANCE    = next_min_dist;
        MAX_TARGET_DISTANCE    = next_max_dist;
        CURVATURE_GAIN         = next_curv_gain;
        CURVATURE_LOOKAHEAD    = next_curv_la;
        CURVATURE_SAMPLE_STEP  = next_curv_step;
        DISTANCE_SMOOTHING_TAU = next_dist_tau;

        RCLCPP_INFO(get_logger(),
                    "Updated sub_goal_generator params: target_distance=%.2f, adaptive=%s [%.2f, %.2f], curv_gain=%.2f, lookahead=%.2f",
                    TARGET_DISTANCE, ADAPTIVE_ENABLE ? "true" : "false", MIN_TARGET_DISTANCE, MAX_TARGET_DISTANCE, CURVATURE_GAIN,
                    CURVATURE_LOOKAHEAD);
        return result;
      });

      // subscriber
      global_path_sub_ =
          create_subscription<nav_msgs::msg::Path>(GLOBALPATH_TOPIC, rclcpp::QoS(10).reliable(), [&](const nav_msgs::msg::Path::SharedPtr msg) {
            if (msg->poses.size() <= 2) {
              path_ = std::nullopt;
              RCLCPP_WARN(get_logger(), "Invalid Path");
              return;
            }
            std::vector<Eigen::Vector4d> pts;
            pts.reserve(msg->poses.size());
            for (const auto& ps : msg->poses) {
              pts.emplace_back(ps.pose.position.x, ps.pose.position.y, ps.pose.position.z, tf2::getYaw(ps.pose.orientation));
            }
            path_ = std::move(pts);
          });
      goal_sub_ =
          create_subscription<geometry_msgs::msg::PoseStamped>(TARGET_TOPIC, rclcpp::QoS(10), [&](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
            const Eigen::Vector4d next_target(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z, tf2::getYaw(msg->pose.orientation));
            if (!target_ || (next_target.head<3>() - target_.value().head<3>()).norm() > 0.10) {
              smoothed_sub_goal_.reset();
              smoothed_target_distance_.reset();
            }
            target_ = next_target;
          });
      map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
          MAP_TOPIC, rclcpp::QoS(10).reliable(),
          [&](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) { grid_map_ = ros2_utils::make_gridmap(*msg); });
      // timer
      timer_ = this->create_wall_timer(1s * PERIOD, [&]() {
        if (!tf_buffer_.canTransform(MAP_FRAME, ROBOT_FRAME, rclcpp::Time(0), tf2::durationFromSec(1.0))) {
          RCLCPP_WARN(get_logger(), "%s %s can not Transform", MAP_FRAME.c_str(), ROBOT_FRAME.c_str());
          return;
        }
        if (!target_) return;
        double robot_z        = 0.0;
        auto map_to_base_link = ros2_utils::lookup_transform(tf_buffer_, ROBOT_FRAME, MAP_FRAME);
        if (!map_to_base_link) return;

        auto transform = map_to_base_link.value().transform;
        Eigen::Vector3d robot_pos(transform.translation.x, transform.translation.y, transform.translation.z);
        robot_z = transform.translation.z;

        double target_distance_cfg = 1.2;
        double smooth_tau_cfg      = 0.20;
        bool adaptive_enable       = true;
        double min_dist_cfg        = 0.6;
        double max_dist_cfg        = 1.8;
        double curv_gain_cfg       = 1.5;
        double curv_lookahead_cfg  = 2.0;
        double curv_step_cfg       = 0.30;
        double dist_smooth_tau_cfg = 0.30;
        {
          std::lock_guard<std::mutex> lock(param_mutex_);
          target_distance_cfg = TARGET_DISTANCE;
          smooth_tau_cfg      = SMOOTH_TAU;
          adaptive_enable     = ADAPTIVE_ENABLE;
          min_dist_cfg        = MIN_TARGET_DISTANCE;
          max_dist_cfg        = MAX_TARGET_DISTANCE;
          curv_gain_cfg       = CURVATURE_GAIN;
          curv_lookahead_cfg  = CURVATURE_LOOKAHEAD;
          curv_step_cfg       = CURVATURE_SAMPLE_STEP;
          dist_smooth_tau_cfg = DISTANCE_SMOOTHING_TAU;
        }

        if (!path_ || path_.value().empty()) {
          geometry_msgs::msg::PoseStamped sub_goal;
          sub_goal.header.frame_id = MAP_FRAME;
          sub_goal.header.stamp    = now();
          const double z_out       = USE_3D ? target_.value()(2) : robot_z;
          sub_goal.pose            = ros2_utils::make_geometry_pose(target_.value()(0), target_.value()(1), z_out, target_.value()(3));
          sub_goal_pub_->publish(sub_goal);
          if (target_dist_pub_) {
            const double direct_d = USE_3D ? (target_.value().head<3>() - robot_pos).norm()
                                           : (target_.value().head<2>() - robot_pos.head<2>()).norm();
            target_dist_pub_->publish(ros2_utils::make_float32(direct_d));
          }
          return;
        }

        const auto& pts  = path_.value();
        size_t path_size = pts.size();

        // 最近傍点探索（use_3d=true 時は 3D 距離で探索し、立体交差・複数階層での飛びを防止）
        size_t near_index = 0;
        double min_dist   = std::numeric_limits<double>::infinity();
        for (size_t i = 0; i < path_size; ++i) {
          const double d = USE_3D ? (pts[i].head<3>() - robot_pos).norm() : (pts[i].head<2>() - robot_pos.head<2>()).norm();
          if (d < min_dist) {
            min_dist   = d;
            near_index = i;
          }
        }

        // 経路曲率に応じた可変先読み距離の算出
        double raw_target_distance = target_distance_cfg;
        double effective_curvature = 0.0;
        if (adaptive_enable) {
          const double eval_len = std::max(curv_lookahead_cfg, max_dist_cfg);
          effective_curvature   = compute_ahead_curvature(pts, near_index, eval_len, curv_step_cfg);
          raw_target_distance   = min_dist_cfg + (max_dist_cfg - min_dist_cfg) / (1.0 + curv_gain_cfg * effective_curvature);
          raw_target_distance   = std::clamp(raw_target_distance, min_dist_cfg, max_dist_cfg);
        }

        double effective_target_distance = raw_target_distance;
        if (dist_smooth_tau_cfg > 1e-4 && smoothed_target_distance_) {
          const double alpha_d      = std::clamp(PERIOD / (PERIOD + dist_smooth_tau_cfg), 0.05, 1.0);
          effective_target_distance = smoothed_target_distance_.value() + alpha_d * (raw_target_distance - smoothed_target_distance_.value());
        }
        smoothed_target_distance_ = effective_target_distance;

        Eigen::Vector4d x_tar = pts.back();
        x_tar(3)              = target_.value()(3);

        // 経路に沿って連続線形補間し、厳密に effective_target_distance 先のサブゴールを抽出（離散セル飛びを防止）
        auto is_free_cell = [&](double wx, double wy) -> bool {
          if (!grid_map_) return true;
          const Eigen::Vector2d gpos = grid_map_.value().get_grid_pos(wx, wy);
          const bool in_b            = (0 <= gpos.x() && gpos.x() < static_cast<double>(grid_map_.value().col()) &&
                             0 <= gpos.y() && gpos.y() < static_cast<double>(grid_map_.value().row()));
          return !in_b || (!grid_map_.value().is_wall(gpos) && grid_map_.value().at(gpos) < 85);
        };

        auto dist_from_robot = [&](const Eigen::Vector3d& p) -> double {
          return USE_3D ? (p - robot_pos).norm() : (p.head<2>() - robot_pos.head<2>()).norm();
        };

        for (size_t i = near_index; i < path_size; ++i) {
          const double d_cur = dist_from_robot(pts[i].head<3>());
          if (d_cur >= effective_target_distance) {
            Eigen::Vector3d cand_pos = pts[i].head<3>();
            if (i > near_index) {
              const double d_prev = dist_from_robot(pts[i - 1].head<3>());
              if (d_prev < effective_target_distance && (d_cur - d_prev) > 1e-6) {
                const double t = std::clamp((effective_target_distance - d_prev) / (d_cur - d_prev), 0.0, 1.0);
                cand_pos       = pts[i - 1].head<3>() + t * (pts[i].head<3>() - pts[i - 1].head<3>());
              }
            }
            if (is_free_cell(cand_pos.x(), cand_pos.y())) {
              x_tar.head<3>() = cand_pos;
              if (i + 1 < path_size) {
                const Eigen::Vector2d diff_xy = pts[i + 1].head<2>() - cand_pos.head<2>();
                if (diff_xy.norm() > 1e-5) {
                  x_tar(3) = std::atan2(diff_xy.y(), diff_xy.x());
                } else if (i > 0) {
                  const Eigen::Vector2d diff_prev = cand_pos.head<2>() - pts[i - 1].head<2>();
                  if (diff_prev.norm() > 1e-5) x_tar(3) = std::atan2(diff_prev.y(), diff_prev.x());
                }
              } else {
                x_tar(3) = target_.value()(3);
              }
              break;
            } else {
              logger_->warn("Target point is wall/obstacle!");
            }
          }
        }

        // サブゴール位置・姿勢の滑らかな指数ローパスフィルタ（経路再計画時の瞬間ジャンプを抑制）
        if (smooth_tau_cfg > 1e-4 && smoothed_sub_goal_) {
          const double alpha   = std::clamp(PERIOD / (PERIOD + smooth_tau_cfg), 0.05, 1.0);
          Eigen::Vector4d prev = smoothed_sub_goal_.value();
          x_tar.head<3>()      = prev.head<3>() + alpha * (x_tar.head<3>() - prev.head<3>());
          const double dyaw    = common_utils::normalize_angle(x_tar(3) - prev(3));
          x_tar(3)             = common_utils::normalize_angle(prev(3) + alpha * dyaw);
        }
        smoothed_sub_goal_ = x_tar;

        logger_->debug("near_index: {}, path_size: {}, curv: {:.3f}, lookahead: {:.2f} m", near_index, path_size, effective_curvature,
                       effective_target_distance);
        logger_->debug("x_tar: {}", eigen_to_string(x_tar.transpose()));
        geometry_msgs::msg::PoseStamped sub_goal;
        sub_goal.header.frame_id = MAP_FRAME;
        sub_goal.header.stamp    = now();
        const double z_out       = USE_3D ? x_tar(2) : robot_z;
        sub_goal.pose            = ros2_utils::make_geometry_pose(x_tar(0), x_tar(1), z_out, x_tar(3));
        sub_goal_pub_->publish(sub_goal);
        if (target_dist_pub_) {
          target_dist_pub_->publish(ros2_utils::make_float32(effective_target_distance));
        }
      });

      end_srv_ =
          create_service<std_srvs::srv::Trigger>("/mpc_nav/sub_goal_generator/end", [&](const std_srvs::srv::Trigger::Request::SharedPtr req,
                                                                                        const std_srvs::srv::Trigger::Response::SharedPtr res) {
            (void)req;
            res->success              = true;
            res->message              = "planner stop!";
            path_                     = std::nullopt;
            target_                   = std::nullopt;
            smoothed_sub_goal_        = std::nullopt;
            smoothed_target_distance_ = std::nullopt;
            RCLCPP_INFO(get_logger(), "planner end!");
          });
    }

  private:
    int THREAD_NUM;
    // param
    std::string MAP_FRAME;
    std::string ROBOT_FRAME;
    double PERIOD;
    double TARGET_DISTANCE;
    double SMOOTH_TAU             = 0.20;
    bool USE_3D                   = false;
    bool ADAPTIVE_ENABLE          = true;
    double MIN_TARGET_DISTANCE    = 0.6;
    double MAX_TARGET_DISTANCE    = 1.8;
    double CURVATURE_GAIN         = 1.5;
    double CURVATURE_LOOKAHEAD    = 2.0;
    double CURVATURE_SAMPLE_STEP  = 0.30;
    double DISTANCE_SMOOTHING_TAU = 0.30;
    std::mutex param_mutex_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;
    // log
    std::shared_ptr<spdlog::logger> logger_;
    // tf
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener listener_;
    // timer
    rclcpp::TimerBase::SharedPtr timer_;
    // subscriber
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr global_path_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    // publisher
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr sub_goal_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr target_dist_pub_;
    // service
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr end_srv_;
    // path ([x, y, z, yaw])
    std::optional<std::vector<Eigen::Vector4d>> path_;
    std::optional<Eigen::Vector4d> target_;
    std::optional<Eigen::Vector4d> smoothed_sub_goal_;
    std::optional<double> smoothed_target_distance_;
    std::optional<ext::GridMap> grid_map_;

    // 前方経路を一定弧長間隔でリサンプリングし、グリッド階段ノイズを抑えつつ水平曲率 [rad/m] の最大値を算出
    static double compute_ahead_curvature(const std::vector<Eigen::Vector4d>& pts, size_t start_idx, double eval_len, double sample_step) {
      if (pts.size() < 3 || start_idx + 2 >= pts.size() || eval_len <= 1e-3 || sample_step <= 1e-3) return 0.0;

      std::vector<Eigen::Vector2d> samples;
      std::vector<double> sample_s;
      samples.reserve(static_cast<size_t>(eval_len / sample_step) + 4);
      sample_s.reserve(samples.capacity());

      Eigen::Vector2d prev_p = pts[start_idx].head<2>();
      samples.push_back(prev_p);
      sample_s.push_back(0.0);

      double accum_s   = 0.0;
      double next_s    = sample_step;
      for (size_t i = start_idx + 1; i < pts.size() && accum_s < eval_len; ++i) {
        const Eigen::Vector2d cur_p = pts[i].head<2>();
        const Eigen::Vector2d seg   = cur_p - prev_p;
        const double seg_len        = seg.norm();
        if (seg_len < 1e-6) continue;

        while (accum_s + seg_len >= next_s && next_s <= eval_len + 1e-9) {
          const double frac = (next_s - accum_s) / seg_len;
          samples.push_back(prev_p + frac * seg);
          sample_s.push_back(next_s);
          next_s += sample_step;
        }
        accum_s += seg_len;
        prev_p = cur_p;
      }

      if (samples.size() < 3) return 0.0;

      double max_weighted_curv = 0.0;
      const double fade_start  = 0.6 * eval_len;
      const double fade_span   = std::max(1e-4, eval_len - fade_start);
      for (size_t j = 1; j + 1 < samples.size(); ++j) {
        const Eigen::Vector2d a = samples[j] - samples[j - 1];
        const Eigen::Vector2d b = samples[j + 1] - samples[j];
        const double la         = a.norm();
        const double lb         = b.norm();
        if (la < 1e-5 || lb < 1e-5) continue;

        const double cross  = std::abs(a.x() * b.y() - a.y() * b.x());
        const double dot    = a.x() * b.x() + a.y() * b.y();
        const double dtheta = std::atan2(cross, dot); // [0, pi]
        const double curv   = dtheta / (0.5 * (la + lb));

        // 評価ウィンドウ遠端（0.6L〜L）で滑らかにフェードさせ、カーブ進入時の距離ジャンプを防止
        const double s = sample_s[j];
        const double w = (s <= fade_start) ? 1.0 : std::clamp((eval_len - s) / fade_span, 0.0, 1.0);
        max_weighted_curv = std::max(max_weighted_curv, w * curv);
      }
      return max_weighted_curv;
    }

    static spdlog::level::level_enum parse_log_level(std::string level_str) {
      std::transform(level_str.begin(), level_str.end(), level_str.begin(),
                     [](unsigned char c) { return static_cast<char>(std::toupper(c)); });
      if (level_str == "TRACE") return spdlog::level::trace;
      if (level_str == "DEBUG") return spdlog::level::debug;
      if (level_str == "INFO") return spdlog::level::info;
      if (level_str == "WARN" || level_str == "WARNING") return spdlog::level::warn;
      if (level_str == "ERROR" || level_str == "ERR") return spdlog::level::err;
      if (level_str == "CRITICAL") return spdlog::level::critical;
      if (level_str == "NONE" || level_str == "OFF") return spdlog::level::off;
      return spdlog::level::info;
    }

    static std::shared_ptr<spdlog::logger> init_logger(const std::string& name, const std::string& level_str) {
      auto logger = spdlog::get(name);
      if (!logger) {
        logger = spdlog::stdout_color_mt(name);
      }
      const auto level = parse_log_level(level_str);
      logger->set_level(level);
      spdlog::set_level(level);
      return logger;
    }

    template <typename Derived>
    static std::string eigen_to_string(const Eigen::EigenBase<Derived>& m) {
      std::ostringstream oss;
      oss << m.derived();
      return oss.str();
    }
  };
} // namespace mpc_navigation
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(mpc_navigation::SubGoalGenerator)
