#pragma once
#include <algorithm>
#include <cctype>
#include <cmath>
#include <execution>
#include <iostream>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>
// spdlog
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>
// ros2
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
// extention node
#include "extension_node/extension_node.hpp"
// common_utils
#define USE_ROS2
#include "common_utils/common_utils.hpp"
// terrain 2.5D
#include "mpc_terrain/footprint_ros_param.hpp"
#include "mpc_terrain/terrain_map_25d.hpp"
// OpenMP
#include <omp.h>
// planner
#include "planner/a_star.hpp"
#include "planner/dijkstra.hpp"
#include "planner/extension_a_star.hpp"
#include "planner/grid_path_planner.hpp"
#include "planner/terrain_a_star.hpp"
#include "planner/wave_propagation.hpp"

#define _ENABLE_ATOMIC_ALIGNMENT_FIX
//******************************************************************************
// デバック関連設定
#define DEBUG_OUTPUT
//******************************************************************************
using namespace std::chrono_literals;
namespace mpc_navigation {

  class GlobalPathPlanning : public ext_rclcpp::ExtensionNode {
  public:
    GlobalPathPlanning(const rclcpp::NodeOptions& options) : GlobalPathPlanning("", options) {}
    GlobalPathPlanning(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("global_path_planner_node", name_space, options), tf_buffer_(get_clock()), listener_(tf_buffer_) {
      RCLCPP_INFO(this->get_logger(), "start global_path_planner_node");
      end_ = std::nullopt;
      // get param
      std::string MAP_TOPIC        = param<std::string>("global_path_planner.topic_name.map", "/map");
      std::string CLOUD_TOPIC      = param<std::string>("global_path_planner.topic_name.pointcloud", "/scan_matcher/out_points");
      std::string MAP_CLOUD_TOPIC  = param<std::string>("global_path_planner.topic_name.map_pointcloud", "/map_builder/global_map");
      std::string GLOBALPATH_TOPIC = param<std::string>("global_path_planner.topic_name.global_path", "global_path_planning/path");
      std::string TARGET_TOPIC     = param<std::string>("global_path_planner.topic_name.target", "/goal_pose");
      std::string RESET_SRV        = param<std::string>("global_path_planner.service_name.reset", "/global_path_planning/reset");
      // frame
      MAP_FRAME   = param<std::string>("global_path_planner.tf_frame.map_frame", "map");
      ROBOT_FRAME = param<std::string>("global_path_planner.tf_frame.robot_frame", "base_link");
      // setup
      PLANNING_PERIOD           = param<double>("global_path_planner.planning_period", 0.2);
      REPLAN_PERIOD             = param<double>("global_path_planner.replan_period", 1.5);
      REPLAN_HYSTERESIS_RATIO   = std::clamp(param<double>("global_path_planner.replan_hysteresis_ratio", 0.15), 0.0, 0.9);
      PATH_DEVIATION_THRESHOLD  = std::max(0.1, param<double>("global_path_planner.path_deviation_threshold", 0.8));
      GOAL_CHANGE_THRESHOLD     = std::max(0.01, param<double>("global_path_planner.goal_change_threshold", 0.10));
      SMOOTH_PATH               = param<bool>("global_path_planner.smooth_path", true);
      USE_3D_MAP                = param<bool>("global_path_planner.use_3d_map", false);
      std::string PATH_PLANNER  = param<std::string>("global_path_planner.path_planner", "a_star");
      double w                  = param<double>("global_path_planner.extension_a_star.weight", 0.04);
      double time_out           = param<double>("global_path_planner.time_out", 2.0);
      std::string LOG_LEVEL_STR = param<std::string>("global_path_planner.log_level", "DEBUG"); // TRACE, DEBUG, INFO, WARN, ERROR, CRITICAL, NONE
      logger_                   = init_logger("global_path_planner_node", LOG_LEVEL_STR);

      if (USE_3D_MAP) {
        // 2.5D 地形マップ設定
        terrain_config_.resolution             = param<double>("global_path_planner.terrain.resolution", 0.15);
        terrain_config_.width                  = param<double>("global_path_planner.terrain.width", 0.0); // 0 で点群から自動決定
        terrain_config_.height                 = param<double>("global_path_planner.terrain.height", 0.0);
        terrain_config_.robot_height           = param<double>("global_path_planner.terrain.robot_height", 0.8);
        terrain_config_.ground_clearance       = param<double>("global_path_planner.terrain.ground_clearance", 0.12);
        terrain_config_.max_step_height        = param<double>("global_path_planner.terrain.max_step_height", 0.15);
        terrain_config_.max_slope_deg          = param<double>("global_path_planner.terrain.max_slope_deg", 25.0);
        terrain_config_.inflation_radius       = param<double>("global_path_planner.terrain.inflation_radius", 0.35);
        terrain_config_.slope_cost_weight      = param<double>("global_path_planner.terrain.slope_cost_weight", 0.15);
        terrain_config_.unknown_cost           = param<double>("global_path_planner.terrain.unknown_cost", 0.0);
        terrain_config_.z_window_below         = param<double>("global_path_planner.terrain.z_window_below", 3.0);
        terrain_config_.z_window_above         = param<double>("global_path_planner.terrain.z_window_above", 3.0);
        terrain_config_.aerial_mode            = param<bool>("global_path_planner.terrain.aerial_mode", false);
        terrain_config_.aerial_clearance_below = param<double>("global_path_planner.terrain.aerial_clearance_below", 0.35);
        terrain_config_.aerial_clearance_above = param<double>("global_path_planner.terrain.aerial_clearance_above", 0.35);
        terrain_config_.footprint              = mpc_terrain::load_footprint_from_node(*this, "global_path_planner.robot_footprint");
        double terrain_cost_weight             = param<double>("global_path_planner.terrain.cost_weight", 5.0);
        double terrain_slope_weight            = param<double>("global_path_planner.terrain.slope_weight", 0.5);

        terrain_planner_ = std::make_shared<planner::TerrainAStar>(terrain_cost_weight, terrain_slope_weight, SMOOTH_PATH);
        terrain_planner_->set_log_level(logger_->level());
        terrain_planner_->set_timer([&]() { return now().seconds(); });
        terrain_planner_->set_time_out(time_out);
        RCLCPP_INFO(get_logger(), "2.5D TerrainAStar enabled (scan_cloud=%s, map_cloud=%s, res=%.2f, max_slope=%.1f deg)", CLOUD_TOPIC.c_str(),
                    MAP_CLOUD_TOPIC.empty() ? "(disabled)" : MAP_CLOUD_TOPIC.c_str(), terrain_config_.resolution, terrain_config_.max_slope_deg);
      } else {
        // 従来 2D グリッドパスプランニング設定
        if (PATH_PLANNER.compare("wave_propagation") == 0)
          planner_ = std::make_shared<planner::WavePropagation>();
        else if (PATH_PLANNER.compare("wave_propagation_dist_map") == 0)
          planner_ = std::make_shared<planner::WavePropagation>(true);
        else if (PATH_PLANNER.compare("a_star") == 0)
          planner_ = std::make_shared<planner::AStar>();
        else if (PATH_PLANNER.compare("extension_a_star") == 0)
          planner_ = std::make_shared<planner::ExtensionAStar>(w);
        else if (PATH_PLANNER.compare("dijkstra") == 0)
          planner_ = std::make_shared<planner::Dijkstra>();
        else if (PATH_PLANNER.compare("dijkstra_dist_map") == 0)
          planner_ = std::make_shared<planner::Dijkstra>(true);
        else {
          RCLCPP_ERROR(get_logger(), "Nonexistent path planner algorithm");
          return;
        }
        RCLCPP_INFO(get_logger(), "path planner: %s", PATH_PLANNER.c_str());
        planner_->set_log_level(logger_->level());
        planner_->set_timer([&]() { return now().seconds(); });
        planner_->set_time_out(time_out);
      }

      // publisher
      path_pub_      = this->create_publisher<nav_msgs::msg::Path>(GLOBALPATH_TOPIC, rclcpp::QoS(10).reliable());
      calc_time_pub_ = create_publisher<std_msgs::msg::Float32>("global_path_planning/calc_time", rclcpp::QoS(10));
      if (USE_3D_MAP) {
        rclcpp::PublisherOptions pub_opts;
        pub_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
        terrain_cost_map_pub_ =
            create_publisher<nav_msgs::msg::OccupancyGrid>("global_path_planning/terrain_cost_map", rclcpp::QoS(1).transient_local(), pub_opts);
      }

      // subscriber
      goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
          TARGET_TOPIC, rclcpp::QoS(10), [&](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
            const Eigen::Vector3d new_goal(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z);
            if (!end_ || (new_goal - end_.value()).norm() > GOAL_CHANGE_THRESHOLD) {
              goal_changed_ = true;
              active_path_3d_.clear();
              active_path_2d_.clear();
            }
            end_ = new_goal;
          });

      if (USE_3D_MAP) {
        const double terrain_update_period = param<double>("global_path_planner.terrain.update_period", 0.5);
        auto rebuild_fused_terrain = [this, terrain_update_period](bool force_rebuild) {
          auto now_tp = std::chrono::steady_clock::now();
          const double min_period = (end_.has_value() || !terrain_map_) ? terrain_update_period : std::max(terrain_update_period, 1.0);
          if (!force_rebuild && last_terrain_build_.time_since_epoch().count() > 0 &&
              std::chrono::duration<double>(now_tp - last_terrain_build_).count() < min_period) {
            return;
          }
          last_terrain_build_ = now_tp;

          Eigen::Vector3d center = last_robot_pos_;
          double center_yaw      = last_robot_yaw_;
          auto map_to_base       = ros2_utils::lookup_transform(tf_buffer_, ROBOT_FRAME, MAP_FRAME);
          if (map_to_base) {
            const auto& tf  = map_to_base.value().transform;
            center          = Eigen::Vector3d(tf.translation.x, tf.translation.y, tf.translation.z);
            center_yaw      = tf2::getYaw(tf.rotation);
            last_robot_pos_ = center;
            last_robot_yaw_ = center_yaw;
          }

          std::shared_ptr<const std::vector<Eigen::Vector3f>> map_pts;
          std::shared_ptr<const std::vector<Eigen::Vector3f>> scan_pts;
          {
            std::lock_guard<std::mutex> lock(cloud_mutex_);
            map_pts  = cached_map_points_;
            scan_pts = cached_scan_points_;
          }
          if ((!map_pts || map_pts->empty()) && (!scan_pts || scan_pts->empty())) return;

          auto terrain_map = std::make_shared<mpc_terrain::TerrainMap25D>(terrain_config_);
          terrain_map->build_from_point_sets(map_pts.get(), scan_pts.get(), center.x(), center.y(), center.z(), center_yaw);
          {
            std::lock_guard<std::mutex> lock(terrain_mutex_);
            terrain_map_ = terrain_map;
            terrain_planner_->set_map(terrain_map_);
          }
          if (terrain_cost_map_pub_ && terrain_cost_map_pub_->get_subscription_count() > 0) {
            terrain_cost_map_pub_->publish(terrain_map->to_occupancy_grid(ros2_utils::make_header(MAP_FRAME, now()), center.z()));
          }
        };

        auto extract_to_map = [this](const sensor_msgs::msg::PointCloud2& msg) -> std::shared_ptr<std::vector<Eigen::Vector3f>> {
          const std::string src_frame = msg.header.frame_id.empty() ? MAP_FRAME : msg.header.frame_id;
          geometry_msgs::msg::TransformStamped tf_cloud;
          const geometry_msgs::msg::TransformStamped* tf_ptr = nullptr;
          if (src_frame != MAP_FRAME) {
            auto tf_opt = ros2_utils::lookup_transform(tf_buffer_, src_frame, MAP_FRAME);
            if (!tf_opt) {
              logger_->warn("Cannot transform PointCloud2 from {} to {}", src_frame, MAP_FRAME);
              return nullptr;
            }
            tf_cloud = tf_opt.value();
            tf_ptr   = &tf_cloud;
          }
          return std::make_shared<std::vector<Eigen::Vector3f>>(mpc_terrain::TerrainMap25D::extract_points_from_pointcloud2(msg, tf_ptr));
        };

        // 1. 現在スキャン点群の購読（動的障害物・未反映領域をリアルタイム反映）
        const bool is_latched_scan = (CLOUD_TOPIC.find("global_map") != std::string::npos);
        const auto scan_qos        = is_latched_scan ? rclcpp::QoS(1).transient_local().reliable() : rclcpp::QoS(5).best_effort();
        rclcpp::SubscriptionOptions scan_sub_opts;
        if (is_latched_scan) scan_sub_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
        cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            CLOUD_TOPIC, scan_qos,
            [this, extract_to_map, rebuild_fused_terrain, terrain_update_period](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
              const auto now_tp       = std::chrono::steady_clock::now();
              const double min_period = (end_.has_value() || !terrain_map_) ? terrain_update_period : std::max(terrain_update_period, 1.0);
              if (last_terrain_build_.time_since_epoch().count() > 0 &&
                  std::chrono::duration<double>(now_tp - last_terrain_build_).count() < min_period) {
                return;
              }
              auto pts = extract_to_map(*msg);
              if (!pts) return;
              {
                std::lock_guard<std::mutex> lock(cloud_mutex_);
                cached_scan_points_ = std::move(pts);
              }
              rebuild_fused_terrain(false);
            },
            scan_sub_opts);

        // 2. マップ点群の購読（ロボットから死角になっている壁・障害物もグローバル経路計画に反映）
        if (!MAP_CLOUD_TOPIC.empty() && MAP_CLOUD_TOPIC != CLOUD_TOPIC) {
          rclcpp::SubscriptionOptions map_sub_opts;
          map_sub_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
          map_cloud_sub_                      = create_subscription<sensor_msgs::msg::PointCloud2>(
              MAP_CLOUD_TOPIC, rclcpp::QoS(1).transient_local().reliable(),
              [this, extract_to_map, rebuild_fused_terrain, terrain_update_period](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
                auto pts = extract_to_map(*msg);
                if (!pts) return;
                bool first_map = false;
                {
                  std::lock_guard<std::mutex> lock(cloud_mutex_);
                  first_map          = !cached_map_points_;
                  cached_map_points_ = std::move(pts);
                }
                const auto now_tp = std::chrono::steady_clock::now();
                if (first_map || last_terrain_build_.time_since_epoch().count() == 0 ||
                    std::chrono::duration<double>(now_tp - last_terrain_build_).count() >= terrain_update_period) {
                  rebuild_fused_terrain(true);
                }
              },
              map_sub_opts);
        }
      } else {
        map_sub_ = create_subscription<nav_msgs::msg::OccupancyGrid>(
            MAP_TOPIC, rclcpp::QoS(10).reliable(), [&](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
              ext::GridMap gm = ros2_utils::make_gridmap(*msg);
              latest_grid_map_ = gm;
              planner_->set_map(gm);
            });
      }

      timer_ = this->create_wall_timer(1s * PLANNING_PERIOD, [&]() {
        if (!tf_buffer_.canTransform(MAP_FRAME, ROBOT_FRAME, rclcpp::Time(0), tf2::durationFromSec(1.0))) {
          RCLCPP_WARN(get_logger(), "%s %s can not Transform", MAP_FRAME.c_str(), ROBOT_FRAME.c_str());
          return;
        }
        Eigen::Vector3d start = Eigen::Vector3d::Zero();
        auto map_to_base_link = ros2_utils::lookup_transform(tf_buffer_, ROBOT_FRAME, MAP_FRAME);
        if (map_to_base_link) {
          auto transform  = map_to_base_link.value().transform;
          start.x()       = transform.translation.x;
          start.y()       = transform.translation.y;
          start.z()       = transform.translation.z;
          last_robot_pos_ = start;
        }
        if (!end_) {
          return;
        }

        const auto now_tp      = std::chrono::steady_clock::now();
        const double since_rep = (last_replan_time_.time_since_epoch().count() > 0)
                                     ? std::chrono::duration<double>(now_tp - last_replan_time_).count()
                                     : 1e9;
        const bool periodic_due = (REPLAN_PERIOD <= 0.0) || (since_rep >= REPLAN_PERIOD);

        const double t0 = now().seconds();
        if (USE_3D_MAP) {
          bool published = false;
          std::vector<Eigen::Vector3d> path_to_pub;
          {
            std::lock_guard<std::mutex> lock(terrain_mutex_);
            if (!terrain_map_) return;
            Eigen::Vector3d goal_3d = end_.value();
            // RViz の 2D Goal Pose (z=0) でも地形表面高さへ自動スナップ（空中モード時は現在高度を維持）
            if (!terrain_config_.aerial_mode) {
              double z_ground = 0.0;
              if (terrain_map_->get_elevation(goal_3d.x(), goal_3d.y(), z_ground)) {
                if (std::abs(goal_3d.z()) < 1e-3) {
                  goal_3d.z() = z_ground;
                }
              }
            } else if (std::abs(goal_3d.z()) < 1e-3) {
              goal_3d.z() = std::max(0.8, start.z());
            }

            double active_cost      = std::numeric_limits<double>::infinity();
            const bool active_valid = !goal_changed_ && !active_path_3d_.empty() &&
                                      terrain_planner_->evaluate_path(active_path_3d_, start, PATH_DEVIATION_THRESHOLD, active_cost);

            if (!active_valid || periodic_due) {
              std::vector<Eigen::Vector3d> cand = terrain_planner_->planning(start, goal_3d);
              last_replan_time_                 = now_tp;
              goal_changed_                     = false;
              if (!cand.empty()) {
                bool accept = !active_valid;
                if (!accept) {
                  const double cand_cost = terrain_planner_->compute_path_cost(cand);
                  if (cand_cost < active_cost * (1.0 - REPLAN_HYSTERESIS_RATIO)) {
                    accept = true;
                  }
                }
                if (accept) {
                  active_path_3d_ = std::move(cand);
                  path_to_pub     = active_path_3d_;
                  published       = true;
                }
              }
            }
          }
          if (published && !path_to_pub.empty()) {
            calc_time_pub_->publish(ros2_utils::make_float32(static_cast<float>(now().seconds() - t0)));
            path_pub_->publish(make_path_3d(path_to_pub));
            last_path_pub_time_ = now_tp;
          } else if (!active_path_3d_.empty() &&
                     (last_path_pub_time_.time_since_epoch().count() == 0 ||
                      std::chrono::duration<double>(now_tp - last_path_pub_time_).count() >= 1.0)) {
            // 新規購読者（Web Viewer 等）向けに 1Hz で現在有効な同一経路を再送
            path_pub_->publish(make_path_3d(active_path_3d_));
            last_path_pub_time_ = now_tp;
          }
        } else {
          double active_len       = std::numeric_limits<double>::infinity();
          const bool active_valid = !goal_changed_ && !active_path_2d_.empty() &&
                                    evaluate_path_2d(active_path_2d_, start.head<2>(), PATH_DEVIATION_THRESHOLD, active_len);
          bool updated = false;
          if (!active_valid || periodic_due) {
            std::vector<Eigen::Vector2d> cand = planner_->planning(start.head<2>(), end_.value().head<2>());
            last_replan_time_                 = now_tp;
            goal_changed_                     = false;
            if (cand.size() >= 2) {
              double cand_len = path_length_2d(cand);
              if (!active_valid || cand_len < active_len * (1.0 - REPLAN_HYSTERESIS_RATIO)) {
                active_path_2d_ = std::move(cand);
                updated         = true;
              }
            }
          }
          if (updated && !active_path_2d_.empty()) {
            calc_time_pub_->publish(ros2_utils::make_float32(static_cast<float>(now().seconds() - t0)));
            path_pub_->publish(make_path(active_path_2d_));
            last_path_pub_time_ = now_tp;
          } else if (!active_path_2d_.empty() &&
                     (last_path_pub_time_.time_since_epoch().count() == 0 ||
                      std::chrono::duration<double>(now_tp - last_path_pub_time_).count() >= 1.0)) {
            path_pub_->publish(make_path(active_path_2d_));
            last_path_pub_time_ = now_tp;
          }
        }
      });

      reset_srv_ = create_service<std_srvs::srv::SetBool>(
          RESET_SRV, [&](const std_srvs::srv::SetBool::Request::SharedPtr req, const std_srvs::srv::SetBool::Response::SharedPtr res) {
            res->success = true;
            res->message = req->data ? "planner reset!" : " ";
            if (req->data) {
              end_ = std::nullopt;
              active_path_3d_.clear();
              active_path_2d_.clear();
              goal_changed_ = false;
              RCLCPP_INFO(get_logger(), "planner reset!");
            }
          });
      end_srv_ = create_service<std_srvs::srv::Trigger>(
          "/mpc_nav/global_path_planning/end",
          [&](const std_srvs::srv::Trigger::Request::SharedPtr req, const std_srvs::srv::Trigger::Response::SharedPtr res) {
            (void)req;
            res->success = true;
            res->message = "global_path_planning stop!";
            end_         = std::nullopt;
            active_path_3d_.clear();
            active_path_2d_.clear();
            goal_changed_ = false;
            RCLCPP_INFO(get_logger(), "global_path_planning end!");
          });
    }

  private:
    std::string MAP_FRAME;
    std::string ROBOT_FRAME;
    double PLANNING_PERIOD          = 0.2;
    double REPLAN_PERIOD            = 1.5;
    double REPLAN_HYSTERESIS_RATIO  = 0.15;
    double PATH_DEVIATION_THRESHOLD = 0.8;
    double GOAL_CHANGE_THRESHOLD    = 0.10;
    bool SMOOTH_PATH                = true;
    bool USE_3D_MAP                 = false;
    mpc_terrain::TerrainMapConfig terrain_config_;
    Eigen::Vector3d last_robot_pos_ = Eigen::Vector3d::Zero();
    double last_robot_yaw_          = 0.0;
    // 経路安定化用キャッシュ
    std::vector<Eigen::Vector3d> active_path_3d_;
    std::vector<Eigen::Vector2d> active_path_2d_;
    std::optional<ext::GridMap> latest_grid_map_;
    bool goal_changed_ = false;
    std::chrono::steady_clock::time_point last_replan_time_{};
    std::chrono::steady_clock::time_point last_path_pub_time_{};
    // log
    std::shared_ptr<spdlog::logger> logger_;
    // timer
    rclcpp::TimerBase::SharedPtr timer_;
    // tf
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener listener_;
    // subscriber
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr map_cloud_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    // cached point clouds (MAP_FRAME)
    std::mutex cloud_mutex_;
    std::shared_ptr<const std::vector<Eigen::Vector3f>> cached_map_points_;
    std::shared_ptr<const std::vector<Eigen::Vector3f>> cached_scan_points_;
    std::chrono::steady_clock::time_point last_terrain_build_{};
    // publisher
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr calc_time_pub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr terrain_cost_map_pub_;
    // service
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr reset_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr end_srv_;
    // planner
    std::shared_ptr<planner::GridPathPlanner> planner_;
    std::shared_ptr<planner::TerrainAStar> terrain_planner_;
    std::shared_ptr<mpc_terrain::TerrainMap25D> terrain_map_;
    std::mutex terrain_mutex_;

    std::optional<Eigen::Vector3d> end_;

    static double path_length_2d(const std::vector<Eigen::Vector2d>& path) {
      double len = 0.0;
      for (size_t i = 0; i + 1 < path.size(); ++i) {
        len += (path[i + 1] - path[i]).norm();
      }
      return len;
    }

    bool evaluate_path_2d(const std::vector<Eigen::Vector2d>& path, const Eigen::Vector2d& robot_xy, double max_dev, double& rem_len) const {
      rem_len = std::numeric_limits<double>::infinity();
      if (path.size() < 2) return false;
      size_t near_idx = 0;
      double min_d    = std::numeric_limits<double>::infinity();
      for (size_t i = 0; i < path.size(); ++i) {
        const double d = (path[i] - robot_xy).norm();
        if (d < min_d) {
          min_d    = d;
          near_idx = i;
        }
      }
      if (min_d > max_dev) return false;
      double len = 0.0;
      for (size_t i = near_idx; i + 1 < path.size(); ++i) {
        len += (path[i + 1] - path[i]).norm();
        if (latest_grid_map_) {
          const auto& gm             = latest_grid_map_.value();
          const Eigen::Vector2d gpos = gm.get_grid_pos(path[i + 1].x(), path[i + 1].y());
          if (0 <= gpos.x() && gpos.x() < static_cast<double>(gm.col()) && 0 <= gpos.y() && gpos.y() < static_cast<double>(gm.row())) {
            if (gm.is_wall(gpos) || gm.at(gpos) >= 85) return false;
          }
        }
      }
      rem_len = len;
      return true;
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

    nav_msgs::msg::Path make_path(const std::vector<Eigen::Vector2d>& path) {
      nav_msgs::msg::Path path_msg;
      const auto header = ros2_utils::make_header(MAP_FRAME, rclcpp::Clock().now());
      path_msg.header   = header;
      path_msg.poses.reserve(path.size());
      for (const Eigen::Vector2d& p : path) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header          = header;
        pose.pose.position.x = p.x();
        pose.pose.position.y = p.y();
        pose.pose.position.z = 0.0;
        pose.pose.orientation.w = 1.0;
        path_msg.poses.push_back(pose);
      }
      return path_msg;
    }

    nav_msgs::msg::Path make_path_3d(const std::vector<Eigen::Vector3d>& path) {
      nav_msgs::msg::Path path_msg;
      const auto header = ros2_utils::make_header(MAP_FRAME, rclcpp::Clock().now());
      path_msg.header   = header;
      path_msg.poses.reserve(path.size());
      for (size_t i = 0; i < path.size(); ++i) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header          = header;
        pose.pose.position.x = path[i].x();
        pose.pose.position.y = path[i].y();
        pose.pose.position.z = path[i].z();

        double yaw   = 0.0;
        double pitch = 0.0;
        if (i + 1 < path.size()) {
          const Eigen::Vector3d d = path[i + 1] - path[i];
          const double dh         = std::hypot(d.x(), d.y());
          if (dh > 1e-6) {
            yaw   = std::atan2(d.y(), d.x());
            pitch = -std::atan2(d.z(), dh);
          }
        } else if (i > 0) {
          const Eigen::Vector3d d = path[i] - path[i - 1];
          const double dh         = std::hypot(d.x(), d.y());
          if (dh > 1e-6) {
            yaw   = std::atan2(d.y(), d.x());
            pitch = -std::atan2(d.z(), dh);
          }
        }
        tf2::Quaternion q;
        q.setRPY(0.0, pitch, yaw);
        pose.pose.orientation = tf2::toMsg(q);
        path_msg.poses.push_back(pose);
      }
      return path_msg;
    }
  };

} // namespace mpc_navigation
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(mpc_navigation::GlobalPathPlanning)
