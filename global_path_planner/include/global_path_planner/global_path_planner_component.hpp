#pragma once
#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>
// spdlog
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>
// ros2
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
// extension node
#include "extension_node/extension_node.hpp"
// common_utils (for ros2_utils)
#define USE_ROS2
#include "common_utils/common_utils.hpp"
// pure C++ core + ROS adapters
#include "mpc_navigation/core/global_planner/global_planner_core.hpp"
#include "mpc_navigation/ros/footprint_ros_param.hpp"
#include "mpc_navigation/ros/terrain_ros_adapter.hpp"

using namespace std::chrono_literals;
namespace mpc_navigation {

  /**
   * @brief Thin ROS 2 interface adapter around mpc_nav_core::GlobalPlannerCore.
   */
  class GlobalPathPlanning : public ext_rclcpp::ExtensionNode {
  public:
    /**
     * @brief Construct a GlobalPathPlanning node with the given ROS 2 node options
     * @param options ROS 2 node options for component composition
     */
    GlobalPathPlanning(const rclcpp::NodeOptions& options) : GlobalPathPlanning("", options) {}
    /**
     * @brief Construct a GlobalPathPlanning node with an optional namespace and ROS 2 node options
     * @param name_space Namespace for the ROS 2 node
     * @param options ROS 2 node options
     */
    GlobalPathPlanning(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("global_path_planner_node", name_space, options), tf_buffer_(get_clock()), listener_(tf_buffer_) {
      RCLCPP_INFO(this->get_logger(), "start global_path_planner_node");
      // topics
      std::string MAP_TOPIC        = param<std::string>("global_path_planner.topic_name.map", "/map");
      std::string CLOUD_TOPIC      = param<std::string>("global_path_planner.topic_name.pointcloud", "/scan_matcher/out_points");
      std::string MAP_CLOUD_TOPIC  = param<std::string>("global_path_planner.topic_name.map_pointcloud", "/map_builder/global_map");
      std::string GLOBALPATH_TOPIC = param<std::string>("global_path_planner.topic_name.global_path", "global_path_planning/path");
      std::string TARGET_TOPIC     = param<std::string>("global_path_planner.topic_name.target", "/goal_pose");
      std::string RESET_SRV        = param<std::string>("global_path_planner.service_name.reset", "/global_path_planning/reset");
      // frames
      MAP_FRAME   = param<std::string>("global_path_planner.tf_frame.map_frame", "map");
      ROBOT_FRAME = param<std::string>("global_path_planner.tf_frame.robot_frame", "base_link");
      // core config
      PLANNING_PERIOD = param<double>("global_path_planner.planning_period", 0.2);
      mpc_nav_core::GlobalPlannerConfig core_cfg;
      core_cfg.replan_period           = param<double>("global_path_planner.replan_period", 1.5);
      core_cfg.replan_hysteresis_ratio = param<double>("global_path_planner.replan_hysteresis_ratio", 0.15);
      core_cfg.path_deviation_thresh   = param<double>("global_path_planner.path_deviation_threshold", 0.8);
      core_cfg.goal_change_thresh      = param<double>("global_path_planner.goal_change_threshold", 0.10);
      core_cfg.smooth_path             = param<bool>("global_path_planner.smooth_path", true);
      core_cfg.use_3d_map              = param<bool>("global_path_planner.use_3d_map", false);
      core_cfg.planner_2d              = param<std::string>("global_path_planner.path_planner", "a_star");
      core_cfg.extension_a_star_weight = param<double>("global_path_planner.extension_a_star.weight", 0.04);
      core_cfg.time_out_sec            = param<double>("global_path_planner.time_out", 2.0);
      USE_3D_MAP                       = core_cfg.use_3d_map;

      std::string LOG_LEVEL_STR = param<std::string>("global_path_planner.log_level", "DEBUG");
      logger_                   = init_logger("global_path_planner_node", LOG_LEVEL_STR);

      if (USE_3D_MAP) {
        terrain_config_.resolution             = param<double>("global_path_planner.terrain.resolution", 0.15);
        terrain_config_.width                  = param<double>("global_path_planner.terrain.width", 0.0);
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
        core_cfg.aerial_mode                   = terrain_config_.aerial_mode;
        core_cfg.terrain_cost_weight           = param<double>("global_path_planner.terrain.cost_weight", 5.0);
        core_cfg.terrain_slope_weight          = param<double>("global_path_planner.terrain.slope_weight", 0.5);
      }

      try {
        core_ = std::make_unique<mpc_nav_core::GlobalPlannerCore>(core_cfg);
      } catch (const std::invalid_argument& e) {
        RCLCPP_ERROR(get_logger(), "Nonexistent path planner algorithm: %s", e.what());
        return;
      }
      core_->set_timer([this]() { return now().seconds(); });

      if (USE_3D_MAP) {
        RCLCPP_INFO(get_logger(), "2.5D TerrainAStar enabled (scan_cloud=%s, map_cloud=%s, res=%.2f, max_slope=%.1f deg)", CLOUD_TOPIC.c_str(),
                    MAP_CLOUD_TOPIC.empty() ? "(disabled)" : MAP_CLOUD_TOPIC.c_str(), terrain_config_.resolution, terrain_config_.max_slope_deg);
      } else {
        RCLCPP_INFO(get_logger(), "path planner: %s", core_cfg.planner_2d.c_str());
      }

      // publishers
      path_pub_      = this->create_publisher<nav_msgs::msg::Path>(GLOBALPATH_TOPIC, rclcpp::QoS(10).reliable());
      calc_time_pub_ = create_publisher<std_msgs::msg::Float32>("global_path_planning/calc_time", rclcpp::QoS(10));
      if (USE_3D_MAP) {
        rclcpp::PublisherOptions pub_opts;
        pub_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
        terrain_cost_map_pub_ =
            create_publisher<nav_msgs::msg::OccupancyGrid>("global_path_planning/terrain_cost_map", rclcpp::QoS(1).transient_local(), pub_opts);
      }

      // subscribers
      goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
          TARGET_TOPIC, rclcpp::QoS(10), [&](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(core_mutex_);
            core_->set_goal(Eigen::Vector3d(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z));
          });

      if (USE_3D_MAP) {
        const double terrain_update_period = param<double>("global_path_planner.terrain.update_period", 0.5);
        auto rebuild_fused_terrain         = [this, terrain_update_period](bool force_rebuild) {
          const auto now_tp = std::chrono::steady_clock::now();
          bool has_goal_or_no_map = false;
          {
            std::lock_guard<std::mutex> lock(core_mutex_);
            has_goal_or_no_map = core_->has_goal() || !core_->terrain_map();
          }
          const double min_period = has_goal_or_no_map ? terrain_update_period : std::max(terrain_update_period, 1.0);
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

          auto terrain_map = std::make_shared<mpc_nav_core::TerrainMap25D>(terrain_config_);
          terrain_map->build_from_point_sets(map_pts.get(), scan_pts.get(), center.x(), center.y(), center.z(), center_yaw);
          {
            std::lock_guard<std::mutex> lock(core_mutex_);
            core_->set_terrain_map(terrain_map);
          }
          if (terrain_cost_map_pub_ && terrain_cost_map_pub_->get_subscription_count() > 0) {
            terrain_cost_map_pub_->publish(mpc_terrain::to_occupancy_grid(*terrain_map, ros2_utils::make_header(MAP_FRAME, now()), center.z()));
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
          return std::make_shared<std::vector<Eigen::Vector3f>>(mpc_terrain::extract_points_from_pointcloud2(msg, tf_ptr));
        };

        const bool is_latched_scan = (CLOUD_TOPIC.find("global_map") != std::string::npos);
        const auto scan_qos        = is_latched_scan ? rclcpp::QoS(1).transient_local().reliable() : rclcpp::QoS(5).best_effort();
        rclcpp::SubscriptionOptions scan_sub_opts;
        if (is_latched_scan) scan_sub_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
        cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            CLOUD_TOPIC, scan_qos,
            [this, extract_to_map, rebuild_fused_terrain, terrain_update_period](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
              const auto now_tp = std::chrono::steady_clock::now();
              bool has_goal_or_no_map = false;
              {
                std::lock_guard<std::mutex> lock(core_mutex_);
                has_goal_or_no_map = core_->has_goal() || !core_->terrain_map();
              }
              const double min_period = has_goal_or_no_map ? terrain_update_period : std::max(terrain_update_period, 1.0);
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
              std::lock_guard<std::mutex> lock(core_mutex_);
              core_->set_grid_map(mpc_terrain::from_occupancy_grid(*msg));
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
          const auto& tf  = map_to_base_link.value().transform;
          start           = Eigen::Vector3d(tf.translation.x, tf.translation.y, tf.translation.z);
          last_robot_pos_ = start;
        }

        const double steady_now = std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
        mpc_nav_core::GlobalPlanResult res;
        {
          std::lock_guard<std::mutex> lock(core_mutex_);
          if (!core_->has_goal()) return;
          res = core_->plan(start, steady_now);
        }

        if (res.updated) {
          calc_time_pub_->publish(ros2_utils::make_float32(static_cast<float>(res.calc_time_sec)));
        }
        if (res.updated || res.should_republish) {
          if (res.is_3d && !res.waypoints_3d.empty()) {
            path_pub_->publish(make_path_3d(res.waypoints_3d));
          } else if (!res.is_3d && !res.path_2d.empty()) {
            path_pub_->publish(make_path_2d(res.path_2d));
          }
        }
      });

      reset_srv_ = create_service<std_srvs::srv::SetBool>(
          RESET_SRV, [&](const std_srvs::srv::SetBool::Request::SharedPtr req, const std_srvs::srv::SetBool::Response::SharedPtr res) {
            res->success = true;
            res->message = req->data ? "planner reset!" : " ";
            if (req->data) {
              std::lock_guard<std::mutex> lock(core_mutex_);
              core_->reset();
              RCLCPP_INFO(get_logger(), "planner reset!");
            }
          });
      end_srv_ = create_service<std_srvs::srv::Trigger>(
          "/mpc_nav/global_path_planning/end",
          [&](const std_srvs::srv::Trigger::Request::SharedPtr req, const std_srvs::srv::Trigger::Response::SharedPtr res) {
            (void)req;
            res->success = true;
            res->message = "global_path_planning stop!";
            {
              std::lock_guard<std::mutex> lock(core_mutex_);
              core_->reset();
            }
            RCLCPP_INFO(get_logger(), "global_path_planning end!");
          });
    }

  private:
    std::string MAP_FRAME;
    std::string ROBOT_FRAME;
    double PLANNING_PERIOD = 0.2;
    bool USE_3D_MAP        = false;
    mpc_nav_core::TerrainMapConfig terrain_config_;
    Eigen::Vector3d last_robot_pos_ = Eigen::Vector3d::Zero();
    double last_robot_yaw_          = 0.0;

    std::mutex core_mutex_;
    std::unique_ptr<mpc_nav_core::GlobalPlannerCore> core_;

    std::shared_ptr<spdlog::logger> logger_;
    rclcpp::TimerBase::SharedPtr timer_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener listener_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr map_cloud_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    std::mutex cloud_mutex_;
    std::shared_ptr<const std::vector<Eigen::Vector3f>> cached_map_points_;
    std::shared_ptr<const std::vector<Eigen::Vector3f>> cached_scan_points_;
    std::chrono::steady_clock::time_point last_terrain_build_{};
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr calc_time_pub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr terrain_cost_map_pub_;
    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr reset_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr end_srv_;

    /**
     * @brief Parse a log level name string into a spdlog level enumeration
     * @param level_str Case-insensitive log level name (e.g., DEBUG, INFO, WARN)
     * @return Corresponding spdlog log level, defaulting to spdlog::level::info
     */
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

    /**
     * @brief Retrieve or create a named spdlog console logger and set its verbosity level
     * @param name Logger identifier
     * @param level_str Desired log level name string
     * @return Shared pointer to the configured spdlog logger
     */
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

    /**
     * @brief Convert a 2D global path into a ROS nav_msgs::msg::Path message
     * @param path Sequence of 2D world-frame positions
     * @return Constructed ROS Path message in the map frame
     */
    nav_msgs::msg::Path make_path_2d(const std::vector<Eigen::Vector2d>& path) {
      nav_msgs::msg::Path path_msg;
      const auto header = ros2_utils::make_header(MAP_FRAME, rclcpp::Clock().now());
      path_msg.header   = header;
      path_msg.poses.reserve(path.size());
      for (const Eigen::Vector2d& p : path) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header             = header;
        pose.pose.position.x    = p.x();
        pose.pose.position.y    = p.y();
        pose.pose.position.z    = 0.0;
        pose.pose.orientation.w = 1.0;
        path_msg.poses.push_back(pose);
      }
      return path_msg;
    }

    /**
     * @brief Convert 3D terrain waypoints with pitch and yaw into a ROS nav_msgs::msg::Path message
     * @param waypoints Sequence of 3D waypoints with position, pitch, and yaw
     * @return Constructed ROS Path message in the map frame
     */
    nav_msgs::msg::Path make_path_3d(const std::vector<mpc_nav_core::PathWaypoint3D>& waypoints) {
      nav_msgs::msg::Path path_msg;
      const auto header = ros2_utils::make_header(MAP_FRAME, rclcpp::Clock().now());
      path_msg.header   = header;
      path_msg.poses.reserve(waypoints.size());
      for (const auto& wp : waypoints) {
        geometry_msgs::msg::PoseStamped pose;
        pose.header          = header;
        pose.pose.position.x = wp.position.x();
        pose.pose.position.y = wp.position.y();
        pose.pose.position.z = wp.position.z();
        tf2::Quaternion q;
        q.setRPY(0.0, wp.pitch, wp.yaw);
        pose.pose.orientation = tf2::toMsg(q);
        path_msg.poses.push_back(pose);
      }
      return path_msg;
    }
  };

} // namespace mpc_navigation
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(mpc_navigation::GlobalPathPlanning)
