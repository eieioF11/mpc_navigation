#pragma once

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <iomanip>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <thread>
#include <unordered_map>
#include <vector>

#include <Eigen/Dense>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rcl_interfaces/msg/log.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/version.h>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
#include <mpc_msgs/msg/control_command.hpp>

#include <tf2/utils.h>
#include <tf2_eigen/tf2_eigen.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include "extension_node/extension_node.hpp"
#include "mpc_navigation/viewer/web_viewer_plugins.hpp"
#include "mpc_navigation/viewer/web_viewer_server.hpp"
#include "mpc_navigation/viewer/web_viewer_system.hpp"
#include "mpc_navigation/ros/footprint_ros_param.hpp"
#include "mpc_navigation/ros/terrain_ros_adapter.hpp"

namespace mpc_navigation {

  class WebViewer : public ext_rclcpp::ExtensionNode {
  public:
    /**
     * @brief Construct a WebViewer component node with ROS 2 node options
     * @param options ROS 2 node options
     */
    WebViewer(const rclcpp::NodeOptions& options) : WebViewer("", options) {}

    /**
     * @brief Construct a WebViewer component node, load parameters, initialize ROS interfaces, and start the HTTP/WebSocket server
     * @param name_space Namespace for the ROS 2 node
     * @param options ROS 2 node options
     */
    WebViewer(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("web_viewer", name_space, options) {
      RCLCPP_INFO(this->get_logger(), "Starting mpc_navigation Web Viewer Component...");

      web_server_config_t server_cfg;
      server_cfg.host     = param<std::string>("web_viewer.host", "0.0.0.0");
      server_cfg.port     = static_cast<uint16_t>(param<int>("web_viewer.port", 8081));
      server_cfg.web_root = param<std::string>("web_viewer.web_root", "");
      server_cfg.app_name = "mpc_navigation";
      server_port_        = server_cfg.port;

      std::string pkg_share_dir;
      try {
        pkg_share_dir = ament_index_cpp::get_package_share_directory("mpc_navigation");
      } catch (const std::exception& e) {
        RCLCPP_WARN(this->get_logger(), "Failed to resolve mpc_navigation share dir (%s).", e.what());
      }

      if (server_cfg.web_root.empty()) {
        server_cfg.web_root = pkg_share_dir.empty() ? "web" : (pkg_share_dir + "/web");
      }

      custom_launch_dir_ = param<std::string>("web_viewer.launch_dir", "");
      custom_config_dir_ = param<std::string>("web_viewer.config_dir", "");
      if (!pkg_share_dir.empty()) {
        default_launch_dir_ = pkg_share_dir + "/launch";
        default_config_dir_ = pkg_share_dir + "/config";
      }

      default_rosbag_dir_   = param<std::string>("web_viewer.default_rosbag_dir", "~/rosbag");
      active_rosbag_dir_    = default_rosbag_dir_;
      default_data_log_dir_ = resolveDefaultDataLogDir(param<std::string>("web_viewer.default_data_log_dir", ""), pkg_share_dir);
      active_data_log_dir_  = default_data_log_dir_;
      shutdown_command_     = param<std::string>("web_viewer.shutdown_command", "");
      plugins_config_path_  = resolvePluginsConfigPath(param<std::string>("web_viewer.plugins_config", ""));

      map_frame_id_  = param<std::string>("web_viewer.map_frame_id", "map");
      odom_frame_id_ = param<std::string>("web_viewer.odom_frame_id", "odom");
      base_frame_id_ = param<std::string>("web_viewer.base_frame_id", "base_link");

      // トピック設定
      std::string pointcloud_topic     = param<std::string>("web_viewer.topic_name.pointcloud", "/scan_matcher/out_points");
      std::string map_pointcloud_topic = param<std::string>("web_viewer.topic_name.map_pointcloud", "/map_builder/global_map");
      std::string grid_map_topic       = param<std::string>("web_viewer.topic_name.grid_map", "/global_path_planning/terrain_cost_map");
      std::string global_path_topic = param<std::string>("web_viewer.topic_name.global_path", "/global_path_planning/path");
      std::string opti_path_topic   = param<std::string>("web_viewer.topic_name.opti_path", "/mpc/opti_path");
      std::string sample_path_topic = param<std::string>("web_viewer.topic_name.sample_path", "/mpc/sample_path");
      goal_topic_                   = param<std::string>("web_viewer.topic_name.goal", "/goal_pose");
      std::string sub_goal_topic    = param<std::string>("web_viewer.topic_name.sub_goal", "/mpc_nav/sub_goal");
      std::string odom_topic        = param<std::string>("web_viewer.topic_name.odom", "/odom");
      std::string nav_status_topic  = param<std::string>("web_viewer.topic_name.nav_status", "/mpc_nav/nav_status");
      std::string solve_time_topic  = param<std::string>("web_viewer.topic_name.solve_time", "/mpc_nav/solve_time");
      std::string control_cmd_topic = param<std::string>("web_viewer.topic_name.control_command", "/mpc_nav/control_command");
      auto_cmd_vel_topic_           = param<std::string>("web_viewer.topic_name.auto_cmd_vel", "/auto/cmd_vel");
      manual_cmd_vel_topic_         = param<std::string>("web_viewer.topic_name.manual_cmd_vel", "/manual/cmd_vel");
      twist_switch_topic_           = param<std::string>("web_viewer.topic_name.twist_switch", "/twist_bridge/switch");
      twist_ems_service_            = param<std::string>("web_viewer.topic_name.twist_ems", "/twist_bridge/ems");
      active_twist_source_          = auto_cmd_vel_topic_;

      // 3D TerrainMap25D 設定
      enable_terrain_map_               = param<bool>("web_viewer.terrain.enable", true);
      terrain_config_.resolution        = param<double>("web_viewer.terrain.resolution", 0.15);
      terrain_config_.width             = param<double>("web_viewer.terrain.width", 20.0);
      terrain_config_.height            = param<double>("web_viewer.terrain.height", 20.0);
      terrain_config_.robot_height      = param<double>("web_viewer.terrain.robot_height", 0.8);
      terrain_config_.ground_clearance  = param<double>("web_viewer.terrain.ground_clearance", 0.12);
      terrain_config_.max_step_height   = param<double>("web_viewer.terrain.max_step_height", 0.15);
      terrain_config_.max_slope_deg     = param<double>("web_viewer.terrain.max_slope_deg", 25.0);
      terrain_config_.inflation_radius  = param<double>("web_viewer.terrain.inflation_radius", 0.35);
      terrain_config_.slope_cost_weight = param<double>("web_viewer.terrain.slope_cost_weight", 0.15);
      terrain_config_.unknown_cost      = param<double>("web_viewer.terrain.unknown_cost", 0.0);
      terrain_config_.z_window_below         = param<double>("web_viewer.terrain.z_window_below", 2.0);
      terrain_config_.z_window_above         = param<double>("web_viewer.terrain.z_window_above", 2.5);
      terrain_config_.aerial_mode            = param<bool>("web_viewer.terrain.aerial_mode", false);
      terrain_config_.aerial_clearance_below = param<double>("web_viewer.terrain.aerial_clearance_below", 0.35);
      terrain_config_.aerial_clearance_above = param<double>("web_viewer.terrain.aerial_clearance_above", 0.35);
      terrain_config_.planar_mode            = param<bool>("web_viewer.terrain.planar_mode", false);

      // ロボットフットプリント設定 (Polygon / Circle, base_link 基準 [m])
      terrain_config_.footprint = mpc_terrain::load_footprint_from_node(*this, "web_viewer.robot_footprint");

      // 手動操作ジョイスティック設定 (/manual/cmd_vel)
      manual_max_vx_      = std::max(0.05, param<double>("web_viewer.manual_control.max_vx", 0.6));
      manual_max_vy_      = std::max(0.05, param<double>("web_viewer.manual_control.max_vy", 0.4));
      manual_max_vz_      = std::max(0.05, param<double>("web_viewer.manual_control.max_vz", 0.6));
      manual_max_w_       = std::max(0.05, param<double>("web_viewer.manual_control.max_w", 1.2));
      manual_holonomic_   = param<bool>("web_viewer.manual_control.holonomic", false) || terrain_config_.aerial_mode;
      manual_timeout_sec_ = std::max(0.1, param<double>("web_viewer.manual_control.timeout_sec", 0.5));

      max_cloud_points_ = static_cast<size_t>(param<int>("web_viewer.max_cloud_points", 100000));
      max_sample_paths_ = static_cast<size_t>(param<int>("web_viewer.max_sample_paths", 250));

      double pose_rate_hz    = param<double>("web_viewer.pose_publish_rate", 20.0);
      double cloud_rate_hz   = param<double>("web_viewer.cloud_rate", 5.0);
      double terrain_rate_hz = param<double>("web_viewer.terrain_rate", 2.0);
      double sample_rate_hz  = param<double>("web_viewer.sample_path_rate", 10.0);
      cloud_min_period_      = (cloud_rate_hz > 0.0) ? (1.0 / cloud_rate_hz) : 0.0;
      terrain_min_period_    = (terrain_rate_hz > 0.0) ? (1.0 / terrain_rate_hz) : 0.0;
      sample_min_period_     = (sample_rate_hz > 0.0) ? (1.0 / sample_rate_hz) : 0.0;

      tf_buffer_   = std::make_unique<tf2_ros::Buffer>(this->get_clock());
      tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

      server_ = std::make_unique<WebViewerServer>(server_cfg);
      server_->setInfoLogger([this](const std::string& msg) { RCLCPP_INFO(this->get_logger(), "%s", msg.c_str()); });
      server_->setWarnLogger([this](const std::string& msg) { RCLCPP_WARN(this->get_logger(), "%s", msg.c_str()); });

      // Goal publisher & navigation service clients (twist_ems_cli_ in dedicated reentrant group for instant E-STOP response)
      twist_cb_group_   = this->create_callback_group(rclcpp::CallbackGroupType::Reentrant);
      goal_pub_         = this->create_publisher<geometry_msgs::msg::PoseStamped>(goal_topic_, rclcpp::QoS(10));
      manual_cmd_pub_   = this->create_publisher<geometry_msgs::msg::Twist>(manual_cmd_vel_topic_, rclcpp::QoS(10));
      twist_switch_pub_ = this->create_publisher<std_msgs::msg::String>(twist_switch_topic_, rclcpp::QoS(10));
#if RCLCPP_VERSION_GTE(21, 0, 0)
      twist_ems_cli_    = this->create_client<std_srvs::srv::SetBool>(twist_ems_service_, rclcpp::ServicesQoS(), twist_cb_group_);
#else
      twist_ems_cli_    = this->create_client<std_srvs::srv::SetBool>(twist_ems_service_, rmw_qos_profile_services_default, twist_cb_group_);
#endif
      planner_end_cli_  = this->create_client<std_srvs::srv::Trigger>("/planner/end");
      planner_rst_cli_  = this->create_client<std_srvs::srv::SetBool>("/planner/reset");
      set_param_cli_    = this->create_client<rcl_interfaces::srv::SetParameters>("/mpc_path_planner_node/set_parameters");

      // Load runtime plugins dynamically from plugins.json (fallback to built-in defaults)
      reloadPluginsFromManifest();

      // 子プロセス (ros2 launch / ros2 bag) の出力をブラウザの Logs タブへ転送
      nav_proc_.setOutputCallback([this](const std::string& line) {
        if (shutting_down_ || !server_) return;
        std::string lvl = (line.find("ERROR") != std::string::npos || line.find("error:") != std::string::npos) ? "ERROR"
                        : (line.find("WARN") != std::string::npos)                                              ? "WARN"
                                                                                                                : "INFO";
        server_->pushLog({lvl, "nav_launch", line});
      });
      rosbag_proc_.setOutputCallback([this](const std::string& line) {
        if (shutting_down_ || !server_) return;
        std::string lvl = (line.find("ERROR") != std::string::npos || line.find("error:") != std::string::npos) ? "ERROR"
                        : (line.find("WARN") != std::string::npos)                                              ? "WARN"
                                                                                                                : "INFO";
        server_->pushLog({lvl, "rosbag_record", line});
      });

      registerNavigationActions();
      registerPluginActions();
      registerSystemActions();
      registerDataLogHttpRoutes();
      registerPluginHttpRoutes();

      // Subscribers
      cloud_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
          pointcloud_topic, rclcpp::QoS(5).best_effort(), std::bind(&WebViewer::pointCloudCallback, this, std::placeholders::_1));

      if (!map_pointcloud_topic.empty() && map_pointcloud_topic != pointcloud_topic) {
        rclcpp::SubscriptionOptions latched_sub_opts;
        latched_sub_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
        map_cloud_sub_                          = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            map_pointcloud_topic, rclcpp::QoS(1).transient_local().reliable(),
            std::bind(&WebViewer::mapPointCloudCallback, this, std::placeholders::_1), latched_sub_opts);
      }

      {
        rclcpp::SubscriptionOptions grid_sub_opts;
        grid_sub_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
        grid_map_sub_                        = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
            grid_map_topic, rclcpp::QoS(1).transient_local(), std::bind(&WebViewer::gridMapCallback, this, std::placeholders::_1), grid_sub_opts);
      }

      global_path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
          global_path_topic, rclcpp::QoS(10), std::bind(&WebViewer::globalPathCallback, this, std::placeholders::_1));

      opti_path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
          opti_path_topic, rclcpp::QoS(10), std::bind(&WebViewer::optiPathCallback, this, std::placeholders::_1));

      sample_path_sub_ = this->create_subscription<visualization_msgs::msg::MarkerArray>(
          sample_path_topic, rclcpp::QoS(5), std::bind(&WebViewer::samplePathCallback, this, std::placeholders::_1));

      goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
          goal_topic_, rclcpp::QoS(10), [&](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(nav_mtx_);
            goal_pose_ = Eigen::Vector4d(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z, tf2::getYaw(msg->pose.orientation));
          });

      sub_goal_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
          sub_goal_topic, rclcpp::QoS(10), [&](const geometry_msgs::msg::PoseStamped::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(nav_mtx_);
            sub_goal_pose_ =
                Eigen::Vector4d(msg->pose.position.x, msg->pose.position.y, msg->pose.position.z, tf2::getYaw(msg->pose.orientation));
          });

      odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
          odom_topic, rclcpp::QoS(10), [&](const nav_msgs::msg::Odometry::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(nav_mtx_);
            odom_vx_ = msg->twist.twist.linear.x;
            odom_vy_ = msg->twist.twist.linear.y;
            odom_w_  = msg->twist.twist.angular.z;
          });

      nav_status_sub_ = this->create_subscription<std_msgs::msg::String>(
          nav_status_topic, rclcpp::QoS(5), [&](const std_msgs::msg::String::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(nav_mtx_);
            nav_status_ = msg->data;
            if (msg->data == "reset" || msg->data == "end") {
              goal_pose_       = std::nullopt;
              sub_goal_pose_   = std::nullopt;
              horizon_enabled_ = false;
              horizon_vx_.clear();
              horizon_vy_.clear();
              horizon_w_.clear();
            }
          });

      solve_time_sub_ = this->create_subscription<std_msgs::msg::Float32>(
          solve_time_topic, rclcpp::QoS(10), [&](const std_msgs::msg::Float32::SharedPtr msg) {
            solve_time_ms_.store(msg->data * 1000.0f);
          });

      control_cmd_sub_ = this->create_subscription<mpc_msgs::msg::ControlCommand>(
          control_cmd_topic, rclcpp::QoS(10).reliable(), [&](const mpc_msgs::msg::ControlCommand::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(nav_mtx_);
            horizon_enabled_   = msg->control_params.control_enabled;
            horizon_holonomic_ = msg->control_params.holonomic;
            horizon_dt_        = (msg->control_params.dt > 1e-4) ? msg->control_params.dt : 0.1;
            const auto& tw     = msg->optimal_twists.twists;
            if (!horizon_enabled_ || tw.empty()) {
              horizon_vx_.clear();
              horizon_vy_.clear();
              horizon_w_.clear();
              return;
            }
            const size_t n = tw.size();
            horizon_vx_.resize(n);
            horizon_vy_.resize(n);
            horizon_w_.resize(n);
            for (size_t i = 0; i < n; ++i) {
              horizon_vx_[i] = static_cast<float>(tw[i].twist.linear.x);
              horizon_vy_[i] = static_cast<float>(tw[i].twist.linear.y);
              horizon_w_[i]  = static_cast<float>(tw[i].twist.angular.z);
            }
          });

      rosout_sub_ = this->create_subscription<rcl_interfaces::msg::Log>(
          "/rosout", rclcpp::QoS(50), std::bind(&WebViewer::rosoutCallback, this, std::placeholders::_1));

      {
        rclcpp::SubscriptionOptions dlog_sub_opts;
        dlog_sub_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
        data_log_topic_sub_                  = this->create_subscription<std_msgs::msg::String>(
            "/data_logger/log", rclcpp::QoS(50).reliable(),
            [this](const std_msgs::msg::String::SharedPtr msg) {
              const std::string& raw = msg->data;
              auto bar1              = raw.find('|');
              if (bar1 == std::string::npos || bar1 == 0) return;
              auto bar2 = raw.find('|', bar1 + 1);
              if (bar2 == std::string::npos) return;

              std::string base = std::filesystem::path(raw.substr(0, bar1)).filename().string();
              if (!isSafeChildName(base)) return;
              std::string fname   = base + ".csv";
              std::string headers = raw.substr(bar1 + 1, bar2 - bar1 - 1);
              std::string data    = raw.substr(bar2 + 1);

              auto now_sc   = std::chrono::steady_clock::now();
              auto ros_now  = this->now();
              std::lock_guard<std::mutex> lock(data_log_live_mtx_);
              if (!data_log_stream_started_) {
                data_log_stream_started_    = true;
                data_log_stream_start_ros_  = ros_now;
                data_log_stream_start_wall_ = now_sc;
              }
              double t_sec = 0.0;
              if (ros_now.nanoseconds() > 0 && data_log_stream_start_ros_.nanoseconds() > 0) {
                t_sec = (ros_now - data_log_stream_start_ros_).seconds();
                if (t_sec < -1.0) {
                  data_log_stream_start_ros_ = ros_now;
                  t_sec                      = 0.0;
                }
              } else {
                t_sec = std::chrono::duration<double>(now_sc - data_log_stream_start_wall_).count();
              }

              last_data_log_rx_time_        = now_sc;
              active_data_log_files_[fname] = now_sc;

              if (server_ && server_->clientCount() > 0) {
                auto& batch   = pending_stream_batches_[fname];
                batch.headers = "time_stamp," + headers;
                std::ostringstream row_ss;
                row_ss << std::fixed << std::setprecision(4) << t_sec << ',' << data;
                if (batch.rows.size() >= 500) {
                  batch.rows.erase(batch.rows.begin());
                }
                batch.rows.push_back(row_ss.str());
              }
            },
            dlog_sub_opts);
      }

      {
        rclcpp::SubscriptionOptions twist_sub_opts;
        twist_sub_opts.callback_group         = twist_cb_group_;
        twist_sub_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;

        twist_switch_sub_ = this->create_subscription<std_msgs::msg::String>(
            twist_switch_topic_, rclcpp::QoS(10),
            [this](const std_msgs::msg::String::SharedPtr msg) {
              if (msg->data.empty()) return;
              std::lock_guard<std::mutex> lock(nav_mtx_);
              active_twist_source_ = msg->data;
            },
            twist_sub_opts);

        twist_ems_state_sub_ = this->create_subscription<std_msgs::msg::Bool>(
            "/twist_bridge/ems_state", rclcpp::QoS(1).transient_local().reliable(),
            [this](const std_msgs::msg::Bool::SharedPtr msg) {
              std::lock_guard<std::mutex> lock(nav_mtx_);
              ems_active_ = msg->data;
              if (ems_active_) manual_cmd_active_ = false;
            },
            twist_sub_opts);

        twist_current_topic_sub_ = this->create_subscription<std_msgs::msg::String>(
            "/twist_bridge/current_topic", rclcpp::QoS(1).transient_local().reliable(),
            [this](const std_msgs::msg::String::SharedPtr msg) {
              if (msg->data.empty()) return;
              std::lock_guard<std::mutex> lock(nav_mtx_);
              active_twist_source_ = msg->data;
            },
            twist_sub_opts);

        auto is_nonzero_twist = [](const geometry_msgs::msg::Twist& t) {
          constexpr double kEps = 1e-3;
          return std::abs(t.linear.x) > kEps || std::abs(t.linear.y) > kEps || std::abs(t.linear.z) > kEps ||
                 std::abs(t.angular.x) > kEps || std::abs(t.angular.y) > kEps || std::abs(t.angular.z) > kEps;
        };

        auto_cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            auto_cmd_vel_topic_, rclcpp::QoS(10),
            [this, is_nonzero_twist](const geometry_msgs::msg::Twist::SharedPtr msg) {
              std::lock_guard<std::mutex> lock(nav_mtx_);
              last_auto_cmd_time_ = std::chrono::steady_clock::now();
              auto_cmd_vx_        = msg->linear.x;
              auto_cmd_vy_        = msg->linear.y;
              auto_cmd_vz_        = msg->linear.z;
              auto_cmd_w_         = msg->angular.z;
              auto_cmd_nonzero_   = is_nonzero_twist(*msg);
            },
            twist_sub_opts);

        manual_cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
            manual_cmd_vel_topic_, rclcpp::QoS(10),
            [this, is_nonzero_twist](const geometry_msgs::msg::Twist::SharedPtr msg) {
              std::lock_guard<std::mutex> lock(nav_mtx_);
              last_manual_rx_time_ = std::chrono::steady_clock::now();
              manual_rx_vx_        = msg->linear.x;
              manual_rx_vy_        = msg->linear.y;
              manual_rx_vz_        = msg->linear.z;
              manual_rx_w_         = msg->angular.z;
              manual_rx_nonzero_   = is_nonzero_twist(*msg);
            },
            twist_sub_opts);
      }

      viewer_registry_pub_ = this->create_publisher<std_msgs::msg::String>("/web_viewer/registry", rclcpp::QoS(10));
      viewer_registry_sub_ = this->create_subscription<std_msgs::msg::String>(
          "/web_viewer/registry", rclcpp::QoS(10), [this](const std_msgs::msg::String::SharedPtr msg) {
            std::string id = extractJsonStringField(msg->data, "id");
            int port       = extractJsonIntField(msg->data, "port", 0);
            if (id.empty() || id == "mpc_navigation" || port <= 0 || port > 65535) return;
            peer_viewer_info_t info;
            info.id             = id;
            info.label          = extractJsonStringField(msg->data, "label");
            info.description    = extractJsonStringField(msg->data, "description");
            if (info.label.empty()) info.label = id;
            info.port           = static_cast<uint16_t>(port);
            info.launch_running = extractJsonBoolField(msg->data, "launch_running", false);
            info.launch_file    = extractJsonStringField(msg->data, "launch_file");
            info.last_seen      = std::chrono::steady_clock::now();
            std::lock_guard<std::mutex> lock(peer_mtx_);
            peer_viewers_[id] = std::move(info);
          });

      loc_status_sub_ = this->create_subscription<std_msgs::msg::String>(
          "/simple_localization/status", rclcpp::QoS(10), [this](const std_msgs::msg::String::SharedPtr msg) {
            if (!msg) return;
            std::lock_guard<std::mutex> lock(nav_mtx_);
            loc_initialized_      = extractJsonBoolField(msg->data, "initialized", false);
            loc_map_loaded_       = extractJsonBoolField(msg->data, "map_loaded", false);
            last_loc_status_time_ = std::chrono::steady_clock::now();
          });

      auto pose_period       = std::chrono::milliseconds(static_cast<int>(1000.0 / std::max(1.0, pose_rate_hz)));
      pose_timer_            = this->create_wall_timer(pose_period, std::bind(&WebViewer::publishPoseAndStats, this));
      system_timer_          = this->create_wall_timer(std::chrono::seconds(1), std::bind(&WebViewer::publishSystemState, this));
      data_log_stream_timer_ = this->create_wall_timer(std::chrono::milliseconds(150), std::bind(&WebViewer::flushDataLogStream, this));

      publishSystemState();

      if (!server_->start()) {
        RCLCPP_ERROR(this->get_logger(), "Failed to start Web Viewer HTTP/WebSocket server on %s:%u", server_cfg.host.c_str(), server_cfg.port);
      } else {
        RCLCPP_INFO(this->get_logger(), "mpc_navigation Web Viewer ready! Open http://<host-ip>:%u in browser (web_root=%s)",
                    server_cfg.port, server_cfg.web_root.c_str());
      }

      this->get_node_base_interface()->get_context()->add_pre_shutdown_callback([this]() {
        shutting_down_ = true;
        rosbag_proc_.stop(3000);
        nav_proc_.stop(3000);
      });
    }

    /**
     * @brief Destroy the WebViewer node, publish a zero manual velocity command, stop the web server, and terminate managed subprocesses
     */
    ~WebViewer() {
      RCLCPP_INFO(this->get_logger(), "Shutting down mpc_navigation Web Viewer...");
      shutting_down_ = true;
      if (manual_cmd_pub_) {
        manual_cmd_pub_->publish(geometry_msgs::msg::Twist{});
      }
      if (server_) {
        server_->stop();
      }
      rosbag_proc_.stop(5000);
      nav_proc_.stop(5000);
    }

  private:
    std::string map_frame_id_;
    std::string odom_frame_id_;
    std::string base_frame_id_;
    std::string goal_topic_;
    std::string auto_cmd_vel_topic_;
    std::string manual_cmd_vel_topic_;
    std::string twist_switch_topic_;
    std::string twist_ems_service_;
    uint16_t server_port_ = 8081;

    double manual_max_vx_      = 0.6;
    double manual_max_vy_      = 0.4;
    double manual_max_vz_      = 0.6;
    double manual_max_w_       = 1.2;
    bool manual_holonomic_     = false;
    double manual_timeout_sec_ = 0.5;

    struct peer_viewer_info_t {
      std::string id;
      std::string label;
      std::string description;
      uint16_t port       = 0;
      bool launch_running = false;
      std::string launch_file;
      std::chrono::steady_clock::time_point last_seen;
    };
    std::mutex peer_mtx_;
    std::unordered_map<std::string, peer_viewer_info_t> peer_viewers_;

    std::string custom_launch_dir_;
    std::string default_launch_dir_;
    std::string custom_config_dir_;
    std::string default_config_dir_;
    std::string default_rosbag_dir_;
    std::string active_rosbag_dir_;
    std::string default_data_log_dir_;
    std::string active_data_log_dir_;
    struct data_log_stream_batch_t {
      std::string headers;
      std::vector<std::string> rows;
    };
    std::mutex data_log_live_mtx_;
    bool data_log_stream_started_ = false;
    rclcpp::Time data_log_stream_start_ros_{0, 0, RCL_ROS_TIME};
    std::chrono::steady_clock::time_point data_log_stream_start_wall_{};
    std::chrono::steady_clock::time_point last_data_log_rx_time_{};
    std::unordered_map<std::string, std::chrono::steady_clock::time_point> active_data_log_files_;
    std::unordered_map<std::string, data_log_stream_batch_t> pending_stream_batches_;
    std::atomic<size_t> active_rosbag_topic_count_{0};
    std::string shutdown_command_;

    ManagedProcess nav_proc_;
    ManagedProcess rosbag_proc_;
    SystemMonitor sys_monitor_;
    system_metrics_t last_metrics_{};
    std::chrono::steady_clock::time_point last_metrics_time_{};
    std::mutex sys_mtx_;
    std::atomic<bool> shutting_down_{false};

    bool enable_terrain_map_ = true;
    mpc_terrain::TerrainMapConfig terrain_config_;
    std::shared_ptr<mpc_terrain::TerrainMap25D> latest_terrain_;
    std::mutex terrain_mtx_;
    std::mutex cloud_mtx_;
    std::shared_ptr<const std::vector<Eigen::Vector3f>> cached_map_points_;
    std::shared_ptr<const std::vector<Eigen::Vector3f>> cached_scan_points_;
    std::atomic<bool> pending_map_refresh_{false};

    size_t max_cloud_points_ = 100000;
    size_t max_sample_paths_ = 250;

    double cloud_min_period_   = 0.2;
    double terrain_min_period_ = 0.5;
    double sample_min_period_  = 0.1;
    std::chrono::steady_clock::time_point last_cloud_time_{};
    std::chrono::steady_clock::time_point last_terrain_time_{};
    std::chrono::steady_clock::time_point last_sample_time_{};

    std::atomic<size_t> cloud_pt_count_{0};
    std::atomic<size_t> global_path_count_{0};
    std::atomic<size_t> opti_path_count_{0};
    std::atomic<size_t> sample_count_{0};
    std::atomic<float> solve_time_ms_{0.0f};
    int tf_warn_cnt_ = 0;

    std::mutex nav_mtx_;
    std::optional<Eigen::Vector4d> goal_pose_;
    std::optional<Eigen::Vector4d> sub_goal_pose_;
    double odom_vx_          = 0.0;
    double odom_vy_          = 0.0;
    double odom_w_           = 0.0;
    std::string nav_status_  = "standby";
    std::string active_planner_ = "ilqr";
    std::string active_twist_source_ = "/auto/cmd_vel";
    bool ems_active_                 = false;
    bool manual_cmd_active_          = false;
    std::chrono::steady_clock::time_point last_manual_cmd_time_{};
    bool auto_cmd_nonzero_           = false;
    double auto_cmd_vx_              = 0.0;
    double auto_cmd_vy_              = 0.0;
    double auto_cmd_vz_              = 0.0;
    double auto_cmd_w_               = 0.0;
    std::chrono::steady_clock::time_point last_auto_cmd_time_{};
    bool manual_rx_nonzero_          = false;
    double manual_rx_vx_             = 0.0;
    double manual_rx_vy_             = 0.0;
    double manual_rx_vz_             = 0.0;
    double manual_rx_w_              = 0.0;
    std::chrono::steady_clock::time_point last_manual_rx_time_{};
    Eigen::Vector3d last_robot_pos_ = Eigen::Vector3d::Zero();
    double last_robot_yaw_          = 0.0;
    bool horizon_enabled_   = false;
    bool horizon_holonomic_ = false;
    double horizon_dt_      = 0.1;
    std::vector<float> horizon_vx_;
    std::vector<float> horizon_vy_;
    std::vector<float> horizon_w_;

    std::unique_ptr<WebViewerServer> server_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

    rclcpp::CallbackGroup::SharedPtr twist_cb_group_;
    rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr manual_cmd_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr twist_switch_pub_;
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr twist_ems_cli_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr planner_end_cli_;
    rclcpp::Client<std_srvs::srv::SetBool>::SharedPtr planner_rst_cli_;
    rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr set_param_cli_;

    // Dynamic JSON-driven runtime plugin bridges
    struct plugin_runtime_t {
      plugin_spec_t spec;
      mutable std::mutex state_mtx;
      bool enabled = false;
      std::string status;
      std::string info_json;
      std::chrono::steady_clock::time_point last_seen{};
      std::chrono::steady_clock::time_point last_push_time{};

      mutable std::mutex frame_mtx;
      std::string latest_jpeg;
      uint64_t frame_seq = 0;
      std::chrono::steady_clock::time_point last_frame_time{};

      rclcpp::Subscription<std_msgs::msg::String>::SharedPtr status_sub;
      rclcpp::Subscription<std_msgs::msg::String>::SharedPtr info_sub;
      rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr image_sub;
      rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr detect_cli;
      std::unordered_map<std::string, rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr> action_clis;
    };

    std::string plugins_config_path_;
    mutable std::mutex plugin_mtx_;
    std::vector<std::shared_ptr<plugin_runtime_t>> plugins_;
    std::unordered_map<std::string, std::shared_ptr<plugin_runtime_t>> plugins_by_id_;

    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr twist_switch_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr twist_ems_state_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr twist_current_topic_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr auto_cmd_vel_sub_;
    rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr manual_cmd_vel_sub_;

    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr map_cloud_sub_;
    rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_map_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr global_path_sub_;
    rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr opti_path_sub_;
    rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr sample_path_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_goal_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr nav_status_sub_;
    rclcpp::Subscription<std_msgs::msg::Float32>::SharedPtr solve_time_sub_;
    rclcpp::Subscription<mpc_msgs::msg::ControlCommand>::SharedPtr control_cmd_sub_;
    rclcpp::Subscription<rcl_interfaces::msg::Log>::SharedPtr rosout_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr data_log_topic_sub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr viewer_registry_pub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr viewer_registry_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr loc_status_sub_;
    std::string active_mode_ = "none";
    bool loc_initialized_    = false;
    bool loc_map_loaded_     = false;
    std::chrono::steady_clock::time_point last_loc_status_time_{};
    int64_t last_tf_stamp_ns_ = -1;
    std::chrono::steady_clock::time_point last_tf_update_wall_{};
    bool has_live_tf_ = false;
    rclcpp::TimerBase::SharedPtr pose_timer_;
    rclcpp::TimerBase::SharedPtr system_timer_;
    rclcpp::TimerBase::SharedPtr data_log_stream_timer_;

    /**
     * @brief Collect candidate directories to search for ROS 2 launch files
     * @return Ordered list of launch file search directory paths
     */
    std::vector<std::string> getLaunchSearchDirs() {
      std::vector<std::string> dirs;
      std::string custom;
      {
        std::lock_guard<std::mutex> lock(sys_mtx_);
        custom = custom_launch_dir_;
      }
      if (!custom.empty()) dirs.push_back(custom);
      if (const char* ws = std::getenv("ROS_WORKSPACE"); ws && ws[0] != '\0') {
        dirs.push_back(std::string(ws) + "/src/mpc_navigation/mpc_navigation/launch");
        dirs.push_back(std::string(ws) + "/install/mpc_navigation/share/mpc_navigation/launch");
      }
      if (const char* ws = std::getenv("ROS_WS"); ws && ws[0] != '\0') {
        dirs.push_back(std::string(ws) + "/src/mpc_navigation/mpc_navigation/launch");
        dirs.push_back(std::string(ws) + "/install/mpc_navigation/share/mpc_navigation/launch");
      }
      if (!default_launch_dir_.empty()) dirs.push_back(default_launch_dir_);
      dirs.push_back("~/ros2_ws/src/mpc_navigation/mpc_navigation/launch");
      return dirs;
    }

    /**
     * @brief Collect candidate directories to search for YAML configuration files
     * @return Ordered list of configuration file search directory paths
     */
    std::vector<std::string> getConfigSearchDirs() {
      std::vector<std::string> dirs;
      std::string custom;
      {
        std::lock_guard<std::mutex> lock(sys_mtx_);
        custom = custom_config_dir_;
      }
      if (!custom.empty()) {
        dirs.push_back(custom);
        return dirs;
      }
      // mpc_navigation パッケージの config ディレクトリを編集対象にする
      if (const char* ws = std::getenv("ROS_WORKSPACE"); ws && ws[0] != '\0') {
        dirs.push_back(std::string(ws) + "/src/mpc_navigation/mpc_navigation/config");
      }
      if (const char* ws = std::getenv("ROS_WS"); ws && ws[0] != '\0') {
        dirs.push_back(std::string(ws) + "/src/mpc_navigation/mpc_navigation/config");
      }
      dirs.push_back("~/ros2_ws/src/mpc_navigation/mpc_navigation/config");
      if (!default_config_dir_.empty()) dirs.push_back(default_config_dir_);
      return dirs;
    }

    /**
     * @brief Resolve a relative configuration file path to its full filesystem path
     * @param rel_file Relative path of the configuration file
     * @return Resolved full path if found, or an empty string otherwise
     */
    std::string resolveConfigFilePath(const std::string& rel_file) {
      auto files = scanConfigFiles(getConfigSearchDirs());
      for (const auto& f : files) {
        if (f.rel_path == rel_file) return f.full_path;
      }
      return "";
    }

    /**
     * @brief Scan configuration directories and broadcast the available YAML file list to connected web clients
     */
    void publishConfigList() {
      auto search_dirs = getConfigSearchDirs();
      auto files       = scanConfigFiles(search_dirs);
      std::string cur_dir;
      {
        std::lock_guard<std::mutex> lock(sys_mtx_);
        cur_dir = custom_config_dir_;
      }
      if (cur_dir.empty() && !files.empty()) {
        namespace fs = std::filesystem;
        fs::path fp(files.front().full_path);
        fs::path rp(files.front().rel_path);
        size_t depth = 0;
        for (auto it = rp.begin(); it != rp.end(); ++it) ++depth;
        for (size_t i = 0; i < depth; ++i) fp = fp.parent_path();
        cur_dir = fp.string();
      } else if (cur_dir.empty()) {
        cur_dir = default_config_dir_;
      }

      std::ostringstream ss;
      ss << "{\"type\":\"config_list\",\"config_dir\":\"" << escapeJsonString(cur_dir) << "\",\"files\":[";
      for (size_t i = 0; i < files.size(); ++i) {
        if (i > 0) ss << ",";
        ss << "{\"rel_path\":\"" << escapeJsonString(files[i].rel_path) << "\",\"full_path\":\"" << escapeJsonString(files[i].full_path) << "\"}";
      }
      ss << "]}";
      server_->broadcastJson(ss.str());
    }

    /**
     * @brief Parse a YAML configuration file and broadcast its parameters and raw text to web clients
     * @param rel_file Relative path of the configuration file to read
     * @param err_msg Output error message populated if the file cannot be resolved
     * @return True if the configuration file was found and broadcast, false otherwise
     */
    bool publishConfigData(const std::string& rel_file, std::string& err_msg) {
      std::string full_path = resolveConfigFilePath(rel_file);
      if (full_path.empty()) {
        err_msg = "Config file not found: " + rel_file;
        return false;
      }
      std::string raw_text;
      auto params = parseYamlParameters(full_path, raw_text);

      std::ostringstream ss;
      ss << "{\"type\":\"config_data\",\"file\":\"" << escapeJsonString(rel_file) << "\",\"full_path\":\"" << escapeJsonString(full_path)
         << "\",\"params\":[";
      for (size_t i = 0; i < params.size(); ++i) {
        if (i > 0) ss << ",";
        const auto& p = params[i];
        ss << "{\"key\":\"" << escapeJsonString(p.full_key) << "\",\"display_key\":\"" << escapeJsonString(p.display_key) << "\",\"value\":\""
           << escapeJsonString(p.value) << "\",\"raw_value\":\"" << escapeJsonString(p.raw_value) << "\",\"value_type\":\""
           << escapeJsonString(p.value_type) << "\",\"comment\":\"" << escapeJsonString(p.comment) << "\",\"line\":" << (p.line_index + 1) << "}";
      }
      ss << "],\"raw\":\"" << escapeJsonString(raw_text) << "\"}";
      server_->broadcastJson(ss.str());
      return true;
    }

    std::string resolvePluginsConfigPath(const std::string& param_path) const {
      namespace fs = std::filesystem;
      std::error_code ec;
      if (!param_path.empty()) {
        std::string exp = expandHomePath(param_path);
        if (fs::exists(exp, ec)) {
          fs::path canon = fs::canonical(exp, ec);
          return ec ? exp : canon.string();
        }
        return exp;
      }
      try {
        std::string bringup_dir = ament_index_cpp::get_package_share_directory("nav11_bringup");
        fs::path cand = fs::path(bringup_dir) / "config" / "plugins.json";
        if (fs::exists(cand, ec)) {
          fs::path canon = fs::canonical(cand, ec);
          return ec ? cand.string() : canon.string();
        }
      } catch (const std::exception&) {
      }
      return "";
    }

    void reloadPluginsFromManifest() {
      std::vector<plugin_spec_t> specs;
      std::string raw_text, err;
      if (!plugins_config_path_.empty() &&
          loadPluginsManifestFile(plugins_config_path_, "mpc_navigation", specs, raw_text, err)) {
        RCLCPP_INFO(this->get_logger(), "Loaded %zu plugin(s) for mpc_navigation from %s",
                    specs.size(), plugins_config_path_.c_str());
      } else {
        if (!plugins_config_path_.empty()) {
          RCLCPP_WARN(this->get_logger(), "Using built-in plugin defaults (%s)", err.c_str());
        }
        specs = makeDefaultPluginSpecs("mpc_navigation");
      }

      std::vector<std::shared_ptr<plugin_runtime_t>> next_list;
      std::unordered_map<std::string, std::shared_ptr<plugin_runtime_t>> next_map;
      next_list.reserve(specs.size());

      for (auto& sp : specs) {
        auto rt = std::make_shared<plugin_runtime_t>();
        rt->spec = sp;
        rt->status = (sp.id == "person_follower") ? "stopped" : "idle";

        std::weak_ptr<plugin_runtime_t> weak_rt = rt;
        if (!sp.status_topic.empty()) {
          rt->status_sub = this->create_subscription<std_msgs::msg::String>(
              sp.status_topic, rclcpp::QoS(10), [this, weak_rt](const std_msgs::msg::String::SharedPtr msg) {
                auto p = weak_rt.lock();
                if (!p || !msg) return;
                bool changed = false;
                {
                  std::lock_guard<std::mutex> lk(p->state_mtx);
                  if (p->status != msg->data) {
                    p->status = msg->data;
                    if (p->status == "stopped" || p->status == "idle") p->enabled = false;
                    else if (!p->status.empty()) p->enabled = true;
                    changed = true;
                  }
                  p->last_seen = std::chrono::steady_clock::now();
                }
                if (changed && !shutting_down_ && server_ && server_->clientCount() > 0) {
                  broadcastPluginState();
                }
              });
        }

        if (!sp.info_topic.empty()) {
          rt->info_sub = this->create_subscription<std_msgs::msg::String>(
              sp.info_topic, rclcpp::QoS(10), [this, weak_rt](const std_msgs::msg::String::SharedPtr msg) {
                auto p = weak_rt.lock();
                if (!p || !msg) return;
                bool should_push = false;
                {
                  const auto now_sc = std::chrono::steady_clock::now();
                  std::lock_guard<std::mutex> lk(p->state_mtx);
                  p->info_json = msg->data;
                  p->enabled   = extractJsonBoolField(msg->data, "enabled", p->enabled);
                  std::string st = extractJsonStringField(msg->data, "status");
                  if (!st.empty()) p->status = st;
                  p->last_seen = now_sc;
                  if (p->last_push_time.time_since_epoch().count() == 0 ||
                      std::chrono::duration<double>(now_sc - p->last_push_time).count() >= 0.25) {
                    p->last_push_time = now_sc;
                    should_push = true;
                  }
                }
                if (should_push && !shutting_down_ && server_ && server_->clientCount() > 0) {
                  broadcastPluginState();
                }
              });
        }

        if (!sp.image_compressed_topic.empty()) {
          rt->image_sub = this->create_subscription<sensor_msgs::msg::CompressedImage>(
              sp.image_compressed_topic, rclcpp::QoS(2).best_effort(),
              [weak_rt](const sensor_msgs::msg::CompressedImage::ConstSharedPtr msg) {
                auto p = weak_rt.lock();
                if (!p || !msg || msg->data.empty()) return;
                std::lock_guard<std::mutex> lk(p->frame_mtx);
                p->latest_jpeg.assign(reinterpret_cast<const char*>(msg->data.data()), msg->data.size());
                p->frame_seq++;
                p->last_frame_time = std::chrono::steady_clock::now();
              });
        }

        if (!sp.detect_service.empty()) {
          rt->detect_cli = this->create_client<std_srvs::srv::Trigger>(sp.detect_service);
        }
        for (const auto& act : sp.actions) {
          if (!act.service.empty()) {
            rt->action_clis[act.id] = this->create_client<std_srvs::srv::Trigger>(act.service);
          }
        }

        next_map[rt->spec.id] = rt;
        next_list.push_back(std::move(rt));
      }

      std::lock_guard<std::mutex> lock(plugin_mtx_);
      plugins_       = std::move(next_list);
      plugins_by_id_ = std::move(next_map);
    }

    bool isPluginRuntimeAvailable(const plugin_runtime_t& rt, const std::set<std::string>& node_bases) const {
      if (rt.detect_cli && rt.detect_cli->service_is_ready()) return true;
      for (const auto& kv : rt.action_clis) {
        if (kv.second && kv.second->service_is_ready()) return true;
      }
      for (const auto& dn : rt.spec.detect_nodes) {
        if (node_bases.count(dn) > 0) return true;
      }
      std::lock_guard<std::mutex> lk(rt.state_mtx);
      if (rt.last_seen.time_since_epoch().count() > 0) {
        const double age = std::chrono::duration<double>(std::chrono::steady_clock::now() - rt.last_seen).count();
        if (age <= 4.0) return true;
      }
      return false;
    }

    std::set<std::string> collectNodeBaseNames() const {
      std::set<std::string> bases;
      try {
        for (const auto& full : this->get_node_names()) {
          std::string base = full;
          auto slash       = base.find_last_of('/');
          if (slash != std::string::npos) base = base.substr(slash + 1);
          bases.insert(base);
        }
      } catch (const std::exception&) {
      }
      return bases;
    }

    bool isPersonFollowerAvailable() const {
      std::shared_ptr<plugin_runtime_t> pf;
      {
        std::lock_guard<std::mutex> lock(plugin_mtx_);
        auto it = plugins_by_id_.find("person_follower");
        if (it != plugins_by_id_.end()) pf = it->second;
      }
      if (!pf) return false;
      return isPluginRuntimeAvailable(*pf, collectNodeBaseNames());
    }

    std::string buildPluginPayloadFieldsJson() const {
      const auto node_bases = collectNodeBaseNames();
      std::vector<std::shared_ptr<plugin_runtime_t>> snapshot;
      {
        std::lock_guard<std::mutex> lock(plugin_mtx_);
        snapshot = plugins_;
      }

      // Backward-compatible legacy summary fields + dynamic plugin_list array
      bool pf_av = false, pf_en = false, pf_has_tgt = false, pf_has_frame = false;
      std::string pf_st = "stopped", pf_bk;
      int pf_lid = -1, pf_tc = 0;
      double pf_dist = 0.0;
      uint64_t pf_seq = 0;
      bool exp_av = false;
      std::string exp_st = "idle";

      std::ostringstream list_ss;
      list_ss << "[";
      bool first_p = true;

      for (const auto& rt : snapshot) {
        const bool av = isPluginRuntimeAvailable(*rt, node_bases);
        bool en = false;
        std::string st, info;
        {
          std::lock_guard<std::mutex> lk(rt->state_mtx);
          if (av) {
            en   = rt->enabled;
            st   = rt->status;
            info = rt->info_json;
          } else {
            st = (rt->spec.id == "person_follower") ? "stopped" : "idle";
          }
        }
        bool has_frame = false;
        uint64_t seq = 0;
        {
          std::lock_guard<std::mutex> flk(rt->frame_mtx);
          if (!rt->latest_jpeg.empty() && rt->last_frame_time.time_since_epoch().count() > 0) {
            const double age = std::chrono::duration<double>(std::chrono::steady_clock::now() - rt->last_frame_time).count();
            if (age <= 5.0) {
              has_frame = true;
              seq       = rt->frame_seq;
            }
          }
        }

        if (rt->spec.id == "person_follower") {
          pf_av        = av;
          pf_en        = en;
          pf_st        = st;
          pf_has_frame = has_frame;
          pf_seq       = seq;
          if (!info.empty()) {
            pf_bk      = extractJsonStringField(info, "backend");
            pf_lid     = extractJsonIntField(info, "locked_id", -1);
            pf_tc      = extractJsonIntField(info, "track_count", 0);
            pf_dist    = extractJsonDoubleField(info, "target_dist_m", 0.0);
            pf_has_tgt = extractJsonBoolField(info, "has_target", false);
          }
        } else if (rt->spec.id == "slam_explorer") {
          exp_av = av;
          exp_st = st;
        }

        if (!first_p) list_ss << ",";
        first_p = false;
        list_ss << "{\"id\":\"" << escapeJsonString(rt->spec.id)
                << "\",\"name\":\"" << escapeJsonString(rt->spec.name)
                << "\",\"description\":\"" << escapeJsonString(rt->spec.description)
                << "\",\"ui_type\":\"" << escapeJsonString(rt->spec.ui_type)
                << "\",\"default_visible\":" << (rt->spec.default_visible ? "true" : "false")
                << ",\"available\":" << (av ? "true" : "false")
                << ",\"enabled\":" << (en ? "true" : "false")
                << ",\"status\":\"" << escapeJsonString(st)
                << "\",\"has_image\":" << (!rt->spec.image_compressed_topic.empty() ? "true" : "false")
                << ",\"has_frame\":" << (has_frame ? "true" : "false")
                << ",\"frame_seq\":" << seq
                << ",\"info_raw\":\"" << escapeJsonString(info)
                << "\",\"actions\":[";
        for (size_t ai = 0; ai < rt->spec.actions.size(); ++ai) {
          if (ai > 0) list_ss << ",";
          const auto& a = rt->spec.actions[ai];
          list_ss << "{\"id\":\"" << escapeJsonString(a.id)
                  << "\",\"label\":\"" << escapeJsonString(a.label)
                  << "\",\"style\":\"" << escapeJsonString(a.style) << "\"}";
        }
        list_ss << "]}";
      }
      list_ss << "]";

      std::ostringstream ss;
      ss << std::fixed << std::setprecision(2);
      ss << "\"plugins\":{\"person_follower\":{\"available\":" << (pf_av ? "true" : "false")
         << ",\"enabled\":" << (pf_en ? "true" : "false")
         << ",\"status\":\"" << escapeJsonString(pf_st)
         << "\",\"backend\":\"" << escapeJsonString(pf_bk)
         << "\",\"locked_id\":" << pf_lid
         << ",\"track_count\":" << pf_tc
         << ",\"target_dist_m\":" << pf_dist
         << ",\"has_target\":" << (pf_has_tgt ? "true" : "false")
         << ",\"has_frame\":" << (pf_has_frame ? "true" : "false")
         << ",\"frame_seq\":" << pf_seq
         << "},\"explorer\":{\"available\":" << (exp_av ? "true" : "false")
         << ",\"state\":\"" << escapeJsonString(exp_st)
         << "\"}},\"plugin_list\":" << list_ss.str()
         << ",\"plugins_config_path\":\"" << escapeJsonString(plugins_config_path_) << "\"";
      return ss.str();
    }

    void broadcastPluginState() {
      if (shutting_down_ || !server_ || server_->clientCount() == 0) return;
      server_->broadcastJson("{\"type\":\"plugin_state\"," + buildPluginPayloadFieldsJson() + "}");
    }

    void publishPluginsConfigData() {
      if (shutting_down_ || !server_) return;
      std::string raw_text;
      if (!plugins_config_path_.empty()) {
        std::ifstream ifs(plugins_config_path_);
        if (ifs) {
          std::ostringstream ss;
          ss << ifs.rdbuf();
          raw_text = ss.str();
        }
      }
      if (raw_text.empty()) {
        raw_text = "{\n  \"version\": 1,\n  \"plugins\": []\n}\n";
      }
      std::ostringstream out;
      out << "{\"type\":\"plugins_config\",\"path\":\"" << escapeJsonString(plugins_config_path_)
          << "\",\"writable\":" << (!plugins_config_path_.empty() ? "true" : "false")
          << ",\"raw\":\"" << escapeJsonString(raw_text) << "\"}";
      server_->broadcastJson(out.str());
    }

    void dispatchPluginCommand(const std::string& plugin_id, const std::string& cmd, WebViewerServer::ActionResponder respond) {
      std::shared_ptr<plugin_runtime_t> rt;
      {
        std::lock_guard<std::mutex> lock(plugin_mtx_);
        auto it = plugins_by_id_.find(plugin_id);
        if (it != plugins_by_id_.end()) rt = it->second;
      }
      if (!rt) {
        respond(false, "Unknown plugin: " + plugin_id);
        return;
      }
      auto cit = rt->action_clis.find(cmd);
      if (cit == rt->action_clis.end() || !cit->second) {
        respond(false, "Unsupported command '" + cmd + "' for plugin '" + plugin_id + "'.");
        return;
      }
      auto cli = cit->second;
      if (!cli->service_is_ready()) {
        respond(false, "Plugin service for '" + plugin_id + ":" + cmd + "' is not available.");
        return;
      }
      auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
      cli->async_send_request(
          req, [this, rt, plugin_id, cmd, respond](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
            try {
              auto res = future.get();
              if (res->success) {
                {
                  std::lock_guard<std::mutex> lk(rt->state_mtx);
                  if (cmd == "stop") {
                    rt->enabled = false;
                    rt->status  = (plugin_id == "person_follower") ? "stopped" : "idle";
                  } else if (cmd == "pause") {
                    rt->status = "paused";
                  } else if (cmd == "return_home") {
                    rt->status = "returning_home";
                  } else if (cmd == "start") {
                    rt->enabled = true;
                    if (plugin_id == "person_follower" && rt->status == "stopped") rt->status = "searching";
                    else if (plugin_id == "slam_explorer") rt->status = "exploring";
                  }
                }
                if (!shutting_down_) {
                  broadcastPluginState();
                  publishSystemState();
                }
              }
              respond(res->success, res->message.empty() ? (plugin_id + " " + cmd + " OK") : res->message);
            } catch (const std::exception& e) {
              respond(false, std::string("Plugin action error: ") + e.what());
            }
          });
    }

    /**
     * @brief Evaluate whether robot localization pose is confirmed and ready for autonomous navigation
     * @param reason_out Output machine-readable reason code when pose is not ready
     * @return True if pose is confirmed and navigation can start
     */
    bool evaluatePoseReadiness(std::string& reason_out) {
      if (map_frame_id_ == base_frame_id_) {
        reason_out = "local_frame";
        return true;
      }
      if (isPersonFollowerAvailable()) {
        reason_out = "person_follower";
        return true;
      }
      std::string mode;
      bool has_live_tf = false;
      bool loc_inited  = false;
      bool loc_map     = false;
      bool loc_fresh   = false;
      {
        const auto now_sc = std::chrono::steady_clock::now();
        std::lock_guard<std::mutex> lock(nav_mtx_);
        mode        = active_mode_;
        has_live_tf = has_live_tf_ && last_tf_update_wall_.time_since_epoch().count() > 0 &&
                      std::chrono::duration<double>(now_sc - last_tf_update_wall_).count() <= 3.0;
        loc_fresh   = last_loc_status_time_.time_since_epoch().count() > 0 &&
                      std::chrono::duration<double>(now_sc - last_loc_status_time_).count() <= 4.0;
        loc_inited  = loc_fresh && loc_initialized_;
        loc_map     = loc_fresh && loc_map_loaded_;
      }

      if (mode == "localization") {
        if (!loc_map) {
          reason_out = "localization_no_map";
          return false;
        }
        if (!loc_inited) {
          reason_out = "localization_uninitialized";
          return false;
        }
        if (!has_live_tf) {
          reason_out = "waiting_tf";
          return false;
        }
        reason_out = "ready";
        return true;
      }

      if (mode == "slam") {
        if (!has_live_tf) {
          reason_out = "slam_waiting_tf";
          return false;
        }
        reason_out = "ready";
        return true;
      }

      // mode == "none": allow external GT TF (e.g. sim_3d.launch.py) only when live TF is actively updating
      if (!has_live_tf) {
        reason_out = "no_localization_source";
        return false;
      }
      reason_out = "ready";
      return true;
    }

    /**
     * @brief Register navigation-related WebSocket actions such as goal setting, planner control, twist switching, E-STOP, and manual teleoperation
     */
    void registerNavigationActions() {
      // 1. ゴール位置・姿勢送信 (/goal_pose)
      server_->registerAction({"set_goal", "Set Goal", "primary", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                std::string pose_reason;
                                if (!evaluatePoseReadiness(pose_reason)) {
                                  respond(false, "自己位置が確定していないため自律移動を開始できません。SLAM または Localization で自己位置を確定してください。");
                                  return;
                                }
                                bool has_x = false, has_y = false, has_z = false;
                                double x   = extractJsonDoubleField(raw_json, "x", 0.0, &has_x);
                                double y   = extractJsonDoubleField(raw_json, "y", 0.0, &has_y);
                                double z      = extractJsonDoubleField(raw_json, "z", 0.0, &has_z);
                                double yaw    = extractJsonDoubleField(raw_json, "yaw", 0.0);
                                bool snap_z   = extractJsonBoolField(raw_json, "snap_terrain", true);
                                double z_off  = extractJsonDoubleField(raw_json, "z_offset", 0.0);

                                if (!has_x || !has_y || !std::isfinite(x) || !std::isfinite(y) || !std::isfinite(yaw) || !std::isfinite(z_off)) {
                                  respond(false, "Invalid goal coordinates.");
                                  return;
                                }

                                if (snap_z || !has_z) {
                                  std::shared_ptr<mpc_terrain::TerrainMap25D> tmap;
                                  {
                                    std::lock_guard<std::mutex> lock(terrain_mtx_);
                                    tmap = latest_terrain_;
                                  }
                                  double z_elev = 0.0;
                                  if (tmap && tmap->get_elevation(x, y, z_elev)) {
                                    z = z_elev + z_off;
                                  } else if (terrain_config_.aerial_mode && !has_z) {
                                    std::lock_guard<std::mutex> lock(nav_mtx_);
                                    z = std::max(1.2, last_robot_pos_.z());
                                  } else if (!has_z) {
                                    std::lock_guard<std::mutex> lock(nav_mtx_);
                                    z = last_robot_pos_.z() + z_off;
                                  }
                                }

                                geometry_msgs::msg::PoseStamped msg;
                                msg.header.frame_id = map_frame_id_;
                                msg.header.stamp    = this->now();
                                msg.pose.position.x = x;
                                msg.pose.position.y = y;
                                msg.pose.position.z = z;
                                tf2::Quaternion q;
                                q.setRPY(0.0, 0.0, yaw);
                                msg.pose.orientation = tf2::toMsg(q);
                                goal_pub_->publish(msg);

                                {
                                  std::lock_guard<std::mutex> lock(nav_mtx_);
                                  goal_pose_ = Eigen::Vector4d(x, y, z, yaw);
                                }

                                std::ostringstream ss;
                                ss << std::fixed << std::setprecision(2) << "Goal sent: (" << x << ", " << y << ", " << z
                                   << ") yaw=" << (yaw * 180.0 / 3.14159265358979323846) << " deg";
                                RCLCPP_INFO(this->get_logger(), "%s", ss.str().c_str());
                                respond(true, ss.str());
                              });

      // 2. ナビゲーション停止 (/planner/end)
      server_->registerAction({"stop_nav", "Stop Nav", "danger", "actions"},
                              [this](const std::string& /*raw_json*/, WebViewerServer::ActionResponder respond) {
                                if (!planner_end_cli_->service_is_ready()) {
                                  respond(false, "Service '/planner/end' is not available.");
                                  return;
                                }
                                auto req = std::make_shared<std_srvs::srv::Trigger::Request>();
                                planner_end_cli_->async_send_request(
                                    req, [this, respond](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
                                      try {
                                        auto res = future.get();
                                        {
                                          std::lock_guard<std::mutex> lock(nav_mtx_);
                                          goal_pose_     = std::nullopt;
                                          sub_goal_pose_ = std::nullopt;
                                        }
                                        respond(res->success, res->message.empty() ? "Navigation stopped." : res->message);
                                      } catch (const std::exception& e) {
                                        respond(false, std::string("Stop failed: ") + e.what());
                                      }
                                    });
                              });

      // 3. プランナーリセット (/planner/reset)
      server_->registerAction({"reset_planner", "Reset Nav", "default", "actions"},
                              [this](const std::string& /*raw_json*/, WebViewerServer::ActionResponder respond) {
                                if (!planner_rst_cli_->service_is_ready()) {
                                  respond(false, "Service '/planner/reset' is not available.");
                                  return;
                                }
                                auto req  = std::make_shared<std_srvs::srv::SetBool::Request>();
                                req->data = true;
                                planner_rst_cli_->async_send_request(
                                    req, [this, respond](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture future) {
                                      try {
                                        auto res = future.get();
                                        {
                                          std::lock_guard<std::mutex> lock(nav_mtx_);
                                          goal_pose_     = std::nullopt;
                                          sub_goal_pose_ = std::nullopt;
                                        }
                                        respond(res->success, res->message.empty() ? "Planner reset." : res->message);
                                      } catch (const std::exception& e) {
                                        respond(false, std::string("Reset failed: ") + e.what());
                                      }
                                    });
                              });

      // 4. プランナー動的切り替え (ilqr / mppi)
      server_->registerAction({"switch_planner", "Switch Planner", "default", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                std::string planner_type = extractJsonStringField(raw_json, "planner_type");
                                if (planner_type != "mppi" && planner_type != "ilqr") {
                                  respond(false, "Unsupported planner_type: " + planner_type);
                                  return;
                                }
                                if (!set_param_cli_->service_is_ready()) {
                                  respond(false, "mpc_path_planner_node is not running.");
                                  return;
                                }
                                auto req = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
                                rcl_interfaces::msg::Parameter p;
                                p.name               = "mpc_path_planner.planner_type";
                                p.value.type         = rcl_interfaces::msg::ParameterType::PARAMETER_STRING;
                                p.value.string_value = planner_type;
                                req->parameters.push_back(p);

                                set_param_cli_->async_send_request(
                                    req, [this, planner_type, respond](rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedFuture future) {
                                      try {
                                        auto res = future.get();
                                        if (!res->results.empty() && res->results[0].successful) {
                                          {
                                            std::lock_guard<std::mutex> lock(nav_mtx_);
                                            active_planner_ = planner_type;
                                          }
                                          if (planner_type != "mppi") {
                                            sample_count_ = 0;
                                            server_->updateBinaryLayer(WebBinaryType::MPPI_SAMPLES,
                                                                       packColoredLinesFrame(WebBinaryType::MPPI_SAMPLES, nullptr, 0));
                                          }
                                          respond(true, "Switched planner to: " + planner_type);
                                        } else {
                                          std::string reason = res->results.empty() ? "Unknown error" : res->results[0].reason;
                                          respond(false, "Failed to switch planner: " + reason);
                                        }
                                        } catch (const std::exception& e) {
                                          respond(false, std::string("Switch planner error: ") + e.what());
                                        }
                                      });
                              });

      // 5. Twist ソース切り替え (/twist_bridge/switch: /auto/cmd_vel <-> /manual/cmd_vel)
      server_->registerAction({"twist_switch", "Switch Twist", "default", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                std::string req_src = extractJsonStringField(raw_json, "source");
                                std::string target_topic;
                                if (req_src == "auto" || req_src == auto_cmd_vel_topic_) {
                                  target_topic = auto_cmd_vel_topic_;
                                } else if (req_src == "manual" || req_src == manual_cmd_vel_topic_) {
                                  target_topic = manual_cmd_vel_topic_;
                                } else if (!req_src.empty() && req_src[0] == '/') {
                                  target_topic = req_src;
                                } else {
                                  respond(false, "Unsupported twist source: " + req_src);
                                  return;
                                }

                                std_msgs::msg::String msg;
                                msg.data = target_topic;
                                twist_switch_pub_->publish(msg);

                                {
                                  std::lock_guard<std::mutex> lock(nav_mtx_);
                                  active_twist_source_ = target_topic;
                                  manual_cmd_active_   = false;
                                }
                                if (target_topic == manual_cmd_vel_topic_ && manual_cmd_pub_) {
                                  manual_cmd_pub_->publish(geometry_msgs::msg::Twist{});
                                }

                                RCLCPP_INFO(this->get_logger(), "Switched twist source to: %s", target_topic.c_str());
                                respond(true, "Twist switched to: " + target_topic);
                              });

      // 6. 非常停止 (/twist_bridge/ems)
      server_->registerAction({"emergency_stop", "Emergency Stop", "danger", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                bool enable = extractJsonBoolField(raw_json, "enable", true);
                                if (enable) {
                                  {
                                    std::lock_guard<std::mutex> lock(nav_mtx_);
                                    manual_cmd_active_ = false;
                                  }
                                  if (manual_cmd_pub_) {
                                    manual_cmd_pub_->publish(geometry_msgs::msg::Twist{});
                                  }
                                }
                                if (!twist_ems_cli_->service_is_ready()) {
                                  if (!enable) {
                                    std::lock_guard<std::mutex> lock(nav_mtx_);
                                    ems_active_ = false;
                                  }
                                  respond(false, "Service '" + twist_ems_service_ + "' is not available (twist_bridge_node not running?).");
                                  return;
                                }
                                auto req  = std::make_shared<std_srvs::srv::SetBool::Request>();
                                req->data = enable;
                                twist_ems_cli_->async_send_request(
                                    req, [this, enable, respond](rclcpp::Client<std_srvs::srv::SetBool>::SharedFuture future) {
                                      try {
                                        auto res = future.get();
                                        if (res->success) {
                                          {
                                            std::lock_guard<std::mutex> lock(nav_mtx_);
                                            ems_active_ = enable;
                                          }
                                          RCLCPP_WARN(this->get_logger(), "Emergency stop %s (%s)", enable ? "ENGAGED" : "RELEASED",
                                                      res->message.c_str());
                                        }
                                        respond(res->success, res->message.empty()
                                                                  ? (enable ? "Emergency stop ON" : "Emergency stop OFF")
                                                                  : res->message);
                                      } catch (const std::exception& e) {
                                        respond(false, std::string("Emergency stop error: ") + e.what());
                                      }
                                    });
                              });

      // 7. 手動ジョイスティック速度指令 (/manual/cmd_vel)
      server_->registerAction({"manual_twist", "Manual Twist", "default", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                bool stop_req = extractJsonBoolField(raw_json, "stop", false);
                                double vx     = extractJsonDoubleField(raw_json, "vx", 0.0);
                                double vy     = extractJsonDoubleField(raw_json, "vy", 0.0);
                                double vz     = extractJsonDoubleField(raw_json, "vz", 0.0);
                                double w      = extractJsonDoubleField(raw_json, "w", 0.0);

                                if (!std::isfinite(vx)) vx = 0.0;
                                if (!std::isfinite(vy)) vy = 0.0;
                                if (!std::isfinite(vz)) vz = 0.0;
                                if (!std::isfinite(w)) w = 0.0;

                                bool ems_now = false;
                                {
                                  std::lock_guard<std::mutex> lock(nav_mtx_);
                                  ems_now = ems_active_;
                                }

                                geometry_msgs::msg::Twist tw;
                                if (!stop_req && !ems_now) {
                                  tw.linear.x  = std::clamp(vx, -manual_max_vx_, manual_max_vx_);
                                  tw.linear.y  = manual_holonomic_ ? std::clamp(vy, -manual_max_vy_, manual_max_vy_) : 0.0;
                                  tw.linear.z  = terrain_config_.aerial_mode ? std::clamp(vz, -manual_max_vz_, manual_max_vz_) : 0.0;
                                  tw.angular.z = std::clamp(w, -manual_max_w_, manual_max_w_);
                                }

                                const bool nonzero = (std::abs(tw.linear.x) > 1e-4 || std::abs(tw.linear.y) > 1e-4 ||
                                                      std::abs(tw.linear.z) > 1e-4 || std::abs(tw.angular.z) > 1e-4);
                                {
                                  std::lock_guard<std::mutex> lock(nav_mtx_);
                                  manual_cmd_active_    = nonzero;
                                  last_manual_cmd_time_ = std::chrono::steady_clock::now();
                                }

                                if (manual_cmd_pub_) {
                                  manual_cmd_pub_->publish(tw);
                                }
                                respond(true, "");
                              });
    }

    /**
     * @brief Register WebSocket actions for dynamic JSON-configured plugins
     */
    void registerPluginActions() {
      server_->registerAction(
          {"plugin_control", "Plugin Control", "primary", "system"},
          [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
            const std::string plugin_id = extractJsonStringField(raw_json, "plugin_id");
            const std::string cmd       = extractJsonStringField(raw_json, "cmd");
            dispatchPluginCommand(plugin_id, cmd, respond);
          });

      server_->registerAction(
          {"person_follower_control", "Person Follower Control", "primary", "system"},
          [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
            dispatchPluginCommand("person_follower", extractJsonStringField(raw_json, "cmd"), respond);
          });

      server_->registerAction(
          {"explorer_control", "Explorer Control", "primary", "system"},
          [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
            dispatchPluginCommand("slam_explorer", extractJsonStringField(raw_json, "cmd"), respond);
          });

      server_->registerAction(
          {"plugins_config_get", "Get Plugins JSON", "default", "system"},
          [this](const std::string& /*raw_json*/, WebViewerServer::ActionResponder respond) {
            publishPluginsConfigData();
            respond(true, "Plugins config loaded.");
          });

      server_->registerAction(
          {"plugins_config_save", "Save Plugins JSON", "primary", "system"},
          [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
            MiniJsonValue req_obj;
            std::string parse_err;
            std::string content;
            if (MiniJsonParser(raw_json).parse(req_obj, parse_err)) {
              content = req_obj.getString("raw");
            } else {
              content = extractJsonStringField(raw_json, "raw");
            }
            if (content.empty()) {
              respond(false, "Empty plugins JSON content.");
              return;
            }
            std::string err;
            if (!savePluginsManifestFile(plugins_config_path_, content, err)) {
              respond(false, err);
              return;
            }
            reloadPluginsFromManifest();
            if (!shutting_down_) {
              publishPluginsConfigData();
              broadcastPluginState();
              publishSystemState();
            }
            respond(true, "plugins.json を保存し、プラグイン定義を再読み込みしました。");
          });
    }

    /**
     * @brief Register HTTP GET routes for dynamic plugin camera JPEG frames
     */
    void registerPluginHttpRoutes() {
      auto serve_frame = [this](const std::string& plugin_id) -> http_get_response_t {
        http_get_response_t resp;
        resp.headers.emplace_back("Cache-Control", "no-store, no-cache, must-revalidate");
        std::shared_ptr<plugin_runtime_t> rt;
        {
          std::lock_guard<std::mutex> lock(plugin_mtx_);
          auto it = plugins_by_id_.find(plugin_id);
          if (it != plugins_by_id_.end()) rt = it->second;
        }
        if (!rt) {
          resp.status = 404;
          resp.body   = "Unknown plugin: " + plugin_id;
          return resp;
        }
        std::string jpeg_copy;
        uint64_t seq = 0;
        bool fresh   = false;
        {
          std::lock_guard<std::mutex> flk(rt->frame_mtx);
          if (!rt->latest_jpeg.empty() && rt->last_frame_time.time_since_epoch().count() > 0) {
            const double age = std::chrono::duration<double>(std::chrono::steady_clock::now() - rt->last_frame_time).count();
            if (age <= 5.0) {
              jpeg_copy = rt->latest_jpeg;
              seq       = rt->frame_seq;
              fresh     = true;
            }
          }
        }
        if (!fresh) {
          resp.status       = 204;
          resp.content_type = "text/plain";
          return resp;
        }
        resp.status       = 200;
        resp.content_type = "image/jpeg";
        resp.headers.emplace_back("X-Frame-Seq", std::to_string(seq));
        resp.body = std::move(jpeg_copy);
        return resp;
      };

      server_->registerHttpGetHandler(
          "/api/plugins/frame.jpg",
          [serve_frame](const std::string& /*path*/, const std::unordered_map<std::string, std::string>& query) -> http_get_response_t {
            auto it = query.find("id");
            return serve_frame((it != query.end() && !it->second.empty()) ? it->second : "person_follower");
          });

      server_->registerHttpGetHandler(
          "/api/plugins/person_follower/frame.jpg",
          [serve_frame](const std::string& /*path*/, const std::unordered_map<std::string, std::string>& /*query*/) -> http_get_response_t {
            return serve_frame("person_follower");
          });
    }

    /**
     * @brief Register system-management WebSocket actions including launch control, rosbag recording, data log management, config editing, and shutdown
     */
    void registerSystemActions() {
      // 1. Navigation Launch 起動
      server_->registerAction({"nav_start", "Start Nav", "primary", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                std::string launch_file = extractJsonStringField(raw_json, "launch_file");
                                if (launch_file.empty()) {
                                  respond(false, "Launch file is not specified.");
                                  return;
                                }
                                auto files = scanLaunchFiles(getLaunchSearchDirs());
                                std::string matched_path;
                                for (const auto& f : files) {
                                  if (f.name == launch_file) {
                                    matched_path = f.path;
                                    break;
                                  }
                                }
                                if (matched_path.empty()) {
                                  respond(false, "Launch file not found: " + launch_file);
                                  return;
                                }

                                std::string err;
                                bool ok = false;
                                {
                                  std::lock_guard<std::mutex> lock(sys_mtx_);
                                  ok = nav_proc_.start({"ros2", "launch", matched_path}, launch_file, matched_path, err);
                                }
                                publishSystemState();
                                if (ok) {
                                  RCLCPP_INFO(this->get_logger(), "Started Nav launch: %s (%s)", launch_file.c_str(), matched_path.c_str());
                                  respond(true, "Started Navigation: " + launch_file);
                                } else {
                                  RCLCPP_WARN(this->get_logger(), "Failed to start Nav launch: %s", err.c_str());
                                  respond(false, err);
                                }
                              });

      // 2. Navigation Launch 停止
      server_->registerAction({"nav_stop", "Stop Nav Launch", "danger", "system"},
                              [this](const std::string& /*raw_json*/, WebViewerServer::ActionResponder respond) {
                                std::thread([this, respond]() {
                                  bool stopped = false;
                                  {
                                    std::lock_guard<std::mutex> lock(sys_mtx_);
                                    stopped = nav_proc_.stop(5000);
                                  }
                                  if (!shutting_down_) publishSystemState();
                                  respond(stopped, stopped ? "Navigation launch stopped." : "Navigation launch is not running.");
                                }).detach();
                              });

      // 3. Launch ファイル一覧更新
      server_->registerAction({"refresh_launch_files", "Refresh Launch", "default", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                std::string new_dir = extractJsonStringField(raw_json, "launch_dir");
                                if (raw_json.find("\"launch_dir\"") != std::string::npos) {
                                  std::lock_guard<std::mutex> lock(sys_mtx_);
                                  custom_launch_dir_ = new_dir;
                                }
                                publishSystemState();
                                auto files = scanLaunchFiles(getLaunchSearchDirs());
                                respond(true, "Found " + std::to_string(files.size()) + " launch file(s).");
                              });

      // 3.5 Viewer リセット
      server_->registerAction({"viewer_reset", "Clear Viewer", "default", "system"},
                              [this](const std::string& /*raw_json*/, WebViewerServer::ActionResponder respond) {
                                cloud_pt_count_    = 0;
                                global_path_count_ = 0;
                                opti_path_count_   = 0;
                                sample_count_      = 0;
                                {
                                  std::lock_guard<std::mutex> lock(nav_mtx_);
                                  goal_pose_       = std::nullopt;
                                  sub_goal_pose_   = std::nullopt;
                                  horizon_enabled_ = false;
                                  horizon_vx_.clear();
                                  horizon_vy_.clear();
                                  horizon_w_.clear();
                                }
                                {
                                  std::lock_guard<std::mutex> lock(terrain_mtx_);
                                  latest_terrain_.reset();
                                }
                                {
                                  std::lock_guard<std::mutex> lock(cloud_mtx_);
                                  cached_map_points_.reset();
                                  cached_scan_points_.reset();
                                }
                                if (tf_buffer_) tf_buffer_->clear();
                                server_->clearVisualState();
                                respond(true, "Viewer cleared.");
                              });

      // 4. Rosbag 記録開始
      server_->registerAction({"rosbag_start", "Start Rosbag", "primary", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                std::string dir_raw  = extractJsonStringField(raw_json, "dir");
                                std::string bag_name = sanitizeBagPrefix(extractJsonStringField(raw_json, "bag_name"));
                                bool record_all      = extractJsonBoolField(raw_json, "record_all", false);
                                auto topics          = extractJsonStringArrayField(raw_json, "topics");
                                if (dir_raw.empty()) dir_raw = default_rosbag_dir_;
                                std::string expanded_dir = expandHomePath(dir_raw);

                                std::error_code ec;
                                std::filesystem::create_directories(expanded_dir, ec);
                                if (ec) {
                                  respond(false, "Failed to create directory '" + expanded_dir + "': " + ec.message());
                                  return;
                                }

                                std::string prefix      = bag_name.empty() ? "rosbag" : bag_name;
                                std::string output_path = (std::filesystem::path(expanded_dir) / (prefix + "_" + makeTimestampString())).string();
                                std::vector<std::string> args = {"ros2", "bag", "record", "--disable-keyboard-controls", "-o", output_path};
                                size_t valid_topic_count      = 0;

                                if (record_all) {
                                  args.push_back("-a");
                                } else {
                                  for (const auto& t : topics) {
                                    if (t.empty() || t[0] != '/' || t.find_first_of(" \t\r\n") != std::string::npos) continue;
                                    args.push_back(t);
                                    ++valid_topic_count;
                                  }
                                  if (valid_topic_count == 0) {
                                    respond(false, "No topics selected for rosbag recording.");
                                    return;
                                  }
                                }

                                std::string err;
                                bool ok = false;
                                {
                                  std::lock_guard<std::mutex> lock(sys_mtx_);
                                  active_rosbag_dir_         = dir_raw;
                                  active_rosbag_topic_count_ = valid_topic_count;
                                  ok                         = rosbag_proc_.start(args, output_path, dir_raw, err);
                                }
                                publishSystemState();
                                if (!ok) {
                                  respond(false, err);
                                  return;
                                }
                                std::thread([this, output_path, respond]() {
                                  std::this_thread::sleep_for(std::chrono::milliseconds(500));
                                  if (!rosbag_proc_.isRunning()) {
                                    std::string detail = rosbag_proc_.getLastOutput();
                                    if (!shutting_down_) publishSystemState();
                                    std::string msg = "ros2 bag record exited immediately.";
                                    if (!detail.empty()) msg += " (" + detail + ")";
                                    respond(false, msg);
                                  } else {
                                    respond(true, "Recording rosbag to " + output_path);
                                  }
                                }).detach();
                              });

      // 5. Rosbag 記録停止
      server_->registerAction({"rosbag_stop", "Stop Rosbag", "danger", "system"},
                              [this](const std::string& /*raw_json*/, WebViewerServer::ActionResponder respond) {
                                std::thread([this, respond]() {
                                  std::string saved_path;
                                  bool stopped = false;
                                  {
                                    std::lock_guard<std::mutex> lock(sys_mtx_);
                                    saved_path = rosbag_proc_.getStatus().label;
                                    stopped    = rosbag_proc_.stop(8000);
                                  }
                                  if (!shutting_down_) {
                                    publishSystemState();
                                    publishRosbagList();
                                  }
                                  respond(stopped, stopped ? ("Rosbag saved: " + saved_path) : "Rosbag is not recording.");
                                }).detach();
                              });

      // 5.5 Rosbag 一覧取得
      server_->registerAction({"rosbag_list", "List Rosbags", "default", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                publishRosbagList(extractJsonStringField(raw_json, "dir"));
                                respond(true, "Rosbag list updated.");
                              });

      // 5.6 Rosbag 削除
      server_->registerAction({"rosbag_delete", "Delete Rosbags", "danger", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                if (!extractJsonBoolField(raw_json, "confirm", false)) {
                                  respond(false, "Deletion requires confirmation.");
                                  return;
                                }
                                std::string dir = extractJsonStringField(raw_json, "dir");
                                auto names      = extractJsonStringArrayField(raw_json, "names");
                                if (names.empty()) {
                                  std::string single = extractJsonStringField(raw_json, "name");
                                  if (!single.empty()) names.push_back(single);
                                }
                                if (names.empty()) {
                                  respond(false, "No rosbag selected.");
                                  return;
                                }
                                std::thread([this, dir, names = std::move(names), respond]() {
                                  std::string target_dir = dir;
                                  if (target_dir.empty()) {
                                    std::lock_guard<std::mutex> lock(sys_mtx_);
                                    target_dir = active_rosbag_dir_.empty() ? default_rosbag_dir_ : active_rosbag_dir_;
                                  }
                                  auto bag_st             = rosbag_proc_.getStatus();
                                  std::string active_path = bag_st.running ? bag_st.label : "";
                                  size_t deleted_cnt      = 0;
                                  uint64_t total_freed    = 0;
                                  std::vector<std::string> errors;
                                  for (const auto& name : names) {
                                    uint64_t freed = 0;
                                    std::string err;
                                    if (deleteRosbagDirectory(target_dir, name, active_path, freed, err)) {
                                      deleted_cnt++;
                                      total_freed += freed;
                                    } else {
                                      errors.push_back(err);
                                    }
                                  }
                                  if (!shutting_down_) {
                                    {
                                      std::lock_guard<std::mutex> lock(sys_mtx_);
                                      last_metrics_time_ = {};
                                    }
                                    publishSystemState();
                                    publishRosbagList(target_dir);
                                  }
                                  std::ostringstream msg;
                                  msg << std::fixed << std::setprecision(1) << "Deleted " << deleted_cnt << " rosbag(s) (freed "
                                      << (static_cast<double>(total_freed) / (1024.0 * 1024.0)) << " MB)";
                                  if (!errors.empty()) msg << ". Error: " << errors.front();
                                  respond(deleted_cnt > 0 && errors.empty(), msg.str());
                                }).detach();
                              });

      // 5.7 Data Logger セッション一覧取得
      server_->registerAction({"data_log_list", "List Data Logs", "default", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                std::string dir = extractJsonStringField(raw_json, "dir");
                                if (!dir.empty()) {
                                  std::lock_guard<std::mutex> lock(sys_mtx_);
                                  active_data_log_dir_ = dir;
                                }
                                publishDataLogList(dir);
                                respond(true, "Data log list updated.");
                              });

      // 5.8 Data Logger セッション削除 (単体・複数)
      server_->registerAction({"data_log_delete", "Delete Data Logs", "danger", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                if (!extractJsonBoolField(raw_json, "confirm", false)) {
                                  respond(false, "Deletion requires confirmation.");
                                  return;
                                }
                                std::string dir = extractJsonStringField(raw_json, "dir");
                                auto names      = extractJsonStringArrayField(raw_json, "names");
                                if (names.empty()) {
                                  std::string single = extractJsonStringField(raw_json, "name");
                                  if (!single.empty()) names.push_back(single);
                                }
                                if (names.empty()) {
                                  respond(false, "No data log session selected.");
                                  return;
                                }
                                std::thread([this, dir, names = std::move(names), respond]() {
                                  std::string target_dir = dir;
                                  if (target_dir.empty()) {
                                    std::lock_guard<std::mutex> lock(sys_mtx_);
                                    target_dir = active_data_log_dir_.empty() ? default_data_log_dir_ : active_data_log_dir_;
                                  }
                                  size_t deleted_cnt   = 0;
                                  uint64_t total_freed = 0;
                                  std::vector<std::string> errors;
                                  for (const auto& name : names) {
                                    uint64_t freed = 0;
                                    std::string err;
                                    if (deleteDataLogSession(target_dir, name, freed, err)) {
                                      deleted_cnt++;
                                      total_freed += freed;
                                    } else {
                                      errors.push_back(err);
                                    }
                                  }
                                  if (!shutting_down_) {
                                    {
                                      std::lock_guard<std::mutex> lock(sys_mtx_);
                                      last_metrics_time_ = {};
                                    }
                                    publishSystemState();
                                    publishDataLogList(target_dir);
                                  }
                                  std::ostringstream msg;
                                  msg << "Deleted " << deleted_cnt << " session(s) (freed ";
                                  if (total_freed >= 1024ULL * 1024ULL) {
                                    msg << std::fixed << std::setprecision(2) << (static_cast<double>(total_freed) / (1024.0 * 1024.0)) << " MB)";
                                  } else {
                                    msg << std::fixed << std::setprecision(1) << (static_cast<double>(total_freed) / 1024.0) << " KB)";
                                  }
                                  if (!errors.empty()) msg << ". Error: " << errors.front();
                                  respond(deleted_cnt > 0 && errors.empty(), msg.str());
                                }).detach();
                              });

      // 5.9 Data Logger CSV ファイル単体削除 (オプションで空になったセッションディレクトリも削除)
      server_->registerAction({"data_log_delete_file", "Delete Data Log File", "danger", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                if (!extractJsonBoolField(raw_json, "confirm", false)) {
                                  respond(false, "Deletion requires confirmation.");
                                  return;
                                }
                                std::string dir       = extractJsonStringField(raw_json, "dir");
                                std::string session   = extractJsonStringField(raw_json, "session");
                                std::string file      = extractJsonStringField(raw_json, "file");
                                bool remove_empty_dir = extractJsonBoolField(raw_json, "remove_empty_dir", true);
                                if (session.empty() || file.empty()) {
                                  respond(false, "Session and file name are required.");
                                  return;
                                }
                                std::thread([this, dir, session, file, remove_empty_dir, respond]() {
                                  std::string target_dir = dir;
                                  if (target_dir.empty()) {
                                    std::lock_guard<std::mutex> lock(sys_mtx_);
                                    target_dir = active_data_log_dir_.empty() ? default_data_log_dir_ : active_data_log_dir_;
                                  }
                                  uint64_t freed   = 0;
                                  bool dir_removed = false;
                                  std::string err;
                                  bool ok = deleteDataLogFile(target_dir, session, file, freed, err, remove_empty_dir, &dir_removed);
                                  if (!shutting_down_) {
                                    {
                                      std::lock_guard<std::mutex> lock(sys_mtx_);
                                      last_metrics_time_ = {};
                                    }
                                    publishSystemState();
                                    publishDataLogList(target_dir);
                                  }
                                  if (!ok) {
                                    respond(false, err);
                                    return;
                                  }
                                  std::ostringstream msg;
                                  msg << "Deleted " << session << "/" << file << " (freed " << std::fixed << std::setprecision(1)
                                      << (static_cast<double>(freed) / 1024.0) << " KB)";
                                  if (dir_removed) {
                                    msg << " & removed empty dir '" << session << "'";
                                  }
                                  respond(true, msg.str());
                                }).detach();
                              });

      // 6. ROS トピック一覧更新
      server_->registerAction({"refresh_topics", "Refresh Topics", "default", "system"},
                              [this](const std::string& /*raw_json*/, WebViewerServer::ActionResponder respond) {
                                publishSystemState();
                                respond(true, "Topic list refreshed.");
                              });

      // 6.5 YAML パラメータファイル一覧取得
      server_->registerAction({"config_list", "List Configs", "default", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                if (raw_json.find("\"config_dir\"") != std::string::npos) {
                                  std::string new_dir = extractJsonStringField(raw_json, "config_dir");
                                  std::lock_guard<std::mutex> lock(sys_mtx_);
                                  custom_config_dir_ = new_dir;
                                }
                                publishConfigList();
                                auto files = scanConfigFiles(getConfigSearchDirs());
                                respond(true, "Found " + std::to_string(files.size()) + " YAML file(s).");
                              });

      // 6.6 YAML パラメータ読み込み
      server_->registerAction({"config_read", "Read Config", "default", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                std::string file = extractJsonStringField(raw_json, "file");
                                std::string err;
                                respond(publishConfigData(file, err), err.empty() ? ("Loaded " + file) : err);
                              });

      // 6.7 YAML パラメータ一括保存
      server_->registerAction({"config_save_params", "Save Config Params", "primary", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                std::string file = extractJsonStringField(raw_json, "file");
                                auto keys        = extractJsonStringArrayField(raw_json, "keys");
                                auto values      = extractJsonStringArrayField(raw_json, "values");
                                std::string full_path = resolveConfigFilePath(file);
                                if (full_path.empty()) {
                                  respond(false, "Config file not found: " + file);
                                  return;
                                }
                                if (keys.empty() || keys.size() != values.size()) {
                                  respond(false, "No parameter updates specified.");
                                  return;
                                }
                                std::vector<std::pair<std::string, std::string>> updates;
                                for (size_t i = 0; i < keys.size(); ++i) updates.emplace_back(keys[i], values[i]);
                                size_t updated_cnt = 0;
                                std::string err;
                                if (!updateYamlParametersInPlace(full_path, updates, updated_cnt, err)) {
                                  respond(false, err);
                                  return;
                                }
                                publishConfigData(file, err);
                                std::string msg = "Saved " + std::to_string(updated_cnt) + " change(s) to " + file;
                                if (nav_proc_.isRunning()) msg += " (Restart Nav to apply)";
                                respond(true, msg);
                              });

      // 6.8 YAML 生テキスト保存
      server_->registerAction({"config_save_raw", "Save Raw YAML", "primary", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                std::string file      = extractJsonStringField(raw_json, "file");
                                std::string raw_text  = extractJsonStringField(raw_json, "raw");
                                std::string full_path = resolveConfigFilePath(file);
                                if (full_path.empty()) {
                                  respond(false, "Config file not found: " + file);
                                  return;
                                }
                                std::ofstream ofs(full_path, std::ios::trunc);
                                if (!ofs) {
                                  respond(false, "Failed to write file: " + full_path);
                                  return;
                                }
                                ofs << raw_text;
                                if (!raw_text.empty() && raw_text.back() != '\n') ofs << "\n";
                                ofs.close();
                                std::string err;
                                publishConfigData(file, err);
                                respond(true, "Saved " + file);
                              });

      // 7. PC シャットダウン
      server_->registerAction({"system_shutdown", "Shutdown", "danger", "system"},
                              [this](const std::string& raw_json, WebViewerServer::ActionResponder respond) {
                                if (!extractJsonBoolField(raw_json, "confirm", false)) {
                                  respond(false, "Shutdown rejected: confirmation is required.");
                                  return;
                                }
                                std::thread([this, respond]() {
                                  {
                                    std::lock_guard<std::mutex> lock(sys_mtx_);
                                    rosbag_proc_.stop(5000);
                                    nav_proc_.stop(5000);
                                  }
                                  if (!shutting_down_) publishSystemState();
                                  std::string msg;
                                  bool ok = executeShutdownCommand(shutdown_command_, msg);
                                  respond(ok, msg);
                                }).detach();
                              });
    }

    /**
     * @brief Gather process status, system metrics, ROS topics, peer viewers, and data logger state, and update the server system state JSON
     */
    void publishSystemState() {
      auto launch_files = scanLaunchFiles(getLaunchSearchDirs());
      auto nav_st       = nav_proc_.getStatus();
      auto bag_st       = rosbag_proc_.getStatus();

      std::string bag_dir;
      std::string data_log_dir;
      std::string current_launch_dir;
      {
        std::lock_guard<std::mutex> lock(sys_mtx_);
        bag_dir            = active_rosbag_dir_.empty() ? default_rosbag_dir_ : active_rosbag_dir_;
        data_log_dir       = active_data_log_dir_.empty() ? default_data_log_dir_ : active_data_log_dir_;
        current_launch_dir = custom_launch_dir_.empty() ? default_launch_dir_ : custom_launch_dir_;
      }

      auto topics_map = this->get_topic_names_and_types();

      system_metrics_t metrics;
      {
        std::lock_guard<std::mutex> lock(sys_mtx_);
        auto now = std::chrono::steady_clock::now();
        if (last_metrics_time_.time_since_epoch().count() == 0 ||
            std::chrono::duration<double>(now - last_metrics_time_).count() >= 0.5) {
          last_metrics_      = sys_monitor_.sample(bag_dir);
          last_metrics_time_ = now;
        }
        metrics = last_metrics_;
      }

      if (viewer_registry_pub_) {
        std_msgs::msg::String reg_msg;
        reg_msg.data = "{\"id\":\"mpc_navigation\",\"label\":\"mpc_navigation\",\"description\":\"Navigation / MPC\",\"port\":" +
                       std::to_string(server_port_) + "}";
        viewer_registry_pub_->publish(reg_msg);
      }

      std::vector<peer_viewer_info_t> active_peers;
      {
        std::lock_guard<std::mutex> lock(peer_mtx_);
        auto now = std::chrono::steady_clock::now();
        for (auto it = peer_viewers_.begin(); it != peer_viewers_.end();) {
          if (std::chrono::duration<double>(now - it->second.last_seen).count() > 4.0) {
            it = peer_viewers_.erase(it);
          } else {
            active_peers.push_back(it->second);
            ++it;
          }
        }
      }

      // Detect active backend mode (SLAM vs Localization) from peer registry + ROS graph nodes
      bool slam_active = false;
      bool loc_active  = false;
      bool nav_nodes_active = nav_st.running;
      for (const auto& pv : active_peers) {
        if (pv.id == "simple_slam" && pv.launch_running) slam_active = true;
        if (pv.id == "simple_localization" && pv.launch_running) loc_active = true;
      }
      try {
        for (const auto& full : this->get_node_names()) {
          std::string base = full;
          auto slash       = base.find_last_of('/');
          if (slash != std::string::npos) base = base.substr(slash + 1);
          if (base == "pose_graph_optimizer" || base == "map_builder" || base == "loop_closure") slam_active = true;
          else if (base == "map_localizer" || base == "initial_pose_estimator") loc_active = true;
          else if (base == "mpc_path_planner_node" || base == "control_node") nav_nodes_active = true;
        }
      } catch (const std::exception&) {
      }
      const char* act_mode = slam_active ? "slam" : (loc_active ? "localization" : "none");
      {
        std::lock_guard<std::mutex> lock(nav_mtx_);
        active_mode_ = act_mode;
      }
      std::string pose_reason;
      const bool pose_ready = evaluatePoseReadiness(pose_reason);

      bool data_log_active = false;
      {
        std::lock_guard<std::mutex> lock(data_log_live_mtx_);
        if (last_data_log_rx_time_.time_since_epoch().count() > 0 &&
            std::chrono::duration<double>(std::chrono::steady_clock::now() - last_data_log_rx_time_).count() <= 5.0) {
          data_log_active = true;
        }
      }
      const bool data_logger_running = isDataLoggerNodeRunning();

      std::ostringstream ss;
      ss << "{\"type\":\"system_state\",\"launch_dir\":\"" << escapeJsonString(current_launch_dir)
         << "\",\"active_mode\":\"" << act_mode
         << "\",\"pose_ready\":" << (pose_ready ? "true" : "false")
         << ",\"pose_reason\":\"" << escapeJsonString(pose_reason) << "\",\"launch_files\":[";
      for (size_t i = 0; i < launch_files.size(); ++i) {
        if (i > 0) ss << ",";
        ss << "{\"name\":\"" << escapeJsonString(launch_files[i].name) << "\",\"path\":\"" << escapeJsonString(launch_files[i].path) << "\"}";
      }
      ss << "],\"nav\":{\"running\":" << (nav_st.running ? "true" : "false") << ",\"launch_file\":\"" << escapeJsonString(nav_st.label)
         << "\",\"uptime_sec\":" << nav_st.elapsed_sec << "},\"rosbag\":{\"recording\":" << (bag_st.running ? "true" : "false")
         << ",\"default_dir\":\"" << escapeJsonString(default_rosbag_dir_) << "\",\"dir\":\"" << escapeJsonString(bag_dir)
         << "\",\"output_path\":\"" << escapeJsonString(bag_st.label) << "\",\"duration_sec\":" << bag_st.elapsed_sec
         << ",\"topic_count\":" << active_rosbag_topic_count_.load() << "},\"data_log\":{\"default_dir\":\""
         << escapeJsonString(default_data_log_dir_) << "\",\"dir\":\"" << escapeJsonString(data_log_dir)
         << "\",\"active\":" << (data_log_active ? "true" : "false")
         << ",\"logger_running\":" << (data_logger_running ? "true" : "false") << "},\"metrics\":{";
      ss << std::fixed << std::setprecision(1);
      ss << "\"cpu\":" << metrics.cpu_percent << ",\"cores\":[";
      for (size_t i = 0; i < metrics.cpu_cores.size(); ++i) {
        if (i > 0) ss << ",";
        ss << metrics.cpu_cores[i];
      }
      ss << "],\"mem_used_mb\":" << metrics.mem_used_mb << ",\"mem_total_mb\":" << metrics.mem_total_mb << ",\"mem_pct\":" << metrics.mem_percent
         << ",\"has_temp\":" << (metrics.has_temp ? "true" : "false") << ",\"temp_c\":" << metrics.cpu_temp_c
         << ",\"disk_free_gb\":" << metrics.disk_free_gb << ",\"disk_total_gb\":" << metrics.disk_total_gb
         << ",\"disk_pct\":" << metrics.disk_used_percent;
      ss << std::setprecision(2);
      ss << ",\"load\":[" << metrics.load_1m << "," << metrics.load_5m << "," << metrics.load_15m << "]},\"topics\":[";

      bool first_topic = true;
      for (const auto& kv : topics_map) {
        if (!first_topic) ss << ",";
        first_topic           = false;
        std::string type_name = kv.second.empty() ? "" : kv.second.front();
        ss << "{\"name\":\"" << escapeJsonString(kv.first) << "\",\"type\":\"" << escapeJsonString(type_name) << "\"}";
      }
      ss << "],\"viewers\":[{\"id\":\"mpc_navigation\",\"label\":\"mpc_navigation\",\"description\":\"Navigation / MPC\",\"port\":" << server_port_
         << ",\"online\":true,\"current\":true,\"launch_running\":" << (nav_nodes_active ? "true" : "false")
         << ",\"launch_file\":\"" << escapeJsonString(nav_st.label) << "\"}";
      for (const auto& pv : active_peers) {
        const bool pv_run = pv.launch_running || (pv.id == "simple_slam" && slam_active) ||
                            (pv.id == "simple_localization" && loc_active);
        ss << ",{\"id\":\"" << escapeJsonString(pv.id) << "\",\"label\":\"" << escapeJsonString(pv.label) << "\",\"description\":\""
           << escapeJsonString(pv.description) << "\",\"port\":" << pv.port << ",\"online\":true,\"current\":false,\"launch_running\":"
           << (pv_run ? "true" : "false") << ",\"launch_file\":\"" << escapeJsonString(pv.launch_file) << "\"}";
      }
      ss << "]," << buildPluginPayloadFieldsJson() << "}";
      server_->updateSystemStateJson(ss.str());
    }

    /**
     * @brief Scan the rosbag directory for recorded bags and disk usage, and broadcast the list to web clients
     * @param dir_override Optional directory path overriding the active rosbag directory
     */
    void publishRosbagList(const std::string& dir_override = "") {
      std::string target_dir = dir_override;
      if (target_dir.empty()) {
        std::lock_guard<std::mutex> lock(sys_mtx_);
        target_dir = active_rosbag_dir_.empty() ? default_rosbag_dir_ : active_rosbag_dir_;
      }

      auto bag_st             = rosbag_proc_.getStatus();
      std::string active_path = bag_st.running ? bag_st.label : "";
      auto bags               = scanRosbags(target_dir, active_path);

      std::string expanded = expandHomePath(target_dir);
      std::error_code ec;
      bool dir_exists      = std::filesystem::exists(expanded, ec) && std::filesystem::is_directory(expanded, ec);
      uint64_t total_bytes = 0;
      for (const auto& b : bags) total_bytes += b.size_bytes;

      std::filesystem::path sp_target(expanded);
      while (!sp_target.empty() && !std::filesystem::exists(sp_target, ec)) {
        auto parent = sp_target.parent_path();
        if (parent == sp_target) break;
        sp_target = parent;
      }
      if (sp_target.empty() || !std::filesystem::exists(sp_target, ec)) sp_target = "/";
      auto si              = std::filesystem::space(sp_target, ec);
      double disk_free_gb  = (!ec && si.capacity > 0) ? (static_cast<double>(si.available) / (1024.0 * 1024.0 * 1024.0)) : 0.0;
      double disk_total_gb = (!ec && si.capacity > 0) ? (static_cast<double>(si.capacity) / (1024.0 * 1024.0 * 1024.0)) : 0.0;

      std::ostringstream ss;
      ss << "{\"type\":\"rosbag_list\",\"dir\":\"" << escapeJsonString(target_dir) << "\",\"resolved_dir\":\"" << escapeJsonString(expanded)
         << "\",\"exists\":" << (dir_exists ? "true" : "false") << ",\"total_bytes\":" << total_bytes;
      ss << std::fixed << std::setprecision(1) << ",\"disk_free_gb\":" << disk_free_gb << ",\"disk_total_gb\":" << disk_total_gb << ",\"bags\":[";
      for (size_t i = 0; i < bags.size(); ++i) {
        if (i > 0) ss << ",";
        const auto& b = bags[i];
        ss << "{\"name\":\"" << escapeJsonString(b.name) << "\",\"storage\":\"" << escapeJsonString(b.storage_type) << "\",\"modified\":\""
           << escapeJsonString(b.modified_str) << "\",\"size_bytes\":" << b.size_bytes << ",\"file_count\":" << b.file_count
           << ",\"has_metadata\":" << (b.has_metadata ? "true" : "false") << ",\"is_recording\":" << (b.is_recording ? "true" : "false") << "}";
      }
      ss << "]}";
      server_->broadcastJson(ss.str());
    }

    /**
     * @brief Register HTTP GET routes for downloading and live-tailing data logger CSV files
     */
    void registerDataLogHttpRoutes() {
      server_->registerHttpGetHandler(
          "/api/data_log/csv", [this](const std::string& /*path*/, const std::unordered_map<std::string, std::string>& query) -> http_get_response_t {
            http_get_response_t resp;
            auto get_q = [&](const std::string& k) -> std::string {
              auto it = query.find(k);
              return (it != query.end()) ? it->second : "";
            };

            std::string dir        = get_q("dir");
            std::string session    = get_q("session");
            std::string file       = get_q("file");
            std::string dl         = get_q("download");
            std::string offset_str = get_q("offset");

            if (dir.empty()) {
              std::lock_guard<std::mutex> lock(sys_mtx_);
              dir = active_data_log_dir_.empty() ? default_data_log_dir_ : active_data_log_dir_;
            }

            std::filesystem::path full_path;
            std::string err;
            if (!resolveDataLogFilePath(dir, session, file, full_path, err)) {
              resp.status = 404;
              resp.body   = err;
              return resp;
            }

            std::error_code ec;
            uint64_t sz = std::filesystem::file_size(full_path, ec);
            if (ec) {
              resp.status = 500;
              resp.body   = "Failed to stat CSV file.";
              return resp;
            }

            const bool is_download = (dl == "1" || dl == "true");
            uint64_t offset        = 0;
            bool has_offset        = false;
            if (!is_download && !offset_str.empty()) {
              char* end_ptr = nullptr;
              unsigned long long parsed = std::strtoull(offset_str.c_str(), &end_ptr, 10);
              if (end_ptr != offset_str.c_str() && *end_ptr == '\0') {
                offset     = static_cast<uint64_t>(parsed);
                has_offset = true;
              }
            }

            resp.status       = 200;
            resp.content_type = "text/csv; charset=utf-8";

            if (has_offset && offset > sz) {
              resp.headers.emplace_back("X-Truncated", "1");
              resp.headers.emplace_back("X-File-Size", "0");
              resp.headers.emplace_back("X-File-Total-Size", std::to_string(sz));
              return resp;
            }
            if (has_offset && offset == sz) {
              resp.headers.emplace_back("X-File-Size", std::to_string(offset));
              resp.headers.emplace_back("X-File-Total-Size", std::to_string(sz));
              resp.headers.emplace_back("X-More", "0");
              return resp;
            }

            constexpr uint64_t kMaxFullBytes  = 64ULL * 1024ULL * 1024ULL;
            constexpr uint64_t kMaxChunkBytes = 8ULL * 1024ULL * 1024ULL;
            if (is_download && sz > kMaxFullBytes) {
              resp.status = 413;
              resp.body   = "CSV file exceeds 64 MB limit.";
              return resp;
            }
            if (!has_offset && sz > kMaxFullBytes) {
              resp.status = 413;
              resp.body   = "CSV file exceeds 64 MB limit.";
              return resp;
            }

            std::ifstream ifs(full_path, std::ios::binary);
            if (!ifs) {
              resp.status = 500;
              resp.body   = "Failed to open CSV file.";
              return resp;
            }

            if (is_download) {
              std::ostringstream ss;
              ss << ifs.rdbuf();
              std::string safe_dl      = sanitizeBagPrefix(session) + "_" + file;
              resp.content_disposition = "attachment; filename=\"" + safe_dl + "\"";
              resp.body                = ss.str();
              return resp;
            }

            if (offset > 0) {
              ifs.seekg(static_cast<std::streamoff>(offset), std::ios::beg);
            }
            const uint64_t avail   = (sz > offset) ? (sz - offset) : 0;
            const uint64_t to_read = has_offset ? std::min(avail, kMaxChunkBytes) : avail;

            std::string chunk(static_cast<size_t>(to_read), '\0');
            if (to_read > 0) {
              ifs.read(chunk.data(), static_cast<std::streamsize>(to_read));
              chunk.resize(static_cast<size_t>(ifs.gcount()));
            }

            // Trim to last complete newline so live-tailing never delivers a half-written row
            size_t last_nl = chunk.rfind('\n');
            if (last_nl != std::string::npos) {
              chunk.resize(last_nl + 1);
            } else if (has_offset) {
              chunk.clear();
            }

            const uint64_t new_offset = offset + static_cast<uint64_t>(chunk.size());
            resp.headers.emplace_back("X-File-Size", std::to_string(new_offset));
            resp.headers.emplace_back("X-File-Total-Size", std::to_string(sz));
            resp.headers.emplace_back("X-More", (new_offset < sz && !chunk.empty()) ? "1" : "0");
            resp.body = std::move(chunk);
            return resp;
          });
    }

    /**
     * @brief Check whether a data_logger node is currently present in the ROS 2 node graph
     * @return True if any active ROS 2 node name contains "data_logger", false otherwise
     */
    bool isDataLoggerNodeRunning() const {
      try {
        auto names = this->get_node_names();
        for (const auto& n : names) {
          if (n.find("data_logger") != std::string::npos) return true;
        }
      } catch (...) {
      }
      return false;
    }

    /**
     * @brief Flush buffered live data logger rows and broadcast them to connected web clients as JSON
     */
    void flushDataLogStream() {
      if (shutting_down_ || !server_ || server_->clientCount() == 0) return;
      std::unordered_map<std::string, data_log_stream_batch_t> batches;
      {
        std::lock_guard<std::mutex> lock(data_log_live_mtx_);
        if (pending_stream_batches_.empty()) return;
        batches.swap(pending_stream_batches_);
      }

      std::ostringstream ss;
      ss << "{\"type\":\"data_log_stream\",\"streams\":[";
      bool first_s = true;
      for (const auto& kv : batches) {
        if (kv.second.rows.empty()) continue;
        if (!first_s) ss << ",";
        first_s = false;
        ss << "{\"file\":\"" << escapeJsonString(kv.first) << "\",\"headers\":\"" << escapeJsonString(kv.second.headers) << "\",\"rows\":[";
        for (size_t i = 0; i < kv.second.rows.size(); ++i) {
          if (i > 0) ss << ",";
          ss << "\"" << escapeJsonString(kv.second.rows[i]) << "\"";
        }
        ss << "]}";
      }
      ss << "]}";
      if (!first_s) {
        server_->broadcastJson(ss.str());
      }
    }

    /**
     * @brief Scan data log sessions and disk usage and broadcast the session list to web clients
     * @param dir_override Optional directory path overriding the active data log directory
     */
    void publishDataLogList(const std::string& dir_override = "") {
      std::string target_dir = dir_override;
      if (target_dir.empty()) {
        std::lock_guard<std::mutex> lock(sys_mtx_);
        target_dir = active_data_log_dir_.empty() ? default_data_log_dir_ : active_data_log_dir_;
      }

      auto sessions        = scanDataLogs(target_dir);
      std::string expanded = expandHomePath(target_dir);
      std::error_code ec;
      bool dir_exists      = std::filesystem::exists(expanded, ec) && std::filesystem::is_directory(expanded, ec);
      uint64_t total_bytes = 0;
      size_t total_csvs    = 0;
      size_t empty_count   = 0;
      for (const auto& s : sessions) {
        total_bytes += s.size_bytes;
        total_csvs += s.files.size();
        if (s.files.empty() && s.other_entries == 0) empty_count++;
      }

      const int64_t now_epoch        = static_cast<int64_t>(std::time(nullptr));
      const bool data_logger_running = isDataLoggerNodeRunning();
      bool rx_active                 = false;
      std::set<std::string> live_rx_files;
      {
        std::lock_guard<std::mutex> lock(data_log_live_mtx_);
        auto now_sc = std::chrono::steady_clock::now();
        if (last_data_log_rx_time_.time_since_epoch().count() > 0 &&
            std::chrono::duration<double>(now_sc - last_data_log_rx_time_).count() <= 5.0) {
          rx_active = true;
        }
        for (auto it = active_data_log_files_.begin(); it != active_data_log_files_.end();) {
          if (std::chrono::duration<double>(now_sc - it->second).count() <= 15.0) {
            live_rx_files.insert(it->first);
            ++it;
          } else {
            it = active_data_log_files_.erase(it);
          }
        }
      }

      std::filesystem::path sp_target(expanded);
      while (!sp_target.empty() && !std::filesystem::exists(sp_target, ec)) {
        auto parent = sp_target.parent_path();
        if (parent == sp_target) break;
        sp_target = parent;
      }
      if (sp_target.empty() || !std::filesystem::exists(sp_target, ec)) sp_target = "/";
      auto si              = std::filesystem::space(sp_target, ec);
      double disk_free_gb  = (!ec && si.capacity > 0) ? (static_cast<double>(si.available) / (1024.0 * 1024.0 * 1024.0)) : 0.0;
      double disk_total_gb = (!ec && si.capacity > 0) ? (static_cast<double>(si.capacity) / (1024.0 * 1024.0 * 1024.0)) : 0.0;

      std::ostringstream ss;
      ss << "{\"type\":\"data_log_list\",\"dir\":\"" << escapeJsonString(target_dir) << "\",\"resolved_dir\":\""
         << escapeJsonString(expanded) << "\",\"exists\":" << (dir_exists ? "true" : "false") << ",\"total_bytes\":" << total_bytes
         << ",\"total_csvs\":" << total_csvs << ",\"empty_count\":" << empty_count
         << ",\"logging_active\":" << (rx_active ? "true" : "false")
         << ",\"logger_running\":" << (data_logger_running ? "true" : "false");
      ss << std::fixed << std::setprecision(1) << ",\"disk_free_gb\":" << disk_free_gb << ",\"disk_total_gb\":" << disk_total_gb
         << ",\"sessions\":[";
      for (size_t i = 0; i < sessions.size(); ++i) {
        if (i > 0) ss << ",";
        const auto& s          = sessions[i];
        bool sess_recent_mtime = (s.mtime_epoch > 0 && (now_epoch - s.mtime_epoch) <= 15);
        bool sess_is_current   = (i == 0 && (data_logger_running || rx_active));
        bool sess_is_live      = sess_recent_mtime || (i == 0 && rx_active);
        for (const auto& f : s.files) {
          if ((f.mtime_epoch > 0 && (now_epoch - f.mtime_epoch) <= 15) || (i == 0 && live_rx_files.count(f.name) > 0)) {
            sess_is_live = true;
            break;
          }
        }
        ss << "{\"name\":\"" << escapeJsonString(s.name) << "\",\"modified\":\"" << escapeJsonString(s.modified_str)
           << "\",\"size_bytes\":" << s.size_bytes << ",\"csv_count\":" << s.files.size()
           << ",\"other_count\":" << s.other_entries
           << ",\"empty\":" << ((s.files.empty() && s.other_entries == 0) ? "true" : "false")
           << ",\"is_live\":" << (sess_is_live ? "true" : "false")
           << ",\"is_current\":" << (sess_is_current ? "true" : "false") << ",\"files\":[";
        for (size_t j = 0; j < s.files.size(); ++j) {
          if (j > 0) ss << ",";
          const auto& f     = s.files[j];
          bool file_is_live = (f.mtime_epoch > 0 && (now_epoch - f.mtime_epoch) <= 15) || (i == 0 && live_rx_files.count(f.name) > 0);
          ss << "{\"name\":\"" << escapeJsonString(f.name) << "\",\"size_bytes\":" << f.size_bytes << ",\"modified\":\""
             << escapeJsonString(f.modified_str) << "\",\"is_live\":" << (file_is_live ? "true" : "false") << "}";
        }
        ss << "]}";
      }
      ss << "]}";
      server_->broadcastJson(ss.str());
    }

    /**
     * @brief Look up the latest TF transform from a source frame to the map frame
     * @param src_frame Source coordinate frame ID
     * @param ok Optional output flag set to true on success and false on TF lookup failure
     * @return 4x4 homogeneous transform matrix to the map frame, or identity on failure
     */
    Eigen::Matrix4f lookupToMap(const std::string& src_frame, bool* ok = nullptr) const {
      if (ok) *ok = true;
      if (src_frame.empty() || src_frame == map_frame_id_) return Eigen::Matrix4f::Identity();
      try {
        geometry_msgs::msg::TransformStamped t = tf_buffer_->lookupTransform(map_frame_id_, src_frame, tf2::TimePointZero);
        return tf2::transformToEigen(t.transform).matrix().cast<float>();
      } catch (const tf2::TransformException&) {
        if (ok) *ok = false;
        return Eigen::Matrix4f::Identity();
      }
    }

    std::string activeDisplayFrame() const {
      if (map_frame_id_ == base_frame_id_) return base_frame_id_;
      if (tf_buffer_ && tf_buffer_->canTransform(map_frame_id_, base_frame_id_, tf2::TimePointZero)) {
        return map_frame_id_;
      }
      if (isPersonFollowerAvailable()) {
        return base_frame_id_;
      }
      return map_frame_id_;
    }

    /**
     * @brief Extract 3D points from a PointCloud2 message and transform them into the active display frame
     * @param msg Input PointCloud2 message
     * @return Shared pointer to the extracted points in the display frame, or nullptr if TF lookup fails
     */
    std::shared_ptr<std::vector<Eigen::Vector3f>> extractCloudToMap(const sensor_msgs::msg::PointCloud2& msg) {
      const std::string disp_frame = activeDisplayFrame();
      const std::string src_frame  = msg.header.frame_id.empty() ? disp_frame : msg.header.frame_id;
      geometry_msgs::msg::TransformStamped tf_cloud;
      const geometry_msgs::msg::TransformStamped* tf_ptr = nullptr;
      if (src_frame != disp_frame) {
        try {
          tf_cloud = tf_buffer_->lookupTransform(disp_frame, src_frame, tf2::TimePointZero);
          tf_ptr   = &tf_cloud;
        } catch (const tf2::TransformException&) {
          return nullptr;
        }
      }
      return std::make_shared<std::vector<Eigen::Vector3f>>(mpc_terrain::extract_points_from_pointcloud2(msg, tf_ptr));
    }

    /**
     * @brief Downsample and publish the fused map and scan point clouds and rebuild the 2.5D terrain map layer
     * @param force_send If true, bypass rate-limiting intervals and immediately publish both layers
     */
    void publishFusedCloudAndTerrain(bool force_send) {
      auto now           = std::chrono::steady_clock::now();
      bool send_cloud    = force_send || (cloud_min_period_ <= 0.0 || last_cloud_time_.time_since_epoch().count() == 0 ||
                                       std::chrono::duration<double>(now - last_cloud_time_).count() >= cloud_min_period_);
      bool build_terrain = enable_terrain_map_ && (force_send || terrain_min_period_ <= 0.0 || last_terrain_time_.time_since_epoch().count() == 0 ||
                                                   std::chrono::duration<double>(now - last_terrain_time_).count() >= terrain_min_period_);
      if (!send_cloud && !build_terrain) return;

      std::shared_ptr<const std::vector<Eigen::Vector3f>> map_pts;
      std::shared_ptr<const std::vector<Eigen::Vector3f>> scan_pts;
      {
        std::lock_guard<std::mutex> lock(cloud_mtx_);
        map_pts  = cached_map_points_;
        scan_pts = cached_scan_points_;
      }
      const size_t n_map  = map_pts ? map_pts->size() : 0;
      const size_t n_scan = scan_pts ? scan_pts->size() : 0;
      const size_t total  = n_map + n_scan;
      if (total == 0) return;

      Eigen::Vector3d center;
      double center_yaw = 0.0;
      {
        std::lock_guard<std::mutex> lock(nav_mtx_);
        center     = last_robot_pos_;
        center_yaw = last_robot_yaw_;
      }

      if (send_cloud) {
        last_cloud_time_     = now;
        const size_t stride  = (max_cloud_points_ > 0 && total > max_cloud_points_) ? ((total + max_cloud_points_ - 1) / max_cloud_points_) : 1;
        const bool filter_fp = terrain_config_.footprint.is_active();
        const double cos_yaw = std::cos(center_yaw);
        const double sin_yaw = std::sin(center_yaw);
        std::vector<float> xyz;
        xyz.reserve(((total + stride - 1) / stride) * 3);
        size_t idx = 0;
        if (map_pts) {
          for (const auto& p : *map_pts) {
            if (stride == 1 || (idx % stride) == 0) {
              xyz.push_back(p.x());
              xyz.push_back(p.y());
              xyz.push_back(p.z());
            }
            ++idx;
          }
        }
        if (scan_pts) {
          for (const auto& p : *scan_pts) {
            if (filter_fp && terrain_config_.footprint.contains_world(p.x(), p.y(), center.x(), center.y(), cos_yaw, sin_yaw)) {
              ++idx;
              continue;
            }
            if (stride == 1 || (idx % stride) == 0) {
              xyz.push_back(p.x());
              xyz.push_back(p.y());
              xyz.push_back(p.z());
            }
            ++idx;
          }
        }
        uint32_t pt_count = static_cast<uint32_t>(xyz.size() / 3);
        cloud_pt_count_   = pt_count;
        server_->updateBinaryLayer(WebBinaryType::POINT_CLOUD, packPointCloudFrame(WebBinaryType::POINT_CLOUD, xyz.data(), pt_count));
      }

      if (build_terrain) {
        last_terrain_time_ = now;
        auto tmap = std::make_shared<mpc_terrain::TerrainMap25D>(terrain_config_);
        tmap->build_from_point_sets(map_pts.get(), scan_pts.get(), center.x(), center.y(), center.z(), center_yaw);
        {
          std::lock_guard<std::mutex> lock(terrain_mtx_);
          latest_terrain_ = tmap;
        }
        if (!tmap->empty()) {
          const auto& elev = tmap->elevation_data();
          const auto& cost = tmap->cost_data();
          std::vector<uint8_t> cost_u8(cost.size(), 0);
          for (size_t i = 0; i < cost.size(); ++i) {
            cost_u8[i] = static_cast<uint8_t>(std::clamp(static_cast<int>(std::lround(cost[i] * 100.0f)), 0, 100));
          }
          auto frame = packTerrainMapFrame(static_cast<uint32_t>(tmap->width()), static_cast<uint32_t>(tmap->height()),
                                           static_cast<float>(tmap->resolution()), static_cast<float>(tmap->origin_x()),
                                           static_cast<float>(tmap->origin_y()), static_cast<float>(center.z()), elev.data(), cost_u8.data(),
                                           elev.size());
          server_->updateBinaryLayer(WebBinaryType::TERRAIN_MAP, std::move(frame));
        }
      }
    }

    /**
     * @brief Handle incoming global map PointCloud2 messages, cache map points, and trigger a cloud and terrain refresh
     * @param msg Incoming global map PointCloud2 message
     */
    void mapPointCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
      auto pts = extractCloudToMap(*msg);
      if (!pts) return;
      {
        std::lock_guard<std::mutex> lock(cloud_mtx_);
        cached_map_points_ = std::move(pts);
      }
      if (server_->clientCount() == 0) {
        pending_map_refresh_.store(true);
        return;
      }
      publishFusedCloudAndTerrain(true);
    }

    /**
     * @brief Handle incoming live scan PointCloud2 messages with rate limiting and update cached scan points
     * @param msg Incoming sensor PointCloud2 message
     */
    void pointCloudCallback(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
      if (server_->clientCount() == 0) return;
      auto now           = std::chrono::steady_clock::now();
      bool send_cloud    = (cloud_min_period_ <= 0.0 || last_cloud_time_.time_since_epoch().count() == 0 ||
                         std::chrono::duration<double>(now - last_cloud_time_).count() >= cloud_min_period_);
      bool build_terrain = enable_terrain_map_ && (terrain_min_period_ <= 0.0 || last_terrain_time_.time_since_epoch().count() == 0 ||
                                                   std::chrono::duration<double>(now - last_terrain_time_).count() >= terrain_min_period_);
      if (!send_cloud && !build_terrain) return;

      auto pts = extractCloudToMap(*msg);
      if (!pts) return;
      {
        std::lock_guard<std::mutex> lock(cloud_mtx_);
        cached_scan_points_ = std::move(pts);
      }
      publishFusedCloudAndTerrain(false);
    }

    /**
     * @brief Handle incoming OccupancyGrid messages and update the binary grid map layer on the web server
     * @param msg Incoming OccupancyGrid message
     */
    void gridMapCallback(const nav_msgs::msg::OccupancyGrid::ConstSharedPtr msg) {
      const uint32_t w = msg->info.width;
      const uint32_t h = msg->info.height;
      if (w == 0 || h == 0 || msg->data.size() < static_cast<size_t>(w) * h) return;

      auto frame = packGridMapFrame(w, h, msg->info.resolution, static_cast<float>(msg->info.origin.position.x),
                                    static_cast<float>(msg->info.origin.position.y), static_cast<float>(msg->info.origin.position.z),
                                    msg->data.data(), static_cast<size_t>(w) * h);
      server_->updateBinaryLayer(WebBinaryType::GRID_MAP, std::move(frame));
    }

    /**
     * @brief Handle incoming global Path messages and update the global path binary layer
     * @param msg Incoming global Path message
     */
    void globalPathCallback(const nav_msgs::msg::Path::SharedPtr msg) {
      std::vector<float> xyz;
      xyz.reserve(msg->poses.size() * 3);
      for (const auto& ps : msg->poses) {
        xyz.push_back(static_cast<float>(ps.pose.position.x));
        xyz.push_back(static_cast<float>(ps.pose.position.y));
        xyz.push_back(static_cast<float>(ps.pose.position.z));
      }
      uint32_t pt_count  = static_cast<uint32_t>(xyz.size() / 3);
      global_path_count_ = pt_count;
      server_->updateBinaryLayer(WebBinaryType::GLOBAL_PATH, packPointCloudFrame(WebBinaryType::GLOBAL_PATH, xyz.data(), pt_count));
    }

    /**
     * @brief Handle incoming optimized trajectory Path messages and update the optimized path binary layer
     * @param msg Incoming optimized Path message
     */
    void optiPathCallback(const nav_msgs::msg::Path::SharedPtr msg) {
      const std::string disp_frame = activeDisplayFrame();
      const std::string src_frame  = msg->header.frame_id.empty() ? disp_frame : msg->header.frame_id;
      Eigen::Matrix4f tf_mat       = Eigen::Matrix4f::Identity();
      if (src_frame != disp_frame && tf_buffer_) {
        try {
          auto t = tf_buffer_->lookupTransform(disp_frame, src_frame, tf2::TimePointZero);
          tf_mat = tf2::transformToEigen(t.transform).matrix().cast<float>();
        } catch (const tf2::TransformException&) {
        }
      }
      std::vector<float> xyz;
      xyz.reserve(msg->poses.size() * 3);
      for (const auto& ps : msg->poses) {
        Eigen::Vector4f p(static_cast<float>(ps.pose.position.x), static_cast<float>(ps.pose.position.y),
                          static_cast<float>(ps.pose.position.z), 1.0f);
        Eigen::Vector4f tp = tf_mat * p;
        xyz.push_back(tp.x());
        xyz.push_back(tp.y());
        xyz.push_back(tp.z());
      }
      uint32_t pt_count = static_cast<uint32_t>(xyz.size() / 3);
      opti_path_count_  = pt_count;
      server_->updateBinaryLayer(WebBinaryType::OPTI_PATH, packPointCloudFrame(WebBinaryType::OPTI_PATH, xyz.data(), pt_count));
    }

    /**
     * @brief Handle incoming MPPI sample trajectory MarkerArray messages and update the colored lines binary layer
     * @param msg Incoming MarkerArray message containing sampled trajectories
     */
    void samplePathCallback(const visualization_msgs::msg::MarkerArray::SharedPtr msg) {
      // DELETEALL の場合は即座にクライアント側のサンプルを消去
      for (const auto& mk : msg->markers) {
        if (mk.action == visualization_msgs::msg::Marker::DELETEALL) {
          sample_count_ = 0;
          server_->updateBinaryLayer(WebBinaryType::MPPI_SAMPLES, packColoredLinesFrame(WebBinaryType::MPPI_SAMPLES, nullptr, 0));
          return;
        }
      }

      if (server_->clientCount() == 0) return;

      auto now = std::chrono::steady_clock::now();
      if (sample_min_period_ > 0.0 && last_sample_time_.time_since_epoch().count() > 0) {
        if (std::chrono::duration<double>(now - last_sample_time_).count() < sample_min_period_) return;
      }
      last_sample_time_ = now;

      const size_t total_markers = msg->markers.size();
      const size_t stride        = (max_sample_paths_ > 0 && total_markers > max_sample_paths_)
                                       ? ((total_markers + max_sample_paths_ - 1) / max_sample_paths_)
                                       : 1;

      std::vector<float> verts;
      size_t kept_paths = 0;
      for (size_t i = 0; i < total_markers; i += stride) {
        const auto& mk = msg->markers[i];
        if (mk.points.size() < 2) continue;
        ++kept_paths;
        const float r = mk.color.r;
        const float g = mk.color.g;
        const float b = mk.color.b;
        const float a = std::max(0.15f, mk.color.a);
        for (size_t j = 0; j + 1 < mk.points.size(); ++j) {
          const auto& p0 = mk.points[j];
          const auto& p1 = mk.points[j + 1];
          verts.push_back(static_cast<float>(p0.x));
          verts.push_back(static_cast<float>(p0.y));
          verts.push_back(static_cast<float>(p0.z));
          verts.push_back(r);
          verts.push_back(g);
          verts.push_back(b);
          verts.push_back(a);

          verts.push_back(static_cast<float>(p1.x));
          verts.push_back(static_cast<float>(p1.y));
          verts.push_back(static_cast<float>(p1.z));
          verts.push_back(r);
          verts.push_back(g);
          verts.push_back(b);
          verts.push_back(a);
        }
      }

      sample_count_        = kept_paths;
      uint32_t vertex_cnt  = static_cast<uint32_t>(verts.size() / 7);
      server_->updateBinaryLayer(WebBinaryType::MPPI_SAMPLES, packColoredLinesFrame(WebBinaryType::MPPI_SAMPLES, verts.data(), vertex_cnt));
    }

    /**
     * @brief Forward ROS 2 /rosout log messages to the web viewer log buffer
     * @param msg Incoming ROS 2 log message
     */
    void rosoutCallback(const rcl_interfaces::msg::Log::SharedPtr msg) {
      web_log_entry_t entry;
      switch (msg->level) {
        case rcl_interfaces::msg::Log::DEBUG: entry.level = "DEBUG"; break;
        case rcl_interfaces::msg::Log::INFO: entry.level = "INFO"; break;
        case rcl_interfaces::msg::Log::WARN: entry.level = "WARN"; break;
        case rcl_interfaces::msg::Log::ERROR: entry.level = "ERROR"; break;
        case rcl_interfaces::msg::Log::FATAL: entry.level = "FATAL"; break;
        default: entry.level = "INFO"; break;
      }
      entry.node = msg->name;
      entry.msg  = msg->msg;
      server_->pushLog(entry);
    }

    /**
     * @brief Serialize a 4x4 Eigen matrix in column-major order as a JSON array into an output string stream
     * @param ss Output string stream to append the JSON array to
     * @param m 4x4 matrix to serialize
     */
    static void appendMat4Json(std::ostringstream& ss, const Eigen::Matrix4f& m) {
      ss << "[";
      const float* d = m.data();
      for (int i = 0; i < 16; ++i) {
        if (i > 0) ss << ",";
        ss << (std::isfinite(d[i]) ? d[i] : 0.0f);
      }
      ss << "]";
    }

    /**
     * @brief Enforce the manual teleop deadman watchdog, query the robot TF pose, and publish pose, navigation, twist, and telemetry JSON to web clients
     */
    void publishPoseAndStats() {
      // 手動操作デッドマン監視: 入力途絶やクライアント全切断時に /manual/cmd_vel を安全停止（常時実行）
      {
        bool need_watchdog_stop = false;
        {
          std::lock_guard<std::mutex> lock(nav_mtx_);
          if (manual_cmd_active_) {
            double elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now() - last_manual_cmd_time_).count();
            if (server_->clientCount() == 0 || elapsed > manual_timeout_sec_) {
              manual_cmd_active_ = false;
              need_watchdog_stop = true;
            }
          }
        }
        if (need_watchdog_stop && manual_cmd_pub_) {
          manual_cmd_pub_->publish(geometry_msgs::msg::Twist{});
        }
      }

      if (server_->clientCount() == 0) return;

      bool has_pose               = false;
      Eigen::Matrix4f latest_pose = Eigen::Matrix4f::Identity();
      std::string pose_source     = "waiting...";

      try {
        geometry_msgs::msg::TransformStamped t = tf_buffer_->lookupTransform(map_frame_id_, base_frame_id_, tf2::TimePointZero);
        latest_pose                            = tf2::transformToEigen(t.transform).matrix().cast<float>();
        pose_source                            = map_frame_id_ + "->" + base_frame_id_;
        has_pose                               = true;
        const int64_t stamp_ns                 = static_cast<int64_t>(t.header.stamp.sec) * 1000000000LL + static_cast<int64_t>(t.header.stamp.nanosec);
        const auto now_sc                      = std::chrono::steady_clock::now();
        {
          std::lock_guard<std::mutex> lock(nav_mtx_);
          last_robot_pos_ = Eigen::Vector3d(t.transform.translation.x, t.transform.translation.y, t.transform.translation.z);
          last_robot_yaw_ = tf2::getYaw(t.transform.rotation);
          if (stamp_ns == 0 || stamp_ns != last_tf_stamp_ns_) {
            last_tf_stamp_ns_    = stamp_ns;
            last_tf_update_wall_ = now_sc;
            has_live_tf_         = true;
          } else if (std::chrono::duration<double>(now_sc - last_tf_update_wall_).count() > 3.0) {
            has_live_tf_ = false;
            has_pose     = false;
            pose_source  = "stale TF (" + map_frame_id_ + "->" + base_frame_id_ + ")";
          }
        }
      } catch (const tf2::TransformException& ex) {
        if (++tf_warn_cnt_ % 200 == 1) {
          RCLCPP_DEBUG(this->get_logger(), "TF lookup failed (%s->%s): %s", map_frame_id_.c_str(), base_frame_id_.c_str(), ex.what());
        }
        {
          std::lock_guard<std::mutex> lock(nav_mtx_);
          has_live_tf_ = false;
        }
        pose_source = "waiting TF (" + map_frame_id_ + "->" + base_frame_id_ + ")";
      }

      std::string pose_reason;
      const bool pose_ready = evaluatePoseReadiness(pose_reason);

      if (pending_map_refresh_.exchange(false)) {
        publishFusedCloudAndTerrain(true);
      }

      std::optional<Eigen::Vector4d> goal_copy, sub_goal_copy;
      double vx = 0.0, vy = 0.0, w = 0.0;
      std::string status_copy, planner_copy, twist_src_copy;
      bool ems_copy = false;
      bool auto_cmd_active_copy = false, manual_cmd_active_copy = false;
      double a_vx = 0.0, a_vy = 0.0, a_vz = 0.0, a_w = 0.0;
      double m_vx = 0.0, m_vy = 0.0, m_vz = 0.0, m_w = 0.0;
      bool h_enabled = false, h_holonomic = false;
      double h_dt = 0.1;
      std::vector<float> h_vx, h_vy, h_w;
      {
        const auto now_sc = std::chrono::steady_clock::now();
        constexpr double kCmdActiveTimeoutSec = 1.0;
        std::lock_guard<std::mutex> lock(nav_mtx_);
        goal_copy      = goal_pose_;
        sub_goal_copy  = sub_goal_pose_;
        vx             = odom_vx_;
        vy             = odom_vy_;
        w              = odom_w_;
        status_copy    = nav_status_;
        planner_copy   = active_planner_;
        twist_src_copy = active_twist_source_;
        ems_copy       = ems_active_;
        if (auto_cmd_nonzero_ && last_auto_cmd_time_.time_since_epoch().count() > 0 &&
            std::chrono::duration<double>(now_sc - last_auto_cmd_time_).count() <= kCmdActiveTimeoutSec) {
          auto_cmd_active_copy = true;
          a_vx                 = auto_cmd_vx_;
          a_vy                 = auto_cmd_vy_;
          a_vz                 = auto_cmd_vz_;
          a_w                  = auto_cmd_w_;
        }
        if (manual_rx_nonzero_ && last_manual_rx_time_.time_since_epoch().count() > 0 &&
            std::chrono::duration<double>(now_sc - last_manual_rx_time_).count() <= kCmdActiveTimeoutSec) {
          manual_cmd_active_copy = true;
          m_vx                   = manual_rx_vx_;
          m_vy                   = manual_rx_vy_;
          m_vz                   = manual_rx_vz_;
          m_w                    = manual_rx_w_;
        }
        h_enabled      = horizon_enabled_;
        h_holonomic    = horizon_holonomic_;
        h_dt           = horizon_dt_;
        h_vx           = horizon_vx_;
        h_vy           = horizon_vy_;
        h_w            = horizon_w_;
      }
      const bool ems_available = twist_ems_cli_ && twist_ems_cli_->service_is_ready();
      const std::string twist_mode = (twist_src_copy == manual_cmd_vel_topic_) ? "manual" : "auto";

      auto appendFloatArray = [](std::ostringstream& out, const std::vector<float>& arr) {
        out << "[";
        for (size_t i = 0; i < arr.size(); ++i) {
          if (i > 0) out << ",";
          out << (std::isfinite(arr[i]) ? arr[i] : 0.0f);
        }
        out << "]";
      };

      std::ostringstream ss;
      ss << std::fixed << std::setprecision(4);
      ss << "{\"type\":\"pose\",\"has_pose\":" << (has_pose ? "true" : "false")
         << ",\"pose_ready\":" << (pose_ready ? "true" : "false")
         << ",\"pose_reason\":\"" << escapeJsonString(pose_reason)
         << "\",\"aerial_mode\":" << (terrain_config_.aerial_mode ? "true" : "false") << ",\"source\":\"" << escapeJsonString(pose_source)
         << "\",\"map_pose\":";
      appendMat4Json(ss, latest_pose);
      ss << ",\"nav\":{\"status\":\"" << escapeJsonString(status_copy) << "\",\"planner\":\"" << escapeJsonString(planner_copy)
         << "\",\"solve_time_ms\":" << solve_time_ms_.load() << ",\"vx\":" << vx << ",\"vy\":" << vy << ",\"w\":" << w;

      if (goal_copy) {
        const auto& g = goal_copy.value();
        ss << ",\"goal\":{\"x\":" << g(0) << ",\"y\":" << g(1) << ",\"z\":" << g(2) << ",\"yaw\":" << g(3) << "}";
      } else {
        ss << ",\"goal\":null";
      }
      if (sub_goal_copy) {
        const auto& sg = sub_goal_copy.value();
        ss << ",\"sub_goal\":{\"x\":" << sg(0) << ",\"y\":" << sg(1) << ",\"z\":" << sg(2) << ",\"yaw\":" << sg(3) << "}";
      } else {
        ss << ",\"sub_goal\":null";
      }
      const auto& fp = terrain_config_.footprint;
      ss << "},\"footprint\":{\"enable\":" << (fp.enable ? "true" : "false") << ",\"shape\":\"" << fp.shape_string()
         << "\",\"radius\":" << fp.radius << ",\"points\":[";
      for (size_t i = 0; i < fp.polygon.size(); ++i) {
        if (i > 0) ss << ",";
        ss << "[" << fp.polygon[i].x() << "," << fp.polygon[i].y() << "]";
      }
      ss << "]},\"horizon\":{\"enabled\":" << (h_enabled ? "true" : "false") << ",\"holonomic\":" << (h_holonomic ? "true" : "false")
         << ",\"dt\":" << h_dt << ",\"vx\":";
      ss << std::setprecision(3);
      appendFloatArray(ss, h_vx);
      ss << ",\"vy\":";
      appendFloatArray(ss, h_vy);
      ss << ",\"w\":";
      appendFloatArray(ss, h_w);
      ss << "},\"twist\":{\"source\":\"" << escapeJsonString(twist_src_copy) << "\",\"mode\":\"" << twist_mode
         << "\",\"auto_topic\":\"" << escapeJsonString(auto_cmd_vel_topic_) << "\",\"manual_topic\":\""
         << escapeJsonString(manual_cmd_vel_topic_) << "\",\"ems\":" << (ems_copy ? "true" : "false")
         << ",\"ems_available\":" << (ems_available ? "true" : "false")
         << ",\"auto_cmd_active\":" << (auto_cmd_active_copy ? "true" : "false")
         << ",\"auto_cmd\":{\"vx\":" << a_vx << ",\"vy\":" << a_vy << ",\"vz\":" << a_vz << ",\"w\":" << a_w << "}"
         << ",\"manual_cmd_active\":" << (manual_cmd_active_copy ? "true" : "false")
         << ",\"manual_cmd\":{\"vx\":" << m_vx << ",\"vy\":" << m_vy << ",\"vz\":" << m_vz << ",\"w\":" << m_w << "}"
         << ",\"holonomic\":" << (manual_holonomic_ ? "true" : "false")
         << ",\"max_vx\":" << manual_max_vx_ << ",\"max_vy\":" << manual_max_vy_
         << ",\"max_vz\":" << manual_max_vz_ << ",\"max_w\":" << manual_max_w_
         << "},\"counts\":{\"cloud\":" << cloud_pt_count_.load() << ",\"global_path\":" << global_path_count_.load()
         << ",\"opti_path\":" << opti_path_count_.load() << ",\"samples\":" << sample_count_.load() << "},\"clients\":" << server_->clientCount()
         << "}";

      server_->updatePoseJson(ss.str());
    }
  };

} // namespace mpc_navigation

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(mpc_navigation::WebViewer)
