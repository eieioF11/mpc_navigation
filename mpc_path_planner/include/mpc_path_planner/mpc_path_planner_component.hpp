#pragma once
#include <algorithm>
#include <array>
#include <cctype>
#include <chrono>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <vector>
// Eigen
#include <Eigen/Dense>
// spdlog
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>
// ROS
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/set_bool.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <visualization_msgs/msg/marker_array.hpp>
// mpc_msgs
#include <mpc_msgs/msg/control_command.hpp>
#include <mpc_msgs/msg/control_params.hpp>
#include <mpc_msgs/msg/twist_multi_array.hpp>
// extension node
#include "extension_node/extension_node.hpp"
// common_utils (for ros2_utils / data_logger)
#define USE_ROS2
#include "common_utils/common_utils.hpp"
// pure C++ core + ROS adapters
#include "mpc_navigation/core/local_planner/mpc_planner_core.hpp"
#include "mpc_navigation/ros/footprint_ros_param.hpp"
#include "mpc_navigation/ros/terrain_ros_adapter.hpp"

using namespace std::chrono_literals;
namespace mpc_navigation {

  constexpr size_t DIM_U = mpc_nav_core::MpcPlannerCore::DIM_U;
  constexpr size_t DIM_X = mpc_nav_core::MpcPlannerCore::DIM_X;
  using control_t        = mpc_nav_core::MpcPlannerCore::control_t;
  using state_t          = mpc_nav_core::MpcPlannerCore::state_t;

  /**
   * @brief Thin ROS 2 interface adapter around mpc_nav_core::MpcPlannerCore.
   */
  class MPCPathPlanning : public ext_rclcpp::ExtensionNode {
  public:
    /**
     * @brief Construct an MPCPathPlanning node with the given ROS 2 node options
     * @param options ROS 2 node options for component composition
     */
    MPCPathPlanning(const rclcpp::NodeOptions& options) : MPCPathPlanning("", options) {}
    /**
     * @brief Construct an MPCPathPlanning node with an optional namespace and ROS 2 node options
     * @param name_space Namespace for the ROS 2 node
     * @param options ROS 2 node options
     */
    MPCPathPlanning(const std::string& name_space = "", const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : ext_rclcpp::ExtensionNode("mpc_path_planner_node", name_space, options), tf_buffer_(get_clock()), listener_(tf_buffer_) {
      RCLCPP_INFO(get_logger(), "start mpc_path_planner_node");
      THREAD_NUM = omp_get_max_threads();

      // frames
      MAP_FRAME   = param<std::string>("mpc_path_planner.tf_frame.map_frame", "map");
      ROBOT_FRAME = param<std::string>("mpc_path_planner.tf_frame.robot_frame", "base_link");
      // topics
      std::string CLOUD_TOPIC        = param<std::string>("mpc_path_planner.topic_name.pointcloud", "/scan_matcher/out_points");
      std::string MAP_CLOUD_TOPIC    = param<std::string>("mpc_path_planner.topic_name.map_pointcloud", "/map_builder/global_map");
      std::string TARGET_TOPIC       = param<std::string>("mpc_path_planner.topic_name.target", "/goal_pose");
      std::string LOCAL_TARGET_TOPIC = param<std::string>("mpc_path_planner.topic_name.local_target", "/person_follower/target_pose");
      std::string ODOM_TOPIC         = param<std::string>("mpc_path_planner.topic_name.odom", "/odom");
      active_frame_                  = MAP_FRAME;
      std::string OPTI_PATH_TOPIC   = param<std::string>("mpc_path_planner.topic_name.opti_path", "mpc/opti_path");
      std::string SAMPLE_PATH_TOPIC = param<std::string>("mpc_path_planner.topic_name.sample_path", "mpc/sample_path");
      // general params
      PLANNING_PERIOD           = param<double>("mpc_path_planner.planning_period", 0.1);
      std::string LOG_LEVEL_STR = param<std::string>("mpc_path_planner.log_level", "DEBUG");
      logger_                   = init_logger("mpc_path_planner_node", LOG_LEVEL_STR);
      USE_SUB_GOAL              = param<bool>("mpc_path_planner.use_sub_goal", false);

      mpc_nav_core::MpcPlannerConfig core_cfg;
      core_cfg.planner_type = param<std::string>("mpc_path_planner.planner_type", "mppi");

      terrain_config_.resolution             = param<double>("mpc_path_planner.terrain.resolution", 0.1);
      terrain_config_.width                  = param<double>("mpc_path_planner.terrain.width", 15.0);
      terrain_config_.height                 = param<double>("mpc_path_planner.terrain.height", 15.0);
      terrain_config_.robot_height           = param<double>("mpc_path_planner.terrain.robot_height", 0.8);
      terrain_config_.ground_clearance       = param<double>("mpc_path_planner.terrain.ground_clearance", 0.12);
      terrain_config_.max_step_height        = param<double>("mpc_path_planner.terrain.max_step_height", 0.15);
      terrain_config_.max_slope_deg          = param<double>("mpc_path_planner.terrain.max_slope_deg", 25.0);
      terrain_config_.inflation_radius       = param<double>("mpc_path_planner.terrain.inflation_radius", 0.38);
      terrain_config_.slope_cost_weight      = param<double>("mpc_path_planner.terrain.slope_cost_weight", 0.15);
      terrain_config_.unknown_cost           = param<double>("mpc_path_planner.terrain.unknown_cost", 0.0);
      terrain_config_.z_window_below         = param<double>("mpc_path_planner.terrain.z_window_below", 1.5);
      terrain_config_.z_window_above         = param<double>("mpc_path_planner.terrain.z_window_above", 2.0);
      terrain_config_.aerial_mode            = param<bool>("mpc_path_planner.terrain.aerial_mode", false);
      terrain_config_.aerial_clearance_below = param<double>("mpc_path_planner.terrain.aerial_clearance_below", 0.35);
      terrain_config_.aerial_clearance_above = param<double>("mpc_path_planner.terrain.aerial_clearance_above", 0.35);
      terrain_config_.planar_mode            = param<bool>("mpc_path_planner.terrain.planar_mode", false);
      terrain_config_.footprint              = mpc_terrain::load_footprint_from_node(*this, "mpc_path_planner.robot_footprint");
      terrain_update_period_                 = param<double>("mpc_path_planner.terrain.update_period", 0.2);
      core_cfg.aerial_mode                   = terrain_config_.aerial_mode;
      core_cfg.planar_mode                   = terrain_config_.planar_mode;

      // Common MPC params
      auto& mp = core_cfg.mpc_param;
      mp.T     = static_cast<size_t>(param<int>("mpc_path_planner.mpc.T", 40));
      mp.dt    = param<double>("mpc_path_planner.mpc.dt", 0.01);
      auto state_weight_vec =
          param<std::vector<double>>("mpc_path_planner.mpc.weight.state", std::vector<double>{10.0, 0.0, 1.0, 800.0, 800.0, 0.0});
      auto control_weight_vec = param<std::vector<double>>("mpc_path_planner.mpc.weight.control", std::vector<double>{2.0, 0.0, 5.0});
      auto terminal_weight_vec =
          param<std::vector<double>>("mpc_path_planner.mpc.weight.terminal", std::vector<double>{0.0, 0.0, 0.0, 1200.0, 1200.0, 1.0});
      mp.Q                   = vec_to_diag<DIM_X>(state_weight_vec);
      mp.R                   = vec_to_diag<DIM_U>(control_weight_vec);
      mp.Q_T                 = vec_to_diag<DIM_X>(terminal_weight_vec);
      mp.obstacle_cost       = param<double>("mpc_path_planner.mpc.obstacle_cost", 2000.0);
      mp.terminal_distance   = param<double>("mpc_path_planner.mpc.terminal_distance", 0.1);
      mp.angle_normalization = param<bool>("mpc_path_planner.mpc.angle_normalization", true);
      mp.use_cost_map        = param<bool>("mpc_path_planner.cost_map", true);
      mp.max_cost_map_value  = param<double>("mpc_path_planner.max_cost_map_value", 0.7);
      mp.min_cost_map_value  = param<double>("mpc_path_planner.min_cost_map_value", 0.5);
      mp.num_threads         = param<int>("mpc_path_planner.num_threads", std::min(THREAD_NUM, 2));
      mp.vector_map          = mpc_nav_core::MpcPlannerCore::default_vector_map();

      bool holonomic_flag          = param<bool>("mpc_path_planner.holonomic", false);
      const std::string motion_str = param<std::string>("mpc_path_planner.motion_model", "");
      const auto motion_model_type = mpc_nav_core::parse_motion_model(motion_str, holonomic_flag);
      mp.motion_model              = motion_model_type;
      mp.holonomic                 = (motion_model_type == mpc_nav_core::MotionModelType::Holonomic);
      mp.wheelbase                 = std::max(0.05, param<double>("mpc_path_planner.ackermann.wheelbase", 0.54));
      mp.max_steer_angle           = std::clamp(param<double>("mpc_path_planner.ackermann.max_steer_angle", 0.58), 0.05, 1.35);

      auto min_vel                     = param<std::vector<double>>("mpc_path_planner.min_vel", std::vector<double>{-0.3, 0.0, -1.0});
      auto max_vel                     = param<std::vector<double>>("mpc_path_planner.max_vel", std::vector<double>{0.3, 0.0, 1.0});
      core_cfg.min_vel                 = {min_vel[0], min_vel[1], min_vel[2]};
      core_cfg.max_vel                 = {max_vel[0], max_vel[1], max_vel[2]};
      core_cfg.xy_vel_time_constant    = param<double>("mpc_path_planner.xy_vel_time_constant", 0.0);
      core_cfg.theta_vel_time_constant = param<double>("mpc_path_planner.theta_vel_time_constant", 0.0);

      // MPPI params
      mp.mppi.K                  = static_cast<size_t>(param<int>("mpc_path_planner.mppi.K", 500));
      mp.mppi.J                  = param<double>("mpc_path_planner.mppi.J", 0.1);
      mp.mppi.lambda             = param<double>("mpc_path_planner.mppi.lambda", 1.0);
      mp.mppi.alpha              = param<double>("mpc_path_planner.mppi.alpha", 0.2);
      mp.mppi.window_size        = param<double>("mpc_path_planner.mppi.window_size", 70.0);
      mp.mppi.lambda_auto_tuning = param<bool>("mpc_path_planner.mppi.lambda_auto_tuning", true);
      auto sigma_vec             = param<std::vector<double>>("mpc_path_planner.mppi.sigma", std::vector<double>{0.5, 0.0001, 2.5});
      mp.mppi.sigma              = vec_to_diag<DIM_U>(sigma_vec);

      // iLQR params
      mp.ilqr.max_iter      = static_cast<size_t>(param<int>("mpc_path_planner.ilqr.max_iter", 15));
      mp.ilqr.reg_init      = param<double>("mpc_path_planner.ilqr.reg_init", 1e-3);
      mp.ilqr.reg_factor    = param<double>("mpc_path_planner.ilqr.reg_factor", 10.0);
      mp.ilqr.reg_min       = param<double>("mpc_path_planner.ilqr.reg_min", 1e-7);
      mp.ilqr.reg_max       = param<double>("mpc_path_planner.ilqr.reg_max", 1e6);
      mp.ilqr.cost_tol      = param<double>("mpc_path_planner.ilqr.cost_tol", 1e-4);
      mp.ilqr.fd_eps        = param<double>("mpc_path_planner.ilqr.fd_eps", 1e-6);
      mp.ilqr.u_diff_weight = param<double>("mpc_path_planner.ilqr.u_diff_weight", 20.0);
      mp.ilqr.yaw_stop_tol  = param<double>("mpc_path_planner.ilqr.yaw_stop_tol", 0.05);

      logger_->info("sigma:\n{}", eigen_to_string(mp.mppi.sigma));
      logger_->info("Q:\n{}", eigen_to_string(mp.Q));
      logger_->info("R:\n{}", eigen_to_string(mp.R));
      logger_->info("Q_T:\n{}", eigen_to_string(mp.Q_T));

      core_ = std::make_unique<mpc_nav_core::MpcPlannerCore>(core_cfg);

      RCLCPP_INFO(
          get_logger(),
          "planner=%s (available: [%s]), motion_model=%s (wheelbase=%.2f, max_steer=%.2f rad), planar=%s, holonomic=%s, use_sub_goal=%s, target_topic=%s, cloud_topic=%s",
          core_->planner_type().c_str(), mpc_nav_core::PlannerFactory<DIM_U, DIM_X>::available_planners_str().c_str(),
          mpc_nav_core::motion_model_to_string(motion_model_type).c_str(), mp.wheelbase, mp.max_steer_angle,
          terrain_config_.planar_mode ? "true" : "false", mp.holonomic ? "true" : "false", USE_SUB_GOAL ? "true" : "false", TARGET_TOPIC.c_str(),
          CLOUD_TOPIC.c_str());

      control_params_.holonomic       = mp.holonomic;
      control_params_.control_enabled = false;
      control_params_.dt              = mp.dt;

      // publishers
      log_.init_data_logger({"vx", "vy", "w", "u_vx", "u_vy", "u_w", "x_t", "y_t", "theta_t", "x_tar", "y_tar", "theta_tar"});
      publish_clock("/mpc_nav/control_clock", 1ms, rclcpp::QoS(10).reliable());
      command_pub_            = create_publisher<mpc_msgs::msg::ControlCommand>("/mpc_nav/control_command", rclcpp::QoS(10).reliable());
      opti_path_pub_          = create_publisher<nav_msgs::msg::Path>(OPTI_PATH_TOPIC, rclcpp::QoS(10).reliable());
      sample_path_marker_pub_ = create_publisher<visualization_msgs::msg::MarkerArray>(SAMPLE_PATH_TOPIC, rclcpp::QoS(10));
      solve_time_pub_         = create_publisher<std_msgs::msg::Float32>("/mpc_nav/solve_time", rclcpp::QoS(10));
      steering_angle_pub_     = create_publisher<std_msgs::msg::Float32>("/mpc_nav/steering_angle", rclcpp::QoS(10));
      nav_status_pub_         = create_publisher<std_msgs::msg::String>("/mpc_nav/nav_status", rclcpp::QoS(5));
      {
        rclcpp::PublisherOptions pub_opts;
        pub_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
        terrain_cost_map_pub_ =
            create_publisher<nav_msgs::msg::OccupancyGrid>("mpc/terrain_cost_map", rclcpp::QoS(1).transient_local(), pub_opts);
      }

      // dynamic parameter callback (runtime planner switching)
      param_cb_handle_ = this->add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        for (const auto& p : params) {
          if (p.get_name() == "mpc_path_planner.planner_type" || p.get_name() == "mpc_path_planning.planner_type") {
            if (p.get_type() != rclcpp::ParameterType::PARAMETER_STRING) {
              result.successful = false;
              result.reason     = "mpc_path_planner.planner_type must be a string";
              return result;
            }
            const std::string next_type = p.as_string();
            if (!core_->switch_planner(next_type)) {
              result.successful = false;
              result.reason     = "Unsupported planner_type '" + next_type +
                              "'. Available: " + mpc_nav_core::PlannerFactory<DIM_U, DIM_X>::available_planners_str();
              return result;
            }
            clear_samples_marker();
            RCLCPP_INFO(get_logger(), "Active planner: %s", next_type.c_str());
          }
        }
        return result;
      });

      // subscribers
      auto extract_to_frame = [this](const sensor_msgs::msg::PointCloud2& msg, const std::string& target_frame) -> std::shared_ptr<std::vector<Eigen::Vector3f>> {
          const std::string src_frame = msg.header.frame_id.empty() ? target_frame : msg.header.frame_id;
          geometry_msgs::msg::TransformStamped tf_cloud;
          const geometry_msgs::msg::TransformStamped* tf_ptr = nullptr;
          if (src_frame != target_frame) {
            auto tf_opt = ros2_utils::lookup_transform(tf_buffer_, src_frame, target_frame);
            if (!tf_opt) {
              logger_->warn("Cannot transform PointCloud2 from {} to {}", src_frame, target_frame);
              return nullptr;
            }
            tf_cloud = tf_opt.value();
            tf_ptr   = &tf_cloud;
          }
          return std::make_shared<std::vector<Eigen::Vector3f>>(mpc_terrain::extract_points_from_pointcloud2(msg, tf_ptr));
        };

      auto rebuild_local_terrain = [this]() {
          const std::string cur_frame = get_active_frame();
          double cx = 0.0, cy = 0.0, cz = 0.0, cyaw = 0.0;
          if (cur_frame != ROBOT_FRAME) {
            {
              std::lock_guard<std::mutex> lock(state_mutex_);
              cx   = last_robot_x_;
              cy   = last_robot_y_;
              cz   = last_robot_z_;
              cyaw = last_robot_yaw_;
            }
            auto map_to_base = ros2_utils::lookup_transform(tf_buffer_, ROBOT_FRAME, cur_frame);
            if (map_to_base) {
              const auto& tf = map_to_base.value().transform;
              cx             = tf.translation.x;
              cy             = tf.translation.y;
              cz             = tf.translation.z;
              cyaw           = tf2::getYaw(tf.rotation);
            }
          }

          std::shared_ptr<const std::vector<Eigen::Vector3f>> map_pts;
          std::shared_ptr<const std::vector<Eigen::Vector3f>> scan_pts;
          {
            std::lock_guard<std::mutex> lock(cloud_mutex_);
            // Only fuse static/SLAM global map points when planning in MAP_FRAME
            if (cur_frame == MAP_FRAME) {
              map_pts = cached_map_points_;
            }
            scan_pts = cached_scan_points_;
          }
          if ((!map_pts || map_pts->empty()) && (!scan_pts || scan_pts->empty())) return;

          auto terrain_map = std::make_shared<mpc_nav_core::TerrainMap25D>(terrain_config_);
          terrain_map->build_from_point_sets(map_pts.get(), scan_pts.get(), cx, cy, cz, cyaw);
          core_->set_terrain_map(terrain_map);
          if (terrain_cost_map_pub_ && terrain_cost_map_pub_->get_subscription_count() > 0) {
            terrain_cost_map_pub_->publish(mpc_terrain::to_occupancy_grid(*terrain_map, ros2_utils::make_header(cur_frame, now()), cz));
          }
        };

      auto switch_active_frame = [this, extract_to_frame, rebuild_local_terrain](const std::string& next_frame) {
          bool changed = false;
          {
            std::lock_guard<std::mutex> lock(state_mutex_);
            if (active_frame_ != next_frame) {
              active_frame_ = next_frame;
              changed       = true;
            }
          }
          if (!changed) return;
          RCLCPP_INFO(get_logger(), "MPC planner switched active frame to: %s", next_frame.c_str());
          sensor_msgs::msg::PointCloud2::SharedPtr raw_scan;
          {
            std::lock_guard<std::mutex> lock(cloud_mutex_);
            cached_scan_points_.reset();
            raw_scan = last_raw_scan_msg_;
          }
          if (raw_scan) {
            auto pts = extract_to_frame(*raw_scan, next_frame);
            if (pts) {
              std::lock_guard<std::mutex> lock(cloud_mutex_);
              cached_scan_points_ = std::move(pts);
            }
          }
          rebuild_local_terrain();
        };

        cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
            CLOUD_TOPIC, rclcpp::QoS(5).best_effort(),
            [this, extract_to_frame, rebuild_local_terrain](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
              const auto now_tp = std::chrono::steady_clock::now();
              {
                std::lock_guard<std::mutex> lock(cloud_mutex_);
                last_raw_scan_msg_ = msg;
                if (terrain_update_period_ > 0.0 && last_terrain_build_.time_since_epoch().count() > 0 &&
                    std::chrono::duration<double>(now_tp - last_terrain_build_).count() < terrain_update_period_) {
                  return;
                }
              }
              const std::string cur_frame = get_active_frame();
              auto pts = extract_to_frame(*msg, cur_frame);
              if (!pts) return;
              {
                std::lock_guard<std::mutex> lock(cloud_mutex_);
                last_terrain_build_ = now_tp;
                cached_scan_points_ = std::move(pts);
              }
              rebuild_local_terrain();
            });

        if (!MAP_CLOUD_TOPIC.empty() && MAP_CLOUD_TOPIC != CLOUD_TOPIC) {
          rclcpp::SubscriptionOptions latched_sub_opts;
          latched_sub_opts.use_intra_process_comm = rclcpp::IntraProcessSetting::Disable;
          map_cloud_sub_                          = create_subscription<sensor_msgs::msg::PointCloud2>(
              MAP_CLOUD_TOPIC, rclcpp::QoS(1).transient_local().reliable(),
              [this, extract_to_frame, rebuild_local_terrain](const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
                auto pts = extract_to_frame(*msg, MAP_FRAME);
                if (!pts) return;
                const auto now_tp = std::chrono::steady_clock::now();
                bool should_build = false;
                {
                  std::lock_guard<std::mutex> lock(cloud_mutex_);
                  const bool first_map = !cached_map_points_;
                  cached_map_points_   = std::move(pts);
                  if (get_active_frame() == MAP_FRAME &&
                      (first_map || terrain_update_period_ <= 0.0 || last_terrain_build_.time_since_epoch().count() == 0 ||
                       std::chrono::duration<double>(now_tp - last_terrain_build_).count() >= terrain_update_period_)) {
                    last_terrain_build_ = now_tp;
                    should_build        = true;
                  }
                }
                if (should_build) {
                  rebuild_local_terrain();
                }
              },
              latched_sub_opts);
      }

      odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
          ODOM_TOPIC, rclcpp::QoS(10), [&](nav_msgs::msg::Odometry::SharedPtr msg) {
            std::lock_guard<std::mutex> lock(state_mutex_);
            odom_vel_ = msg->twist.twist;
          });

      auto handle_target_pose = [this, switch_active_frame](const geometry_msgs::msg::PoseStamped::SharedPtr msg, const std::string& default_frame) {
        const std::string tgt_frame = msg->header.frame_id.empty() ? default_frame : msg->header.frame_id;
        switch_active_frame(tgt_frame);

        mpc_nav_core::MpcTargetPose target;
        target.x   = msg->pose.position.x;
        target.y   = msg->pose.position.y;
        target.z   = msg->pose.position.z;
        target.yaw = tf2::getYaw(msg->pose.orientation);
        const auto snapped = core_->set_target(target);

        geometry_msgs::msg::Pose target_pose = msg->pose;
        target_pose.position.z               = snapped.z;
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          control_params_.target_pose = target_pose;
        }
        log_.set("x_tar", snapped.x);
        log_.set("y_tar", snapped.y);
        log_.set("theta_tar", snapped.yaw);
      };

      goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
          TARGET_TOPIC, rclcpp::QoS(10), [handle_target_pose, this](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
            handle_target_pose(msg, MAP_FRAME);
          });

      if (!LOCAL_TARGET_TOPIC.empty() && LOCAL_TARGET_TOPIC != TARGET_TOPIC) {
        local_target_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
            LOCAL_TARGET_TOPIC, rclcpp::QoS(10), [handle_target_pose, this](geometry_msgs::msg::PoseStamped::SharedPtr msg) {
              handle_target_pose(msg, ROBOT_FRAME);
            });
      }

      // services
      reset_srv_ = create_service<std_srvs::srv::SetBool>(
          "/planner/reset", [&](const std_srvs::srv::SetBool::Request::SharedPtr req, const std_srvs::srv::SetBool::Response::SharedPtr res) {
            res->success = true;
            res->message = req->data ? "planner reset!" : " ";
            if (req->data) {
              core_->reset();
              stop_cmd();
              RCLCPP_INFO(get_logger(), "planner reset!");
              nav_status_pub_->publish(ros2_utils::make_string("reset"));
            }
          });
      end_srv_ = create_service<std_srvs::srv::Trigger>(
          "/planner/end", [&](const std_srvs::srv::Trigger::Request::SharedPtr req, const std_srvs::srv::Trigger::Response::SharedPtr res) {
            (void)req;
            res->success = true;
            res->message = "planner stop!";
            core_->reset();
            stop_cmd();
            RCLCPP_INFO(get_logger(), "planner end!");
            nav_status_pub_->publish(ros2_utils::make_string("end"));
          });

      // planning timer
      timer_ = this->create_wall_timer(1s * PLANNING_PERIOD, [&]() {
        const std::string cur_frame = get_active_frame();
        if (cur_frame != ROBOT_FRAME &&
            !tf_buffer_.canTransform(cur_frame, ROBOT_FRAME, rclcpp::Time(0), tf2::durationFromSec(0.0))) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s %s can not Transform", cur_frame.c_str(), ROBOT_FRAME.c_str());
          stop_cmd();
          return;
        }
        mpc_nav_core::MpcRobotStateInput state_in;
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          control_params_.control_enabled = false;
          state_in.vx                     = odom_vel_.linear.x;
          state_in.vy                     = odom_vel_.linear.y;
          state_in.wz                     = odom_vel_.angular.z;
        }
        if (cur_frame != ROBOT_FRAME) {
          auto map_to_base_link = ros2_utils::lookup_transform(tf_buffer_, ROBOT_FRAME, cur_frame);
          if (map_to_base_link) {
            const auto& tf = map_to_base_link.value().transform;
            state_in.x     = tf.translation.x;
            state_in.y     = tf.translation.y;
            state_in.z     = tf.translation.z;
            tf2::Quaternion q(tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w);
            double roll = 0.0, pitch = 0.0, yaw = 0.0;
            tf2::Matrix3x3(q).getRPY(roll, pitch, yaw);
            state_in.pitch = pitch;
            state_in.yaw   = yaw;
            std::lock_guard<std::mutex> lock(state_mutex_);
            last_robot_x_   = state_in.x;
            last_robot_y_   = state_in.y;
            last_robot_z_   = state_in.z;
            last_robot_yaw_ = state_in.yaw;
          }
        }

        if (!core_->has_target()) {
          nav_status_pub_->publish(ros2_utils::make_string("standby"));
          return;
        }
        nav_status_pub_->publish(ros2_utils::make_string("running"));

        const bool need_sample_markers = (sample_path_marker_pub_->get_subscription_count() > 0);
        const rclcpp::Time stamp       = this->now();
        const auto res                 = core_->solve(state_in, need_sample_markers);

        log_.set("vx", res.x_t(0));
        log_.set("vy", res.x_t(1));
        log_.set("w", res.x_t(2));
        log_.set("x_t", res.x_t(3));
        log_.set("y_t", res.x_t(4));
        log_.set("theta_t", res.x_t(5));
        logger_->debug("x_t: {}", eigen_to_string(res.x_t.transpose()));
        logger_->debug("x_tar: {}", eigen_to_string(res.x_tar.transpose()));

        if (!res.valid) return;

        mpc_msgs::msg::ControlCommand cmd;
        cmd.header = ros2_utils::make_header(ROBOT_FRAME, stamp);
        {
          std::lock_guard<std::mutex> lock(state_mutex_);
          control_params_.header          = ros2_utils::make_header(cur_frame, stamp);
          control_params_.control_enabled = true;
          cmd.control_params              = control_params_;
        }
        cmd.optimal_twists = make_twist_multi_array(cmd.header, res.twists);
        command_pub_->publish(cmd);

        if (core_->kinematic_model().is_ackermann() && steering_angle_pub_) {
          steering_angle_pub_->publish(ros2_utils::make_float32(static_cast<float>(res.steer_angle)));
        }

        log_.set("u_vx", res.twists[0](0));
        log_.set("u_vy", res.twists[0](1));
        log_.set("u_w", res.twists[0](2));
        solve_time_pub_->publish(ros2_utils::make_float32(static_cast<float>(res.solve_time)));

        const auto map_header = ros2_utils::make_header(cur_frame, stamp);
        const auto tmap       = core_->terrain_map();
        const double def_z    = state_in.z;
        opti_path_pub_->publish(make_nav_path(map_header, res.opt_path, tmap.get(), def_z));
        if (need_sample_markers && !res.sample_path.empty() && !res.costs.empty()) {
          sample_path_marker_pub_->publish(make_samples_marker(map_header, res.sample_path, res.costs, tmap.get(), state_in.z));
        }
        log_.publish();
      });

      if (USE_SUB_GOAL) {
        sub_goal_end_srv_       = this->create_client<std_srvs::srv::Trigger>("/mpc_nav/sub_goal_generator/end");
        global_planner_end_srv_ = this->create_client<std_srvs::srv::Trigger>("/mpc_nav/global_path_planning/end");
      }
    }

    /**
     * @brief Destructor that disables control commands and notifies downstream nodes to stop
     */
    ~MPCPathPlanning() { stop_cmd(); }

  private:
    int THREAD_NUM = 1;
    std::string MAP_FRAME;
    std::string ROBOT_FRAME;
    std::string active_frame_;
    double PLANNING_PERIOD = 0.1;
    bool USE_SUB_GOAL      = false;

    std::string get_active_frame() {
      std::lock_guard<std::mutex> lock(state_mutex_);
      return active_frame_.empty() ? MAP_FRAME : active_frame_;
    }
    double last_robot_x_   = 0.0;
    double last_robot_y_   = 0.0;
    double last_robot_z_   = 0.0;
    double last_robot_yaw_ = 0.0;

    mpc_nav_core::TerrainMapConfig terrain_config_;
    std::unique_ptr<mpc_nav_core::MpcPlannerCore> core_;

    std::shared_ptr<spdlog::logger> logger_;
    tf2_ros::Buffer tf_buffer_;
    tf2_ros::TransformListener listener_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr cloud_sub_;
    rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr map_cloud_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr local_target_sub_;
    std::mutex cloud_mutex_;
    sensor_msgs::msg::PointCloud2::SharedPtr last_raw_scan_msg_;
    std::shared_ptr<const std::vector<Eigen::Vector3f>> cached_map_points_;
    std::shared_ptr<const std::vector<Eigen::Vector3f>> cached_scan_points_;
    double terrain_update_period_ = 0.2;
    std::chrono::steady_clock::time_point last_terrain_build_{};

    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr opti_path_pub_;
    rclcpp::Publisher<mpc_msgs::msg::ControlCommand>::SharedPtr command_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr solve_time_pub_;
    rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr steering_angle_pub_;
    rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr sample_path_marker_pub_;
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr nav_status_pub_;
    rclcpp::Publisher<nav_msgs::msg::OccupancyGrid>::SharedPtr terrain_cost_map_pub_;

    rclcpp::Service<std_srvs::srv::SetBool>::SharedPtr reset_srv_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr end_srv_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr sub_goal_end_srv_;
    rclcpp::Client<std_srvs::srv::Trigger>::SharedPtr global_planner_end_srv_;

    std::mutex state_mutex_;
    geometry_msgs::msg::Twist odom_vel_;
    mpc_msgs::msg::ControlParams control_params_;

    /**
     * @brief Build an N x N diagonal matrix from a vector of diagonal entries
     * @param v Vector of diagonal values (missing entries default to zero)
     * @return Diagonal Eigen matrix of size N x N
     */
    template <size_t N>
    static Eigen::Matrix<double, N, N> vec_to_diag(const std::vector<double>& v) {
      Eigen::Matrix<double, N, 1> diag = Eigen::Matrix<double, N, 1>::Zero();
      for (size_t i = 0; i < N && i < v.size(); ++i) {
        diag(static_cast<Eigen::Index>(i)) = v[i];
      }
      return diag.asDiagonal();
    }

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
      return logger;
    }

    /**
     * @brief Format an Eigen matrix or vector expression into a printable string
     * @param m Eigen expression to format
     * @return Formatted string representation of the Eigen object
     */
    template <typename Derived>
    static std::string eigen_to_string(const Eigen::EigenBase<Derived>& m) {
      std::ostringstream oss;
      oss << m.derived();
      return oss.str();
    }

    /**
     * @brief Publish a DELETEALL marker to clear previously visualized sample trajectories
     */
    void clear_samples_marker() {
      if (!rclcpp::ok() || !sample_path_marker_pub_) return;
      visualization_msgs::msg::MarkerArray markers;
      visualization_msgs::msg::Marker marker;
      marker.header = ros2_utils::make_header(MAP_FRAME, this->now());
      marker.ns     = "sample_path";
      marker.action = visualization_msgs::msg::Marker::DELETEALL;
      markers.markers.push_back(marker);
      sample_path_marker_pub_->publish(markers);
    }

    /**
     * @brief Publish a disabled control command and signal sub-goal and global planners to stop
     */
    void stop_cmd() {
      if (!rclcpp::ok() || !command_pub_) return;
      mpc_msgs::msg::ControlCommand cmd;
      cmd.header                         = ros2_utils::make_header(ROBOT_FRAME, this->now());
      cmd.control_params.control_enabled = false;
      command_pub_->publish(cmd);
      if (USE_SUB_GOAL && get_active_frame() == MAP_FRAME) {
        sub_goal_end();
        global_planner_end();
      }
    }

    /**
     * @brief Asynchronously request the sub-goal generator node to stop
     */
    void sub_goal_end() {
      if (!USE_SUB_GOAL || !sub_goal_end_srv_ || !sub_goal_end_srv_->service_is_ready()) return;
      auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
      auto result  = sub_goal_end_srv_->async_send_request(request, [&](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
        RCLCPP_INFO(this->get_logger(), "%s", future.get()->message.c_str());
      });
    }

    /**
     * @brief Asynchronously request the global path planner node to stop
     */
    void global_planner_end() {
      if (!USE_SUB_GOAL || !global_planner_end_srv_ || !global_planner_end_srv_->service_is_ready()) return;
      auto request = std::make_shared<std_srvs::srv::Trigger::Request>();
      auto result  = global_planner_end_srv_->async_send_request(request, [&](rclcpp::Client<std_srvs::srv::Trigger>::SharedFuture future) {
        RCLCPP_INFO(this->get_logger(), "%s", future.get()->message.c_str());
      });
    }

    /**
     * @brief Convert a sequence of 2D twist vectors into a ROS TwistMultiArray message
     * @param header ROS message header for the array and individual twists
     * @param twists Sequence of (vx, vy, wz) velocity commands
     * @return Constructed TwistMultiArray message
     */
    static mpc_msgs::msg::TwistMultiArray make_twist_multi_array(const std_msgs::msg::Header& header, const std::vector<Eigen::Vector3d>& twists) {
      mpc_msgs::msg::TwistMultiArray twist_multi_array;
      twist_multi_array.header = header;
      twist_multi_array.twists.resize(twists.size());
      for (size_t i = 0; i < twists.size(); ++i) {
        twist_multi_array.twists[i].header          = header;
        twist_multi_array.twists[i].twist.linear.x  = twists[i](0);
        twist_multi_array.twists[i].twist.linear.y  = twists[i](1);
        twist_multi_array.twists[i].twist.angular.z = twists[i](2);
      }
      return twist_multi_array;
    }

    /**
     * @brief Convert a trajectory of MPC states into a ROS nav_msgs::msg::Path message
     * @param header ROS message header for the path and poses
     * @param path Sequence of planned MPC state vectors
     * @param terrain_map Optional 2.5D terrain map for projecting elevation and pitch
     * @param default_z Fallback z elevation when terrain elevation is unavailable
     * @return Constructed ROS Path message
     */
    static nav_msgs::msg::Path make_nav_path(const std_msgs::msg::Header& header, const std::vector<state_t>& path,
                                             const mpc_nav_core::TerrainMap25D* terrain_map = nullptr, double default_z = 0.1) {
      nav_msgs::msg::Path ppath;
      ppath.header = header;
      ppath.poses.resize(path.size());
      for (size_t i = 0; i < path.size(); ++i) {
        ppath.poses[i].header = header;
        double z              = default_z;
        double pitch          = 0.0;
        const double yaw      = path[i](5);
        if (terrain_map && !terrain_map->empty()) {
          terrain_map->get_elevation(path[i](3), path[i](4), z);
          double dz_dx = 0.0, dz_dy = 0.0;
          if (terrain_map->get_gradient(path[i](3), path[i](4), dz_dx, dz_dy)) {
            pitch = -std::atan2(dz_dx * std::cos(yaw) + dz_dy * std::sin(yaw), 1.0);
          }
        }
        geometry_msgs::msg::Pose pose;
        pose.position.x = path[i](3);
        pose.position.y = path[i](4);
        pose.position.z = z;
        tf2::Quaternion q;
        q.setRPY(0.0, pitch, yaw);
        pose.orientation    = tf2::toMsg(q);
        ppath.poses[i].pose = pose;
      }
      return ppath;
    }

    /**
     * @brief Build a MarkerArray visualizing sampled rollout trajectories colored by cost
     * @param header ROS message header for the markers
     * @param sample_path Collection of sampled state trajectories
     * @param cost Cost value associated with each sampled trajectory
     * @param terrain_map Optional 2.5D terrain map for projecting trajectory elevation
     * @param default_z Fallback z elevation when terrain elevation is unavailable
     * @return MarkerArray of LINE_STRIP markers for visualization
     */
    static visualization_msgs::msg::MarkerArray make_samples_marker(const std_msgs::msg::Header& header,
                                                                    const std::vector<std::vector<state_t>>& sample_path,
                                                                    const std::vector<double>& cost,
                                                                    const mpc_nav_core::TerrainMap25D* terrain_map = nullptr,
                                                                    double default_z = 0.0) {
      const double max_cost = *std::max_element(cost.begin(), cost.end());
      const double min_cost = *std::min_element(cost.begin(), cost.end());
      visualization_msgs::msg::MarkerArray markers;
      markers.markers.reserve(sample_path.size());
      for (size_t i = 0; i < sample_path.size(); ++i) {
        visualization_msgs::msg::Marker marker;
        marker.header             = header;
        marker.ns                 = "sample_path";
        marker.id                 = static_cast<int>(i);
        marker.type               = visualization_msgs::msg::Marker::LINE_STRIP;
        marker.action             = visualization_msgs::msg::Marker::ADD;
        marker.pose.orientation.w = 1.0;
        marker.scale.x            = 0.01;
        marker.color.a            = 0.3f;
        marker.color.g            = 0.5f;
        const double s            = common_utils::transform_range_clamped<double>(cost[i], min_cost, max_cost, 0.0, 1.0);
        marker.color.r            = static_cast<float>(1.0 - s);
        marker.color.b            = static_cast<float>(s);
        marker.points.reserve(sample_path[i].size());
        for (size_t j = 0; j < sample_path[i].size(); ++j) {
          geometry_msgs::msg::Point p;
          p.x      = sample_path[i][j](3);
          p.y      = sample_path[i][j](4);
          double z = default_z;
          if (terrain_map && !terrain_map->empty()) {
            terrain_map->get_elevation(p.x, p.y, z);
          }
          p.z = z;
          marker.points.push_back(p);
        }
        markers.markers.push_back(std::move(marker));
      }
      return markers;
    }
  };

} // namespace mpc_navigation
#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(mpc_navigation::MPCPathPlanning)
