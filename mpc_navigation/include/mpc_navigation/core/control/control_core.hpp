#pragma once

#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

#include <Eigen/Dense>

#include "common_utils/utility/math_utils.hpp"

namespace mpc_nav_core {

  struct ControlConfig {
    bool use_3d                  = false;
    bool enable_altitude_control = false;
    double default_altitude      = 1.2;  // [m]
    double min_altitude          = 0.4;  // [m]
    double max_altitude          = 6.0;  // [m]
    double altitude_kp           = 1.4;
    double altitude_kd           = 0.35;
    double max_vz                = 0.8;  // [m/s]

    // Goal convergence thresholds
    double goal_pos_range         = 0.25; // [m]
    double goal_angle_range_rad   = 0.087266; // [rad] (~5 deg)
    double goal_min_vel_range     = 0.2;  // [m/s]
    double goal_min_angular_range = 0.2;  // [rad/s]
  };

  struct ControlHorizon {
    bool enabled              = false;
    double stamp_sec          = 0.0;
    double dt                 = 0.1;
    Eigen::Vector4d target    = Eigen::Vector4d::Zero(); // [x, y, z, yaw]
    std::vector<Eigen::Vector3d> twists;                 // [vx, vy, wz] per horizon step
  };

  struct RobotState3D {
    Eigen::Vector3d position = Eigen::Vector3d::Zero(); // [x, y, z]
    double yaw               = 0.0;
    Eigen::Vector3d linear_vel = Eigen::Vector3d::Zero(); // [vx, vy, vz]
    double yaw_rate          = 0.0;
  };

  struct ControlStepResult {
    bool has_output          = false;
    bool goal_reached        = false;
    bool command_cleared     = false;
    bool sequence_expired    = false;
    Eigen::Vector4d twist    = Eigen::Vector4d::Zero(); // [vx, vy, vz, wz]
    double control_time      = 0.0;
    double target_dist       = 0.0;
    double target_diff_angle = 0.0;
    double speed             = 0.0;
    double angular_speed     = 0.0;
  };

  /**
   * @brief Pure C++ MPC trajectory-follower core:
   *        - Linearly interpolates optimal twist horizon over elapsed time
   *        - Evaluates 2D/3D goal convergence (position, heading, speed, yaw rate)
   *        - Computes PD altitude/depth control (vz) for aerial/underwater vehicles
   */
  class ControlCore {
  public:
    /**
     * @brief Default constructor initializing ControlCore with default configuration
     */
    ControlCore() = default;

    /**
     * @brief Construct ControlCore with the given configuration
     * @param cfg Control configuration parameters
     */
    explicit ControlCore(const ControlConfig& cfg) { set_config(cfg); }

    /**
     * @brief Update the control configuration and initialize clamped hover altitude
     * @param cfg New control configuration parameters
     */
    void set_config(const ControlConfig& cfg) {
      cfg_            = cfg;
      cfg_.max_vz     = std::max(0.1, cfg_.max_vz);
      hover_altitude_ = std::clamp(cfg_.default_altitude, cfg_.min_altitude, cfg_.max_altitude);
    }

    /**
     * @brief Get the current control configuration
     * @return Const reference to the active ControlConfig
     */
    const ControlConfig& config() const { return cfg_; }

    /**
     * @brief Get the current target hover altitude
     * @return Hover altitude in meters
     */
    double hover_altitude() const { return hover_altitude_; }

    /**
     * @brief Check whether an active control horizon command is set
     * @return True if a control horizon is currently stored, false otherwise
     */
    bool has_command() const { return horizon_.has_value(); }

    /**
     * @brief Set the active MPC control horizon command
     * @param horizon Control horizon containing target pose and twist sequence
     */
    void set_command(const ControlHorizon& horizon) { horizon_ = horizon; }

    /**
     * @brief Clear the active control horizon command
     */
    void clear_command() { horizon_.reset(); }

    /**
     * @brief Compute clamped PD vertical velocity command for altitude/depth tracking
     * @param current_z Current robot altitude in meters
     * @param target_z Desired target altitude in meters
     * @param current_vz Current vertical velocity in meters per second
     * @return Clamped vertical velocity command in meters per second
     */
    double compute_altitude_vz(double current_z, double target_z, double current_vz) const {
      const double err = target_z - current_z;
      return std::clamp(cfg_.altitude_kp * err - cfg_.altitude_kd * current_vz, -cfg_.max_vz, cfg_.max_vz);
    }

    /**
     * @brief Advance one control step by interpolating the twist horizon and checking goal convergence
     * @param robot Current 3D robot pose and velocity state
     * @param now_sec Current timestamp in seconds
     * @return ControlStepResult containing output twist and convergence status
     */
    ControlStepResult step(const RobotState3D& robot, double now_sec) {
      ControlStepResult out;
      const double cur_z  = robot.position.z();
      const double cur_vz = robot.linear_vel.z();

      if (!horizon_) {
        if (cfg_.enable_altitude_control) {
          out.has_output = true;
          out.twist      = Eigen::Vector4d(0.0, 0.0, compute_altitude_vz(cur_z, hover_altitude_, cur_vz), 0.0);
        }
        return out;
      }

      if (!horizon_->enabled) {
        horizon_.reset();
        out.command_cleared = true;
        out.has_output      = true;
        if (cfg_.enable_altitude_control) {
          out.twist = Eigen::Vector4d(0.0, 0.0, compute_altitude_vz(cur_z, hover_altitude_, cur_vz), 0.0);
        } else {
          out.twist.setZero();
        }
        return out;
      }

      const auto& h  = horizon_.value();
      double x_tar_z = h.target.z();
      if (cfg_.enable_altitude_control) {
        x_tar_z         = std::clamp((std::abs(x_tar_z) > 0.05) ? x_tar_z : cfg_.default_altitude, cfg_.min_altitude, cfg_.max_altitude);
        hover_altitude_ = x_tar_z;
      }

      const double dt = std::max(1e-4, h.dt);
      double ctrl_t   = now_sec - h.stamp_sec;
      out.control_time = ctrl_t;
      if (ctrl_t < 0.0) ctrl_t = 0.0;

      const size_t n0     = static_cast<size_t>(std::floor(ctrl_t / dt));
      const size_t u_size = h.twists.size();
      if (n0 >= u_size) {
        out.sequence_expired = true;
        return out;
      }

      const Eigen::Vector3d& v0 = h.twists[n0];
      const size_t n1           = (n0 + 1 < u_size) ? (n0 + 1) : n0;
      const Eigen::Vector3d& v1 = h.twists[n1];
      const double frac         = (ctrl_t - dt * static_cast<double>(n0)) / dt;
      const Eigen::Vector3d u_t = v0 + (v1 - v0) * frac;

      const double dx          = h.target.x() - robot.position.x();
      const double dy          = h.target.y() - robot.position.y();
      const double dz          = x_tar_z - cur_z;
      out.target_dist          = cfg_.use_3d ? std::sqrt(dx * dx + dy * dy + dz * dz) : std::hypot(dx, dy);
      out.target_diff_angle    = std::abs(common_utils::normalize_angle(h.target(3) - robot.yaw));
      out.speed                = std::hypot(robot.linear_vel.x(), robot.linear_vel.y());
      out.angular_speed        = std::abs(robot.yaw_rate);

      if (out.target_dist < cfg_.goal_pos_range && out.target_diff_angle < cfg_.goal_angle_range_rad &&
          common_utils::approx_zero(out.speed, cfg_.goal_min_vel_range) &&
          common_utils::approx_zero(out.angular_speed, cfg_.goal_min_angular_range)) {
        horizon_.reset();
        out.goal_reached    = true;
        out.command_cleared = true;
        out.has_output      = true;
        if (cfg_.enable_altitude_control) {
          out.twist = Eigen::Vector4d(0.0, 0.0, compute_altitude_vz(cur_z, hover_altitude_, cur_vz), 0.0);
        } else {
          out.twist.setZero();
        }
        return out;
      }

      const double vz = cfg_.enable_altitude_control ? compute_altitude_vz(cur_z, x_tar_z, cur_vz) : 0.0;
      out.has_output  = true;
      out.twist       = Eigen::Vector4d(u_t.x(), u_t.y(), vz, u_t.z());
      return out;
    }

  private:
    ControlConfig cfg_;
    double hover_altitude_ = 1.2;
    std::optional<ControlHorizon> horizon_;
  };

} // namespace mpc_nav_core
