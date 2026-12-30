#pragma once

#include <algorithm>
#include <cctype>
#include <cmath>
#include <string>

#include <Eigen/Dense>

namespace mpc_nav_core {

  enum class MotionModelType {
    DiffDrive,
    Holonomic,
    Ackermann,
  };

  /**
   * @brief Parse a motion model type from a string identifier
   * @param s Motion model name string (case-insensitive)
   * @param fallback_holonomic If true, fall back to Holonomic instead of DiffDrive on unrecognized names
   * @return Parsed MotionModelType value
   */
  inline MotionModelType parse_motion_model(std::string s, bool fallback_holonomic = false) {
    std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (s == "ackermann" || s == "bicycle" || s == "car") {
      return MotionModelType::Ackermann;
    }
    if (s == "holonomic" || s == "omni" || s == "mecanum") {
      return MotionModelType::Holonomic;
    }
    if (s == "diff_drive" || s == "diff" || s == "differential" || s == "skid_steer" || s == "unicycle") {
      return MotionModelType::DiffDrive;
    }
    return fallback_holonomic ? MotionModelType::Holonomic : MotionModelType::DiffDrive;
  }

  /**
   * @brief Convert a MotionModelType enum value to its canonical string name
   * @param type Motion model type to convert
   * @return Canonical string representation of the motion model
   */
  inline std::string motion_model_to_string(MotionModelType type) {
    switch (type) {
      case MotionModelType::Holonomic:
        return "holonomic";
      case MotionModelType::Ackermann:
        return "ackermann";
      case MotionModelType::DiffDrive:
      default:
        return "diff_drive";
    }
  }

  struct MotionModelConfig {
    MotionModelType type   = MotionModelType::DiffDrive;
    double lpf_xy_gain     = 1.0;  // dt / (dt + xy_vel_time_constant) in (0, 1]
    double lpf_theta_gain  = 1.0;  // dt / (dt + theta_vel_time_constant) in (0, 1]
    double wheelbase       = 0.54; // Ackermann wheelbase L [m]
    double max_steer_angle = 0.58; // Ackermann max front-wheel steering angle [rad]
  };

  /**
   * @brief Unified 6-state / 3-input kinematic model supporting DiffDrive, Holonomic, and Ackermann (bicycle) vehicles.
   *
   * State layout x = [x0, x1, x2, x, y, yaw]^T:
   *   - DiffDrive / Holonomic: x0 = vx, x1 = vy, x2 = w (yaw rate [rad/s])
   *   - Ackermann (rear-axle base_link): x0 = v [m/s], x1 = 0, x2 = delta (steering angle [rad])
   *
   * Control layout u = [u0, u1, u2]^T:
   *   - DiffDrive:  [vx, 0, w]^T
   *   - Holonomic:  [vx, vy, w]^T
   *   - Ackermann:  [v, 0, delta]^T   with yaw rate w = (v / L) * tan(delta)
   */
  template <typename Scalar = double>
  class KinematicModel {
  public:
    using state_t   = Eigen::Matrix<Scalar, 6, 1>;
    using control_t = Eigen::Matrix<Scalar, 3, 1>;
    using FxMat     = Eigen::Matrix<Scalar, 6, 6>;
    using FuMat     = Eigen::Matrix<Scalar, 6, 3>;

    /**
     * @brief Default constructor initializing default kinematic parameters
     */
    KinematicModel() = default;

    /**
     * @brief Construct a kinematic model with the specified configuration
     * @param cfg Motion model configuration parameters
     */
    explicit KinematicModel(const MotionModelConfig& cfg) : cfg_(cfg) { sanitize_config(); }

    /**
     * @brief Update and sanitize the motion model configuration
     * @param cfg New motion model configuration
     */
    void set_config(const MotionModelConfig& cfg) {
      cfg_ = cfg;
      sanitize_config();
    }

    /**
     * @brief Get the current motion model configuration
     * @return Const reference to the active MotionModelConfig
     */
    const MotionModelConfig& config() const { return cfg_; }

    /**
     * @brief Get the active motion model type
     * @return Configured MotionModelType
     */
    MotionModelType type() const { return cfg_.type; }

    /**
     * @brief Check whether the model is configured as an Ackermann vehicle
     * @return True if the motion model type is Ackermann, false otherwise
     */
    bool is_ackermann() const { return cfg_.type == MotionModelType::Ackermann; }

    /**
     * @brief Check whether the model is configured as a holonomic vehicle
     * @return True if the motion model type is Holonomic, false otherwise
     */
    bool is_holonomic() const { return cfg_.type == MotionModelType::Holonomic; }

    /**
     * @brief Propagate discrete-time kinematics x_{k+1} = f(x_k, u_k, dt) with optional 3D slope projection
     * @param x_s Current 6-element state vector
     * @param u_s Control input vector
     * @param dt Integration time step in seconds
     * @param cos_pitch Cosine of terrain pitch angle for horizontal projection
     * @return Next state vector after time step dt
     */
    state_t step(const state_t& x_s, const control_t& u_s, Scalar dt, Scalar cos_pitch = static_cast<Scalar>(1.0)) const {
      const Scalar c    = std::cos(x_s(5));
      const Scalar s    = std::sin(x_s(5));
      const Scalar dt_h = dt * cos_pitch;
      const Scalar av   = static_cast<Scalar>(cfg_.lpf_xy_gain);
      const Scalar at   = static_cast<Scalar>(cfg_.lpf_theta_gain);

      state_t x_next;
      if (cfg_.type == MotionModelType::Ackermann) {
        const Scalar v_next   = (static_cast<Scalar>(1.0) - av) * x_s(0) + av * u_s(0);
        const Scalar d_raw    = (static_cast<Scalar>(1.0) - at) * x_s(2) + at * u_s(2);
        const Scalar d_lim    = static_cast<Scalar>(safe_max_steer_);
        const Scalar d_next   = std::clamp(d_raw, -d_lim, d_lim);
        const Scalar inv_L    = static_cast<Scalar>(1.0 / cfg_.wheelbase);
        const Scalar yaw_rate = v_next * inv_L * std::tan(d_next);

        x_next(0) = v_next;
        x_next(1) = static_cast<Scalar>(0.0);
        x_next(2) = d_next;
        x_next(3) = x_s(3) + dt_h * c * v_next;
        x_next(4) = x_s(4) + dt_h * s * v_next;
        x_next(5) = x_s(5) + dt * yaw_rate;
        return x_next;
      }

      x_next(0) = (static_cast<Scalar>(1.0) - av) * x_s(0) + av * u_s(0);
      x_next(1) = (static_cast<Scalar>(1.0) - av) * x_s(1) + av * u_s(1);
      x_next(2) = (static_cast<Scalar>(1.0) - at) * x_s(2) + at * u_s(2);
      if (cfg_.type == MotionModelType::Holonomic) {
        x_next(3) = x_s(3) + dt_h * (c * u_s(0) - s * u_s(1));
        x_next(4) = x_s(4) + dt_h * (s * u_s(0) + c * u_s(1));
      } else {
        x_next(3) = x_s(3) + dt_h * c * u_s(0);
        x_next(4) = x_s(4) + dt_h * s * u_s(0);
      }
      x_next(5) = x_s(5) + dt * u_s(2);
      return x_next;
    }

    /**
     * @brief Compute exact analytic Jacobians fx = df/dx and fu = df/du for iLQR
     * @param x_s Current 6-element state vector
     * @param u_s Control input vector
     * @param dt Integration time step in seconds
     * @param fx Output state Jacobian matrix (6x6)
     * @param fu Output control Jacobian matrix (6x3)
     * @param cos_pitch Cosine of terrain pitch angle for horizontal projection
     */
    void jacobian(const state_t& x_s, const control_t& u_s, Scalar dt, FxMat& fx, FuMat& fu,
                  Scalar cos_pitch = static_cast<Scalar>(1.0)) const {
      const Scalar c    = std::cos(x_s(5));
      const Scalar s    = std::sin(x_s(5));
      const Scalar dt_h = dt * cos_pitch;
      const Scalar av   = static_cast<Scalar>(cfg_.lpf_xy_gain);
      const Scalar at   = static_cast<Scalar>(cfg_.lpf_theta_gain);

      fx.setZero();
      fu.setZero();

      if (cfg_.type == MotionModelType::Ackermann) {
        const Scalar one_m_av = static_cast<Scalar>(1.0) - av;
        const Scalar one_m_at = static_cast<Scalar>(1.0) - at;
        const Scalar v_next   = one_m_av * x_s(0) + av * u_s(0);
        const Scalar d_raw    = one_m_at * x_s(2) + at * u_s(2);
        const Scalar d_lim    = static_cast<Scalar>(safe_max_steer_);
        const bool saturated  = (d_raw < -d_lim) || (d_raw > d_lim);
        const Scalar d_next   = std::clamp(d_raw, -d_lim, d_lim);
        const Scalar inv_L    = static_cast<Scalar>(1.0 / cfg_.wheelbase);
        const Scalar tan_d    = std::tan(d_next);
        const Scalar cos_d    = std::cos(d_next);
        const Scalar sec2_d   = static_cast<Scalar>(1.0) / std::max(static_cast<Scalar>(1e-6), cos_d * cos_d);
        const Scalar d_scale  = saturated ? static_cast<Scalar>(0.0) : static_cast<Scalar>(1.0);

        fx(0, 0) = one_m_av;
        fx(2, 2) = d_scale * one_m_at;
        fx(3, 0) = dt_h * c * one_m_av;
        fx(3, 3) = static_cast<Scalar>(1.0);
        fx(3, 5) = -dt_h * v_next * s;
        fx(4, 0) = dt_h * s * one_m_av;
        fx(4, 4) = static_cast<Scalar>(1.0);
        fx(4, 5) = dt_h * v_next * c;
        fx(5, 0) = dt * inv_L * tan_d * one_m_av;
        fx(5, 2) = dt * inv_L * v_next * sec2_d * d_scale * one_m_at;
        fx(5, 5) = static_cast<Scalar>(1.0);

        fu(0, 0) = av;
        fu(2, 2) = d_scale * at;
        fu(3, 0) = dt_h * c * av;
        fu(4, 0) = dt_h * s * av;
        fu(5, 0) = dt * inv_L * tan_d * av;
        fu(5, 2) = dt * inv_L * v_next * sec2_d * d_scale * at;
        return;
      }

      fx(0, 0) = static_cast<Scalar>(1.0) - av;
      fx(1, 1) = static_cast<Scalar>(1.0) - av;
      fx(2, 2) = static_cast<Scalar>(1.0) - at;
      fx(3, 3) = static_cast<Scalar>(1.0);
      fx(4, 4) = static_cast<Scalar>(1.0);
      fx(5, 5) = static_cast<Scalar>(1.0);

      fu(0, 0) = av;
      fu(1, 1) = av;
      fu(2, 2) = at;
      fu(3, 0) = dt_h * c;
      fu(4, 0) = dt_h * s;
      fu(5, 2) = dt;

      if (cfg_.type == MotionModelType::Holonomic) {
        fx(3, 5) = dt_h * (-s * u_s(0) - c * u_s(1));
        fx(4, 5) = dt_h * (c * u_s(0) - s * u_s(1));
        fu(3, 1) = -dt_h * s;
        fu(4, 1) = dt_h * c;
      } else {
        fx(3, 5) = -dt_h * s * u_s(0);
        fx(4, 5) = dt_h * c * u_s(0);
      }
    }

    /**
     * @brief Convert model control vector u to body-frame Twist [vx, vy, wz]
     * @param u_s Model control input vector
     * @return Body-frame velocity vector [vx, vy, wz]
     */
    Eigen::Matrix<Scalar, 3, 1> control_to_twist(const control_t& u_s) const {
      Eigen::Matrix<Scalar, 3, 1> tw;
      if (cfg_.type == MotionModelType::Ackermann) {
        const Scalar d_lim = static_cast<Scalar>(safe_max_steer_);
        const Scalar delta = std::clamp(u_s(2), -d_lim, d_lim);
        tw(0)              = u_s(0);
        tw(1)              = static_cast<Scalar>(0.0);
        tw(2)              = (u_s(0) / static_cast<Scalar>(cfg_.wheelbase)) * std::tan(delta);
        return tw;
      }
      if (cfg_.type == MotionModelType::Holonomic) {
        return u_s;
      }
      tw(0) = u_s(0);
      tw(1) = static_cast<Scalar>(0.0);
      tw(2) = u_s(2);
      return tw;
    }

    /**
     * @brief Estimate Ackermann steering angle from odometry (vx, wz) with low-speed fallback
     * @param vx Forward linear velocity in m/s
     * @param wz Yaw rate in rad/s
     * @param fallback_steer Steering angle returned when speed is below min_speed
     * @param min_speed Minimum speed threshold for kinematic estimation in m/s
     * @return Clamped steering angle estimate in radians
     */
    Scalar estimate_steer_angle(Scalar vx, Scalar wz, Scalar fallback_steer = static_cast<Scalar>(0.0),
                                Scalar min_speed = static_cast<Scalar>(0.05)) const {
      const Scalar d_lim = static_cast<Scalar>(safe_max_steer_);
      if (std::abs(vx) > min_speed) {
        const Scalar est = std::atan(static_cast<Scalar>(cfg_.wheelbase) * wz / vx);
        return std::clamp(est, -d_lim, d_lim);
      }
      return std::clamp(fallback_steer, -d_lim, d_lim);
    }

    /**
     * @brief Compute the minimum turning radius for the configured motion model
     * @return Minimum turning radius in meters (0 for non-Ackermann models)
     */
    Scalar min_turning_radius() const {
      if (cfg_.type != MotionModelType::Ackermann) return static_cast<Scalar>(0.0);
      const Scalar tan_max = std::tan(static_cast<Scalar>(safe_max_steer_));
      if (tan_max < static_cast<Scalar>(1e-4)) return static_cast<Scalar>(1e6);
      return static_cast<Scalar>(cfg_.wheelbase) / tan_max;
    }

  private:
    MotionModelConfig cfg_;
    double safe_max_steer_ = 0.58;

    /**
     * @brief Clamp configuration parameters to safe, physically valid ranges
     */
    void sanitize_config() {
      cfg_.lpf_xy_gain     = std::clamp(cfg_.lpf_xy_gain, 1e-4, 1.0);
      cfg_.lpf_theta_gain  = std::clamp(cfg_.lpf_theta_gain, 1e-4, 1.0);
      cfg_.wheelbase       = std::max(0.05, cfg_.wheelbase);
      cfg_.max_steer_angle = std::clamp(cfg_.max_steer_angle, 0.05, 1.35);
      safe_max_steer_      = cfg_.max_steer_angle;
    }
  };

} // namespace mpc_nav_core
