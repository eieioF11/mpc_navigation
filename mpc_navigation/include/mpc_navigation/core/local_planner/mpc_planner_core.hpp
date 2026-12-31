#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <unordered_map>
#include <vector>

#include <Eigen/Dense>

#include "mpc_navigation/core/local_planner/base_path_planner.hpp"
#include "mpc_navigation/core/local_planner/motion_model.hpp"
#include "mpc_navigation/core/local_planner/param.hpp"
#include "mpc_navigation/core/local_planner/planner_factory.hpp"
#include "mpc_navigation/core/terrain/terrain_map_25d.hpp"
#include "common_utils/ext/grid_map.hpp"

namespace mpc_nav_core {

  struct MpcPlannerConfig {
    std::string planner_type        = "mppi";
    bool aerial_mode                = false;
    bool planar_mode                = false;
    double xy_vel_time_constant     = 0.0;
    double theta_vel_time_constant  = 0.0;
    std::array<double, 3> min_vel   = {-0.3, 0.0, -1.0};
    std::array<double, 3> max_vel   = {0.3, 0.0, 1.0};
    param_t<3, 6> mpc_param;
  };

  struct MpcRobotStateInput {
    double vx    = 0.0;
    double vy    = 0.0;
    double wz    = 0.0;
    double x     = 0.0;
    double y     = 0.0;
    double z     = 0.0;
    double pitch = 0.0;
    double yaw   = 0.0;
  };

  struct MpcTargetPose {
    double x   = 0.0;
    double y   = 0.0;
    double z   = 0.0;
    double yaw = 0.0;
  };

  struct MpcSolveOutput {
    static constexpr size_t DIM_U = 3;
    static constexpr size_t DIM_X = 6;
    using control_t               = Eigen::Matrix<double, DIM_U, 1>;
    using state_t                 = Eigen::Matrix<double, DIM_X, 1>;

    bool valid          = false;
    double solve_time   = 0.0;
    double steer_angle  = 0.0;
    state_t x_t         = state_t::Zero();
    state_t x_tar       = state_t::Zero();
    std::vector<control_t> controls;
    std::vector<Eigen::Vector3d> twists; // body-frame [vx, vy, wz]
    std::vector<state_t> opt_path;
    std::vector<std::vector<state_t>> sample_path;
    std::vector<double> costs;
  };

  /**
   * @brief Pure C++ local MPC planning coordinator (kinematics, MPPI/iLQR switching, 2D/2.5D map handling, Ackermann state).
   */
  class MpcPlannerCore {
  public:
    static constexpr size_t DIM_U = 3;
    static constexpr size_t DIM_X = 6;
    using control_t               = Eigen::Matrix<double, DIM_U, 1>;
    using state_t                 = Eigen::Matrix<double, DIM_X, 1>;

    /**
     * @brief Get the default mapping from state variable names to 6-state indices
     * @return Const reference to the default state name-to-index map
     */
    static const std::unordered_map<std::string, size_t>& default_vector_map() {
      static const std::unordered_map<std::string, size_t> kMap = {{"vx", 0}, {"vy", 1}, {"w", 2}, {"x", 3}, {"y", 4}, {"yaw", 5}};
      return kMap;
    }

    /**
     * @brief Construct the local MPC planner coordinator and initialize the active backend planner
     * @param cfg Planner configuration including motion model, limits, and MPC parameters
     */
    explicit MpcPlannerCore(const MpcPlannerConfig& cfg) : cfg_(cfg) {
      if (cfg_.mpc_param.vector_map.empty()) {
        cfg_.mpc_param.vector_map = default_vector_map();
      }
      if (cfg_.mpc_param.motion_model == MotionModelType::Ackermann) {
        cfg_.min_vel[1] = 0.0;
        cfg_.max_vel[1] = 0.0;
        cfg_.min_vel[2] = -cfg_.mpc_param.max_steer_angle;
        cfg_.max_vel[2] = cfg_.mpc_param.max_steer_angle;
      }

      MotionModelConfig model_cfg;
      model_cfg.type            = cfg_.mpc_param.motion_model;
      model_cfg.lpf_xy_gain     = cfg_.mpc_param.dt / (cfg_.mpc_param.dt + std::max(0.0, cfg_.xy_vel_time_constant));
      model_cfg.lpf_theta_gain  = cfg_.mpc_param.dt / (cfg_.mpc_param.dt + std::max(0.0, cfg_.theta_vel_time_constant));
      model_cfg.wheelbase       = cfg_.mpc_param.wheelbase;
      model_cfg.max_steer_angle = cfg_.mpc_param.max_steer_angle;
      kinematic_model_.set_config(model_cfg);

      dyn_fn_     = [this](state_t x_s, control_t u_s, double dt) { return kinematic_model_.step(x_s, u_s, dt, cos_pitch_); };
      dyn_jac_fn_ = [this](const state_t& x_s, const control_t& u_s, double dt, BasePathPlanner<DIM_U, DIM_X>::FxMat& fx,
                           BasePathPlanner<DIM_U, DIM_X>::FuMat& fu) { kinematic_model_.jacobian(x_s, u_s, dt, fx, fu, cos_pitch_); };

      if (!switch_planner(cfg_.planner_type)) {
        throw std::invalid_argument("Unsupported planner_type: " + cfg_.planner_type);
      }
    }

    /**
     * @brief Get the active planner configuration
     * @return Const reference to MpcPlannerConfig
     */
    const MpcPlannerConfig& config() const { return cfg_; }

    /**
     * @brief Get the underlying kinematic motion model
     * @return Const reference to the configured KinematicModel
     */
    const KinematicModel<double>& kinematic_model() const { return kinematic_model_; }

    /**
     * @brief Get the name of the currently active local planner backend
     * @return Active planner type string
     */
    std::string planner_type() const {
      std::lock_guard<std::mutex> lock(mutex_);
      return active_planner_type_;
    }

    /**
     * @brief Switch the active local planner backend at runtime
     * @param planner_type Registered planner type name (e.g., "mppi", "ilqr")
     * @return True if the planner was switched successfully, false if unsupported
     */
    bool switch_planner(const std::string& planner_type) {
      if (!PlannerFactory<DIM_U, DIM_X>::is_supported(planner_type)) {
        return false;
      }
      auto new_planner = PlannerFactory<DIM_U, DIM_X>::create(planner_type, cfg_.mpc_param, dyn_fn_);
      new_planner->set_u_limit(cfg_.min_vel, cfg_.max_vel);
      new_planner->set_dynamics_jacobian(dyn_jac_fn_);

      std::lock_guard<std::mutex> lock(mutex_);
      if (latest_map_) {
        new_planner->set_map(latest_map_.value());
      }
      planner_             = std::move(new_planner);
      active_planner_type_ = planner_type;
      return true;
    }

    /**
     * @brief Update the 2D occupancy or cost grid map used by the planner
     * @param map Latest 2D grid map
     */
    void set_grid_map(const ext::GridMap& map) {
      std::lock_guard<std::mutex> lock(mutex_);
      latest_map_ = map;
      if (planner_) planner_->set_map(map);
    }

    /**
     * @brief Update the 2.5D terrain map and project it to a 2D grid map for planning
     * @param terrain_map Shared pointer to the latest 2.5D terrain map
     */
    void set_terrain_map(std::shared_ptr<const TerrainMap25D> terrain_map) {
      if (!terrain_map) return;
      ext::GridMap gm = terrain_map->to_grid_map();
      std::lock_guard<std::mutex> lock(mutex_);
      latest_terrain_map_ = std::move(terrain_map);
      latest_map_         = gm;
      if (planner_) planner_->set_map(gm);
    }

    /**
     * @brief Get the most recently set 2.5D terrain map
     * @return Shared pointer to the terrain map, or nullptr if unset
     */
    std::shared_ptr<const TerrainMap25D> terrain_map() const {
      std::lock_guard<std::mutex> lock(mutex_);
      return latest_terrain_map_;
    }

    /**
     * @brief Update target pose (auto-snapping z in 3D mode if z==0) and return the snapped target
     * @param target Desired target pose in the planning frame
     * @return Target pose after optional 3D elevation snapping
     */
    MpcTargetPose set_target(MpcTargetPose target) {
      std::lock_guard<std::mutex> lock(mutex_);
      if (std::abs(target.z) < 1e-3) {
        if (cfg_.aerial_mode) {
          target.z = std::max(0.8, robot_z_);
        } else if (cfg_.planar_mode) {
          target.z = robot_z_;
        } else if (latest_terrain_map_) {
          double z_ground = 0.0;
          if (latest_terrain_map_->get_elevation(target.x, target.y, z_ground)) {
            target.z = z_ground;
          }
        }
      }
      state_t v = state_t::Zero();
      v(3)      = target.x;
      v(4)      = target.y;
      v(5)      = target.yaw;
      x_tar_    = v;
      return target;
    }

    /**
     * @brief Check whether a target pose has been set
     * @return True if a target is currently active, false otherwise
     */
    bool has_target() const {
      std::lock_guard<std::mutex> lock(mutex_);
      return x_tar_.has_value();
    }

    /**
     * @brief Clear the active target, steering state, and internal planner buffers
     */
    void reset() {
      std::lock_guard<std::mutex> lock(mutex_);
      x_tar_            = std::nullopt;
      last_steer_angle_ = 0.0;
      if (planner_) planner_->reset();
    }

    /**
     * @brief Solve for an optimal local trajectory given the current robot state
     * @param state_in Current robot pose and velocity measurements
     * @param include_samples If true, include sampled rollout paths and costs in the output
     * @return Optimization result containing controls, body twists, and predicted trajectory
     */
    MpcSolveOutput solve(const MpcRobotStateInput& state_in, bool include_samples = false) {
      MpcSolveOutput out;
      std::lock_guard<std::mutex> lock(mutex_);

      state_t x_t = state_t::Zero();
      x_t(0)      = state_in.vx;
      if (kinematic_model_.is_ackermann()) {
        x_t(1) = 0.0;
        x_t(2) = kinematic_model_.estimate_steer_angle(state_in.vx, state_in.wz, last_steer_angle_);
      } else {
        x_t(1) = state_in.vy;
        x_t(2) = state_in.wz;
      }
      x_t(3)     = state_in.x;
      x_t(4)     = state_in.y;
      x_t(5)     = state_in.yaw;
      robot_z_   = state_in.z;
      cos_pitch_ = cfg_.planar_mode ? 1.0 : std::clamp(std::cos(state_in.pitch), 0.3, 1.0);

      out.x_t = x_t;
      if (!x_tar_ || !planner_) {
        return out;
      }
      out.x_tar = x_tar_.value();

      auto u = planner_->solve(x_t, x_tar_.value());
      if (u.empty()) {
        return out;
      }

      out.valid      = true;
      out.solve_time = planner_->get_solve_time();
      out.controls   = std::move(u);
      out.opt_path   = planner_->get_opt_path();
      out.twists.reserve(out.controls.size());
      for (const auto& uk : out.controls) {
        out.twists.push_back(kinematic_model_.control_to_twist(uk));
      }
      if (kinematic_model_.is_ackermann()) {
        last_steer_angle_ = out.controls[0](2);
        out.steer_angle   = last_steer_angle_;
      }
      if (include_samples) {
        out.sample_path = planner_->get_sample_path();
        out.costs       = planner_->get_cost();
      }
      return out;
    }

  private:
    MpcPlannerConfig cfg_;
    KinematicModel<double> kinematic_model_;
    BasePathPlanner<DIM_U, DIM_X>::DynamicsFn dyn_fn_;
    BasePathPlanner<DIM_U, DIM_X>::DynamicsJacFn dyn_jac_fn_;

    mutable std::mutex mutex_;
    std::string active_planner_type_;
    std::shared_ptr<BasePathPlanner<DIM_U, DIM_X>> planner_;
    std::optional<ext::GridMap> latest_map_;
    std::shared_ptr<const TerrainMap25D> latest_terrain_map_;
    std::optional<state_t> x_tar_;
    double robot_z_          = 0.0;
    double cos_pitch_        = 1.0;
    double last_steer_angle_ = 0.0;
  };

} // namespace mpc_nav_core
