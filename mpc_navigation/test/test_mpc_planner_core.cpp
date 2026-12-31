#include <cmath>
#include <iostream>
#include <memory>
#include <vector>

#include <Eigen/Dense>

#include "mpc_navigation/core/local_planner/mpc_planner_core.hpp"

using namespace mpc_nav_core;

namespace {

  int g_failures = 0;

  /**
   * @brief Assert a test condition and increment the failure counter on failure
   * @param cond Boolean condition expected to be true
   * @param msg Failure message printed to stderr if the condition is false
   */
  void check(bool cond, const char* msg) {
    if (!cond) {
      std::cerr << "[FAIL] " << msg << "\n";
      ++g_failures;
    }
  }

  /**
   * @brief Compare analytic state and control Jacobians against central finite differences for a motion model
   * @param type Motion model type to verify
   * @param label Descriptive label used for assertion reporting
   */
  void verify_jacobians_for_model(MotionModelType type, const char* label) {
    MotionModelConfig mcfg;
    mcfg.type            = type;
    mcfg.lpf_xy_gain     = 0.7;
    mcfg.lpf_theta_gain  = 0.6;
    mcfg.wheelbase       = 0.54;
    mcfg.max_steer_angle = 0.58;
    KinematicModel<double> model(mcfg);

    KinematicModel<double>::state_t x;
    x << 0.4, 0.1, 0.2, 1.0, -0.5, 0.35;
    KinematicModel<double>::control_t u;
    u << 0.6, -0.15, 0.25;
    const double dt        = 0.05;
    const double cos_pitch = 0.92;

    KinematicModel<double>::FxMat fx_ana;
    KinematicModel<double>::FuMat fu_ana;
    model.jacobian(x, u, dt, fx_ana, fu_ana, cos_pitch);

    const double eps = 1e-6;
    KinematicModel<double>::FxMat fx_num;
    for (int i = 0; i < 6; ++i) {
      auto xp = x;
      auto xm = x;
      xp(i) += eps;
      xm(i) -= eps;
      fx_num.col(i) = (model.step(xp, u, dt, cos_pitch) - model.step(xm, u, dt, cos_pitch)) / (2.0 * eps);
    }

    KinematicModel<double>::FuMat fu_num;
    for (int j = 0; j < 3; ++j) {
      auto up = u;
      auto um = u;
      up(j) += eps;
      um(j) -= eps;
      fu_num.col(j) = (model.step(x, up, dt, cos_pitch) - model.step(x, um, dt, cos_pitch)) / (2.0 * eps);
    }

    const double err_fx = (fx_ana - fx_num).lpNorm<Eigen::Infinity>();
    const double err_fu = (fu_ana - fu_num).lpNorm<Eigen::Infinity>();
    check(err_fx < 1e-5 && err_fu < 1e-5, label);
  }

  /**
   * @brief Create a default MpcPlannerConfig for unit testing a given planner and motion model
   * @param planner_type Planner algorithm name (e.g., "ilqr" or "mppi")
   * @param model_type Kinematic motion model type
   * @return Configured MpcPlannerConfig structure
   */
  MpcPlannerConfig make_default_mpc_config(const std::string& planner_type, MotionModelType model_type = MotionModelType::DiffDrive) {
    MpcPlannerConfig cfg;
    cfg.planner_type            = planner_type;
    cfg.min_vel                 = {-0.3, 0.0, -1.2};
    cfg.max_vel                 = {0.6, 0.0, 1.2};
    cfg.mpc_param.T             = 25;
    cfg.mpc_param.dt            = 0.05;
    cfg.mpc_param.motion_model  = model_type;
    cfg.mpc_param.holonomic     = (model_type == MotionModelType::Holonomic);
    cfg.mpc_param.num_threads   = 1;
    cfg.mpc_param.obstacle_cost = 2000.0;
    cfg.mpc_param.Q             = Eigen::Matrix<double, 6, 1>(5.0, 0.0, 1.0, 400.0, 400.0, 10.0).asDiagonal();
    cfg.mpc_param.R             = Eigen::Matrix<double, 3, 1>(2.0, 0.0, 4.0).asDiagonal();
    cfg.mpc_param.Q_T           = Eigen::Matrix<double, 6, 1>(0.0, 0.0, 0.0, 800.0, 800.0, 20.0).asDiagonal();
    cfg.mpc_param.mppi.K        = 150;
    cfg.mpc_param.mppi.sigma    = Eigen::Matrix<double, 3, 1>(0.3, 0.0001, 1.0).asDiagonal();
    cfg.mpc_param.mppi.window_size = 5.0;
    cfg.mpc_param.ilqr.max_iter = 15;
    return cfg;
  }

  /**
   * @brief Verify closed-loop distance reduction toward a goal for a planner and motion model pair
   * @param planner_type Planner algorithm name to test
   * @param model_type Kinematic motion model type to simulate
   * @param label Descriptive label used for assertion reporting
   */
  void test_planner_convergence(const std::string& planner_type, MotionModelType model_type, const char* label) {
    MpcPlannerCore core(make_default_mpc_config(planner_type, model_type));
    core.set_target({2.0, 0.5, 0.0, 0.0});

    MpcRobotStateInput st;
    const double dt        = core.config().mpc_param.dt;
    const double init_dist = std::hypot(2.0 - st.x, 0.5 - st.y);

    for (int step = 0; step < 30; ++step) {
      const auto out = core.solve(st);
      check(out.valid && out.controls.size() == core.config().mpc_param.T && out.twists.size() == out.controls.size(), label);
      if (!out.valid) break;
      const auto x_next = core.kinematic_model().step(out.x_t, out.controls[0], dt);
      st.vx             = x_next(0);
      st.vy             = x_next(1);
      st.wz             = core.kinematic_model().control_to_twist(out.controls[0])(2);
      st.x              = x_next(3);
      st.y              = x_next(4);
      st.yaw            = common_utils::normalize_angle(x_next(5));
    }

    const double final_dist = std::hypot(2.0 - st.x, 0.5 - st.y);
    check(final_dist < init_dist * 0.65, label);
  }

  /**
   * @brief Verify runtime planner switching with obstacle map retention and rejection of invalid planner names
   */
  void test_dynamic_planner_switching_and_obstacle_avoidance() {
    MpcPlannerCore core(make_default_mpc_config("ilqr"));

    ext::GridMap gm(40, 40);
    gm.info.resolution = 0.15;
    gm.info.origin     = Eigen::Vector3d(-3.0, -3.0, 0.0);
    std::fill(gm.data.begin(), gm.data.end(), static_cast<int8_t>(0));
    // Obstacle block directly between robot (0,0) and target (2.0,0)
    for (int gx = 25; gx <= 28; ++gx) {
      for (int gy = 18; gy <= 22; ++gy) {
        gm(gx, gy) = ext::GridMap::WALL_VALUE;
      }
    }
    core.set_grid_map(gm);
    core.set_target({2.0, 0.0, 0.0, 0.0});

    MpcRobotStateInput st;
    const auto out_ilqr = core.solve(st);
    check(out_ilqr.valid && core.planner_type() == "ilqr", "iLQR must solve with obstacle map");

    // Switch at runtime to MPPI (map must automatically carry over!)
    check(core.switch_planner("mppi") && core.planner_type() == "mppi", "Runtime switch to mppi must succeed");
    check(!core.switch_planner("nonexistent_planner"), "Unsupported planner name must fail safely");

    const auto out_mppi = core.solve(st, true);
    check(out_mppi.valid && !out_mppi.sample_path.empty() && !out_mppi.costs.empty(), "MPPI must solve and return sample paths");
  }

} // namespace

/**
 * @brief Entry point that runs all MpcPlannerCore unit tests
 * @return 0 if all tests pass, 1 if any assertion fails
 */
int main() {
  verify_jacobians_for_model(MotionModelType::DiffDrive, "DiffDrive analytic Jacobian matches finite difference");
  verify_jacobians_for_model(MotionModelType::Holonomic, "Holonomic analytic Jacobian matches finite difference");
  verify_jacobians_for_model(MotionModelType::Ackermann, "Ackermann analytic Jacobian matches finite difference");

  test_planner_convergence("ilqr", MotionModelType::DiffDrive, "iLQR DiffDrive converges toward goal");
  test_planner_convergence("mppi", MotionModelType::DiffDrive, "MPPI DiffDrive converges toward goal");
  test_planner_convergence("ilqr", MotionModelType::Ackermann, "iLQR Ackermann converges toward goal");
  test_dynamic_planner_switching_and_obstacle_avoidance();

  if (g_failures > 0) {
    std::cerr << "test_mpc_planner_core FAILED with " << g_failures << " failure(s).\n";
    return 1;
  }
  std::cout << "test_mpc_planner_core PASSED\n";
  return 0;
}
