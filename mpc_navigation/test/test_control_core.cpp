#include <cmath>
#include <iostream>

#include <Eigen/Dense>

#include "mpc_navigation/core/control/control_core.hpp"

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
   * @brief Verify linear twist interpolation across a control horizon and sequence expiration
   */
  void test_horizon_interpolation() {
    ControlConfig cfg;
    cfg.goal_pos_range = 0.2;
    ControlCore ctrl(cfg);

    ControlHorizon h;
    h.enabled   = true;
    h.stamp_sec = 10.0;
    h.dt        = 0.1;
    h.target    = Eigen::Vector4d(5.0, 0.0, 0.0, 0.0);
    h.twists    = {
        Eigen::Vector3d(0.2, 0.0, 0.0),
        Eigen::Vector3d(0.6, 0.0, 0.4),
        Eigen::Vector3d(0.8, 0.0, 0.0),
    };
    ctrl.set_command(h);

    RobotState3D robot;
    // Midpoint between step 0 and step 1 (t = 10.05) -> vx=0.4, wz=0.2
    const auto r = ctrl.step(robot, 10.05);
    check(r.has_output && !r.goal_reached && !r.sequence_expired, "Mid-horizon step must produce valid output");
    check(std::abs(r.twist(0) - 0.4) < 1e-6 && std::abs(r.twist(3) - 0.2) < 1e-6, "Linear interpolation of twist must be exact");

    // Past horizon end -> sequence_expired
    const auto expired = ctrl.step(robot, 10.5);
    check(!expired.has_output && expired.sequence_expired, "Elapsed time beyond horizon must mark sequence_expired");
  }

  /**
   * @brief Verify goal convergence detection in both 2D (ignoring z) and 3D modes
   */
  void test_2d_and_3d_goal_convergence() {
    ControlConfig cfg;
    cfg.use_3d                  = false;
    cfg.goal_pos_range          = 0.25;
    cfg.goal_angle_range_rad    = 0.1;
    cfg.goal_min_vel_range      = 0.2;
    cfg.goal_min_angular_range  = 0.2;

    ControlCore ctrl(cfg);
    ControlHorizon h;
    h.enabled   = true;
    h.stamp_sec = 1.0;
    h.dt        = 0.1;
    h.target    = Eigen::Vector4d(2.0, 1.0, 5.0, 0.5);
    h.twists    = {Eigen::Vector3d(0.1, 0.0, 0.0)};
    ctrl.set_command(h);

    // 2D mode ignores z difference -> goal reached!
    RobotState3D robot;
    robot.position = Eigen::Vector3d(2.05, 0.98, 0.0);
    robot.yaw      = 0.52;
    const auto r2d = ctrl.step(robot, 1.0);
    check(r2d.goal_reached && r2d.command_cleared && r2d.twist.norm() < 1e-9, "2D mode must reach goal ignoring z");
    check(!ctrl.has_command(), "Command must be cleared after goal reached");

    // 3D mode checks z -> NOT reached when z differs by 5m
    cfg.use_3d = true;
    ctrl.set_config(cfg);
    ctrl.set_command(h);
    const auto r3d_far = ctrl.step(robot, 1.0);
    check(!r3d_far.goal_reached && r3d_far.has_output, "3D mode must NOT reach goal when z differs");

    robot.position.z()  = 4.95;
    const auto r3d_near = ctrl.step(robot, 1.0);
    check(r3d_near.goal_reached, "3D mode must reach goal when x, y, z, yaw are all within tolerance");
  }

  /**
   * @brief Verify altitude PD control, altitude clamping, and hover behavior when commands are disabled
   */
  void test_altitude_pd_control_and_clamping() {
    ControlConfig cfg;
    cfg.use_3d                  = true;
    cfg.enable_altitude_control = true;
    cfg.default_altitude        = 1.5;
    cfg.min_altitude            = 0.5;
    cfg.max_altitude            = 4.0;
    cfg.altitude_kp             = 1.5;
    cfg.altitude_kd             = 0.3;
    cfg.max_vz                  = 0.8;

    ControlCore ctrl(cfg);
    RobotState3D robot;
    robot.position.z() = 0.2;

    // Idle hover (no command) -> climbs toward default_altitude=1.5, clamped at max_vz=0.8
    const auto idle = ctrl.step(robot, 0.0);
    check(idle.has_output && std::abs(idle.twist(2) - 0.8) < 1e-6, "Idle altitude control must climb at clamped max_vz");

    // Command with out-of-range target z=10.0 -> clamped to max_altitude=4.0
    ControlHorizon h;
    h.enabled   = true;
    h.stamp_sec = 1.0;
    h.dt        = 0.1;
    h.target    = Eigen::Vector4d(5.0, 0.0, 10.0, 0.0);
    h.twists    = {Eigen::Vector3d(0.3, 0.0, 0.0)};
    ctrl.set_command(h);

    robot.position.z() = 3.8;
    const auto act     = ctrl.step(robot, 1.0);
    check(act.has_output && std::abs(ctrl.hover_altitude() - 4.0) < 1e-6, "Target altitude must clamp to max_altitude");
    check(std::abs(act.twist(2) - 0.3) < 1e-6, "PD altitude output at err=0.2, vz=0 should be 1.5*0.2=0.3");

    // Disabled command clears command and still outputs hover vz
    h.enabled = false;
    ctrl.set_command(h);
    const auto dis = ctrl.step(robot, 1.1);
    check(dis.command_cleared && dis.has_output && std::abs(dis.twist(0)) < 1e-9 && dis.twist(2) > 0.0,
          "Disabled command must zero xy/yaw and maintain altitude hover");
  }

} // namespace

/**
 * @brief Entry point that runs all ControlCore unit tests
 * @return 0 if all tests pass, 1 if any assertion fails
 */
int main() {
  test_horizon_interpolation();
  test_2d_and_3d_goal_convergence();
  test_altitude_pd_control_and_clamping();

  if (g_failures > 0) {
    std::cerr << "test_control_core FAILED with " << g_failures << " failure(s).\n";
    return 1;
  }
  std::cout << "test_control_core PASSED\n";
  return 0;
}
