#include <cmath>
#include <iostream>
#include <vector>

#include <Eigen/Dense>

#include "mpc_navigation/core/sub_goal/sub_goal_generator_core.hpp"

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
   * @brief Generate a straight-line reference path along the x-axis with an optional vertical slope
   * @param length Total horizontal length of the path in meters
   * @param step Spacing between consecutive waypoints in meters
   * @param slope_z Vertical elevation change per unit x
   * @return Sequence of (x, y, z, yaw) waypoints
   */
  std::vector<Eigen::Vector4d> make_straight_path(double length = 6.0, double step = 0.2, double slope_z = 0.0) {
    std::vector<Eigen::Vector4d> pts;
    for (double x = 0.0; x <= length + 1e-6; x += step) {
      pts.emplace_back(x, 0.0, slope_z * x, 0.0);
    }
    return pts;
  }

  /**
   * @brief Generate an L-shaped reference path with a 90-degree turn at x = 1.0
   * @return Sequence of (x, y, z, yaw) waypoints forming an L-turn
   */
  std::vector<Eigen::Vector4d> make_l_turn_path() {
    std::vector<Eigen::Vector4d> pts;
    for (double x = 0.0; x <= 1.0; x += 0.1) {
      pts.emplace_back(x, 0.0, 0.0, 0.0);
    }
    for (double y = 0.1; y <= 3.0; y += 0.1) {
      pts.emplace_back(1.0, y, 0.0, common_utils::PI * 0.5);
    }
    return pts;
  }

  /**
   * @brief Verify curvature estimation and adaptive lookahead shrinking on straight versus sharp-turn paths
   */
  void test_curvature_and_adaptive_lookahead() {
    SubGoalConfig cfg;
    cfg.adaptive_enable        = true;
    cfg.min_target_distance    = 0.6;
    cfg.max_target_distance    = 1.8;
    cfg.curvature_gain         = 1.5;
    cfg.curvature_lookahead    = 2.0;
    cfg.curvature_sample_step  = 0.3;
    cfg.smoothing_tau          = 0.0;
    cfg.distance_smoothing_tau = 0.0;

    // Straight path -> curvature ~0, lookahead ~ max_target_distance
    {
      SubGoalGeneratorCore gen(cfg);
      gen.set_path(make_straight_path());
      gen.set_target(Eigen::Vector4d(6.0, 0.0, 0.0, 0.0));
      const auto out = gen.compute(Eigen::Vector3d(0.0, 0.0, 0.0), 0.1);
      check(out.valid && !out.direct_target_fallback, "Straight path sub-goal must be valid");
      check(out.effective_curvature < 1e-3, "Straight path curvature should be ~0");
      check(std::abs(out.effective_distance - 1.8) < 1e-2, "Straight path lookahead should equal max_target_distance");
      check(std::abs(out.pose.x() - 1.8) < 1e-2 && std::abs(out.pose.y()) < 1e-2, "Interpolated sub-goal position should be at x=1.8");
    }

    // Sharp 90-deg turn -> high curvature, lookahead shrinks toward min_target_distance
    {
      SubGoalGeneratorCore gen(cfg);
      gen.set_path(make_l_turn_path());
      gen.set_target(Eigen::Vector4d(1.0, 3.0, 0.0, common_utils::PI * 0.5));
      const auto out = gen.compute(Eigen::Vector3d(0.2, 0.0, 0.0), 0.1);
      check(out.valid, "L-turn sub-goal must be valid");
      check(out.effective_curvature > 0.5, "L-turn ahead curvature must be high");
      check(out.effective_distance < 1.3, "Lookahead distance must shrink on sharp curve");
    }
  }

  /**
   * @brief Verify that sub-goal selection skips cells occupied by obstacles on the grid map
   */
  void test_obstacle_cell_skipping() {
    SubGoalConfig cfg;
    cfg.adaptive_enable = false;
    cfg.target_distance = 1.0;
    cfg.smoothing_tau   = 0.0;

    ext::GridMap gm(50, 20);
    gm.info.resolution = 0.2;
    gm.info.origin     = Eigen::Vector3d(-1.0, -2.0, 0.0);
    std::fill(gm.data.begin(), gm.data.end(), static_cast<int8_t>(0));
    // Place an obstacle at x=1.0, y=0.0
    const Eigen::Vector2d gp = gm.get_grid_pos(1.0, 0.0);
    gm.set(gp, ext::GridMap::WALL_VALUE);

    SubGoalGeneratorCore gen(cfg);
    gen.set_grid_map(gm);
    gen.set_path(make_straight_path(5.0, 0.2));
    gen.set_target(Eigen::Vector4d(5.0, 0.0, 0.0, 0.0));

    const auto out = gen.compute(Eigen::Vector3d(0.0, 0.0, 0.0), 0.1);
    check(out.valid && out.skipped_obstacle_cell, "Sub-goal must skip blocked obstacle cell");
    check(out.pose.x() > 1.1, "Sub-goal should advance past obstacle cell at x=1.0");
  }

  /**
   * @brief Verify elevation preservation in 3D mode and low-pass filter smoothing across sudden position jumps
   */
  void test_3d_mode_and_lpf_smoothing() {
    SubGoalConfig cfg;
    cfg.use_3d          = true;
    cfg.adaptive_enable = false;
    cfg.target_distance = 1.0;
    cfg.smoothing_tau   = 0.2;

    SubGoalGeneratorCore gen(cfg);
    gen.set_path(make_straight_path(5.0, 0.2, 0.5));
    gen.set_target(Eigen::Vector4d(5.0, 0.0, 2.5, 0.0));

    const auto out1 = gen.compute(Eigen::Vector3d(0.0, 0.0, 0.0), 0.1);
    check(out1.valid && out1.pose.z() > 0.3, "3D mode must preserve path elevation");

    // Sudden jump in robot position -> LPF should smooth sub-goal transition
    const auto out2 = gen.compute(Eigen::Vector3d(2.0, 0.0, 1.0), 0.1);
    check(out2.pose.x() > out1.pose.x() && out2.pose.x() < 2.5, "LPF must smoothly interpolate sub-goal jumps");
  }

} // namespace

/**
 * @brief Entry point that runs all SubGoalGeneratorCore unit tests
 * @return 0 if all tests pass, 1 if any assertion fails
 */
int main() {
  test_curvature_and_adaptive_lookahead();
  test_obstacle_cell_skipping();
  test_3d_mode_and_lpf_smoothing();

  if (g_failures > 0) {
    std::cerr << "test_sub_goal_generator_core FAILED with " << g_failures << " failure(s).\n";
    return 1;
  }
  std::cout << "test_sub_goal_generator_core PASSED\n";
  return 0;
}
