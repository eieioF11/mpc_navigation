#include <cmath>
#include <iostream>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "mpc_navigation/core/global_planner/global_planner_core.hpp"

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
   * @brief Build a flat 2.5D terrain map with an optional vertical wall obstacle along x = 0
   * @param include_mid_wall If true, add a wall at x = 0 spanning y in [-1.5, 1.5]
   * @return Shared pointer to the constructed TerrainMap25D
   */
  std::shared_ptr<TerrainMap25D> make_flat_terrain_map(bool include_mid_wall) {
    TerrainMapConfig tcfg;
    tcfg.resolution       = 0.2;
    tcfg.width            = 10.0;
    tcfg.height           = 10.0;
    tcfg.inflation_radius = 0.25;
    tcfg.max_step_height  = 0.18;
    tcfg.max_slope_deg    = 25.0;

    std::vector<Eigen::Vector3f> pts;
    for (float x = -4.5f; x <= 4.5f; x += 0.08f) {
      for (float y = -4.5f; y <= 4.5f; y += 0.08f) {
        pts.emplace_back(x, y, 0.0f);
      }
    }
    if (include_mid_wall) {
      for (float x = -0.2f; x <= 0.2f; x += 0.06f) {
        for (float y = -1.5f; y <= 1.5f; y += 0.06f) {
          for (float z = 0.2f; z <= 0.8f; z += 0.15f) {
            pts.emplace_back(x, y, z);
          }
        }
      }
    }

    auto tmap = std::make_shared<TerrainMap25D>(tcfg);
    tmap->build_from_points(pts, -3.0, 0.0, 0.0, 0.0);
    return tmap;
  }

  /**
   * @brief Verify periodic replan hysteresis, path republishing, and immediate replanning upon obstacle invalidation
   */
  void test_replan_hysteresis_and_invalidation() {
    auto tmap_open = make_flat_terrain_map(false);
    GlobalPlannerConfig cfg;
    cfg.replan_period           = 1.0;
    cfg.replan_hysteresis_ratio = 0.15;
    cfg.republish_period        = 1.0;

    GlobalPlannerCore core(cfg);
    core.set_terrain_map(tmap_open);
    core.set_goal(Eigen::Vector3d(3.0, 0.0, 0.0));

    const auto r1 = core.plan(Eigen::Vector3d(-3.0, 0.0, 0.0), 0.0);
    check(r1.updated && r1.path_3d.size() >= 5, "Initial flat TerrainAStar plan must succeed");

    // Shortly after: neither replan nor republish
    const auto r2 = core.plan(Eigen::Vector3d(-2.9, 0.0, 0.0), 0.2);
    check(!r2.updated && !r2.should_republish, "No unnecessary replan before replan_period");

    // At 1.1s with identical map: hysteresis should keep active path and trigger republish
    const auto r3 = core.plan(Eigen::Vector3d(-2.9, 0.0, 0.0), 1.1);
    check(!r3.updated && r3.should_republish, "Identical cost should keep active path via hysteresis and republish");

    // Place a wall right across the active path -> immediate invalidation & replan around wall
    auto tmap_wall = make_flat_terrain_map(true);
    core.set_terrain_map(tmap_wall);
    const auto r4 = core.plan(Eigen::Vector3d(-2.9, 0.0, 0.0), 1.2);
    check(r4.updated && !r4.path_3d.empty(), "Blocking obstacle on active path must trigger immediate replan");
  }

  /**
   * @brief Verify planar_mode planning using only 2D LiDAR wall points without floor returns
   */
  void test_planar_2d_scan_planner() {
    TerrainMapConfig tcfg;
    tcfg.resolution       = 0.2;
    tcfg.width            = 10.0;
    tcfg.height           = 10.0;
    tcfg.inflation_radius = 0.25;
    tcfg.z_window_below   = 0.5;
    tcfg.z_window_above   = 1.0;
    tcfg.planar_mode      = true;

    // Only 2D LiDAR wall points at z = 0.25m (no floor points)
    std::vector<Eigen::Vector3f> pts;
    for (float y = -1.5f; y <= 1.5f; y += 0.05f) {
      pts.emplace_back(0.0f, y, 0.25f);
    }

    auto tmap = std::make_shared<TerrainMap25D>(tcfg);
    tmap->build_from_points(pts, 0.0, 0.0, 0.0, 0.0);

    GlobalPlannerConfig gcfg;
    gcfg.planar_mode = true;
    GlobalPlannerCore core(gcfg);
    core.set_terrain_map(tmap);
    core.set_goal(Eigen::Vector3d(3.0, 0.0, 0.0));

    const auto res = core.plan(Eigen::Vector3d(-3.0, 0.0, 0.0), 1.0);
    check(res.updated && res.path_3d.size() >= 5, "Planar 2D scan mode must find collision-free path around wall");
    if (!res.path_3d.empty()) {
      bool collided = false;
      for (const auto& p : res.path_3d) {
        int gx = 0, gy = 0;
        if (tmap->world_to_grid(p.x(), p.y(), gx, gy) && tmap->is_obstacle(gx, gy)) collided = true;
      }
      check(!collided, "Planar mode path must avoid 2D scan wall");
    }
  }

  /**
   * @brief Verify 3D terrain A* planning, elevation snapping, and obstacle avoidance on a sloped ramp
   */
  void test_terrain_3d_planner() {
    TerrainMapConfig tcfg;
    tcfg.resolution       = 0.2;
    tcfg.width            = 10.0;
    tcfg.height           = 10.0;
    tcfg.inflation_radius = 0.25;
    tcfg.max_step_height  = 0.18;
    tcfg.max_slope_deg    = 25.0;

    // Gentle ramp z = 0.1 * x with an obstacle pillar at (0, 0)
    std::vector<Eigen::Vector3f> pts;
    for (float x = -4.5f; x <= 4.5f; x += 0.06f) {
      for (float y = -4.5f; y <= 4.5f; y += 0.06f) {
        pts.emplace_back(x, y, 0.1f * x);
      }
    }
    for (float x = -0.3f; x <= 0.3f; x += 0.06f) {
      for (float y = -0.6f; y <= 0.6f; y += 0.06f) {
        for (float z = 0.2f; z <= 0.8f; z += 0.1f) {
          pts.emplace_back(x, y, z);
        }
      }
    }

    auto tmap = std::make_shared<TerrainMap25D>(tcfg);
    tmap->build_from_points(pts, 0.0, 0.0, 0.0, 0.0);

    GlobalPlannerConfig gcfg;
    gcfg.smooth_path          = true;
    gcfg.terrain_cost_weight  = 5.0;
    gcfg.terrain_slope_weight = 0.5;
    GlobalPlannerCore core(gcfg);
    core.set_terrain_map(tmap);
    // Goal has z=0 -> should auto-snap to ramp elevation (~0.3m at x=3.0)
    core.set_goal(Eigen::Vector3d(3.0, 0.0, 0.0));

    const auto res = core.plan(Eigen::Vector3d(-3.0, 0.0, -0.3), 1.0);
    check(res.updated && res.path_3d.size() >= 5, "3D TerrainAStar must find valid path around obstacle");
    check(res.waypoints_3d.size() == res.path_3d.size(), "3D waypoints must match path size");
    if (!res.path_3d.empty()) {
      check(res.path_3d.back().z() > 0.15, "3D path end should snap to terrain elevation (>0.15m)");
      bool collided = false;
      for (const auto& p : res.path_3d) {
        int gx = 0, gy = 0;
        if (tmap->world_to_grid(p.x(), p.y(), gx, gy) && tmap->is_obstacle(gx, gy)) collided = true;
      }
      check(!collided, "3D path must avoid obstacle pillar");
    }
  }

} // namespace

/**
 * @brief Entry point that runs all GlobalPlannerCore unit tests
 * @return 0 if all tests pass, 1 if any assertion fails
 */
int main() {
  test_replan_hysteresis_and_invalidation();
  test_planar_2d_scan_planner();
  test_terrain_3d_planner();

  if (g_failures > 0) {
    std::cerr << "test_global_planner_core FAILED with " << g_failures << " failure(s).\n";
    return 1;
  }
  std::cout << "test_global_planner_core PASSED\n";
  return 0;
}
