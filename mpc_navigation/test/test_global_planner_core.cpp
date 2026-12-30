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
   * @brief Construct a 40x40 test occupancy grid containing a vertical wall obstacle
   * @return Populated GridMap instance with a wall along x = 0
   */
  GridMap make_test_grid_map_with_wall() {
    GridMap gm(40, 40);
    gm.info.resolution = 0.2;
    gm.info.origin     = Eigen::Vector3d(-4.0, -4.0, 0.0);
    std::fill(gm.data.begin(), gm.data.end(), static_cast<int8_t>(0));
    // Vertical wall at x=0 (col=20), y from -2.0 to +2.0 (rows 10..30)
    for (int y = 10; y <= 30; ++y) {
      gm(20, y) = GridMap::WALL_VALUE;
    }
    return gm;
  }

  /**
   * @brief Verify that all supported 2D global planning algorithms find collision-free paths around a wall
   */
  void test_all_2d_planners() {
    const GridMap gm = make_test_grid_map_with_wall();
    const std::vector<std::string> algos = {
        "a_star",
        "extension_a_star",
        "dijkstra",
        "dijkstra_dist_map",
        "wave_propagation",
        "wave_propagation_dist_map",
    };

    for (const auto& algo : algos) {
      GlobalPlannerConfig cfg;
      cfg.use_3d_map    = false;
      cfg.planner_2d    = algo;
      cfg.replan_period = 0.5;
      GlobalPlannerCore core(cfg);
      core.set_grid_map(gm);
      core.set_goal(Eigen::Vector3d(2.0, 0.0, 0.0));

      const auto res = core.plan(Eigen::Vector3d(-2.0, 0.0, 0.0), 1.0);
      check(res.updated && !res.is_3d && res.path_2d.size() >= 5, ("2D planner must find path: " + algo).c_str());

      if (!res.path_2d.empty()) {
        check((res.path_2d.front() - Eigen::Vector2d(-2.0, 0.0)).norm() < 0.35, ("Path start near robot: " + algo).c_str());
        check((res.path_2d.back() - Eigen::Vector2d(2.0, 0.0)).norm() < 0.35, ("Path end near goal: " + algo).c_str());
        bool hits_wall = false;
        for (const auto& p : res.path_2d) {
          const Eigen::Vector2d gp = gm.get_grid_pos(p);
          if (gm.is_contain(gp) && gm.is_wall(gp)) hits_wall = true;
        }
        check(!hits_wall, ("Path must avoid wall: " + algo).c_str());
      }
    }
  }

  /**
   * @brief Verify periodic replan hysteresis, path republishing, and immediate replanning upon obstacle invalidation
   */
  void test_2d_replan_hysteresis_and_invalidation() {
    GridMap gm = make_test_grid_map_with_wall();
    GlobalPlannerConfig cfg;
    cfg.use_3d_map              = false;
    cfg.planner_2d              = "a_star";
    cfg.replan_period           = 1.0;
    cfg.replan_hysteresis_ratio = 0.15;
    cfg.republish_period        = 1.0;

    GlobalPlannerCore core(cfg);
    core.set_grid_map(gm);
    core.set_goal(Eigen::Vector3d(2.0, 0.0, 0.0));

    const auto r1 = core.plan(Eigen::Vector3d(-2.0, 0.0, 0.0), 0.0);
    check(r1.updated && !r1.path_2d.empty(), "Initial 2D plan must succeed");

    // Shortly after: neither replan nor republish
    const auto r2 = core.plan(Eigen::Vector3d(-1.9, 0.0, 0.0), 0.2);
    check(!r2.updated && !r2.should_republish, "No unnecessary replan before replan_period");

    // At 1.1s with identical map: hysteresis should keep active path and trigger republish
    const auto r3 = core.plan(Eigen::Vector3d(-1.9, 0.0, 0.0), 1.1);
    check(!r3.updated && r3.should_republish, "Identical cost should keep active path via hysteresis and republish");

    // Place a wall right on the middle of the active path -> immediate invalidation & replan
    const Eigen::Vector2d mid = r1.path_2d[r1.path_2d.size() / 2];
    const Eigen::Vector2d mg  = gm.get_grid_pos(mid);
    gm(static_cast<int>(mg.x()), static_cast<int>(mg.y())) = GridMap::WALL_VALUE;
    core.set_grid_map(gm);
    const auto r4 = core.plan(Eigen::Vector3d(-1.9, 0.0, 0.0), 1.2);
    check(r4.updated && !r4.path_2d.empty(), "Blocking obstacle on active path must trigger immediate replan");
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
    gcfg.use_3d_map           = true;
    gcfg.smooth_path          = true;
    gcfg.terrain_cost_weight  = 5.0;
    gcfg.terrain_slope_weight = 0.5;
    GlobalPlannerCore core(gcfg);
    core.set_terrain_map(tmap);
    // Goal has z=0 -> should auto-snap to ramp elevation (~0.3m at x=3.0)
    core.set_goal(Eigen::Vector3d(3.0, 0.0, 0.0));

    const auto res = core.plan(Eigen::Vector3d(-3.0, 0.0, -0.3), 1.0);
    check(res.updated && res.is_3d && res.path_3d.size() >= 5, "3D TerrainAStar must find valid path around obstacle");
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
  test_all_2d_planners();
  test_2d_replan_hysteresis_and_invalidation();
  test_terrain_3d_planner();

  if (g_failures > 0) {
    std::cerr << "test_global_planner_core FAILED with " << g_failures << " failure(s).\n";
    return 1;
  }
  std::cout << "test_global_planner_core PASSED\n";
  return 0;
}
