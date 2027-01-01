#include <cmath>
#include <iostream>
#include <random>
#include <vector>

#include <Eigen/Dense>

#include "common_utils/utility/math_utils.hpp"
#include "mpc_navigation/core/terrain/terrain_map_25d.hpp"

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
   * @brief Generate a uniform grid of 3D points representing a flat horizontal floor
   * @param x_min Minimum x coordinate in meters
   * @param x_max Maximum x coordinate in meters
   * @param y_min Minimum y coordinate in meters
   * @param y_max Maximum y coordinate in meters
   * @param step Grid point spacing in meters
   * @param z Constant floor elevation in meters
   * @return Vector of 3D floor points
   */
  std::vector<Eigen::Vector3f> make_flat_floor(float x_min, float x_max, float y_min, float y_max, float step = 0.05f, float z = 0.0f) {
    std::vector<Eigen::Vector3f> pts;
    for (float x = x_min; x <= x_max; x += step) {
      for (float y = y_min; y <= y_max; y += step) {
        pts.emplace_back(x, y, z);
      }
    }
    return pts;
  }

  /**
   * @brief Verify that mild floor noise and isolated outliers produce no false obstacles and preserve grid conversion
   */
  void test_flat_floor_with_noise_and_outliers() {
    TerrainMapConfig cfg;
    cfg.resolution       = 0.15;
    cfg.width            = 8.0;
    cfg.height           = 8.0;
    cfg.inflation_radius = 0.25;
    cfg.max_step_height  = 0.15;
    cfg.max_slope_deg    = 25.0;

    std::mt19937 rng(42);
    std::normal_distribution<float> floor_noise(0.0f, 0.015f);
    std::vector<Eigen::Vector3f> pts;
    for (float x = -3.5f; x <= 3.5f; x += 0.05f) {
      for (float y = -3.5f; y <= 3.5f; y += 0.05f) {
        pts.emplace_back(x, y, floor_noise(rng));
      }
    }
    // Inject isolated single-point outliers (salt-and-pepper noise simulation)
    pts.emplace_back(1.0f, 1.0f, 0.22f);
    pts.emplace_back(-1.2f, 0.8f, -0.20f);
    pts.emplace_back(0.5f, -1.5f, 0.25f);

    TerrainMap25D tmap(cfg);
    tmap.build_from_points(pts, 0.0, 0.0, 0.0, 0.0);

    int obs_count = 0;
    for (int gy = 4; gy < tmap.height() - 4; ++gy) {
      for (int gx = 4; gx < tmap.width() - 4; ++gx) {
        if (tmap.is_obstacle(gx, gy)) ++obs_count;
      }
    }
    check(obs_count == 0, "Flat floor with mild noise and isolated outliers must have zero false obstacles");

    double z = 999.0;
    check(tmap.get_elevation(0.5, 0.5, z) && std::abs(z) < 0.05, "Elevation on flat floor should be near 0");

    ext::GridMap gm = tmap.to_grid_map();
    check(!gm.data.empty() && gm.col() == static_cast<size_t>(tmap.width()) && gm.row() == static_cast<size_t>(tmap.height()),
          "to_grid_map should match terrain dimensions");
  }

  /**
   * @brief Verify traversability classification and gradient accuracy on gentle versus steep ramps
   */
  void test_gentle_vs_steep_ramp() {
    TerrainMapConfig cfg;
    cfg.resolution       = 0.15;
    cfg.width            = 8.0;
    cfg.height           = 8.0;
    cfg.inflation_radius = 0.15;
    cfg.max_step_height  = 0.18;
    cfg.max_slope_deg    = 25.0;

    // 10 deg gentle ramp (traversable)
    {
      const float tan10 = std::tan(static_cast<float>(common_utils::deg_to_rad(10.0)));
      std::vector<Eigen::Vector3f> pts;
      for (float x = -3.0f; x <= 3.0f; x += 0.05f) {
        for (float y = -3.0f; y <= 3.0f; y += 0.05f) {
          pts.emplace_back(x, y, x * tan10);
        }
      }
      TerrainMap25D tmap(cfg);
      tmap.build_from_points(pts, 0.0, 0.0, 0.0, 0.0);
      int gx = 0, gy = 0;
      check(tmap.world_to_grid(1.5, 0.0, gx, gy), "world_to_grid valid on gentle ramp");
      check(!tmap.is_obstacle(gx, gy), "10-degree ramp should be traversable");
      double dz_dx = 0.0, dz_dy = 0.0;
      check(tmap.get_gradient(1.5, 0.0, dz_dx, dz_dy) && std::abs(dz_dx - tan10) < 0.06, "Gradient on 10-deg ramp should match tan(10 deg)");
    }

    // 40 deg steep ramp (non-traversable)
    {
      const float tan40 = std::tan(static_cast<float>(common_utils::deg_to_rad(40.0)));
      std::vector<Eigen::Vector3f> pts;
      for (float x = -3.0f; x <= 3.0f; x += 0.05f) {
        for (float y = -3.0f; y <= 3.0f; y += 0.05f) {
          pts.emplace_back(x, y, x * tan40);
        }
      }
      TerrainMap25D tmap(cfg);
      tmap.build_from_points(pts, 0.0, 0.0, 0.0, 0.0);
      int gx = 0, gy = 0;
      check(tmap.world_to_grid(1.5, 0.0, gx, gy), "world_to_grid valid on steep ramp");
      check(tmap.is_obstacle(gx, gy), "40-degree ramp should be marked as obstacle");
    }
  }

  /**
   * @brief Verify obstacle detection for walls and low overhangs while keeping high ceilings passable
   */
  void test_curb_wall_and_overhang() {
    TerrainMapConfig cfg;
    cfg.resolution       = 0.15;
    cfg.width            = 8.0;
    cfg.height           = 8.0;
    cfg.robot_height     = 0.8;
    cfg.ground_clearance = 0.12;
    cfg.max_step_height  = 0.15;
    cfg.inflation_radius = 0.15;

    auto pts = make_flat_floor(-3.5f, 3.5f, -3.5f, 3.5f, 0.05f, 0.0f);
    // Solid wall block around x=1.5, y in [-0.6, 0.6], z in [0.1, 0.7]
    for (float x = 1.35f; x <= 1.65f; x += 0.05f) {
      for (float y = -0.6f; y <= 0.6f; y += 0.05f) {
        for (float z = 0.15f; z <= 0.65f; z += 0.08f) {
          pts.emplace_back(x, y, z);
        }
      }
    }
    // Passable high ceiling (tunnel) at x=-1.5, z=1.5 (> robot_height=0.8)
    for (float x = -1.8f; x <= -1.2f; x += 0.05f) {
      for (float y = -0.6f; y <= 0.6f; y += 0.05f) {
        pts.emplace_back(x, y, 1.5f);
      }
    }
    // Low blocking overhang at x=-1.5, y=2.0, z=0.5 (< robot_height=0.8)
    for (float x = -1.8f; x <= -1.2f; x += 0.05f) {
      for (float y = 1.7f; y <= 2.3f; y += 0.05f) {
        pts.emplace_back(x, y, 0.5f);
      }
    }

    TerrainMap25D tmap(cfg);
    tmap.build_from_points(pts, 0.0, 0.0, 0.0, 0.0);

    int gx = 0, gy = 0;
    check(tmap.world_to_grid(1.5, 0.0, gx, gy) && tmap.is_obstacle(gx, gy), "Wall block must be obstacle");
    check(tmap.world_to_grid(-1.5, 0.0, gx, gy) && !tmap.is_obstacle(gx, gy), "High ceiling tunnel (z=1.5m) must be passable");
    check(tmap.world_to_grid(-1.5, 2.0, gx, gy) && tmap.is_obstacle(gx, gy), "Low overhang (z=0.5m) must be obstacle");
  }

  /**
   * @brief Verify that points falling inside the robot footprint are filtered out as self-returns
   */
  void test_footprint_self_filtering() {
    TerrainMapConfig cfg;
    cfg.resolution       = 0.15;
    cfg.width            = 6.0;
    cfg.height           = 6.0;
    cfg.inflation_radius = 0.15;
    cfg.footprint.set_circle(0.5);

    auto pts = make_flat_floor(-2.5f, 2.5f, -2.5f, 2.5f, 0.05f, 0.0f);
    // Robot body self-returns inside footprint around origin at z=0.4m
    for (float x = -0.3f; x <= 0.3f; x += 0.05f) {
      for (float y = -0.3f; y <= 0.3f; y += 0.05f) {
        pts.emplace_back(x, y, 0.4f);
      }
    }

    TerrainMap25D tmap(cfg);
    tmap.build_from_points(pts, 0.0, 0.0, 0.0, 0.0);
    int gx = 0, gy = 0;
    check(tmap.world_to_grid(0.0, 0.0, gx, gy) && !tmap.is_obstacle(gx, gy), "Self-returns inside robot footprint must be filtered out");
  }

  /**
   * @brief Verify that planar_mode treats 2D LiDAR wall points as obstacles without requiring floor points
   */
  void test_planar_2d_scan_mode() {
    TerrainMapConfig cfg;
    cfg.resolution       = 0.15;
    cfg.width            = 8.0;
    cfg.height           = 8.0;
    cfg.inflation_radius = 0.20;
    cfg.z_window_below   = 0.5;
    cfg.z_window_above   = 1.0;
    cfg.planar_mode      = true;

    // 2D LiDAR ring wall at x=1.5m, z=0.25m (NO floor points at all)
    std::vector<Eigen::Vector3f> pts;
    for (float y = -1.5f; y <= 1.5f; y += 0.05f) {
      pts.emplace_back(1.5f, y, 0.25f);
    }

    TerrainMap25D tmap(cfg);
    tmap.build_from_points(pts, 0.0, 0.0, 0.0, 0.0);
    int gx = 0, gy = 0;
    check(tmap.world_to_grid(1.5, 0.0, gx, gy) && tmap.is_obstacle(gx, gy), "Planar 2D scan wall must be marked obstacle without floor points");
    check(tmap.world_to_grid(0.0, 0.0, gx, gy) && !tmap.is_obstacle(gx, gy), "Free space around robot must remain passable in planar_mode");
  }

} // namespace

/**
 * @brief Entry point that runs all TerrainMap25D unit tests
 * @return 0 if all tests pass, 1 if any assertion fails
 */
int main() {
  test_flat_floor_with_noise_and_outliers();
  test_gentle_vs_steep_ramp();
  test_curb_wall_and_overhang();
  test_footprint_self_filtering();
  test_planar_2d_scan_mode();

  if (g_failures > 0) {
    std::cerr << "test_terrain_map_25d FAILED with " << g_failures << " failure(s).\n";
    return 1;
  }
  std::cout << "test_terrain_map_25d PASSED\n";
  return 0;
}
