#pragma once

#include <algorithm>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "mpc_navigation/core/global_planner/a_star.hpp"
#include "mpc_navigation/core/global_planner/dijkstra.hpp"
#include "mpc_navigation/core/global_planner/extension_a_star.hpp"
#include "mpc_navigation/core/global_planner/grid_path_planner.hpp"
#include "mpc_navigation/core/global_planner/terrain_a_star.hpp"
#include "mpc_navigation/core/global_planner/wave_propagation.hpp"
#include "mpc_navigation/core/terrain/terrain_map_25d.hpp"
#include "mpc_navigation/core/types/grid_map.hpp"

namespace mpc_nav_core {

  struct GlobalPlannerConfig {
    bool use_3d_map                = false;
    std::string planner_2d         = "a_star"; // a_star, extension_a_star, dijkstra, dijkstra_dist_map, wave_propagation, wave_propagation_dist_map
    double extension_a_star_weight = 0.04;
    double time_out_sec            = 2.0;
    double replan_period           = 1.5;
    double replan_hysteresis_ratio = 0.15;
    double path_deviation_thresh   = 0.8;
    double goal_change_thresh      = 0.10;
    double republish_period        = 1.0;
    bool smooth_path               = true;
    double terrain_cost_weight     = 5.0;
    double terrain_slope_weight    = 0.5;
    bool aerial_mode               = false;
  };

  struct PathWaypoint3D {
    Eigen::Vector3d position = Eigen::Vector3d::Zero();
    double pitch             = 0.0;
    double yaw               = 0.0;
  };

  struct GlobalPlanResult {
    bool updated          = false; // True when a newly computed path was accepted
    bool should_republish = false; // True when an existing active path should be periodically republished
    bool is_3d            = false;
    double calc_time_sec  = 0.0;
    std::vector<Eigen::Vector2d> path_2d;
    std::vector<Eigen::Vector3d> path_3d;
    std::vector<PathWaypoint3D> waypoints_3d;
  };

  /**
   * @brief Pure C++ global path planning coordinator (2D grid planners & 2.5D TerrainAStar) with replan hysteresis.
   */
  class GlobalPlannerCore {
  public:
    /**
     * @brief Construct GlobalPlannerCore with the given configuration and initialize the backend planner
     * @param cfg Global planner configuration parameters
     */
    explicit GlobalPlannerCore(const GlobalPlannerConfig& cfg = GlobalPlannerConfig()) : cfg_(cfg) {
      cfg_.replan_hysteresis_ratio = std::clamp(cfg_.replan_hysteresis_ratio, 0.0, 0.9);
      cfg_.path_deviation_thresh   = std::max(0.1, cfg_.path_deviation_thresh);
      cfg_.goal_change_thresh      = std::max(0.01, cfg_.goal_change_thresh);
      init_planner();
    }

    /**
     * @brief Get the active global planner configuration
     * @return Const reference to GlobalPlannerConfig
     */
    const GlobalPlannerConfig& config() const { return cfg_; }

    /**
     * @brief Check whether the configured 2D or 2.5D planner backend is initialized
     * @return True if the active planner backend is ready, false otherwise
     */
    bool is_ready() const { return cfg_.use_3d_map ? static_cast<bool>(terrain_planner_) : static_cast<bool>(planner_2d_); }

    /**
     * @brief Set the clock callback used for planning timeout and duration measurement
     * @param timer Callable returning current time in seconds
     */
    void set_timer(const std::function<double()>& timer) {
      timer_ = timer;
      if (terrain_planner_) terrain_planner_->set_timer(timer);
      if (planner_2d_) planner_2d_->set_timer(timer);
    }

    /**
     * @brief Set the 2D occupancy/cost grid map used for 2D path planning
     * @param map 2D grid map
     */
    void set_grid_map(const GridMap& map) {
      latest_grid_map_ = map;
      if (planner_2d_) planner_2d_->set_map(map);
    }

    /**
     * @brief Set the 2.5D terrain map used for 3D terrain path planning
     * @param map Shared pointer to an immutable TerrainMap25D instance
     */
    void set_terrain_map(std::shared_ptr<const TerrainMap25D> map) {
      terrain_map_ = std::move(map);
      if (terrain_planner_) terrain_planner_->set_map(terrain_map_);
    }

    /**
     * @brief Get the currently assigned 2.5D terrain map
     * @return Shared pointer to the active TerrainMap25D, or nullptr if unset
     */
    std::shared_ptr<const TerrainMap25D> terrain_map() const { return terrain_map_; }

    /**
     * @brief Set a new navigation goal, invalidating cached paths if the goal moved beyond threshold
     * @param new_goal Target 3D position [x, y, z]
     */
    void set_goal(const Eigen::Vector3d& new_goal) {
      if (!goal_ || (new_goal - goal_.value()).norm() > cfg_.goal_change_thresh) {
        goal_changed_ = true;
        active_path_3d_.clear();
        active_path_2d_.clear();
      }
      goal_ = new_goal;
    }

    /**
     * @brief Check whether a navigation goal is currently set
     * @return True if a goal is set, false otherwise
     */
    bool has_goal() const { return goal_.has_value(); }

    /**
     * @brief Get the currently set navigation goal
     * @return Const reference to the optional 3D goal position
     */
    const std::optional<Eigen::Vector3d>& goal() const { return goal_; }

    /**
     * @brief Reset goal, cached active paths, timing state, and underlying 2D planner state
     */
    void reset() {
      goal_ = std::nullopt;
      active_path_3d_.clear();
      active_path_2d_.clear();
      goal_changed_       = false;
      has_replan_time_    = false;
      has_republish_time_ = false;
      if (planner_2d_) planner_2d_->reset();
    }

    /**
     * @brief Get the currently active 2D global path
     * @return Const reference to the active 2D waypoint vector
     */
    const std::vector<Eigen::Vector2d>& active_path_2d() const { return active_path_2d_; }

    /**
     * @brief Get the currently active 3D global path
     * @return Const reference to the active 3D waypoint vector
     */
    const std::vector<Eigen::Vector3d>& active_path_3d() const { return active_path_3d_; }

    /**
     * @brief Compute tangent pitch and yaw orientations along a 3D path
     * @param path Sequence of 3D path positions
     * @return Sequence of PathWaypoint3D containing position, pitch, and yaw
     */
    static std::vector<PathWaypoint3D> compute_waypoints_3d(const std::vector<Eigen::Vector3d>& path) {
      std::vector<PathWaypoint3D> out;
      out.reserve(path.size());
      for (size_t i = 0; i < path.size(); ++i) {
        PathWaypoint3D wp;
        wp.position = path[i];
        if (i + 1 < path.size()) {
          const Eigen::Vector3d d = path[i + 1] - path[i];
          const double dh         = std::hypot(d.x(), d.y());
          if (dh > 1e-6) {
            wp.yaw   = std::atan2(d.y(), d.x());
            wp.pitch = -std::atan2(d.z(), dh);
          }
        } else if (i > 0) {
          const Eigen::Vector3d d = path[i] - path[i - 1];
          const double dh         = std::hypot(d.x(), d.y());
          if (dh > 1e-6) {
            wp.yaw   = std::atan2(d.y(), d.x());
            wp.pitch = -std::atan2(d.z(), dh);
          }
        }
        out.push_back(wp);
      }
      return out;
    }

    /**
     * @brief Run one global planning cycle with replan period, deviation check, and cost hysteresis
     * @param start Current robot 3D start position [x, y, z]
     * @param now_sec Current timestamp in seconds
     * @return GlobalPlanResult containing update/republish flags and planned path data
     */
    GlobalPlanResult plan(const Eigen::Vector3d& start, double now_sec) {
      GlobalPlanResult res;
      res.is_3d = cfg_.use_3d_map;
      if (!goal_ || !is_ready()) {
        return res;
      }

      const double since_replan = has_replan_time_ ? (now_sec - last_replan_sec_) : 1e9;
      const bool periodic_due   = (cfg_.replan_period <= 0.0) || (since_replan >= cfg_.replan_period);
      const double t0           = timer_ ? timer_() : now_sec;

      if (cfg_.use_3d_map) {
        if (!terrain_map_ || terrain_map_->empty()) return res;

        Eigen::Vector3d goal_3d = goal_.value();
        if (!cfg_.aerial_mode) {
          double z_ground = 0.0;
          if (terrain_map_->get_elevation(goal_3d.x(), goal_3d.y(), z_ground)) {
            if (std::abs(goal_3d.z()) < 1e-3) {
              goal_3d.z() = z_ground;
            }
          }
        } else if (std::abs(goal_3d.z()) < 1e-3) {
          goal_3d.z() = std::max(0.8, start.z());
        }

        double active_cost      = std::numeric_limits<double>::infinity();
        const bool active_valid = !goal_changed_ && !active_path_3d_.empty() &&
                                  terrain_planner_->evaluate_path(active_path_3d_, start, cfg_.path_deviation_thresh, active_cost);

        if (!active_valid || periodic_due) {
          std::vector<Eigen::Vector3d> cand = terrain_planner_->planning(start, goal_3d);
          last_replan_sec_                  = now_sec;
          has_replan_time_                  = true;
          goal_changed_                     = false;
          if (!cand.empty()) {
            bool accept = !active_valid;
            if (!accept) {
              const double cand_cost = terrain_planner_->compute_path_cost(cand);
              if (cand_cost < active_cost * (1.0 - cfg_.replan_hysteresis_ratio)) {
                accept = true;
              }
            }
            if (accept) {
              active_path_3d_ = std::move(cand);
              res.updated     = true;
            }
          }
        }

        if (res.updated && !active_path_3d_.empty()) {
          res.calc_time_sec   = timer_ ? (timer_() - t0) : 0.0;
          res.path_3d         = active_path_3d_;
          res.waypoints_3d    = compute_waypoints_3d(active_path_3d_);
          last_republish_sec_ = now_sec;
          has_republish_time_ = true;
        } else if (!active_path_3d_.empty() &&
                   (!has_republish_time_ || (now_sec - last_republish_sec_) >= cfg_.republish_period)) {
          res.should_republish = true;
          res.path_3d          = active_path_3d_;
          res.waypoints_3d     = compute_waypoints_3d(active_path_3d_);
          last_republish_sec_  = now_sec;
          has_republish_time_  = true;
        }
        return res;
      }

      // 2D mode
      if (!latest_grid_map_ || latest_grid_map_->empty()) return res;

      double active_len       = std::numeric_limits<double>::infinity();
      const bool active_valid = !goal_changed_ && !active_path_2d_.empty() &&
                                evaluate_path_2d(active_path_2d_, start.head<2>(), cfg_.path_deviation_thresh, active_len);

      if (!active_valid || periodic_due) {
        std::vector<Eigen::Vector2d> cand = planner_2d_->planning(start.head<2>(), goal_.value().head<2>());
        last_replan_sec_                  = now_sec;
        has_replan_time_                  = true;
        goal_changed_                     = false;
        if (cand.size() >= 2) {
          const double cand_len = path_length_2d(cand);
          if (!active_valid || cand_len < active_len * (1.0 - cfg_.replan_hysteresis_ratio)) {
            active_path_2d_ = std::move(cand);
            res.updated     = true;
          }
        }
      }

      if (res.updated && !active_path_2d_.empty()) {
        res.calc_time_sec   = timer_ ? (timer_() - t0) : 0.0;
        res.path_2d         = active_path_2d_;
        last_republish_sec_ = now_sec;
        has_republish_time_ = true;
      } else if (!active_path_2d_.empty() &&
                 (!has_republish_time_ || (now_sec - last_republish_sec_) >= cfg_.republish_period)) {
        res.should_republish = true;
        res.path_2d          = active_path_2d_;
        last_republish_sec_  = now_sec;
        has_republish_time_  = true;
      }
      return res;
    }

    /**
     * @brief Compute the total Euclidean length of a 2D polyline path
     * @param path Sequence of 2D waypoints
     * @return Total path length in meters
     */
    static double path_length_2d(const std::vector<Eigen::Vector2d>& path) {
      double len = 0.0;
      for (size_t i = 0; i + 1 < path.size(); ++i) {
        len += (path[i + 1] - path[i]).norm();
      }
      return len;
    }

    /**
     * @brief Validate a 2D path against robot deviation and current grid map obstacles and compute remaining length
     * @param path Candidate 2D path to evaluate
     * @param robot_xy Current 2D robot position [x, y]
     * @param max_dev Maximum allowed lateral deviation from the path in meters
     * @param rem_len Output parameter receiving the remaining path length from the nearest waypoint
     * @return True if the path is valid and collision-free, false otherwise
     */
    bool evaluate_path_2d(const std::vector<Eigen::Vector2d>& path, const Eigen::Vector2d& robot_xy, double max_dev, double& rem_len) const {
      rem_len = std::numeric_limits<double>::infinity();
      if (path.size() < 2) return false;
      size_t near_idx = 0;
      double min_d    = std::numeric_limits<double>::infinity();
      for (size_t i = 0; i < path.size(); ++i) {
        const double d = (path[i] - robot_xy).norm();
        if (d < min_d) {
          min_d    = d;
          near_idx = i;
        }
      }
      if (min_d > max_dev) return false;
      double len = 0.0;
      for (size_t i = near_idx; i + 1 < path.size(); ++i) {
        len += (path[i + 1] - path[i]).norm();
        if (latest_grid_map_) {
          const auto& gm             = latest_grid_map_.value();
          const Eigen::Vector2d gpos = gm.get_grid_pos(path[i + 1].x(), path[i + 1].y());
          if (0.0 <= gpos.x() && gpos.x() < static_cast<double>(gm.col()) && 0.0 <= gpos.y() && gpos.y() < static_cast<double>(gm.row())) {
            if (gm.is_wall(gpos) || gm.at(gpos) >= 85) return false;
          }
        }
      }
      rem_len = len;
      return true;
    }

  private:
    /**
     * @brief Instantiate and configure the selected 2D or 2.5D path planner backend
     */
    void init_planner() {
      if (cfg_.use_3d_map) {
        terrain_planner_ = std::make_shared<TerrainAStar>(cfg_.terrain_cost_weight, cfg_.terrain_slope_weight, cfg_.smooth_path);
        terrain_planner_->set_time_out(cfg_.time_out_sec);
      } else {
        if (cfg_.planner_2d == "wave_propagation")
          planner_2d_ = std::make_shared<WavePropagation>(false);
        else if (cfg_.planner_2d == "wave_propagation_dist_map")
          planner_2d_ = std::make_shared<WavePropagation>(true);
        else if (cfg_.planner_2d == "a_star")
          planner_2d_ = std::make_shared<AStar>();
        else if (cfg_.planner_2d == "extension_a_star")
          planner_2d_ = std::make_shared<ExtensionAStar>(cfg_.extension_a_star_weight);
        else if (cfg_.planner_2d == "dijkstra")
          planner_2d_ = std::make_shared<Dijkstra>(false);
        else if (cfg_.planner_2d == "dijkstra_dist_map")
          planner_2d_ = std::make_shared<Dijkstra>(true);
        else {
          throw std::invalid_argument("Unsupported 2D global path planner: " + cfg_.planner_2d);
        }
        planner_2d_->set_time_out(cfg_.time_out_sec);
      }
    }

    GlobalPlannerConfig cfg_;
    std::function<double()> timer_;
    std::shared_ptr<GridPathPlanner> planner_2d_;
    std::shared_ptr<TerrainAStar> terrain_planner_;
    std::optional<GridMap> latest_grid_map_;
    std::shared_ptr<const TerrainMap25D> terrain_map_;
    std::optional<Eigen::Vector3d> goal_;
    std::vector<Eigen::Vector2d> active_path_2d_;
    std::vector<Eigen::Vector3d> active_path_3d_;
    bool goal_changed_       = false;
    bool has_replan_time_    = false;
    bool has_republish_time_ = false;
    double last_replan_sec_  = 0.0;
    double last_republish_sec_ = 0.0;
  };

} // namespace mpc_nav_core
