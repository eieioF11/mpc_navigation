#pragma once

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>
#include <utility>
#include <vector>

#include <Eigen/Dense>

#include "common_utils/ext/grid_map.hpp"
#include "common_utils/utility/math_utils.hpp"

namespace mpc_nav_core {

  struct SubGoalConfig {
    bool use_3d                   = false;
    double target_distance        = 1.2;  // [m]
    double smoothing_tau          = 0.20; // [s]
    bool adaptive_enable          = true;
    double min_target_distance    = 0.6;  // [m]
    double max_target_distance    = 1.8;  // [m]
    double curvature_gain         = 1.5;
    double curvature_lookahead    = 2.0;  // [m]
    double curvature_sample_step  = 0.30; // [m]
    double distance_smoothing_tau = 0.30; // [s]
    double goal_reset_threshold   = 0.10; // [m]
    int8_t obstacle_cost_thresh   = 85;
  };

  struct SubGoalOutput {
    bool valid                     = false;
    bool direct_target_fallback    = false;
    bool skipped_obstacle_cell     = false;
    Eigen::Vector4d pose           = Eigen::Vector4d::Zero(); // [x, y, z, yaw]
    double effective_distance      = 0.0;
    double effective_curvature     = 0.0;
    size_t near_index              = 0;
  };

  /**
   * @brief Pure C++ curvature-adaptive sub-goal generator core:
   *        - 2D/3D nearest-point tracking along global path
   *        - Arc-length resampled ahead curvature estimation
   *        - Curvature-adaptive lookahead distance with exponential LPF
   *        - Continuous linear interpolation & obstacle-cell skipping
   *        - Smooth pose & wrapped-yaw LPF to suppress replanning jumps
   */
  class SubGoalGeneratorCore {
  public:
    /**
     * @brief Default constructor initializing SubGoalGeneratorCore with default configuration
     */
    SubGoalGeneratorCore() = default;

    /**
     * @brief Construct SubGoalGeneratorCore with the given configuration
     * @param cfg Sub-goal generator configuration parameters
     */
    explicit SubGoalGeneratorCore(const SubGoalConfig& cfg) { set_config(cfg); }

    /**
     * @brief Update and sanitize sub-goal generator configuration parameters
     * @param cfg New sub-goal configuration parameters
     */
    void set_config(const SubGoalConfig& cfg) {
      cfg_                        = cfg;
      cfg_.target_distance        = std::max(0.05, cfg_.target_distance);
      cfg_.smoothing_tau          = std::max(0.0, cfg_.smoothing_tau);
      cfg_.min_target_distance    = std::max(0.05, cfg_.min_target_distance);
      cfg_.max_target_distance    = std::max(cfg_.min_target_distance, cfg_.max_target_distance);
      cfg_.curvature_gain         = std::max(0.0, cfg_.curvature_gain);
      cfg_.curvature_lookahead    = std::max(0.2, cfg_.curvature_lookahead);
      cfg_.curvature_sample_step  = std::max(0.05, cfg_.curvature_sample_step);
      cfg_.distance_smoothing_tau = std::max(0.0, cfg_.distance_smoothing_tau);
    }

    /**
     * @brief Get the active sub-goal generator configuration
     * @return Const reference to SubGoalConfig
     */
    const SubGoalConfig& config() const { return cfg_; }

    /**
     * @brief Set the global reference path used for sub-goal extraction
     * @param pts Sequence of path poses [x, y, z, yaw]; paths with <= 2 points clear the stored path
     */
    void set_path(std::vector<Eigen::Vector4d> pts) {
      if (pts.size() <= 2) {
        path_.reset();
        return;
      }
      path_ = std::move(pts);
    }

    /**
     * @brief Clear the currently stored global reference path
     */
    void clear_path() { path_.reset(); }

    /**
     * @brief Set the final navigation target pose, resetting smoothing filters if the target jumped
     * @param next_target Target pose [x, y, z, yaw]
     */
    void set_target(const Eigen::Vector4d& next_target) {
      if (!target_ || (next_target.head<3>() - target_.value().head<3>()).norm() > cfg_.goal_reset_threshold) {
        smoothed_sub_goal_.reset();
        smoothed_target_distance_.reset();
      }
      target_ = next_target;
    }

    /**
     * @brief Set the 2D occupancy/cost grid map used to skip obstacle cells during sub-goal selection
     * @param map 2D occupancy/cost grid map
     */
    void set_grid_map(const ext::GridMap& map) { grid_map_ = map; }

    /**
     * @brief Clear the stored 2D grid map
     */
    void clear_grid_map() { grid_map_.reset(); }

    /**
     * @brief Clear the stored path, target pose, and smoothing filter states
     */
    void reset() {
      path_.reset();
      target_.reset();
      smoothed_sub_goal_.reset();
      smoothed_target_distance_.reset();
    }

    /**
     * @brief Check whether a navigation target pose is currently set
     * @return True if a target pose is set, false otherwise
     */
    bool has_target() const { return target_.has_value(); }

    /**
     * @brief Compute the curvature-adaptive, low-pass filtered sub-goal pose for the current robot position
     * @param robot_pos Current robot 3D position [x, y, z]
     * @param dt Elapsed time since the previous compute call in seconds
     * @return SubGoalOutput containing validity flags, sub-goal pose, and lookahead metrics
     */
    SubGoalOutput compute(const Eigen::Vector3d& robot_pos, double dt) {
      SubGoalOutput out;
      if (!target_) return out;

      if (!path_ || path_->empty()) {
        out.valid                  = true;
        out.direct_target_fallback = true;
        out.pose                   = target_.value();
        if (!cfg_.use_3d) out.pose(2) = robot_pos.z();
        out.effective_distance = cfg_.use_3d ? (target_->head<3>() - robot_pos).norm()
                                             : (target_->head<2>() - robot_pos.head<2>()).norm();
        return out;
      }

      const auto& pts        = path_.value();
      const size_t path_size = pts.size();

      // 1. Nearest point search (3D when use_3d=true to avoid multi-level jumps)
      size_t near_index = 0;
      double min_dist   = std::numeric_limits<double>::infinity();
      for (size_t i = 0; i < path_size; ++i) {
        const double d = cfg_.use_3d ? (pts[i].head<3>() - robot_pos).norm()
                                     : (pts[i].head<2>() - robot_pos.head<2>()).norm();
        if (d < min_dist) {
          min_dist   = d;
          near_index = i;
        }
      }

      // 2. Curvature-adaptive lookahead distance
      double raw_target_distance = cfg_.target_distance;
      double effective_curvature = 0.0;
      if (cfg_.adaptive_enable) {
        const double eval_len = std::max(cfg_.curvature_lookahead, cfg_.max_target_distance);
        effective_curvature   = compute_ahead_curvature(pts, near_index, eval_len, cfg_.curvature_sample_step);
        raw_target_distance =
            cfg_.min_target_distance + (cfg_.max_target_distance - cfg_.min_target_distance) / (1.0 + cfg_.curvature_gain * effective_curvature);
        raw_target_distance = std::clamp(raw_target_distance, cfg_.min_target_distance, cfg_.max_target_distance);
      }

      double effective_dist = raw_target_distance;
      if (cfg_.distance_smoothing_tau > 1e-4 && smoothed_target_distance_ && dt > 0.0) {
        const double alpha_d = std::clamp(dt / (dt + cfg_.distance_smoothing_tau), 0.05, 1.0);
        effective_dist       = smoothed_target_distance_.value() + alpha_d * (raw_target_distance - smoothed_target_distance_.value());
      }
      smoothed_target_distance_ = effective_dist;

      // 3. Continuous linear interpolation along path at effective_dist
      Eigen::Vector4d x_tar = pts.back();
      x_tar(3)              = target_.value()(3);

      auto is_free_cell = [&](double wx, double wy) -> bool {
        if (!grid_map_ || grid_map_->data.empty()) return true;
        const Eigen::Vector2d gpos = grid_map_->get_grid_pos(wx, wy);
        if (!grid_map_->is_contain(gpos)) return true;
        return !grid_map_->is_wall(gpos) && grid_map_->at(gpos) < cfg_.obstacle_cost_thresh;
      };

      auto dist_from_robot = [&](const Eigen::Vector3d& p) -> double {
        return cfg_.use_3d ? (p - robot_pos).norm() : (p.head<2>() - robot_pos.head<2>()).norm();
      };

      for (size_t i = near_index; i < path_size; ++i) {
        const double d_cur = dist_from_robot(pts[i].head<3>());
        if (d_cur >= effective_dist) {
          Eigen::Vector3d cand_pos = pts[i].head<3>();
          if (i > near_index) {
            const double d_prev = dist_from_robot(pts[i - 1].head<3>());
            if (d_prev < effective_dist && (d_cur - d_prev) > 1e-6) {
              const double t = std::clamp((effective_dist - d_prev) / (d_cur - d_prev), 0.0, 1.0);
              cand_pos       = pts[i - 1].head<3>() + t * (pts[i].head<3>() - pts[i - 1].head<3>());
            }
          }
          if (is_free_cell(cand_pos.x(), cand_pos.y())) {
            x_tar.head<3>() = cand_pos;
            if (i + 1 < path_size) {
              const Eigen::Vector2d diff_xy = pts[i + 1].head<2>() - cand_pos.head<2>();
              if (diff_xy.norm() > 1e-5) {
                x_tar(3) = std::atan2(diff_xy.y(), diff_xy.x());
              } else if (i > 0) {
                const Eigen::Vector2d diff_prev = cand_pos.head<2>() - pts[i - 1].head<2>();
                if (diff_prev.norm() > 1e-5) x_tar(3) = std::atan2(diff_prev.y(), diff_prev.x());
              }
            } else {
              x_tar(3) = target_.value()(3);
            }
            break;
          } else {
            out.skipped_obstacle_cell = true;
          }
        }
      }

      // 4. Exponential LPF on sub-goal pose
      if (cfg_.smoothing_tau > 1e-4 && smoothed_sub_goal_ && dt > 0.0) {
        const double alpha   = std::clamp(dt / (dt + cfg_.smoothing_tau), 0.05, 1.0);
        Eigen::Vector4d prev = smoothed_sub_goal_.value();
        x_tar.head<3>()      = prev.head<3>() + alpha * (x_tar.head<3>() - prev.head<3>());
        const double dyaw    = common_utils::normalize_angle(x_tar(3) - prev(3));
        x_tar(3)             = common_utils::normalize_angle(prev(3) + alpha * dyaw);
      }
      smoothed_sub_goal_ = x_tar;

      if (!cfg_.use_3d) x_tar(2) = robot_pos.z();

      out.valid               = true;
      out.pose                = x_tar;
      out.effective_distance  = effective_dist;
      out.effective_curvature = effective_curvature;
      out.near_index          = near_index;
      return out;
    }

    /**
     * @brief Estimate maximum distance-weighted ahead curvature along a path via arc-length resampling
     * @param pts Sequence of path poses [x, y, z, yaw]
     * @param start_idx Index along pts from which to begin curvature evaluation
     * @param eval_len Ahead arc length over which to evaluate curvature in meters
     * @param sample_step Uniform arc-length resampling interval in meters
     * @return Maximum weighted curvature in radians per meter
     */
    static double compute_ahead_curvature(const std::vector<Eigen::Vector4d>& pts, size_t start_idx, double eval_len, double sample_step) {
      if (pts.size() < 3 || start_idx + 2 >= pts.size() || eval_len <= 1e-3 || sample_step <= 1e-3) return 0.0;

      std::vector<Eigen::Vector2d> samples;
      std::vector<double> sample_s;
      samples.reserve(static_cast<size_t>(eval_len / sample_step) + 4);
      sample_s.reserve(samples.capacity());

      Eigen::Vector2d prev_p = pts[start_idx].head<2>();
      samples.push_back(prev_p);
      sample_s.push_back(0.0);

      double accum_s = 0.0;
      double next_s  = sample_step;
      for (size_t i = start_idx + 1; i < pts.size() && accum_s < eval_len; ++i) {
        const Eigen::Vector2d cur_p = pts[i].head<2>();
        const Eigen::Vector2d seg   = cur_p - prev_p;
        const double seg_len        = seg.norm();
        if (seg_len < 1e-6) continue;

        while (accum_s + seg_len >= next_s && next_s <= eval_len + 1e-9) {
          const double frac = (next_s - accum_s) / seg_len;
          samples.push_back(prev_p + frac * seg);
          sample_s.push_back(next_s);
          next_s += sample_step;
        }
        accum_s += seg_len;
        prev_p = cur_p;
      }

      if (samples.size() < 3) return 0.0;

      double max_weighted_curv = 0.0;
      const double fade_start  = 0.6 * eval_len;
      const double fade_span   = std::max(1e-4, eval_len - fade_start);
      for (size_t j = 1; j + 1 < samples.size(); ++j) {
        const Eigen::Vector2d a = samples[j] - samples[j - 1];
        const Eigen::Vector2d b = samples[j + 1] - samples[j];
        const double la         = a.norm();
        const double lb         = b.norm();
        if (la < 1e-5 || lb < 1e-5) continue;

        const double cross  = std::abs(a.x() * b.y() - a.y() * b.x());
        const double dot    = a.x() * b.x() + a.y() * b.y();
        const double dtheta = std::atan2(cross, dot);
        const double curv   = dtheta / (0.5 * (la + lb));

        const double s    = sample_s[j];
        const double w    = (s <= fade_start) ? 1.0 : std::clamp((eval_len - s) / fade_span, 0.0, 1.0);
        max_weighted_curv = std::max(max_weighted_curv, w * curv);
      }
      return max_weighted_curv;
    }

  private:
    SubGoalConfig cfg_;
    std::optional<std::vector<Eigen::Vector4d>> path_;
    std::optional<Eigen::Vector4d> target_;
    std::optional<Eigen::Vector4d> smoothed_sub_goal_;
    std::optional<double> smoothed_target_distance_;
    std::optional<ext::GridMap> grid_map_;
  };

} // namespace mpc_nav_core
