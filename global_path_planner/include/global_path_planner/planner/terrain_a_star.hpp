#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <limits>
#include <memory>
#include <queue>
#include <vector>

#include <Eigen/Dense>
#include <spdlog/sinks/stdout_color_sinks.h>
#include <spdlog/spdlog.h>

#include "mpc_terrain/terrain_map_25d.hpp"

namespace planner {

  /**
   * @brief 2.5D 標高・傾斜・段差・3D障害物を考慮する高速 A* プランナー（経路平滑化・有効性評価付き）
   */
  class TerrainAStar {
  public:
    explicit TerrainAStar(double cost_weight = 5.0, double slope_weight = 2.0, bool smooth_path = true)
        : cost_weight_(cost_weight), slope_weight_(slope_weight), smooth_path_(smooth_path) {
      logger_ = spdlog::get("TerrainAStar");
      if (!logger_) {
        logger_ = spdlog::stdout_color_mt("TerrainAStar");
      }
    }

    void set_map(std::shared_ptr<const mpc_terrain::TerrainMap25D> map) { map_ = std::move(map); }
    void set_timer(const std::function<double()>& t) { timer_ = t; }
    void set_time_out(double t) { time_out_sec_ = t; }
    void set_smooth_path(bool enable) { smooth_path_ = enable; }
    void set_log_level(spdlog::level::level_enum level) {
      if (logger_) logger_->set_level(level);
    }
    bool time_out() const { return timed_out_; }

    /**
     * @brief 既存経路が現在の 2.5D マップ上で衝突なく有効かを判定し、残余コストを算出する
     */
    bool evaluate_path(const std::vector<Eigen::Vector3d>& path, const Eigen::Vector3d& robot_pos,
                       double max_deviation, double& remaining_cost_out) const {
      remaining_cost_out = std::numeric_limits<double>::infinity();
      if (!map_ || map_->empty() || path.size() < 2) return false;

      // ロボット最近傍点を探索
      size_t near_idx = 0;
      double min_d    = std::numeric_limits<double>::infinity();
      for (size_t i = 0; i < path.size(); ++i) {
        const double d = (path[i].head<2>() - robot_pos.head<2>()).norm();
        if (d < min_d) {
          min_d    = d;
          near_idx = i;
        }
      }
      if (min_d > max_deviation) return false;

      const double res    = map_->resolution();
      const double max_sl = std::max(1e-3, map_->config().max_slope_deg * (3.14159265358979323846 / 180.0));
      double total_cost   = 0.0;

      for (size_t i = near_idx; i + 1 < path.size(); ++i) {
        const Eigen::Vector3d& p0 = path[i];
        const Eigen::Vector3d& p1 = path[i + 1];
        const double seg_xy       = (p1.head<2>() - p0.head<2>()).norm();
        const int n_steps         = std::max(1, static_cast<int>(std::ceil(seg_xy / std::max(0.05, 0.75 * res))));
        int prev_gx = -1, prev_gy = -1;
        for (int s = 0; s <= n_steps; ++s) {
          const double t = static_cast<double>(s) / static_cast<double>(n_steps);
          const double x = p0.x() + (p1.x() - p0.x()) * t;
          const double y = p0.y() + (p1.y() - p0.y()) * t;
          int gx = 0, gy = 0;
          if (!map_->world_to_grid(x, y, gx, gy)) continue;
          if (map_->is_obstacle(gx, gy) || map_->cost_at(gx, gy) >= 0.85f) {
            return false;
          }
          if (prev_gx >= 0 && (gx != prev_gx || gy != prev_gy)) {
            if (std::abs(gx - prev_gx) <= 1 && std::abs(gy - prev_gy) <= 1) {
              double sd = 0.0, sl = 0.0;
              if (!map_->can_step(prev_gx, prev_gy, gx, gy, sd, sl)) {
                return false;
              }
            }
          }
          prev_gx = gx;
          prev_gy = gy;
        }

        const double dz         = std::abs(p1.z() - p0.z());
        const double dist_3d    = std::hypot(seg_xy, dz);
        const double slope      = (seg_xy > 1e-4) ? std::atan2(dz, seg_xy) : 0.0;
        const double slope_norm = map_->config().aerial_mode ? 0.0 : (slope / max_sl);
        const double mid_cost   = map_->get_cost(0.5 * (p0.x() + p1.x()), 0.5 * (p0.y() + p1.y()));
        total_cost += dist_3d * (1.0 + cost_weight_ * mid_cost + slope_weight_ * slope_norm * slope_norm);
      }

      remaining_cost_out = total_cost;
      return true;
    }

    /**
     * @brief 任意の経路の総コストを評価（ヒステリシス比較用）
     */
    double compute_path_cost(const std::vector<Eigen::Vector3d>& path) const {
      if (!map_ || map_->empty() || path.size() < 2) return std::numeric_limits<double>::infinity();
      const double max_sl = std::max(1e-3, map_->config().max_slope_deg * (3.14159265358979323846 / 180.0));
      double total_cost   = 0.0;
      for (size_t i = 0; i + 1 < path.size(); ++i) {
        const Eigen::Vector3d& p0 = path[i];
        const Eigen::Vector3d& p1 = path[i + 1];
        const double seg_xy       = (p1.head<2>() - p0.head<2>()).norm();
        const double dz           = std::abs(p1.z() - p0.z());
        const double dist_3d      = std::hypot(seg_xy, dz);
        const double slope        = (seg_xy > 1e-4) ? std::atan2(dz, seg_xy) : 0.0;
        const double slope_norm   = map_->config().aerial_mode ? 0.0 : (slope / max_sl);
        const double mid_cost     = map_->get_cost(0.5 * (p0.x() + p1.x()), 0.5 * (p0.y() + p1.y()));
        total_cost += dist_3d * (1.0 + cost_weight_ * mid_cost + slope_weight_ * slope_norm * slope_norm);
      }
      return total_cost;
    }

    std::vector<Eigen::Vector3d> planning(const Eigen::Vector3d& start, const Eigen::Vector3d& goal) {
      std::vector<Eigen::Vector3d> path;
      timed_out_ = false;
      if (!map_ || map_->empty()) {
        logger_->error("terrain map is not set");
        return path;
      }

      int sx = 0, sy = 0, ex = 0, ey = 0;
      if (!map_->world_to_grid(start.x(), start.y(), sx, sy)) {
        logger_->warn("start is outside terrain map bounds");
        path.push_back(start);
        return path;
      }

      bool goal_clamped = false;
      if (!map_->world_to_grid(goal.x(), goal.y(), ex, ey)) {
        // ゴールが現在の 2.5D 点群マップ範囲外の場合、スタート→ゴール方向のマップ境界セルを中間目標にする
        const double res   = map_->resolution();
        const double min_x = map_->origin_x() + res;
        const double max_x = map_->origin_x() + static_cast<double>(map_->width() - 1) * res - 1e-3;
        const double min_y = map_->origin_y() + res;
        const double max_y = map_->origin_y() + static_cast<double>(map_->height() - 1) * res - 1e-3;
        const double dx    = goal.x() - start.x();
        const double dy    = goal.y() - start.y();
        double t_hit       = 1.0;
        if (dx > 1e-6)
          t_hit = std::min(t_hit, (max_x - start.x()) / dx);
        else if (dx < -1e-6)
          t_hit = std::min(t_hit, (min_x - start.x()) / dx);
        if (dy > 1e-6)
          t_hit = std::min(t_hit, (max_y - start.y()) / dy);
        else if (dy < -1e-6)
          t_hit = std::min(t_hit, (min_y - start.y()) / dy);
        t_hit             = std::clamp(t_hit, 0.0, 1.0);
        const double gx_w = std::clamp(start.x() + dx * t_hit, min_x, max_x);
        const double gy_w = std::clamp(start.y() + dy * t_hit, min_y, max_y);
        if (!map_->world_to_grid(gx_w, gy_w, ex, ey)) {
          ex = std::clamp(ex, 0, map_->width() - 1);
          ey = std::clamp(ey, 0, map_->height() - 1);
        }
        goal_clamped = true;
      }

      // スタート・ゴールがインフレーション済み障害物内にある場合、近傍の通行可能セルを探索
      if (map_->is_obstacle(sx, sy)) {
        if (!find_nearest_free_cell(sx, sy, 6, sx, sy)) {
          logger_->warn("start cell is blocked in terrain map");
          return path;
        }
      }
      if (map_->is_obstacle(ex, ey)) {
        if (!find_nearest_free_cell(ex, ey, 6, ex, ey)) {
          logger_->warn("goal cell is blocked in terrain map");
          return path;
        }
      }

      if (sx == ex && sy == ey) {
        double z_s = start.z();
        if (!map_->config().aerial_mode) map_->get_elevation(start.x(), start.y(), z_s);
        path.emplace_back(start.x(), start.y(), z_s);
        return path;
      }

      const int w          = map_->width();
      const int h          = map_->height();
      const size_t n_cells = static_cast<size_t>(w) * static_cast<size_t>(h);
      const double res     = map_->resolution();
      const double max_sl  = std::max(1e-3, map_->config().max_slope_deg * (3.14159265358979323846 / 180.0));

      double end_z = goal.z();
      if (!map_->config().aerial_mode && map_->has_elevation(ex, ey)) end_z = static_cast<double>(map_->elevation_at(ex, ey));

      struct PQItem {
        double f;
        size_t idx;
        bool operator>(const PQItem& o) const { return f > o.f; }
      };

      std::vector<double> g_score(n_cells, std::numeric_limits<double>::infinity());
      std::vector<int32_t> parent(n_cells, -1);
      std::vector<uint8_t> closed(n_cells, 0);
      std::priority_queue<PQItem, std::vector<PQItem>, std::greater<PQItem>> open;

      const size_t start_idx = map_->cell_index(sx, sy);
      const size_t goal_idx  = map_->cell_index(ex, ey);
      g_score[start_idx]     = 0.0;

      auto heuristic = [&](int gx, int gy) -> double {
        const double dh = std::hypot(static_cast<double>(ex - gx), static_cast<double>(ey - gy)) * res;
        if (!map_->config().aerial_mode && map_->has_elevation(gx, gy)) {
          const double dz = end_z - static_cast<double>(map_->elevation_at(gx, gy));
          return std::hypot(dh, dz);
        }
        return dh;
      };

      open.push({heuristic(sx, sy), start_idx});

      const int dx8[8]     = {1, -1, 0, 0, 1, 1, -1, -1};
      const int dy8[8]     = {0, 0, 1, -1, 1, -1, 1, -1};
      const double start_t = timer_ ? timer_() : 0.0;
      size_t expansions    = 0;

      while (!open.empty()) {
        if (timer_ && (++expansions & 1023u) == 0u) {
          if (timer_() - start_t > time_out_sec_) {
            logger_->error("2.5D path planning timeout");
            timed_out_ = true;
            path.push_back(start);
            return path;
          }
        }

        const PQItem cur = open.top();
        open.pop();
        if (closed[cur.idx]) continue;
        closed[cur.idx] = 1;

        if (cur.idx == goal_idx) {
          // 経路復元
          std::vector<size_t> rev;
          for (int32_t c = static_cast<int32_t>(goal_idx); c >= 0; c = parent[static_cast<size_t>(c)]) {
            rev.push_back(static_cast<size_t>(c));
            if (static_cast<size_t>(c) == start_idx) break;
          }
          std::reverse(rev.begin(), rev.end());
          path.reserve(rev.size() + 1);
          double last_z = start.z();
          if (!map_->config().aerial_mode && map_->has_elevation(sx, sy)) last_z = static_cast<double>(map_->elevation_at(sx, sy));
          const size_t n_rev = rev.size();
          for (size_t k = 0; k < n_rev; ++k) {
            const size_t idx        = rev[k];
            const int gx            = static_cast<int>(idx % static_cast<size_t>(w));
            const int gy            = static_cast<int>(idx / static_cast<size_t>(w));
            const Eigen::Vector2d p = map_->grid_to_world(gx, gy);
            double z                = last_z;
            if (map_->config().aerial_mode) {
              const double alpha = (n_rev > 1) ? (static_cast<double>(k) / static_cast<double>(n_rev - 1)) : 1.0;
              z                  = start.z() + (goal.z() - start.z()) * alpha;
            } else if (map_->has_elevation(gx, gy)) {
              z      = static_cast<double>(map_->elevation_at(gx, gy));
              last_z = z;
            }
            path.emplace_back(p.x(), p.y(), z);
          }
          if (goal_clamped) {
            path.emplace_back(goal.x(), goal.y(), std::abs(goal.z()) > 1e-3 ? goal.z() : last_z);
          }
          if (smooth_path_ && path.size() >= 4) {
            smooth_in_place(path);
          }
          return path;
        }

        const int gx       = static_cast<int>(cur.idx % static_cast<size_t>(w));
        const int gy       = static_cast<int>(cur.idx / static_cast<size_t>(w));
        const double g_cur = g_score[cur.idx];

        for (int k = 0; k < 8; ++k) {
          const int nx = gx + dx8[k];
          const int ny = gy + dy8[k];
          if (!map_->in_bounds(nx, ny)) continue;
          const size_t n_idx = map_->cell_index(nx, ny);
          if (closed[n_idx]) continue;

          double step_dist_3d = 0.0;
          double step_slope   = 0.0;
          if (!map_->can_step(gx, gy, nx, ny, step_dist_3d, step_slope)) continue;

          const double cell_cost  = static_cast<double>(map_->cost_at(nx, ny));
          const double slope_norm = step_slope / max_sl;
          const double step_cost  = step_dist_3d * (1.0 + cost_weight_ * cell_cost + slope_weight_ * slope_norm * slope_norm);
          const double g_new      = g_cur + step_cost;

          if (g_new < g_score[n_idx]) {
            g_score[n_idx] = g_new;
            parent[n_idx]  = static_cast<int32_t>(cur.idx);
            open.push({g_new + heuristic(nx, ny), n_idx});
          }
        }
      }

      logger_->warn("2.5D path not found");
      return path;
    }

  private:
    /**
     * @brief 障害物・コスト増悪を避けつつグリッド特有のジグザグを除去する軽量平滑化
     */
    void smooth_in_place(std::vector<Eigen::Vector3d>& path) const {
      const size_t n = path.size();
      if (n < 4 || !map_) return;

      std::vector<Eigen::Vector3d> next = path;
      for (int iter = 0; iter < 4; ++iter) {
        for (size_t i = 1; i + 1 < n; ++i) {
          const double sx = 0.25 * path[i - 1].x() + 0.50 * path[i].x() + 0.25 * path[i + 1].x();
          const double sy = 0.25 * path[i - 1].y() + 0.50 * path[i].y() + 0.25 * path[i + 1].y();
          int gx = 0, gy = 0;
          if (!map_->world_to_grid(sx, sy, gx, gy) || map_->is_obstacle(gx, gy)) continue;
          const float orig_c = static_cast<float>(map_->get_cost(path[i].x(), path[i].y()));
          const float new_c  = map_->cost_at(gx, gy);
          // 障害物側へ近づく移動を抑制
          if (new_c > std::max(0.35f, orig_c + 0.08f)) continue;

          double sz = 0.25 * path[i - 1].z() + 0.50 * path[i].z() + 0.25 * path[i + 1].z();
          if (!map_->config().aerial_mode) {
            double z_elev = sz;
            if (map_->get_elevation(sx, sy, z_elev)) sz = z_elev;
          }
          next[i] = Eigen::Vector3d(sx, sy, sz);
        }
        path.swap(next);
      }
    }

    bool find_nearest_free_cell(int cx, int cy, int max_radius, int& out_x, int& out_y) const {
      for (int r = 1; r <= max_radius; ++r) {
        for (int dy = -r; dy <= r; ++dy) {
          for (int dx = -r; dx <= r; ++dx) {
            if (std::abs(dx) != r && std::abs(dy) != r) continue;
            const int nx = cx + dx;
            const int ny = cy + dy;
            if (map_->in_bounds(nx, ny) && !map_->is_obstacle(nx, ny)) {
              out_x = nx;
              out_y = ny;
              return true;
            }
          }
        }
      }
      return false;
    }

    double cost_weight_  = 5.0;
    double slope_weight_ = 2.0;
    bool smooth_path_    = true;
    double time_out_sec_ = 2.0;
    bool timed_out_      = false;
    std::function<double()> timer_;
    std::shared_ptr<const mpc_terrain::TerrainMap25D> map_;
    std::shared_ptr<spdlog::logger> logger_;
  };

} // namespace planner
