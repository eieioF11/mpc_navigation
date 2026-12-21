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
   * @brief 2.5D 標高・傾斜・段差・3D障害物を考慮する高速 A* プランナー
   */
  class TerrainAStar {
  public:
    explicit TerrainAStar(double cost_weight = 5.0, double slope_weight = 2.0)
        : cost_weight_(cost_weight), slope_weight_(slope_weight) {
      logger_ = spdlog::get("TerrainAStar");
      if (!logger_) {
        logger_ = spdlog::stdout_color_mt("TerrainAStar");
      }
    }

    void set_map(std::shared_ptr<const mpc_terrain::TerrainMap25D> map) { map_ = std::move(map); }
    void set_timer(const std::function<double()>& t) { timer_ = t; }
    void set_time_out(double t) { time_out_sec_ = t; }
    void set_log_level(spdlog::level::level_enum level) {
      if (logger_) logger_->set_level(level);
    }
    bool time_out() const { return timed_out_; }

    std::vector<Eigen::Vector3d> planning(const Eigen::Vector3d& start, const Eigen::Vector3d& goal) {
      std::vector<Eigen::Vector3d> path;
      timed_out_ = false;
      if (!map_ || map_->empty()) {
        logger_->error("terrain map is not set");
        return path;
      }

      int sx = 0, sy = 0, ex = 0, ey = 0;
      if (!map_->world_to_grid(start.x(), start.y(), sx, sy) || !map_->world_to_grid(goal.x(), goal.y(), ex, ey)) {
        logger_->warn("start or goal is outside terrain map bounds");
        path.push_back(start);
        return path;
      }

      // ゴールがインフレーション済み障害物内にある場合、近傍の通行可能セルを探索
      if (map_->is_obstacle(ex, ey)) {
        if (!find_nearest_free_cell(ex, ey, 5, ex, ey)) {
          logger_->warn("goal cell is blocked in terrain map");
          return path;
        }
      }

      if (sx == ex && sy == ey) {
        double z_s = start.z();
        map_->get_elevation(start.x(), start.y(), z_s);
        path.emplace_back(start.x(), start.y(), z_s);
        return path;
      }

      const int w          = map_->width();
      const int h          = map_->height();
      const size_t n_cells = static_cast<size_t>(w) * static_cast<size_t>(h);
      const double res     = map_->resolution();
      const double max_sl  = std::max(1e-3, map_->config().max_slope_deg * (3.14159265358979323846 / 180.0));

      double end_z = goal.z();
      if (map_->has_elevation(ex, ey)) end_z = static_cast<double>(map_->elevation_at(ex, ey));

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
        if (map_->has_elevation(gx, gy)) {
          const double dz = end_z - static_cast<double>(map_->elevation_at(gx, gy));
          return std::hypot(dh, dz);
        }
        return dh;
      };

      open.push({heuristic(sx, sy), start_idx});

      const int dx8[8]       = {1, -1, 0, 0, 1, 1, -1, -1};
      const int dy8[8]       = {0, 0, 1, -1, 1, -1, 1, -1};
      const double start_t   = timer_ ? timer_() : 0.0;
      size_t expansions      = 0;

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
          path.reserve(rev.size());
          double last_z = start.z();
          if (map_->has_elevation(sx, sy)) last_z = static_cast<double>(map_->elevation_at(sx, sy));
          for (size_t idx : rev) {
            const int gx           = static_cast<int>(idx % static_cast<size_t>(w));
            const int gy           = static_cast<int>(idx / static_cast<size_t>(w));
            const Eigen::Vector2d p = map_->grid_to_world(gx, gy);
            double z                = last_z;
            if (map_->has_elevation(gx, gy)) {
              z      = static_cast<double>(map_->elevation_at(gx, gy));
              last_z = z;
            }
            path.emplace_back(p.x(), p.y(), z);
          }
          return path;
        }

        const int gx = static_cast<int>(cur.idx % static_cast<size_t>(w));
        const int gy = static_cast<int>(cur.idx / static_cast<size_t>(w));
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
    double time_out_sec_ = 2.0;
    bool timed_out_      = false;
    std::function<double()> timer_;
    std::shared_ptr<const mpc_terrain::TerrainMap25D> map_;
    std::shared_ptr<spdlog::logger> logger_;
  };

} // namespace planner
