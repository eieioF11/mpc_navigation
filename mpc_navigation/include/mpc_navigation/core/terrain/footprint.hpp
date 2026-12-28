#pragma once

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <limits>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Dense>

namespace mpc_nav_core {

  enum class FootprintShape {
    Polygon,
    Circle,
  };

  /**
   * @brief Robot footprint specification (base_link frame [m]) supporting Polygon and Circle shapes.
   *        Used for self-point filtering and visualization.
   */
  struct FootprintConfig {
    bool enable          = true;
    FootprintShape shape = FootprintShape::Polygon;
    double radius        = 0.45;
    std::vector<Eigen::Vector2d> polygon = {
        {0.45, 0.38},
        {0.45, -0.38},
        {-0.45, -0.38},
        {-0.45, 0.38},
    };

    // O(1) AABB cache
    double min_x = -0.45;
    double max_x = 0.45;
    double min_y = -0.38;
    double max_y = 0.38;

    void update_bounds() {
      if (shape == FootprintShape::Circle || polygon.size() < 3) {
        const double r = std::max(0.0, radius);
        min_x          = -r;
        max_x          = r;
        min_y          = -r;
        max_y          = r;
        return;
      }
      min_x = std::numeric_limits<double>::infinity();
      max_x = -std::numeric_limits<double>::infinity();
      min_y = std::numeric_limits<double>::infinity();
      max_y = -std::numeric_limits<double>::infinity();
      for (const auto& pt : polygon) {
        min_x = std::min(min_x, pt.x());
        max_x = std::max(max_x, pt.x());
        min_y = std::min(min_y, pt.y());
        max_y = std::max(max_y, pt.y());
      }
    }

    bool is_active() const {
      if (!enable) return false;
      if (shape == FootprintShape::Circle) return radius > 1e-4;
      return (polygon.size() >= 3) || (radius > 1e-4);
    }

    std::string shape_string() const { return (shape == FootprintShape::Circle) ? "circle" : "polygon"; }

    void set_box(double front, double rear, double left, double right) {
      shape   = FootprintShape::Polygon;
      polygon = {{front, left}, {front, -right}, {-rear, -right}, {-rear, left}};
      update_bounds();
    }

    void set_circle(double r) {
      shape  = FootprintShape::Circle;
      radius = std::max(0.0, r);
      update_bounds();
    }

    void set_polygon(std::vector<Eigen::Vector2d> pts) {
      shape   = FootprintShape::Polygon;
      polygon = std::move(pts);
      update_bounds();
    }

    inline bool contains_local(double lx, double ly) const {
      if (!enable) return false;
      if (shape == FootprintShape::Circle || polygon.size() < 3) {
        return (radius > 1e-4) && (lx * lx + ly * ly <= radius * radius);
      }
      if (lx < min_x || lx > max_x || ly < min_y || ly > max_y) return false;

      bool inside    = false;
      const size_t n = polygon.size();
      for (size_t i = 0, j = n - 1; i < n; j = i++) {
        const double xi = polygon[i].x();
        const double yi = polygon[i].y();
        const double xj = polygon[j].x();
        const double yj = polygon[j].y();
        if ((yi > ly) != (yj > ly)) {
          const double denom = yj - yi;
          if (std::abs(denom) > 1e-12 && lx < (xj - xi) * (ly - yi) / denom + xi) {
            inside = !inside;
          }
        }
      }
      return inside;
    }

    inline bool contains_world(double px, double py, double cx, double cy, double cos_yaw, double sin_yaw) const {
      if (!enable) return false;
      const double dx = px - cx;
      const double dy = py - cy;
      const double lx = cos_yaw * dx + sin_yaw * dy;
      const double ly = -sin_yaw * dx + cos_yaw * dy;
      return contains_local(lx, ly);
    }

    static FootprintShape parse_shape(std::string s) {
      std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
      if (s == "circle" || s == "round" || s == "disk") return FootprintShape::Circle;
      return FootprintShape::Polygon;
    }

    static std::vector<Eigen::Vector2d> parse_points_string(const std::string& raw) {
      std::vector<double> nums;
      const char* p = raw.c_str();
      while (*p != '\0') {
        while (*p != '\0' && !std::isdigit(static_cast<unsigned char>(*p)) && *p != '-' && *p != '+' && *p != '.') {
          ++p;
        }
        if (*p == '\0') break;
        char* end_p = nullptr;
        double v    = std::strtod(p, &end_p);
        if (end_p == p) {
          ++p;
          continue;
        }
        if (std::isfinite(v)) nums.push_back(v);
        p = end_p;
      }
      return parse_points_flat(nums);
    }

    static std::vector<Eigen::Vector2d> parse_points_flat(const std::vector<double>& vals) {
      std::vector<Eigen::Vector2d> pts;
      const size_t n_pairs = vals.size() / 2;
      pts.reserve(n_pairs);
      for (size_t i = 0; i < n_pairs; ++i) {
        const double x = vals[2 * i];
        const double y = vals[2 * i + 1];
        if (std::isfinite(x) && std::isfinite(y)) {
          pts.emplace_back(x, y);
        }
      }
      return pts;
    }

    static std::vector<Eigen::Vector2d> parse_points_string_array(const std::vector<std::string>& arr) {
      std::vector<Eigen::Vector2d> pts;
      pts.reserve(arr.size());
      for (const auto& s : arr) {
        auto pair_pts = parse_points_string(s);
        for (const auto& pt : pair_pts) {
          pts.push_back(pt);
        }
      }
      return pts;
    }
  };

} // namespace mpc_nav_core
