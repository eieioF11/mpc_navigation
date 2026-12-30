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

    /**
     * @brief Recompute the cached axis-aligned bounding box (AABB) for the current footprint geometry
     */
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

    /**
     * @brief Check whether footprint filtering is enabled and configured with valid geometry
     * @return True if the footprint is active and non-degenerate, false otherwise
     */
    bool is_active() const {
      if (!enable) return false;
      if (shape == FootprintShape::Circle) return radius > 1e-4;
      return (polygon.size() >= 3) || (radius > 1e-4);
    }

    /**
     * @brief Get the string representation of the configured footprint shape
     * @return "circle" for circular footprints, or "polygon" for polygonal footprints
     */
    std::string shape_string() const { return (shape == FootprintShape::Circle) ? "circle" : "polygon"; }

    /**
     * @brief Configure the footprint as an axis-aligned rectangular polygon and update AABB bounds
     * @param front Distance from base origin to front edge in meters
     * @param rear Distance from base origin to rear edge in meters
     * @param left Distance from base origin to left edge in meters
     * @param right Distance from base origin to right edge in meters
     */
    void set_box(double front, double rear, double left, double right) {
      shape   = FootprintShape::Polygon;
      polygon = {{front, left}, {front, -right}, {-rear, -right}, {-rear, left}};
      update_bounds();
    }

    /**
     * @brief Configure the footprint as a circle and update AABB bounds
     * @param r Circle radius in meters
     */
    void set_circle(double r) {
      shape  = FootprintShape::Circle;
      radius = std::max(0.0, r);
      update_bounds();
    }

    /**
     * @brief Configure the footprint as a custom 2D polygon and update AABB bounds
     * @param pts Polygon vertices in the robot local frame [x, y]
     */
    void set_polygon(std::vector<Eigen::Vector2d> pts) {
      shape   = FootprintShape::Polygon;
      polygon = std::move(pts);
      update_bounds();
    }

    /**
     * @brief Test whether a point in the robot local frame lies inside the footprint
     * @param lx Local X coordinate in meters
     * @param ly Local Y coordinate in meters
     * @return True if the local point is inside the active footprint, false otherwise
     */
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

    /**
     * @brief Test whether a world-frame 2D point lies inside the robot footprint at a given pose
     * @param px Point X coordinate in world frame
     * @param py Point Y coordinate in world frame
     * @param cx Robot center X coordinate in world frame
     * @param cy Robot center Y coordinate in world frame
     * @param cos_yaw Cosine of robot heading yaw
     * @param sin_yaw Sine of robot heading yaw
     * @return True if the world point falls within the transformed footprint, false otherwise
     */
    inline bool contains_world(double px, double py, double cx, double cy, double cos_yaw, double sin_yaw) const {
      if (!enable) return false;
      const double dx = px - cx;
      const double dy = py - cy;
      const double lx = cos_yaw * dx + sin_yaw * dy;
      const double ly = -sin_yaw * dx + cos_yaw * dy;
      return contains_local(lx, ly);
    }

    /**
     * @brief Parse a footprint shape name string into a FootprintShape enum value
     * @param s Shape name string (e.g., "circle", "round", "disk", or "polygon")
     * @return Parsed FootprintShape enum value
     */
    static FootprintShape parse_shape(std::string s) {
      std::transform(s.begin(), s.end(), s.begin(), [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
      if (s == "circle" || s == "round" || s == "disk") return FootprintShape::Circle;
      return FootprintShape::Polygon;
    }

    /**
     * @brief Parse 2D polygon vertices from a delimited numeric string
     * @param raw String containing paired X/Y numeric values
     * @return Vector of parsed 2D points
     */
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

    /**
     * @brief Parse 2D polygon vertices from a flat interleaved numeric array [x0, y0, x1, y1, ...]
     * @param vals Flat array of interleaved X and Y coordinates
     * @return Vector of finite 2D points
     */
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

    /**
     * @brief Parse 2D polygon vertices from an array of coordinate strings
     * @param arr Vector of strings each encoding one or more X/Y coordinate pairs
     * @return Vector of parsed 2D points
     */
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
