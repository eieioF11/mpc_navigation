#pragma once

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <vector>

#include <Eigen/Dense>

namespace mpc_nav_core {

  struct MapInfo {
    double resolution      = 0.0; // [m/cell]
    uint32_t width         = 0;   // [cells]
    uint32_t height        = 0;   // [cells]
    Eigen::Vector3d origin = Eigen::Vector3d::Zero(); // [x, y, yaw] of cell (0,0)
  };

  /**
   * @brief Pure C++ 2D occupancy / cost grid map (values in [0, 100], -1 = unknown).
   */
  class GridMap {
  public:
    static constexpr int8_t WALL_VALUE = 100;

    MapInfo info;
    std::vector<int8_t> data;

    GridMap() = default;
    GridMap(size_t w, size_t h) { resize(w, h); }
    GridMap(const MapInfo& i, const std::vector<int8_t>& d) : info(i), data(d) {}

    void set_map(const MapInfo& i, const std::vector<int8_t>& d) {
      info = i;
      data = d;
    }

    bool empty() const { return info.width == 0 || info.height == 0 || data.empty(); }

    void resize(size_t w, size_t h) {
      info.width  = static_cast<uint32_t>(w);
      info.height = static_cast<uint32_t>(h);
      data.resize(w * h);
    }

    bool is_wall(int8_t val) const { return val > (WALL_VALUE - 1); }
    bool is_wall(const Eigen::Vector2d& v) const { return is_wall(data[index(v)]); }
    bool is_wall(int x, int y) const { return is_wall(data[index(x, y)]); }

    Eigen::Vector2d get_grid_pos(const Eigen::Vector2d& v) const { return get_grid_pos(v.x(), v.y()); }

    Eigen::Vector2d get_grid_pos(double x, double y) const {
      const double inv_res = 1.0 / info.resolution;
      const double ox      = std::round(-info.origin.x() * inv_res);
      const double oy      = std::round(-info.origin.y() * inv_res);
      return Eigen::Vector2d(std::round(x * inv_res + ox), std::round(y * inv_res + oy));
    }

    Eigen::Vector2d grid_to_pos(const Eigen::Vector2d& v) const { return grid_to_pos(v.x(), v.y()); }

    Eigen::Vector2d grid_to_pos(double x, double y) const {
      const double ox = std::round(-info.origin.x() / info.resolution);
      const double oy = std::round(-info.origin.y() / info.resolution);
      return Eigen::Vector2d((x - ox) * info.resolution, (y - oy) * info.resolution);
    }

    bool is_contain(const Eigen::Vector2d& v) const {
      return (0.0 <= v.x() && v.x() < static_cast<double>(col()) && 0.0 <= v.y() && v.y() < static_cast<double>(row()));
    }

    bool is_contain(int x, int y) const {
      return (0 <= x && static_cast<size_t>(x) < col() && 0 <= y && static_cast<size_t>(y) < row());
    }

    size_t row() const { return info.height; }
    size_t col() const { return info.width; }

    void set(double x, double y, int8_t value) { data[index(x, y)] = value; }
    void set(const Eigen::Vector2d& v, int8_t value) { data[index(v)] = value; }

    int8_t at(int x, int y) const { return data.at(index(x, y)); }
    int8_t operator()(int x, int y) const { return data[index(x, y)]; }
    int8_t& operator()(int x, int y) { return data[index(x, y)]; }

    int8_t at(const Eigen::Vector2d& v) const { return data.at(index(v)); }
    int8_t operator()(const Eigen::Vector2d& v) const { return data[index(v)]; }
    int8_t& operator()(const Eigen::Vector2d& v) { return data[index(v)]; }

  private:
    size_t index(int x, int y) const { return static_cast<size_t>(y) * col() + static_cast<size_t>(x); }
    size_t index(double x, double y) const {
      return static_cast<size_t>(std::llround(y)) * col() + static_cast<size_t>(std::llround(x));
    }
    size_t index(const Eigen::Vector2d& v) const { return index(v.x(), v.y()); }
  };

} // namespace mpc_nav_core
