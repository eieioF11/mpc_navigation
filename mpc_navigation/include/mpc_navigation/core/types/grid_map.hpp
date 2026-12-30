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

    /**
     * @brief Default constructor creating an empty grid map
     */
    GridMap() = default;

    /**
     * @brief Construct a grid map with the specified dimensions
     * @param w Grid width (number of columns)
     * @param h Grid height (number of rows)
     */
    GridMap(size_t w, size_t h) { resize(w, h); }

    /**
     * @brief Construct a grid map from map metadata and cell data
     * @param i Grid map metadata (resolution, dimensions, origin)
     * @param d Flat row-major occupancy/cost data array
     */
    GridMap(const MapInfo& i, const std::vector<int8_t>& d) : info(i), data(d) {}

    /**
     * @brief Replace map metadata and cell data
     * @param i New grid map metadata
     * @param d New flat row-major occupancy/cost data array
     */
    void set_map(const MapInfo& i, const std::vector<int8_t>& d) {
      info = i;
      data = d;
    }

    /**
     * @brief Check whether the grid map is empty
     * @return True if width or height is zero or data is empty, false otherwise
     */
    bool empty() const { return info.width == 0 || info.height == 0 || data.empty(); }

    /**
     * @brief Resize the grid map dimensions and reallocate its cell buffer
     * @param w New grid width (number of columns)
     * @param h New grid height (number of rows)
     */
    void resize(size_t w, size_t h) {
      info.width  = static_cast<uint32_t>(w);
      info.height = static_cast<uint32_t>(h);
      data.resize(w * h);
    }

    /**
     * @brief Check whether an occupancy value represents an occupied wall cell
     * @param val Occupancy/cost value to test
     * @return True if val is at least WALL_VALUE, false otherwise
     */
    bool is_wall(int8_t val) const { return val > (WALL_VALUE - 1); }

    /**
     * @brief Check whether the cell at grid coordinates v is a wall
     * @param v Grid coordinates [x, y]
     * @return True if the cell at v is a wall, false otherwise
     */
    bool is_wall(const Eigen::Vector2d& v) const { return is_wall(data[index(v)]); }

    /**
     * @brief Check whether the cell at integer grid coordinates (x, y) is a wall
     * @param x Grid column index
     * @param y Grid row index
     * @return True if the cell at (x, y) is a wall, false otherwise
     */
    bool is_wall(int x, int y) const { return is_wall(data[index(x, y)]); }

    /**
     * @brief Convert a 2D world position vector to rounded grid coordinates
     * @param v World position [x, y] in meters
     * @return Grid coordinates [col, row]
     */
    Eigen::Vector2d get_grid_pos(const Eigen::Vector2d& v) const { return get_grid_pos(v.x(), v.y()); }

    /**
     * @brief Convert world coordinates (x, y) to rounded grid coordinates
     * @param x World X coordinate in meters
     * @param y World Y coordinate in meters
     * @return Grid coordinates [col, row]
     */
    Eigen::Vector2d get_grid_pos(double x, double y) const {
      const double inv_res = 1.0 / info.resolution;
      const double ox      = std::round(-info.origin.x() * inv_res);
      const double oy      = std::round(-info.origin.y() * inv_res);
      return Eigen::Vector2d(std::round(x * inv_res + ox), std::round(y * inv_res + oy));
    }

    /**
     * @brief Convert a 2D grid coordinate vector to world coordinates
     * @param v Grid coordinates [col, row]
     * @return World position [x, y] in meters
     */
    Eigen::Vector2d grid_to_pos(const Eigen::Vector2d& v) const { return grid_to_pos(v.x(), v.y()); }

    /**
     * @brief Convert grid coordinates (x, y) to world coordinates
     * @param x Grid column coordinate
     * @param y Grid row coordinate
     * @return World position [x, y] in meters
     */
    Eigen::Vector2d grid_to_pos(double x, double y) const {
      const double ox = std::round(-info.origin.x() / info.resolution);
      const double oy = std::round(-info.origin.y() / info.resolution);
      return Eigen::Vector2d((x - ox) * info.resolution, (y - oy) * info.resolution);
    }

    /**
     * @brief Check whether floating-point grid coordinates lie within map bounds
     * @param v Grid coordinates [col, row]
     * @return True if v is within [0, col) x [0, row), false otherwise
     */
    bool is_contain(const Eigen::Vector2d& v) const {
      return (0.0 <= v.x() && v.x() < static_cast<double>(col()) && 0.0 <= v.y() && v.y() < static_cast<double>(row()));
    }

    /**
     * @brief Check whether integer grid indices lie within map bounds
     * @param x Grid column index
     * @param y Grid row index
     * @return True if 0 <= x < col() and 0 <= y < row(), false otherwise
     */
    bool is_contain(int x, int y) const {
      return (0 <= x && static_cast<size_t>(x) < col() && 0 <= y && static_cast<size_t>(y) < row());
    }

    /**
     * @brief Get the number of rows (height) in the grid map
     * @return Grid height in cells
     */
    size_t row() const { return info.height; }

    /**
     * @brief Get the number of columns (width) in the grid map
     * @return Grid width in cells
     */
    size_t col() const { return info.width; }

    /**
     * @brief Set the cell value at rounded grid coordinates (x, y)
     * @param x Grid column coordinate
     * @param y Grid row coordinate
     * @param value Occupancy/cost value to store
     */
    void set(double x, double y, int8_t value) { data[index(x, y)] = value; }

    /**
     * @brief Set the cell value at grid coordinate vector v
     * @param v Grid coordinates [col, row]
     * @param value Occupancy/cost value to store
     */
    void set(const Eigen::Vector2d& v, int8_t value) { data[index(v)] = value; }

    /**
     * @brief Bounds-checked read access to the cell at integer grid coordinates (x, y)
     * @param x Grid column index
     * @param y Grid row index
     * @return Occupancy/cost value at (x, y)
     */
    int8_t at(int x, int y) const { return data.at(index(x, y)); }

    /**
     * @brief Unchecked read access to the cell at integer grid coordinates (x, y)
     * @param x Grid column index
     * @param y Grid row index
     * @return Occupancy/cost value at (x, y)
     */
    int8_t operator()(int x, int y) const { return data[index(x, y)]; }

    /**
     * @brief Unchecked mutable access to the cell at integer grid coordinates (x, y)
     * @param x Grid column index
     * @param y Grid row index
     * @return Mutable reference to the cell value at (x, y)
     */
    int8_t& operator()(int x, int y) { return data[index(x, y)]; }

    /**
     * @brief Bounds-checked read access to the cell at grid coordinate vector v
     * @param v Grid coordinates [col, row]
     * @return Occupancy/cost value at v
     */
    int8_t at(const Eigen::Vector2d& v) const { return data.at(index(v)); }

    /**
     * @brief Unchecked read access to the cell at grid coordinate vector v
     * @param v Grid coordinates [col, row]
     * @return Occupancy/cost value at v
     */
    int8_t operator()(const Eigen::Vector2d& v) const { return data[index(v)]; }

    /**
     * @brief Unchecked mutable access to the cell at grid coordinate vector v
     * @param v Grid coordinates [col, row]
     * @return Mutable reference to the cell value at v
     */
    int8_t& operator()(const Eigen::Vector2d& v) { return data[index(v)]; }

  private:
    /**
     * @brief Compute the row-major flat buffer index for integer grid coordinates (x, y)
     * @param x Grid column index
     * @param y Grid row index
     * @return Flat cell index
     */
    size_t index(int x, int y) const { return static_cast<size_t>(y) * col() + static_cast<size_t>(x); }

    /**
     * @brief Compute the row-major flat buffer index for rounded floating-point grid coordinates (x, y)
     * @param x Grid column coordinate
     * @param y Grid row coordinate
     * @return Flat cell index
     */
    size_t index(double x, double y) const {
      return static_cast<size_t>(std::llround(y)) * col() + static_cast<size_t>(std::llround(x));
    }

    /**
     * @brief Compute the row-major flat buffer index for grid coordinate vector v
     * @param v Grid coordinates [col, row]
     * @return Flat cell index
     */
    size_t index(const Eigen::Vector2d& v) const { return index(v.x(), v.y()); }
  };

} // namespace mpc_nav_core
