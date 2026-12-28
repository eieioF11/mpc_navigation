#pragma once

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "common_utils/ext/grid_map.hpp"

namespace mpc_terrain {

  enum class FootprintShape {
    Polygon,
    Circle,
  };

  /**
   * @brief ロボット自己点群除外・可視化用フットプリント設定 (base_link 基準 [m])
   *        多角形頂点リスト (Polygon) と円形 (Circle) の両方に対応
   */
  struct FootprintConfig {
    bool enable          = true;
    FootprintShape shape = FootprintShape::Polygon;
    double radius        = 0.45; // Circle 時（または polygon 未設定時）の半径 [m]
    std::vector<Eigen::Vector2d> polygon = {
        {0.45, 0.38},
        {0.45, -0.38},
        {-0.45, -0.38},
        {-0.45, 0.38},
    };

    // O(1) 高速棄却用 AABB キャッシュ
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

      // Ray-casting 点包含判定（凸・凹ポリゴン、時計回り／反時計回りすべてに対応）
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

    /**
     * @brief "[[0.45, 0.38], [0.45, -0.38], ...]" 等の文字列から頂点リストを抽出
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
     * @brief [x0, y0, x1, y1, ...] の 1次元配列から頂点リストを構築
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
     * @brief ["[0.45, 0.38]", "[0.45, -0.38]", ...] の文字列配列から頂点リストを構築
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

  struct TerrainMapConfig {
    double resolution        = 0.1;   // [m/cell]
    double width             = 20.0;  // [m] <= 0 の場合は点群範囲から自動計算
    double height            = 20.0;  // [m] <= 0 の場合は点群範囲から自動計算
    double robot_height      = 0.8;   // [m] 頭上クリアランス（この高さ内の点群を3D障害物とみなす）
    double ground_clearance  = 0.12;  // [m] 地面からの障害物判定下限高さ
    double max_step_height   = 0.15;  // [m] 乗り越え可能な最大段差
    double max_slope_deg     = 25.0;  // [deg] 登坂可能な最大傾斜角
    double inflation_radius  = 0.35;  // [m] 障害物インフレーション半径
    double slope_cost_weight = 0.15;  // 傾斜コスト重み [0..1]
    double unknown_cost      = 0.0;   // 未観測セルのコスト（0.0=通行可, 1.0=障害物）
    double z_window_below    = 2.0;   // [m] 基準高さより下の取り込み範囲（<= 0 で無制限）
    double z_window_above    = 2.5;   // [m] 基準高さより上の取り込み範囲（<= 0 で無制限）
    size_t max_grid_dim      = 800;   // 自動サイズ時の最大セル数（メモリ暴走防止）

    // ドローン（飛行体）向け空中モード: true 時は地表の段差・傾斜を無視し、飛行高度帯の3D障害物のみ回避
    bool aerial_mode              = false;
    double aerial_clearance_below = 0.35; // [m] center_z より下の障害物判定幅
    double aerial_clearance_above = 0.35; // [m] center_z より上の障害物判定幅

    // ロボット自己点群除外用フットプリント (Polygon / Circle)
    FootprintConfig footprint{};
  };

  /**
   * @brief PointCloud2 から 2.5D 標高マップ・傾斜/段差・3D 障害物・インフレーション済みコストマップを構築するクラス
   */
  class TerrainMap25D {
  public:
    TerrainMap25D() = default;
    explicit TerrainMap25D(const TerrainMapConfig& config) : config_(config) { config_.footprint.update_bounds(); }

    void set_config(const TerrainMapConfig& config) {
      config_ = config;
      config_.footprint.update_bounds();
    }
    const TerrainMapConfig& config() const { return config_; }

    bool empty() const { return width_cells_ <= 0 || height_cells_ <= 0 || cost_.empty(); }
    int width() const { return width_cells_; }
    int height() const { return height_cells_; }
    double resolution() const { return resolution_; }
    double origin_x() const { return origin_x_; }
    double origin_y() const { return origin_y_; }

    inline bool in_bounds(int gx, int gy) const { return gx >= 0 && gx < width_cells_ && gy >= 0 && gy < height_cells_; }

    inline bool world_to_grid(double x, double y, int& gx, int& gy) const {
      gx = static_cast<int>(std::floor((x - origin_x_) * inv_res_));
      gy = static_cast<int>(std::floor((y - origin_y_) * inv_res_));
      return in_bounds(gx, gy);
    }

    inline Eigen::Vector2d grid_to_world(int gx, int gy) const {
      return Eigen::Vector2d(origin_x_ + (static_cast<double>(gx) + 0.5) * resolution_,
                             origin_y_ + (static_cast<double>(gy) + 0.5) * resolution_);
    }

    inline size_t cell_index(int gx, int gy) const { return static_cast<size_t>(gy) * static_cast<size_t>(width_cells_) + static_cast<size_t>(gx); }

    bool has_elevation(int gx, int gy) const {
      if (!in_bounds(gx, gy)) return false;
      return std::isfinite(elevation_[cell_index(gx, gy)]);
    }

    float elevation_at(int gx, int gy) const {
      if (!in_bounds(gx, gy)) return std::numeric_limits<float>::quiet_NaN();
      return elevation_[cell_index(gx, gy)];
    }

    float cost_at(int gx, int gy) const {
      if (!in_bounds(gx, gy)) return static_cast<float>(config_.unknown_cost);
      return cost_[cell_index(gx, gy)];
    }

    const std::vector<float>& elevation_data() const { return elevation_; }
    const std::vector<float>& cost_data() const { return cost_; }

    bool is_obstacle(int gx, int gy) const {
      if (!in_bounds(gx, gy)) return config_.unknown_cost >= 0.99;
      return obstacle_mask_[cell_index(gx, gy)] != 0;
    }

    /**
     * @brief 隣接セル間の 2.5D 通行可能判定（段差・傾斜・障害物をチェック）
     */
    bool can_step(int gx1, int gy1, int gx2, int gy2, double& step_dist_3d, double& step_slope) const {
      if (!in_bounds(gx2, gy2)) return false;
      if (obstacle_mask_[cell_index(gx2, gy2)] != 0) return false;

      const double dh = std::hypot(static_cast<double>(gx2 - gx1), static_cast<double>(gy2 - gy1)) * resolution_;
      if (config_.aerial_mode) {
        step_slope   = 0.0;
        step_dist_3d = dh;
        return true;
      }

      const float z1 = in_bounds(gx1, gy1) ? elevation_[cell_index(gx1, gy1)] : std::numeric_limits<float>::quiet_NaN();
      const float z2 = elevation_[cell_index(gx2, gy2)];

      if (std::isfinite(z1) && std::isfinite(z2)) {
        const double dz = std::abs(static_cast<double>(z2) - static_cast<double>(z1));
        if (dz > config_.max_step_height) return false;
        step_slope = std::atan2(dz, std::max(1e-6, dh));
        if (step_slope > max_slope_rad_) return false;
        step_dist_3d = std::hypot(dh, dz);
      } else {
        if (config_.unknown_cost >= 0.99 && !std::isfinite(z2)) return false;
        step_slope   = 0.0;
        step_dist_3d = dh;
      }
      return true;
    }

    /**
     * @brief 双線形補間による連続標高取得
     */
    bool get_elevation(double x, double y, double& z_out) const {
      if (empty()) return false;
      const double fx = (x - origin_x_) * inv_res_ - 0.5;
      const double fy = (y - origin_y_) * inv_res_ - 0.5;
      const int x0    = static_cast<int>(std::floor(fx));
      const int y0    = static_cast<int>(std::floor(fy));
      const double tx = fx - static_cast<double>(x0);
      const double ty = fy - static_cast<double>(y0);

      double sum_w       = 0.0;
      double sum_z       = 0.0;
      const int xs[2]    = {x0, x0 + 1};
      const int ys[2]    = {y0, y0 + 1};
      const double wx[2] = {1.0 - tx, tx};
      const double wy[2] = {1.0 - ty, ty};

      for (int ix = 0; ix < 2; ++ix) {
        for (int iy = 0; iy < 2; ++iy) {
          if (!in_bounds(xs[ix], ys[iy])) continue;
          const float z = elevation_[cell_index(xs[ix], ys[iy])];
          if (!std::isfinite(z)) continue;
          const double w = wx[ix] * wy[iy];
          sum_w += w;
          sum_z += w * static_cast<double>(z);
        }
      }
      if (sum_w > 1e-6) {
        z_out = sum_z / sum_w;
        return true;
      }
      // 近傍の単一セルへフォールバック
      int gx = 0, gy = 0;
      if (world_to_grid(x, y, gx, gy)) {
        const float z = elevation_[cell_index(gx, gy)];
        if (std::isfinite(z)) {
          z_out = static_cast<double>(z);
          return true;
        }
      }
      return false;
    }

    /**
     * @brief 地形勾配 (dz/dx, dz/dy) の取得
     */
    bool get_gradient(double x, double y, double& dz_dx, double& dz_dy) const {
      dz_dx = 0.0;
      dz_dy = 0.0;
      double z_xp = 0.0, z_xm = 0.0, z_yp = 0.0, z_ym = 0.0;
      const bool ok_x = get_elevation(x + resolution_, y, z_xp) && get_elevation(x - resolution_, y, z_xm);
      const bool ok_y = get_elevation(x, y + resolution_, z_yp) && get_elevation(x, y - resolution_, z_ym);
      if (ok_x) dz_dx = (z_xp - z_xm) / (2.0 * resolution_);
      if (ok_y) dz_dy = (z_yp - z_ym) / (2.0 * resolution_);
      return ok_x || ok_y;
    }

    double get_cost(double x, double y) const {
      int gx = 0, gy = 0;
      if (!world_to_grid(x, y, gx, gy)) return config_.unknown_cost;
      return static_cast<double>(cost_[cell_index(gx, gy)]);
    }

    /**
     * @brief PointCloud2 をワールド座標系 (MAP_FRAME) の点群ベクトルへ抽出（任意で TF 変換を適用）
     */
    static std::vector<Eigen::Vector3f> extract_points_from_pointcloud2(const sensor_msgs::msg::PointCloud2& msg,
                                                                        const geometry_msgs::msg::TransformStamped* tf_to_map = nullptr) {
      std::vector<Eigen::Vector3f> pts;
      const size_t n_total = static_cast<size_t>(msg.width) * static_cast<size_t>(msg.height);
      if (n_total == 0) return pts;
      pts.reserve(n_total);

      const bool use_tf = (tf_to_map != nullptr);
      Eigen::Matrix3f R = Eigen::Matrix3f::Identity();
      Eigen::Vector3f t = Eigen::Vector3f::Zero();
      if (use_tf) {
        const auto& tr = tf_to_map->transform;
        Eigen::Quaternionf q(static_cast<float>(tr.rotation.w), static_cast<float>(tr.rotation.x), static_cast<float>(tr.rotation.y),
                             static_cast<float>(tr.rotation.z));
        R = q.normalized().toRotationMatrix();
        t = Eigen::Vector3f(static_cast<float>(tr.translation.x), static_cast<float>(tr.translation.y), static_cast<float>(tr.translation.z));
      }

      sensor_msgs::PointCloud2ConstIterator<float> iter_x(msg, "x");
      sensor_msgs::PointCloud2ConstIterator<float> iter_y(msg, "y");
      sensor_msgs::PointCloud2ConstIterator<float> iter_z(msg, "z");
      for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
        const float px = *iter_x;
        const float py = *iter_y;
        const float pz = *iter_z;
        if (!std::isfinite(px) || !std::isfinite(py) || !std::isfinite(pz)) continue;
        Eigen::Vector3f p(px, py, pz);
        if (use_tf) {
          p = R * p + t;
        }
        pts.push_back(p);
      }
      return pts;
    }

    /**
     * @brief PointCloud2 から直接 2.5D 地形・障害物マップを構築（任意で TF 変換を適用）
     */
    void build_from_pointcloud2(const sensor_msgs::msg::PointCloud2& msg, double center_x, double center_y, double center_z,
                                const geometry_msgs::msg::TransformStamped* tf_to_map = nullptr, double center_yaw = 0.0) {
      std::vector<Eigen::Vector3f> pts = extract_points_from_pointcloud2(msg, tf_to_map);
      if (pts.empty()) return;
      build_from_points(pts, center_x, center_y, center_z, center_yaw);
    }

    /**
     * @brief ワールド座標系 (MAP_FRAME) の単一点群から 2.5D マップを構築
     */
    void build_from_points(const std::vector<Eigen::Vector3f>& points, double center_x, double center_y, double center_z,
                           double center_yaw = 0.0) {
      build_from_point_sets(nullptr, &points, center_x, center_y, center_z, center_yaw);
    }

    /**
     * @brief 点がロボットフットプリント (Polygon / Circle, base_link 基準) 内に含まれるか判定
     */
    static inline bool is_inside_footprint(double px, double py, double cx, double cy, double cos_yaw, double sin_yaw,
                                           const FootprintConfig& fp) {
      return fp.contains_world(px, py, cx, cy, cos_yaw, sin_yaw);
    }

    /**
     * @brief マップ点群と現在スキャン点群をゼロコピーで統合し、2.5D 地形・障害物マップを構築
     *        scan_points のうちロボットのフットプリント内の点群は自己干渉として除外する。
     */
    void build_from_point_sets(const std::vector<Eigen::Vector3f>* map_points, const std::vector<Eigen::Vector3f>* scan_points,
                               double center_x, double center_y, double center_z, double center_yaw = 0.0) {
      config_.footprint.update_bounds();
      resolution_    = std::max(0.02, config_.resolution);
      inv_res_       = 1.0 / resolution_;
      max_slope_rad_ = config_.max_slope_deg * (3.14159265358979323846 / 180.0);

      const bool filter_z = (config_.z_window_below > 0.0) || (config_.z_window_above > 0.0);
      const float z_lo = (config_.z_window_below > 0.0) ? static_cast<float>(center_z - config_.z_window_below) : -std::numeric_limits<float>::infinity();
      const float z_hi = (config_.z_window_above > 0.0) ? static_cast<float>(center_z + config_.z_window_above) : std::numeric_limits<float>::infinity();

      const bool filter_fp = config_.footprint.is_active();
      const double cos_y   = std::cos(center_yaw);
      const double sin_y   = std::sin(center_yaw);

      const std::vector<Eigen::Vector3f>* sets[2] = {map_points, scan_points};

      if (config_.width > 0.0 && config_.height > 0.0) {
        // 固定ウィンドウサイズ（ローカルマップ／有界マップ向け）
        width_cells_  = std::max(1, static_cast<int>(std::ceil(config_.width * inv_res_)));
        height_cells_ = std::max(1, static_cast<int>(std::ceil(config_.height * inv_res_)));
        origin_x_     = std::floor((center_x - 0.5 * config_.width) * inv_res_) * resolution_;
        origin_y_     = std::floor((center_y - 0.5 * config_.height) * inv_res_) * resolution_;
      } else {
        // 点群バウンディングボックスから自動決定（グローバルマップ向け）
        double min_x = center_x, max_x = center_x;
        double min_y = center_y, max_y = center_y;
        bool has_pt = false;
        for (const auto* set_ptr : sets) {
          if (!set_ptr) continue;
          for (const auto& p : *set_ptr) {
            if (filter_z && (p.z() < z_lo || p.z() > z_hi)) continue;
            min_x  = std::min(min_x, static_cast<double>(p.x()));
            max_x  = std::max(max_x, static_cast<double>(p.x()));
            min_y  = std::min(min_y, static_cast<double>(p.y()));
            max_y  = std::max(max_y, static_cast<double>(p.y()));
            has_pt = true;
          }
        }
        const double pad = std::max(1.0, 2.0 * config_.inflation_radius);
        if (!has_pt) {
          min_x = center_x - 5.0;
          max_x = center_x + 5.0;
          min_y = center_y - 5.0;
          max_y = center_y + 5.0;
        } else {
          min_x -= pad;
          max_x += pad;
          min_y -= pad;
          max_y += pad;
        }
        const int max_dim    = static_cast<int>(std::max<size_t>(10, config_.max_grid_dim));
        const double max_rad = 0.45 * static_cast<double>(max_dim) * resolution_;
        min_x                = std::max(min_x, center_x - max_rad);
        max_x                = std::min(max_x, center_x + max_rad);
        min_y                = std::max(min_y, center_y - max_rad);
        max_y                = std::min(max_y, center_y + max_rad);
        origin_x_            = std::floor(min_x * inv_res_) * resolution_;
        origin_y_            = std::floor(min_y * inv_res_) * resolution_;
        width_cells_         = std::clamp(static_cast<int>(std::ceil((max_x - origin_x_) * inv_res_)) + 1, 1, max_dim);
        height_cells_        = std::clamp(static_cast<int>(std::ceil((max_y - origin_y_) * inv_res_)) + 1, 1, max_dim);
      }

      origin_ix_ = std::round(-origin_x_ * inv_res_);
      origin_iy_ = std::round(-origin_y_ * inv_res_);

      const size_t n_cells = static_cast<size_t>(width_cells_) * static_cast<size_t>(height_cells_);
      elevation_.assign(n_cells, std::numeric_limits<float>::quiet_NaN());
      cost_.assign(n_cells, static_cast<float>(std::clamp(config_.unknown_cost, 0.0, 1.0)));
      obstacle_mask_.assign(n_cells, 0);

      // 1. セルごとの Z バケット収集（フラット CSR 配列でセル数分の vector 動的確保をゼロ化）
      std::vector<uint32_t> cell_counts(n_cells, 0);
      std::vector<std::pair<uint32_t, float>> valid_pts;
      const size_t approx_pts = (map_points ? map_points->size() : 0) + (scan_points ? scan_points->size() : 0);
      valid_pts.reserve(approx_pts);

      for (int s_idx = 0; s_idx < 2; ++s_idx) {
        const auto* set_ptr = sets[s_idx];
        if (!set_ptr) continue;
        const bool apply_fp = filter_fp && (s_idx == 1);
        for (const auto& p : *set_ptr) {
          if (filter_z && (p.z() < z_lo || p.z() > z_hi)) continue;
          if (apply_fp &&
              config_.footprint.contains_world(static_cast<double>(p.x()), static_cast<double>(p.y()), center_x, center_y, cos_y, sin_y)) {
            continue;
          }
          int gx = 0, gy = 0;
          if (!world_to_grid(static_cast<double>(p.x()), static_cast<double>(p.y()), gx, gy)) continue;
          const uint32_t cidx = static_cast<uint32_t>(cell_index(gx, gy));
          valid_pts.emplace_back(cidx, p.z());
          cell_counts[cidx]++;
        }
      }

      std::vector<uint32_t> offsets(n_cells + 1, 0);
      for (size_t i = 0; i < n_cells; ++i) {
        offsets[i + 1] = offsets[i] + cell_counts[i];
      }
      std::vector<uint32_t> write_pos = offsets;
      std::vector<float> flat_z(valid_pts.size());
      for (const auto& kv : valid_pts) {
        flat_z[write_pos[kv.first]++] = kv.second;
      }

      const float clearance = static_cast<float>(config_.ground_clearance);
      const float rob_h     = static_cast<float>(config_.robot_height);
      const float cz_f      = static_cast<float>(center_z);

      if (config_.aerial_mode) {
        // ドローン空中モード: 飛行高度帯 [center_z - below, center_z + above] 内の点のみ障害物化
        const float band_lo = cz_f - static_cast<float>(std::max(0.05, config_.aerial_clearance_below));
        const float band_hi = cz_f + static_cast<float>(std::max(0.05, config_.aerial_clearance_above));
        for (size_t idx = 0; idx < n_cells; ++idx) {
          const uint32_t beg = offsets[idx];
          const uint32_t end = offsets[idx + 1];
          if (beg == end) continue;
          auto it_beg = flat_z.begin() + beg;
          auto it_end = flat_z.begin() + end;
          std::sort(it_beg, it_end);
          const float z_min = *it_beg;
          auto upper_ground = std::upper_bound(it_beg, it_end, z_min + clearance);
          const size_t n_g  = static_cast<size_t>(std::distance(it_beg, upper_ground));
          elevation_[idx]   = (n_g > 0) ? *(it_beg + (n_g / 2)) : z_min;

          auto it_obs = std::lower_bound(it_beg, it_end, band_lo);
          if (it_obs != it_end && *it_obs <= band_hi) {
            obstacle_mask_[idx] = 1;
            cost_[idx]          = 1.0f;
          } else {
            cost_[idx] = 0.0f;
          }
        }
      } else {
        // 2A. 各セルの最低点群から地面候補標高を算出
        for (size_t idx = 0; idx < n_cells; ++idx) {
          const uint32_t beg = offsets[idx];
          const uint32_t end = offsets[idx + 1];
          if (beg == end) continue;
          auto it_beg = flat_z.begin() + beg;
          auto it_end = flat_z.begin() + end;
          std::sort(it_beg, it_end);
          const float z_min = *it_beg;
          // 下端から ground_clearance 以内の点群の中央値を地面高さ候補として採用（外れ値ノイズ耐性）
          auto upper_ground = std::upper_bound(it_beg, it_end, z_min + clearance);
          const size_t n_g  = static_cast<size_t>(std::distance(it_beg, upper_ground));
          elevation_[idx]   = (n_g > 0) ? *(it_beg + (n_g / 2)) : z_min;
        }

        // 2B. 天井・アーチ・トンネル屋根のみを含むセルを「障害物判定の前」に除外する
        //     分離可能 1D 水平→垂直フィルタにより (2r+1)^2 -> 2(2r+1) に高速化（数学的に等価）
        const int r_ceil = std::clamp(static_cast<int>(std::ceil(std::max(0.55, 4.0 * resolution_) * inv_res_)), 3, 6);
        std::vector<float> row_min(n_cells, std::numeric_limits<float>::infinity());
        std::vector<uint16_t> row_cnt(n_cells, 0);
        for (int gy = 0; gy < height_cells_; ++gy) {
          const size_t row_off = static_cast<size_t>(gy) * static_cast<size_t>(width_cells_);
          for (int gx = 0; gx < width_cells_; ++gx) {
            const int x0 = std::max(0, gx - r_ceil);
            const int x1 = std::min(width_cells_ - 1, gx + r_ceil);
            float m      = std::numeric_limits<float>::infinity();
            uint16_t c   = 0;
            for (int nx = x0; nx <= x1; ++nx) {
              const float zv = elevation_[row_off + static_cast<size_t>(nx)];
              if (std::isfinite(zv)) {
                if (zv < m) m = zv;
                ++c;
              }
            }
            row_min[row_off + static_cast<size_t>(gx)] = m;
            row_cnt[row_off + static_cast<size_t>(gx)] = c;
          }
        }

        std::vector<uint8_t> ceiling_only(n_cells, 0);
        for (int gy = 0; gy < height_cells_; ++gy) {
          const int y0         = std::max(0, gy - r_ceil);
          const int y1         = std::min(height_cells_ - 1, gy + r_ceil);
          const size_t row_off = static_cast<size_t>(gy) * static_cast<size_t>(width_cells_);
          for (int gx = 0; gx < width_cells_; ++gx) {
            const size_t idx = row_off + static_cast<size_t>(gx);
            const float zg   = elevation_[idx];
            if (!std::isfinite(zg)) continue;

            float win_min  = std::numeric_limits<float>::infinity();
            uint32_t w_cnt = 0;
            for (int ny = y0; ny <= y1; ++ny) {
              const size_t nidx = static_cast<size_t>(ny) * static_cast<size_t>(width_cells_) + static_cast<size_t>(gx);
              const uint16_t rc = row_cnt[nidx];
              if (rc > 0) {
                w_cnt += rc;
                const float rm = row_min[nidx];
                if (rm < win_min) win_min = rm;
              }
            }

            const bool has_neighbor = (w_cnt > 1);
            if (has_neighbor && (zg - win_min) > rob_h) {
              ceiling_only[idx] = 1;
            } else if (!has_neighbor && (zg - cz_f) > rob_h) {
              ceiling_only[idx] = 1;
            }
          }
        }
        for (size_t idx = 0; idx < n_cells; ++idx) {
          if (ceiling_only[idx] != 0) {
            elevation_[idx] = std::numeric_limits<float>::quiet_NaN();
            cost_[idx]      = static_cast<float>(std::clamp(config_.unknown_cost, 0.0, 1.0));
          }
        }

        // 2B.5. 3x3 空間メディアンフィルタで単セル Z 外れ値・二重床の斑点を平滑化
        //       線形スロープや段差エッジを保ちつつ、単発の Z 飛びによる段差/3D 誤検出を抑える
        {
          std::vector<float> smooth_elev = elevation_;
          float win[9];
          for (int gy = 0; gy < height_cells_; ++gy) {
            const int y0         = std::max(0, gy - 1);
            const int y1         = std::min(height_cells_ - 1, gy + 1);
            const size_t row_off = static_cast<size_t>(gy) * static_cast<size_t>(width_cells_);
            for (int gx = 0; gx < width_cells_; ++gx) {
              const size_t idx = row_off + static_cast<size_t>(gx);
              if (!std::isfinite(elevation_[idx])) continue;
              const int x0 = std::max(0, gx - 1);
              const int x1 = std::min(width_cells_ - 1, gx + 1);
              int cnt      = 0;
              for (int ny = y0; ny <= y1; ++ny) {
                const size_t nrow = static_cast<size_t>(ny) * static_cast<size_t>(width_cells_);
                for (int nx = x0; nx <= x1; ++nx) {
                  const float zv = elevation_[nrow + static_cast<size_t>(nx)];
                  if (std::isfinite(zv)) win[cnt++] = zv;
                }
              }
              if (cnt >= 3) {
                const int mid = (cnt - 1) / 2;
                std::nth_element(win, win + mid, win + cnt);
                smooth_elev[idx] = win[mid];
              }
            }
          }
          elevation_.swap(smooth_elev);
        }

        // 2C. 平滑化済み地面標高を基準に 3D 障害物判定（天井は robot_height より上なら無視）
        //     SLAM の Z ドリフトによる二重床（薄い水平層）の誤検出を防ぐため、
        //     - (obs_lo, strict_obs_lo] 帯: 3点以上、または2点以上かつ垂直幅 >= 0.05m
        //     - (strict_obs_lo, obs_hi] 帯: 1点以上で障害物候補、2点以上で強い 3D 障害物（孤立除去対象外）
        const float base_obs_clearance = std::max(clearance, static_cast<float>(config_.max_step_height));
        const float strict_clearance   = std::min(base_obs_clearance + 0.08f, std::max(base_obs_clearance, rob_h - 0.02f));
        std::vector<uint8_t> strong_3d_obs(n_cells, 0);
        for (size_t idx = 0; idx < n_cells; ++idx) {
          if (ceiling_only[idx] != 0) continue;
          const float z_g = elevation_[idx];
          if (!std::isfinite(z_g)) continue;

          const float obs_lo        = z_g + base_obs_clearance;
          const float strict_obs_lo = z_g + strict_clearance;
          const float obs_hi        = z_g + rob_h;
          auto it_beg               = flat_z.begin() + offsets[idx];
          auto it_end               = flat_z.begin() + offsets[idx + 1];
          auto it_obs               = std::upper_bound(it_beg, it_end, obs_lo);

          int obs_cnt      = 0;
          int high_obs_cnt = 0;
          float z_obs_min  = std::numeric_limits<float>::infinity();
          float z_obs_max  = -std::numeric_limits<float>::infinity();
          for (auto it = it_obs; it != it_end && *it <= obs_hi; ++it) {
            const float zv = *it;
            ++obs_cnt;
            if (zv < z_obs_min) z_obs_min = zv;
            if (zv > z_obs_max) z_obs_max = zv;
            if (zv > strict_obs_lo) {
              ++high_obs_cnt;
              if (high_obs_cnt >= 2) break;
            }
          }

          const bool has_low_band_obs = (obs_cnt >= 3) || (obs_cnt >= 2 && (z_obs_max - z_obs_min) >= 0.05f);
          if (high_obs_cnt >= 1 || has_low_band_obs) {
            obstacle_mask_[idx] = 1;
            cost_[idx]          = 1.0f;
            if (high_obs_cnt >= 2) {
              strong_3d_obs[idx] = 1;
            }
          } else {
            cost_[idx] = 0.0f;
          }
        }

        // 3. 近傍セルとの段差・傾斜チェック
        //    隣接 1 セル差分による LiDAR/SLAM 標高ノイズ増幅（水平床の誤赤化）を防ぐため、
        //    傾斜角は半径 r_check (~0.45m) 内の地面セルに対する最小二乗平面フィッティングで推定する。
        const int r_check     = std::clamp(static_cast<int>(std::ceil(std::max(0.45, 3.0 * resolution_) * inv_res_)), 2, 5);
        const float tan_slope = static_cast<float>(std::tan(max_slope_rad_));
        const float max_step  = static_cast<float>(config_.max_step_height);
        const float res_f     = static_cast<float>(resolution_);
        const float r_max_m   = static_cast<float>(r_check) * res_f + 1e-5f;

        struct CheckOffset {
          int dx;
          int dy;
          float rx;
          float ry;
          float inv_dh;
          float prot_thresh;
          bool is_adj;
        };
        std::vector<CheckOffset> check_offsets;
        check_offsets.reserve(static_cast<size_t>((2 * r_check + 1) * (2 * r_check + 1)));
        for (int dy = -r_check; dy <= r_check; ++dy) {
          for (int dx = -r_check; dx <= r_check; ++dx) {
            if (dx == 0 && dy == 0) continue;
            const float rx = static_cast<float>(dx) * res_f;
            const float ry = static_cast<float>(dy) * res_f;
            const float dh = std::hypot(rx, ry);
            if (dh > r_max_m) continue;
            const float prot_thresh = std::max(max_step, dh * tan_slope + 0.5f * max_step);
            check_offsets.push_back({dx, dy, rx, ry, 1.0f / std::max(1e-6f, dh), prot_thresh, (std::abs(dx) <= 1 && std::abs(dy) <= 1)});
          }
        }

        std::vector<uint8_t> terrain_obs(n_cells, 0);
        for (int gy = 0; gy < height_cells_; ++gy) {
          const size_t row_off = static_cast<size_t>(gy) * static_cast<size_t>(width_cells_);
          for (int gx = 0; gx < width_cells_; ++gx) {
            const size_t idx = row_off + static_cast<size_t>(gx);
            const float zg   = elevation_[idx];
            if (!std::isfinite(zg) || obstacle_mask_[idx] != 0) continue;

            int valid_neighbor_cnt = 0;
            int protruding_cnt     = 0;
            int adj_step_cnt       = 0;
            bool is_ceiling_only   = false;
            float max_tan_adj      = 0.0f;
            float max_dz_adj       = 0.0f;
            float min_neighbor_z   = std::numeric_limits<float>::infinity();

            // 局所平面フィッティング z = a*rx + b*ry + c 用の統計量（自セル (0,0,0) を含む）
            int fit_n   = 1;
            double s_x  = 0.0;
            double s_y  = 0.0;
            double s_z  = 0.0;
            double s_xx = 0.0;
            double s_xy = 0.0;
            double s_yy = 0.0;
            double s_xz = 0.0;
            double s_yz = 0.0;

            for (const auto& off : check_offsets) {
              const int nx = gx + off.dx;
              const int ny = gy + off.dy;
              if (nx < 0 || nx >= width_cells_ || ny < 0 || ny >= height_cells_) continue;
              const size_t nidx = static_cast<size_t>(ny) * static_cast<size_t>(width_cells_) + static_cast<size_t>(nx);
              const float zn    = elevation_[nidx];
              if (!std::isfinite(zn)) continue;

              ++valid_neighbor_cnt;
              if (zn < min_neighbor_z) min_neighbor_z = zn;

              const float dz_up = zg - zn;
              if (off.is_adj) {
                const float adz = std::abs(dz_up);
                if (adz > max_dz_adj) max_dz_adj = adz;
                if (adz > max_step) ++adj_step_cnt;
                const float t_adj = adz * off.inv_dh;
                if (t_adj > max_tan_adj) max_tan_adj = t_adj;
              }

              if (dz_up > off.prot_thresh) {
                if (dz_up <= rob_h) {
                  ++protruding_cnt;
                } else {
                  is_ceiling_only = true;
                }
              }

              // 明確な 3D 障害物セル（壁・柱）は地面傾斜フィットから除外
              if (obstacle_mask_[nidx] == 0) {
                const double rx = static_cast<double>(off.rx);
                const double ry = static_cast<double>(off.ry);
                const double rz = static_cast<double>(zn - zg);
                ++fit_n;
                s_x += rx;
                s_y += ry;
                s_z += rz;
                s_xx += rx * rx;
                s_xy += rx * ry;
                s_yy += ry * ry;
                s_xz += rx * rz;
                s_yz += ry * rz;
              }
            }

            // 最小二乗平面によるノイズ耐性の高い傾斜角推定（共線的な点配置の悪条件を除外）
            bool has_plane_slope = false;
            float est_tan_slope  = 0.0f;
            if (fit_n >= 5) {
              const double inv_n = 1.0 / static_cast<double>(fit_n);
              const double cxx   = s_xx - s_x * s_x * inv_n;
              const double cxy   = s_xy - s_x * s_y * inv_n;
              const double cyy   = s_yy - s_y * s_y * inv_n;
              const double cxz   = s_xz - s_x * s_z * inv_n;
              const double cyz   = s_yz - s_y * s_z * inv_n;
              const double trace = cxx + cyy;
              const double det   = cxx * cyy - cxy * cxy;
              if (det > 1e-4 && det > 0.02 * trace * trace) {
                const double a  = (cyy * cxz - cxy * cyz) / det;
                const double b  = (cxx * cyz - cxy * cxz) / det;
                est_tan_slope   = static_cast<float>(std::hypot(a, b));
                has_plane_slope = true;
              }
            }
            if (!has_plane_slope) {
              // 疎な境界セル・共線配置では微小標高ノイズによる誤判定を抑制
              const float sparse_dz_floor = std::max(0.08f, 0.5f * max_step);
              est_tan_slope               = (max_dz_adj > sparse_dz_floor) ? max_tan_adj : 0.0f;
            }

            const bool has_neighbor      = (valid_neighbor_cnt > 0);
            const bool is_protruding_obs = (protruding_cnt >= 2) || (valid_neighbor_cnt == 1 && protruding_cnt == 1);
            const bool is_step_obs       = (adj_step_cnt >= 2) || (max_dz_adj > max_step * 1.5f);

            if (is_protruding_obs) {
              terrain_obs[idx] = 1;
            } else if (is_ceiling_only && std::isfinite(min_neighbor_z) && (zg - min_neighbor_z) > rob_h) {
              ceiling_only[idx] = 1;
            } else if (!has_neighbor) {
              const float dz_robot = zg - cz_f;
              if (dz_robot > strict_clearance && dz_robot <= rob_h) {
                terrain_obs[idx] = 1;
              } else if (dz_robot > rob_h) {
                ceiling_only[idx] = 1;
              }
            } else if (is_step_obs || est_tan_slope > tan_slope) {
              if (!std::isfinite(min_neighbor_z) || (zg - min_neighbor_z) <= rob_h) {
                terrain_obs[idx] = 1;
              }
            } else if (max_slope_rad_ > 1e-6 && config_.slope_cost_weight > 0.0 && est_tan_slope > 0.0f) {
              const double est_slope = std::atan(static_cast<double>(est_tan_slope));
              const double ratio     = est_slope / max_slope_rad_;
              cost_[idx]             = static_cast<float>(std::clamp(config_.slope_cost_weight * ratio * ratio, 0.0, 0.9));
            }
          }
        }
        for (size_t idx = 0; idx < n_cells; ++idx) {
          if (ceiling_only[idx] != 0) {
            elevation_[idx] = std::numeric_limits<float>::quiet_NaN();
            cost_[idx]      = static_cast<float>(std::clamp(config_.unknown_cost, 0.0, 1.0));
          } else if (terrain_obs[idx] != 0) {
            obstacle_mask_[idx] = 1;
            cost_[idx]          = 1.0f;
          }
        }

        // 3.5. 孤立障害物セル（ごまノイズ）除去:
        //      強い 3D 障害物（strict_clearance 超が 2 点以上）は 1 セルの細いポールでも保持し、
        //      それ以外の孤立 1x1 / 1x2 / 1x3 斑点をインフレーション前に除去する。
        {
          auto count_obs_neighbors = [&](const std::vector<uint8_t>& mask, int gx, int gy) -> int {
            const int x0 = std::max(0, gx - 1);
            const int x1 = std::min(width_cells_ - 1, gx + 1);
            const int y0 = std::max(0, gy - 1);
            const int y1 = std::min(height_cells_ - 1, gy + 1);
            int cnt      = 0;
            for (int ny = y0; ny <= y1; ++ny) {
              const size_t nrow = static_cast<size_t>(ny) * static_cast<size_t>(width_cells_);
              for (int nx = x0; nx <= x1; ++nx) {
                if (nx == gx && ny == gy) continue;
                if (mask[nrow + static_cast<size_t>(nx)] != 0) ++cnt;
              }
            }
            return cnt;
          };

          std::vector<uint8_t> cleaned = obstacle_mask_;
          for (int gy = 0; gy < height_cells_; ++gy) {
            const size_t row_off = static_cast<size_t>(gy) * static_cast<size_t>(width_cells_);
            for (int gx = 0; gx < width_cells_; ++gx) {
              const size_t idx = row_off + static_cast<size_t>(gx);
              if (obstacle_mask_[idx] == 0 || strong_3d_obs[idx] != 0) continue;
              if (count_obs_neighbors(obstacle_mask_, gx, gy) < 2) {
                cleaned[idx] = 0;
                cost_[idx]   = 0.0f;
              }
            }
          }
          for (int gy = 0; gy < height_cells_; ++gy) {
            const size_t row_off = static_cast<size_t>(gy) * static_cast<size_t>(width_cells_);
            for (int gx = 0; gx < width_cells_; ++gx) {
              const size_t idx = row_off + static_cast<size_t>(gx);
              if (cleaned[idx] == 0 || strong_3d_obs[idx] != 0) continue;
              if (count_obs_neighbors(cleaned, gx, gy) == 0) {
                cleaned[idx] = 0;
                cost_[idx]   = 0.0f;
              }
            }
          }
          obstacle_mask_.swap(cleaned);
        }
      }

      // 4. 2パス Chamfer 距離変換による滑らかな障害物インフレーション（iLQR の勾配取得にも最適）
      if (config_.inflation_radius > 0.0) {
        constexpr float kInf  = 1e9f;
        constexpr float kDiag = 1.41421356f;
        std::vector<float> dist(n_cells, kInf);
        for (size_t idx = 0; idx < n_cells; ++idx) {
          if (obstacle_mask_[idx] != 0) dist[idx] = 0.0f;
        }

        // Forward pass
        for (int gy = 0; gy < height_cells_; ++gy) {
          for (int gx = 0; gx < width_cells_; ++gx) {
            float d = dist[cell_index(gx, gy)];
            if (d == 0.0f) continue;
            if (gx > 0) d = std::min(d, dist[cell_index(gx - 1, gy)] + 1.0f);
            if (gy > 0) d = std::min(d, dist[cell_index(gx, gy - 1)] + 1.0f);
            if (gx > 0 && gy > 0) d = std::min(d, dist[cell_index(gx - 1, gy - 1)] + kDiag);
            if (gx + 1 < width_cells_ && gy > 0) d = std::min(d, dist[cell_index(gx + 1, gy - 1)] + kDiag);
            dist[cell_index(gx, gy)] = d;
          }
        }
        // Backward pass
        for (int gy = height_cells_ - 1; gy >= 0; --gy) {
          for (int gx = width_cells_ - 1; gx >= 0; --gx) {
            float d = dist[cell_index(gx, gy)];
            if (d == 0.0f) continue;
            if (gx + 1 < width_cells_) d = std::min(d, dist[cell_index(gx + 1, gy)] + 1.0f);
            if (gy + 1 < height_cells_) d = std::min(d, dist[cell_index(gx, gy + 1)] + 1.0f);
            if (gx + 1 < width_cells_ && gy + 1 < height_cells_) d = std::min(d, dist[cell_index(gx + 1, gy + 1)] + kDiag);
            if (gx > 0 && gy + 1 < height_cells_) d = std::min(d, dist[cell_index(gx - 1, gy + 1)] + kDiag);
            dist[cell_index(gx, gy)] = d;
          }
        }

        const float inv_inf_r = 1.0f / static_cast<float>(config_.inflation_radius);
        const float res_f     = static_cast<float>(resolution_);
        for (size_t idx = 0; idx < n_cells; ++idx) {
          const float dm = dist[idx] * res_f;
          if (dm < static_cast<float>(config_.inflation_radius)) {
            const float r    = 1.0f - dm * inv_inf_r;
            const float infc = r * r; // 境界で1次微分が連続な2次減衰
            if (infc > cost_[idx]) cost_[idx] = infc;
          }
        }
      }
    }

    /**
     * @brief 既存の MPPI / iLQR 用 ext::GridMap [0..100] へ変換
     */
    ext::GridMap to_grid_map() const {
      ext::map_info_t info;
      info.resolution = resolution_;
      info.width      = static_cast<uint32_t>(std::max(0, width_cells_));
      info.height     = static_cast<uint32_t>(std::max(0, height_cells_));
      info.origin     = Eigen::Vector3d(origin_x_, origin_y_, 0.0);

      std::vector<int8_t> data(cost_.size(), 0);
      for (size_t i = 0; i < cost_.size(); ++i) {
        const int v = static_cast<int>(std::lround(std::clamp(cost_[i], 0.0f, 1.0f) * 100.0f));
        data[i]     = static_cast<int8_t>(std::clamp(v, 0, 100));
      }
      return ext::GridMap(info, data);
    }

    /**
     * @brief RViz 可視化用の nav_msgs::msg::OccupancyGrid を生成
     */
    nav_msgs::msg::OccupancyGrid to_occupancy_grid(const std_msgs::msg::Header& header, double z_display = 0.0) const {
      nav_msgs::msg::OccupancyGrid msg;
      msg.header                    = header;
      msg.info.resolution           = static_cast<float>(resolution_);
      msg.info.width                = static_cast<uint32_t>(std::max(0, width_cells_));
      msg.info.height               = static_cast<uint32_t>(std::max(0, height_cells_));
      msg.info.origin.position.x    = origin_x_;
      msg.info.origin.position.y    = origin_y_;
      msg.info.origin.position.z    = z_display;
      msg.info.origin.orientation.w = 1.0;

      msg.data.resize(cost_.size(), 0);
      for (size_t i = 0; i < cost_.size(); ++i) {
        const int v = static_cast<int>(std::lround(std::clamp(cost_[i], 0.0f, 1.0f) * 100.0f));
        msg.data[i] = static_cast<int8_t>(std::clamp(v, 0, 100));
      }
      return msg;
    }

  private:
    TerrainMapConfig config_;
    int width_cells_      = 0;
    int height_cells_     = 0;
    double resolution_    = 0.1;
    double inv_res_       = 10.0;
    double origin_x_      = 0.0;
    double origin_y_      = 0.0;
    double origin_ix_     = 0.0;
    double origin_iy_     = 0.0;
    double max_slope_rad_ = 25.0 * (3.14159265358979323846 / 180.0);

    std::vector<float> elevation_;
    std::vector<float> cost_;
    std::vector<uint8_t> obstacle_mask_;
  };

} // namespace mpc_terrain
