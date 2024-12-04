#pragma once
// std
#include <algorithm>
#include <chrono>
#include <cmath>
#include <functional>
#include <iostream>
#include <limits>
#include <map>
#include <memory>
#include <optional>
#include <random>
#include <sstream>
#include <stdio.h>
#include <unistd.h>
#include <vector>
// OpenMP
#include <omp.h>
// Eigen
#include <Eigen/Dense>
// casadi
#include "casadi/casadi.hpp"

namespace MPC {
  // 制約条件
  casadi::MX get_guard_circle_cost(const casadi::MX& xy, const casadi::MX& center, const casadi::MX& size, std::string comp) {
    using namespace casadi;
    using Sl = casadi::Slice;
    auto dx  = MX::times(xy - center, MX::vertcat({2 / size(0), 2 / size(1)}));
    auto lh  = sumsqr(dx);
    return (-tanh(pow(lh, 0.5) - 1) + 1) / 2;
  }
  // 円の制約条件
  casadi::MX get_guard_circle_subject(const casadi::MX& xy, const casadi::MX& center, const casadi::MX& size, std::string comp) {
    using namespace casadi;
    using Sl = casadi::Slice;
    auto dx  = MX::times(xy - center, MX::vertcat({2 / size(0), 2 / size(1)}));
    auto lh  = sumsqr(dx);
    if (comp == "<" || comp == "keep in") return lh < 1;
    if (comp == ">" || comp == "keep out") return lh > 1;
    if (comp == "<=") return lh <= 1;
    if (comp == ">=") return lh >= 1;
    return lh == 1;
  }
  // 四角の制約条件
  casadi::MX get_guard_rect_subject(const casadi::MX& xy, casadi::MX center_x, casadi::MX center_y, casadi::MX size_x, casadi::MX size_y,
                                    std::string comp) {
    using namespace casadi;
    using Sl    = casadi::Slice;
    auto center = MX::vertcat({center_x, center_y});
    auto dx     = MX::times(xy - center, MX::vertcat({1 / size_x, 1 / size_y}));
    auto lh     = abs(dx(0) + dx(1)) + abs(dx(0) - dx(1));
    if (comp == "<" || comp == "keep in") return lh < 1;
    if (comp == ">" || comp == "keep out") return lh > 1;
    if (comp == "<=") return lh <= 1;
    if (comp == ">=") return lh >= 1;
    return lh == 1;
  }
  // 楕円を四角に引き伸ばした制約条件 pow_nは偶数値を入れる　多くなるほど四角に近づく
  template <class SubMatType>
  casadi::MX get_guard_rect_subject_approx(const SubMatType& xy, casadi::MX center, casadi::MX size, const int pow_n, std::string comp) {
    using namespace casadi;
    using Sl = casadi::Slice;
    using casadi::MX;
    MX a_n;
    MX b_n;
    MX min_sizeh   = mmin(size) / 2;
    MX min_sizeh_n = pow(min_sizeh, pow_n);
    a_n            = if_else(size(0) < size(1), 1, pow(size(0) / size(1), pow_n));
    b_n            = if_else(size(0) < size(1), pow(size(1) / size(0), pow_n), 1);
    auto dx        = xy - center;
    auto lh        = pow(dx(0), pow_n) / a_n + pow(dx(1), pow_n) / b_n;
    if (comp == "<" || comp == "keep in") return lh < min_sizeh_n;
    if (comp == ">" || comp == "keep out") return lh > min_sizeh_n;
    if (comp == "<=") return lh <= min_sizeh_n;
    if (comp == ">=") return lh >= min_sizeh_n;
    return lh == min_sizeh_n;
  }
} // namespace MPC