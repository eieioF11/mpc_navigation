#pragma once

#include <algorithm>
#include <cmath>
#include <Eigen/Dense>

namespace mpc_nav_core {
  namespace math {

    constexpr double kPi    = 3.14159265358979323846;
    constexpr double kTwoPi = 2.0 * kPi;

    template <typename Scalar = double>
    inline Scalar normalize_angle(Scalar angle) {
      constexpr Scalar pi     = static_cast<Scalar>(kPi);
      constexpr Scalar two_pi = static_cast<Scalar>(kTwoPi);
      Scalar a                = std::fmod(angle + pi, two_pi);
      if (a < static_cast<Scalar>(0.0)) a += two_pi;
      return a - pi;
    }

    template <typename Scalar = double>
    inline Scalar deg_to_rad(Scalar deg) {
      return deg * static_cast<Scalar>(kPi / 180.0);
    }

    template <typename Scalar = double>
    inline Scalar rad_to_deg(Scalar rad) {
      return rad * static_cast<Scalar>(180.0 / kPi);
    }

    template <typename Scalar = double>
    inline bool approx_zero(Scalar val, Scalar tol = static_cast<Scalar>(1e-6)) {
      return std::abs(val) <= tol;
    }

    template <typename Scalar = double>
    inline bool approx_eq(Scalar a, Scalar b, Scalar tol = static_cast<Scalar>(1e-6)) {
      return std::abs(a - b) <= tol;
    }

    template <typename DerivedA, typename DerivedB>
    inline bool approx_eq_vec(const Eigen::MatrixBase<DerivedA>& a, const Eigen::MatrixBase<DerivedB>& b, double tol = 1e-6) {
      if (a.size() != b.size()) return false;
      return (a - b).template lpNorm<Eigen::Infinity>() <= tol;
    }

    template <typename Scalar = double>
    inline Scalar transform_range(Scalar val, Scalar in_min, Scalar in_max, Scalar out_min, Scalar out_max) {
      const Scalar span = in_max - in_min;
      if (std::abs(span) < static_cast<Scalar>(1e-12)) {
        return static_cast<Scalar>(0.5) * (out_min + out_max);
      }
      const Scalar t = std::clamp((val - in_min) / span, static_cast<Scalar>(0.0), static_cast<Scalar>(1.0));
      return out_min + t * (out_max - out_min);
    }

  } // namespace math
} // namespace mpc_nav_core
