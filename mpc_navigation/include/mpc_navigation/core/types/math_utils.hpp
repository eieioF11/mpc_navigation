#pragma once

#include <algorithm>
#include <cmath>
#include <Eigen/Dense>

namespace mpc_nav_core {
  namespace math {

    constexpr double kPi    = 3.14159265358979323846;
    constexpr double kTwoPi = 2.0 * kPi;

    /**
     * @brief Wrap an angle in radians to the interval [-pi, pi)
     * @param angle Input angle in radians
     * @return Normalized angle in [-pi, pi)
     */
    template <typename Scalar = double>
    inline Scalar normalize_angle(Scalar angle) {
      constexpr Scalar pi     = static_cast<Scalar>(kPi);
      constexpr Scalar two_pi = static_cast<Scalar>(kTwoPi);
      Scalar a                = std::fmod(angle + pi, two_pi);
      if (a < static_cast<Scalar>(0.0)) a += two_pi;
      return a - pi;
    }

    /**
     * @brief Convert an angle from degrees to radians
     * @param deg Angle in degrees
     * @return Angle in radians
     */
    template <typename Scalar = double>
    inline Scalar deg_to_rad(Scalar deg) {
      return deg * static_cast<Scalar>(kPi / 180.0);
    }

    /**
     * @brief Convert an angle from radians to degrees
     * @param rad Angle in radians
     * @return Angle in degrees
     */
    template <typename Scalar = double>
    inline Scalar rad_to_deg(Scalar rad) {
      return rad * static_cast<Scalar>(180.0 / kPi);
    }

    /**
     * @brief Check whether a scalar value is approximately zero within a tolerance
     * @param val Scalar value to test
     * @param tol Non-negative absolute tolerance
     * @return True if |val| <= tol, false otherwise
     */
    template <typename Scalar = double>
    inline bool approx_zero(Scalar val, Scalar tol = static_cast<Scalar>(1e-6)) {
      return std::abs(val) <= tol;
    }

    /**
     * @brief Check whether two scalar values are approximately equal within a tolerance
     * @param a First scalar value
     * @param b Second scalar value
     * @param tol Non-negative absolute tolerance
     * @return True if |a - b| <= tol, false otherwise
     */
    template <typename Scalar = double>
    inline bool approx_eq(Scalar a, Scalar b, Scalar tol = static_cast<Scalar>(1e-6)) {
      return std::abs(a - b) <= tol;
    }

    /**
     * @brief Check whether two Eigen vectors or matrices are approximately equal in L-infinity norm
     * @param a First Eigen matrix or vector expression
     * @param b Second Eigen matrix or vector expression
     * @param tol Maximum allowed element-wise absolute difference
     * @return True if dimensions match and max |a_i - b_i| <= tol, false otherwise
     */
    template <typename DerivedA, typename DerivedB>
    inline bool approx_eq_vec(const Eigen::MatrixBase<DerivedA>& a, const Eigen::MatrixBase<DerivedB>& b, double tol = 1e-6) {
      if (a.size() != b.size()) return false;
      return (a - b).template lpNorm<Eigen::Infinity>() <= tol;
    }

    /**
     * @brief Linearly remap and clamp a scalar from an input range to an output range
     * @param val Input value to remap
     * @param in_min Lower bound of the input range
     * @param in_max Upper bound of the input range
     * @param out_min Lower bound of the output range
     * @param out_max Upper bound of the output range
     * @return Remapped value clamped to [out_min, out_max], or midpoint if input span is degenerate
     */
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
