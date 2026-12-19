#pragma once
// Small math helpers for the D3 attitude-control experiment: quaternions and 3x3 matrices.
// Vectors reuse fts::Vec3 from plan 1.
//
// Quaternion convention: q = (w, x, y, z), Hamilton product, q maps body vectors to the
// inertial frame: v_I = q * v_B * q^-1 (SPEC 1: "기체 → ECI").
#include <cmath>

#include "fts/vec3.hpp"

namespace fts::d3 {

using fts::Vec3;

struct Quat {
  double w = 1, x = 0, y = 0, z = 0;
  Vec3 vec() const { return {x, y, z}; }
};

inline Quat operator*(const Quat& a, const Quat& b) {
  return {a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z,
          a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y,
          a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x,
          a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w};
}
inline Quat conj(const Quat& q) { return {q.w, -q.x, -q.y, -q.z}; }
inline double qnorm(const Quat& q) { return std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z); }
inline Quat normalized(const Quat& q) {
  const double n = qnorm(q);
  return {q.w / n, q.x / n, q.y / n, q.z / n};
}
inline Quat qscale(const Quat& q, double s) { return {q.w * s, q.x * s, q.y * s, q.z * s}; }
inline Quat qadd(const Quat& a, const Quat& b) { return {a.w + b.w, a.x + b.x, a.y + b.y, a.z + b.z}; }

// Body -> inertial rotation of a vector.
inline Vec3 rotate(const Quat& q, const Vec3& v) {
  // v' = v + 2 w (u x v) + 2 u x (u x v), u = vector part
  const Vec3 u = q.vec();
  const Vec3 t = 2.0 * cross(u, v);
  return v + q.w * t + cross(u, t);
}
// Inertial -> body.
inline Vec3 rotate_inv(const Quat& q, const Vec3& v) { return rotate(conj(q), v); }

inline Quat from_axis_angle(const Vec3& axis_unit, double angle) {
  const double s = std::sin(0.5 * angle);
  return {std::cos(0.5 * angle), axis_unit.x * s, axis_unit.y * s, axis_unit.z * s};
}

// Rotation vector (axis * angle) of a unit quaternion, angle in [0, pi].
inline Vec3 rotation_vector(const Quat& q_in) {
  Quat q = q_in;
  if (q.w < 0) q = qscale(q, -1.0);
  const double s = norm(q.vec());
  if (s < 1e-300) return {0, 0, 0};
  const double angle = 2.0 * std::atan2(s, q.w);
  return q.vec() * (angle / s);
}

// Quaternion of the frame whose axes (expressed in the inertial frame) are the columns
// ex, ey, ez (orthonormal, right-handed): maps body (1,0,0) -> ex etc.
inline Quat from_axes(const Vec3& ex, const Vec3& ey, const Vec3& ez) {
  const double m00 = ex.x, m10 = ex.y, m20 = ex.z;
  const double m01 = ey.x, m11 = ey.y, m21 = ey.z;
  const double m02 = ez.x, m12 = ez.y, m22 = ez.z;
  const double tr = m00 + m11 + m22;
  Quat q;
  if (tr > 0) {
    const double s = 0.5 / std::sqrt(tr + 1.0);
    q = {0.25 / s, (m21 - m12) * s, (m02 - m20) * s, (m10 - m01) * s};
  } else if (m00 > m11 && m00 > m22) {
    const double s = 2.0 * std::sqrt(1.0 + m00 - m11 - m22);
    q = {(m21 - m12) / s, 0.25 * s, (m01 + m10) / s, (m02 + m20) / s};
  } else if (m11 > m22) {
    const double s = 2.0 * std::sqrt(1.0 + m11 - m00 - m22);
    q = {(m02 - m20) / s, (m01 + m10) / s, 0.25 * s, (m12 + m21) / s};
  } else {
    const double s = 2.0 * std::sqrt(1.0 + m22 - m00 - m11);
    q = {(m10 - m01) / s, (m02 + m20) / s, (m12 + m21) / s, 0.25 * s};
  }
  return normalized(q);
}

// Diagonal inertia (axisymmetric bodies only need diag(Ix, It, It)).
struct Diag3 {
  double x = 0, y = 0, z = 0;
};
inline Vec3 mul(const Diag3& d, const Vec3& v) { return {d.x * v.x, d.y * v.y, d.z * v.z}; }

inline double clampd(double v, double lo, double hi) { return v < lo ? lo : (v > hi ? hi : v); }

}  // namespace fts::d3
